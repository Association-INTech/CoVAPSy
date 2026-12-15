"""Simulated car for ``--dry-run`` and for the unit tests.

* ``FakeWorld``: kinematic bicycle in a 12 x 8 m room with 3 pillars, with
  motor dead time + first-order lag, a rate-limited servo with gain/trim error,
  ESC reverse arming, the Arduino 150 ms watchdog and the firmware fork-speed
  estimator (20 ms tick, mean of 3, unsigned).
* ``FakeSMBus``: speaks the same I2C block protocol as the Arduino.
* ``FakeHokuyo``: a TCP server speaking SCIP 2.0 (QT/VV/PP/II/MD/ME), 40 Hz,
  range noise, dropouts, sensor timestamps, network jitter and rare stalls.

The "true" parameters are in ``FakeWorld.TRUTH`` so the tests can check that
the analysis recovers them.
"""

from __future__ import annotations

import math
import random
import socket
import struct
import threading
import time

import numpy as np

from .scip import N_STEPS, beam_angles_rad, checksum, data_lines, encode_chars


class FakeWorld:
    TRUTH = dict(
        wheelbase_m=0.257,
        dead_time_s=0.06,
        tau_v_s=0.25,
        tau_coast_s=0.8,
        steer_gain=0.8,
        steer_trim_deg=0.5,
        servo_rate_dps=350.0,
        reverse_arm_s=0.17,
        watchdog_s=0.15,
        range_sigma_mm=(8.0, 0.004),  # sigma = a + b * r_mm
        dropout_p=0.005,
    )
    ROOM = (0.0, 12.0, 0.0, 8.0)
    PILLARS = ((4.0, 1.5, 0.15), (8.0, 6.5, 0.15), (10.0, 2.0, 0.15), (6.0, 6.0, 0.2))
    EDGE_MM = 79.0 / 32.0

    def __init__(self, pose=(1.0, 4.0, 0.0), seed: int = 0) -> None:
        self.T = dict(self.TRUTH)
        self.x, self.y, self.yaw = pose
        self.v = 0.0
        self.delta = 0.0
        self.t_ns = time.monotonic_ns()
        self.lock = threading.Lock()
        self.rng = np.random.default_rng(seed)
        self._queue: list[tuple[int, float, float]] = []
        self._applied = (0.0, 0.0)
        self._last_cmd_ns = 0
        self._reverse_since: int | None = None
        self._dist_mm = 0.0
        self._edges_prev = 0
        self._fork_tick_ns = self.t_ns
        self._fork_samples = [0.0, 0.0, 0.0]
        self.fork_speed = 0.0

    def set_cmd(self, t_ns: int, speed_mm_s: float, steer_deg: float) -> None:
        with self.lock:
            self._advance(t_ns)
            self._last_cmd_ns = t_ns
            self._queue.append((t_ns + int(self.T["dead_time_s"] * 1e9), speed_mm_s, steer_deg))

    def advance_to(self, t_ns: int) -> None:
        with self.lock:
            self._advance(t_ns)

    def pose(self) -> tuple[float, float, float]:
        with self.lock:
            return self.x, self.y, self.yaw

    def _advance(self, t_ns: int) -> None:
        dt_ns = 1_000_000
        T = self.T
        while self.t_ns + dt_ns <= t_ns:
            self.t_ns += dt_ns
            dt = dt_ns / 1e9
            while self._queue and self._queue[0][0] <= self.t_ns:
                _, sp, st = self._queue.pop(0)
                prev = self._applied[0]
                if sp < 0 <= prev:
                    self._reverse_since = self.t_ns
                self._applied = (sp, st)
            sp, st = self._applied
            if self.t_ns - self._last_cmd_ns > T["watchdog_s"] * 1e9:
                sp, st = 0.0, 0.0
            if sp < 0 and self._reverse_since is not None and self.t_ns - self._reverse_since < T["reverse_arm_s"] * 1e9:
                sp = 0.0
            v_target = sp / 1000.0
            tau = T["tau_v_s"] if sp != 0 else T["tau_coast_s"]
            self.v += (v_target - self.v) * dt / tau
            d_target = math.radians(T["steer_gain"] * st + T["steer_trim_deg"])
            max_step = math.radians(T["servo_rate_dps"]) * dt
            self.delta += max(-max_step, min(max_step, d_target - self.delta))
            nx = self.x + self.v * math.cos(self.yaw) * dt
            ny = self.y + self.v * math.sin(self.yaw) * dt
            x0, x1, y0, y1 = self.ROOM
            if x0 + 0.2 < nx < x1 - 0.2 and y0 + 0.2 < ny < y1 - 0.2:
                self.x, self.y = nx, ny
                self.yaw += self.v / T["wheelbase_m"] * math.tan(self.delta) * dt
            else:
                self.v = 0.0
            self._dist_mm += abs(self.v) * dt * 1000.0
            if self.t_ns - self._fork_tick_ns >= 20_000_000:  # firmware updateSpeed() @ 50 Hz
                edges = int(self._dist_mm / self.EDGE_MM)
                n = edges - self._edges_prev
                self._edges_prev = edges
                dt_ms = (self.t_ns - self._fork_tick_ns) / 1e6
                self._fork_tick_ns = self.t_ns
                self._fork_samples = [n / 32.0 * 79.0 / (dt_ms * 1e-3)] + self._fork_samples[:2]
                self.fork_speed = sum(self._fork_samples) / 3.0

    # ------------------------------------------------------------------ lidar
    def raycast_mm(self) -> np.ndarray:
        with self.lock:
            x, y, yaw = self.x, self.y, self.yaw
        ang = yaw + beam_angles_rad(N_STEPS)
        c, s = np.cos(ang), np.sin(ang)
        x0, x1, y0, y1 = self.ROOM
        with np.errstate(divide="ignore", invalid="ignore"):
            tx = np.where(c > 0, (x1 - x) / c, np.where(c < 0, (x0 - x) / c, np.inf))
            ty = np.where(s > 0, (y1 - y) / s, np.where(s < 0, (y0 - y) / s, np.inf))
        t = np.minimum(tx, ty)
        for px, py, r in self.PILLARS:
            ox, oy = x - px, y - py
            b = ox * c + oy * s
            disc = b * b - (ox * ox + oy * oy - r * r)
            hit = disc >= 0
            tp = -b - np.sqrt(np.where(hit, disc, 0.0))
            t = np.where(hit & (tp > 0) & (tp < t), tp, t)
        r_mm = t * 1000.0
        a, b = self.T["range_sigma_mm"]
        r_mm = r_mm + self.rng.normal(0.0, 1.0, r_mm.shape) * (a + b * r_mm)
        out = np.clip(np.round(r_mm), 21, 65000).astype(np.uint32)
        out[self.rng.random(out.shape) < self.T["dropout_p"]] = 65533
        out[r_mm > 25000] = 65533
        return out


class FakeSMBus:
    def __init__(self, world: FakeWorld, write_s: float = 0.0009, read_s: float = 0.0013) -> None:
        self.world, self.write_s, self.read_s = world, write_s, read_s

    def write_i2c_block_data(self, addr: int, reg: int, data: list[int]) -> None:
        time.sleep(self.write_s)
        speed, steer = struct.unpack("<ff", bytes(data))
        self.world.set_cmd(time.monotonic_ns(), speed, steer)

    def read_i2c_block_data(self, addr: int, reg: int, n: int) -> list[int]:
        time.sleep(self.read_s)
        self.world.advance_to(time.monotonic_ns())
        return list(struct.pack("<fff", 7.6, 7.2, self.world.fork_speed))[:n]

    def close(self) -> None:
        pass


class FakeHokuyo(threading.Thread):
    def __init__(self, world: FakeWorld, period_s: float = 0.025, stall_p: float = 0.003) -> None:
        super().__init__(daemon=True, name="fake-hokuyo")
        self.world = world
        self.period_s = period_s
        self.stall_p = stall_p
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        self.alive = True
        self._t0 = time.monotonic()
        self.start()

    def close(self) -> None:
        self.alive = False
        try:
            self.srv.close()
        except OSError:
            pass

    def _ts(self) -> int:
        return int((time.monotonic() - self._t0) * 1000 + 16_000_000) & 0xFFFFFF  # wraps after ~13 min

    def run(self) -> None:
        while self.alive:
            try:
                conn, _ = self.srv.accept()
            except OSError:
                return
            self._serve(conn)

    def _serve(self, conn: socket.socket) -> None:
        conn.settimeout(0.005)
        buf = b""
        head = None
        next_t = time.monotonic()
        while self.alive:
            try:
                d = conn.recv(4096)
                if not d:
                    break
                buf += d
            except (socket.timeout, TimeoutError):
                pass
            except OSError:
                break
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                cmd = line.strip()
                if not cmd:
                    continue
                if cmd == b"QT":
                    head = None
                    conn.sendall(b"QT\n00P\n\n")
                elif cmd in (b"VV", b"PP", b"II"):
                    body = b"VEND:FAKE;" if cmd == b"VV" else b"MODL:FAKE-UST;"
                    conn.sendall(cmd + b"\n00P\n" + body + bytes([checksum(body)]) + b"\n\n")
                elif cmd[:2] in (b"MD", b"ME"):
                    head = cmd
                    conn.sendall(cmd + b"\n00P\n\n")
                    next_t = time.monotonic()
            if head is not None and time.monotonic() >= next_t:
                next_t += self.period_s
                self.world.advance_to(time.monotonic_ns())
                ranges = self.world.raycast_mm()
                if head[:2] == b"ME":
                    inten = np.clip(3000 - ranges.astype(np.float64) * 0.1, 50, 6000).astype(np.uint32)
                    pairs = np.stack([ranges, inten], axis=1).reshape(-1)
                    payload = encode_chars(pairs, 3)
                else:
                    payload = encode_chars(ranges, 3)
                ts = encode_chars(np.array([self._ts()]), 4)
                block = head + b"\n99b\n" + ts + bytes([checksum(ts)]) + b"\n" + b"\n".join(data_lines(payload)) + b"\n\n"
                if random.random() < self.stall_p:
                    time.sleep(0.06)  # ethernet hiccup
                time.sleep(random.uniform(0.0, 0.002))
                try:
                    conn.sendall(block)
                except OSError:
                    break
        conn.close()
