"""Instrumented Pi <-> Arduino I2C link (same wire protocol as ``drivers/master_i2c.py``).

Protocol (firmware ``low_level/src/Asserv2bazar``):

* write: ``write_i2c_block_data(0x08, 0, pack('<ff', speed_mm_s, steer_deg))``
* read : ``read_i2c_block_data(0x08, 0, 12)`` -> ``<fff`` = (V_lipo, V_nimh, fork_speed_mm_s)

What the firmware does with it (this is what the analysis must model):

* steering servo PWM refreshed every 5 ms (200 Hz), ``map(deg, -30, 30, 1261, 2501)`` us;
* speed PID + fork speed every 20 ms (50 Hz); fork speed = mean of the last 3
  samples -> ~41 mm/s quantisation and ~30 ms built-in group delay; **unsigned**
  (reverse reads positive);
* reverse from forward/stop goes through 10 ms neutral + 150 ms full reverse
  (brake/arm) + 10 ms neutral before reverse is engaged;
* watchdog: no command for 150 ms -> motor neutral + steering centred.

Like production, both threads *sleep after* each transaction (``write_sleep_s``
default 1 ms, ``read_sleep_s`` default 100 ms = ``I2C_SLEEP_RECEIVED``). Every
transaction is logged with its start/end time so the analysis sees the real
rates, durations, errors and the staleness of the speed reading.

Unlike production, an I2C error backs off 10 ms (production sleeps 1 s, which
is longer than the Arduino 150 ms watchdog: the car stops on a single error).
"""

from __future__ import annotations

import struct
import threading
import time

from . import C
from .recorder import StreamWriter, now_ns

N_FLOATS = 3


def open_bus(bus_id: int = 1):
    try:
        import smbus  # type: ignore

        return smbus.SMBus(bus_id)
    except ImportError:
        import smbus2  # type: ignore

        return smbus2.SMBus(bus_id)


class I2CLink:
    def __init__(
        self,
        bus,
        w_write: StreamWriter,
        w_read: StreamWriter,
        w_cmd: StreamWriter,
        *,
        write_sleep_s: float = 1e-3,
        read_sleep_s: float | None = C.I2C_SLEEP_RECEIVED,
        addr: int = C.SLAVE_ADDRESS,
        event=None,
        log_every_write: int = 1,
        steer_limit_deg: float = C.MAX_ANGLE,
    ) -> None:
        self.steer_limit_deg = float(steer_limit_deg)
        self.bus = bus
        self.addr = addr
        self.w_write, self.w_read, self.w_cmd = w_write, w_read, w_cmd
        self.write_sleep_s = write_sleep_s
        self.read_sleep_s = read_sleep_s
        self.event = event or (lambda kind, **kw: None)
        self.log_every_write = max(1, int(log_every_write))
        self._lock = threading.Lock()
        self._speed = 0.0
        self._steer = 0.0
        self._last_read: tuple[int, float, float, float] | None = None
        self._running = False
        self._threads: list[threading.Thread] = []
        self.stats = {"writes": 0, "write_errors": 0, "reads": 0, "read_errors": 0}

    # -- commands ------------------------------------------------------------
    def set_command(self, speed_mm_s: float, steer_deg: float, source: str = "proc") -> None:
        speed_mm_s = float(min(max(speed_mm_s, C.BACKWARD_IA_SPEED), C.MAX_IA_SPEED))
        steer_deg = float(min(max(steer_deg, -self.steer_limit_deg), self.steer_limit_deg))
        with self._lock:
            changed = (speed_mm_s, steer_deg) != (self._speed, self._steer)
            self._speed, self._steer = speed_mm_s, steer_deg
        if changed:
            self.w_cmd.append(t_ns=now_ns(), speed=speed_mm_s, steer=steer_deg, source=source)

    def command(self) -> tuple[float, float]:
        with self._lock:
            return self._speed, self._steer

    def latest_read(self) -> tuple[int, float, float, float] | None:
        """(t_ns, v_lipo, v_nimh, fork_speed_mm_s) of the last successful read."""
        with self._lock:
            return self._last_read

    def set_read_sleep(self, read_sleep_s: float | None) -> None:
        self.read_sleep_s = read_sleep_s
        self.event("i2c_read_sleep", read_sleep_s=read_sleep_s)

    # -- threads -------------------------------------------------------------
    def start(self) -> None:
        self._running = True
        self.w_cmd.append(t_ns=now_ns(), speed=0.0, steer=0.0, source="init")
        self._threads = [
            threading.Thread(target=self._write_loop, daemon=True, name="r2s-i2c-w"),
            threading.Thread(target=self._read_loop, daemon=True, name="r2s-i2c-r"),
        ]
        for t in self._threads:
            t.start()

    def stop(self) -> None:
        self.set_command(0.0, 0.0, source="stop")
        time.sleep(0.05)  # let the writer push zeros
        self._running = False
        for t in self._threads:
            t.join(timeout=1.0)
        payload = list(struct.pack("<ff", 0.0, 0.0))
        for _ in range(3):
            try:
                self.bus.write_i2c_block_data(self.addr, 0, payload)
            except Exception:
                pass
            time.sleep(0.005)

    def _write_loop(self) -> None:
        n = 0
        while self._running:
            with self._lock:
                speed, steer = self._speed, self._steer
            payload = list(struct.pack("<ff", speed, steer))
            t0 = now_ns()
            try:
                self.bus.write_i2c_block_data(self.addr, 0, payload)
                ok = True
            except Exception as e:
                ok = False
                self.stats["write_errors"] += 1
                self.event("i2c_write_error", error=repr(e))
            t1 = now_ns()
            self.stats["writes"] += 1
            n += 1
            if not ok or n % self.log_every_write == 0:
                self.w_write.append(t0_ns=t0, t1_ns=t1, ok=ok, speed=speed, steer=steer)
            time.sleep(self.write_sleep_s if ok else 0.01)

    def _read_loop(self) -> None:
        length = N_FLOATS * 4
        while self._running:
            sleep = self.read_sleep_s
            if sleep is None:
                time.sleep(0.05)
                continue
            t0 = now_ns()
            vals = (float("nan"),) * N_FLOATS
            try:
                data = self.bus.read_i2c_block_data(self.addr, 0, length)
                ok = len(data) >= length
                if ok:
                    vals = struct.unpack("<" + "f" * N_FLOATS, bytes(data[:length]))
            except Exception as e:
                ok = False
                self.stats["read_errors"] += 1
                self.event("i2c_read_error", error=repr(e))
            t1 = now_ns()
            self.stats["reads"] += 1
            self.w_read.append(t0_ns=t0, t1_ns=t1, ok=ok, v_lipo=vals[0], v_nimh=vals[1], speed=vals[2])
            if ok:
                with self._lock:
                    self._last_read = (t1, vals[0], vals[1], vals[2])
            time.sleep(sleep if ok else 0.01)
