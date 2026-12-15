"""Minimal, instrumented Hokuyo SCIP 2.0 client (UST-10LX).

Differences from ``drivers/lidar.py`` that matter for Real2Sim:

* keeps the **sensor timestamp** (ms, 24 bit) of every scan, so the scan period
  and the host-side jitter/latency can be separated;
* keeps the **host arrival time** of the first and last byte of every scan;
* optional **intensity** (``ME`` command), needed for dropout-vs-reflectivity;
* verifies every line **checksum** and counts corrupted scans;
* never ``os._exit``s on timeout: an Ethernet dropout is *logged as data*
  (event ``lidar_timeout``/``lidar_reconnect``) and the reader reconnects.

Ranges are stored raw (``uint32``, mm). On the UST-10LX values < 21 are error
codes and 65533+ means "no echo"; see ``analysis.io.valid_mask``.

Beam ``i`` is at angle ``-135 deg + 0.25 deg * i`` in the sensor frame (x forward,
y left, CCW positive): index 540 looks straight ahead.
"""

from __future__ import annotations

import logging
import socket
import threading
import time
from dataclasses import dataclass

import numpy as np

from .recorder import StreamWriter, now_ns

N_STEPS = 1081
ANGLE_MIN_DEG = -135.0
STEP_DEG = 0.25
FRONT_INDEX = 540

log = logging.getLogger(__name__)


# ----------------------------------------------------------------------------- codec
def decode_chars(chars: bytes, width: int) -> np.ndarray:
    """Decode SCIP n-character encoding (6 bits/char, offset 0x30) -> uint32 array."""
    a = np.frombuffer(chars, dtype=np.uint8).astype(np.uint32) - 0x30
    if a.size % width:
        raise ValueError(f"payload length {a.size} not a multiple of {width}")
    a = a.reshape(-1, width)
    out = np.zeros(a.shape[0], dtype=np.uint32)
    for k in range(width):
        out = (out << 6) | a[:, k]
    return out


def encode_chars(values: np.ndarray, width: int) -> bytes:
    v = np.asarray(values, dtype=np.uint64).reshape(-1, 1)
    shifts = np.arange(width - 1, -1, -1, dtype=np.uint64) * 6
    chars = ((v >> shifts) & 0x3F) + 0x30
    return chars.astype(np.uint8).tobytes()


def checksum(data: bytes) -> int:
    return (sum(data) & 0x3F) + 0x30


def line_ok(line: bytes) -> bool:
    return len(line) >= 1 and checksum(line[:-1]) == line[-1]


def data_lines(payload: bytes, width: int = 64) -> list[bytes]:
    return [payload[i : i + width] + bytes([checksum(payload[i : i + width])]) for i in range(0, len(payload), width)]


@dataclass
class Scan:
    seq: int
    t_ns: int  # host monotonic time when the last byte of the scan was received
    t_first_ns: int  # host monotonic time when the first byte was received
    sensor_ts_ms: int  # sensor clock, 24-bit wrapping
    ranges: np.ndarray  # (N,) uint32 mm, raw
    intensity: np.ndarray | None  # (N,) uint32, raw


def parse_scan_block(block: bytes, with_intensity: bool, n_steps: int = N_STEPS):
    """Parse one LF-LF terminated SCIP data block.

    Returns ``(sensor_ts_ms, ranges, intensity)`` or raises ValueError.
    """
    lines = block.replace(b"\r", b"").split(b"\n")
    if len(lines) < 4:
        raise ValueError("short block")
    status = lines[1]
    if status[:2] != b"99":
        raise ValueError(f"status {status!r}")
    ts_line = lines[2]
    if not line_ok(ts_line):
        raise ValueError("timestamp checksum")
    ts = int(decode_chars(ts_line[:4], 4)[0])
    payload = bytearray()
    for ln in lines[3:]:
        if not ln:
            continue
        if not line_ok(ln):
            raise ValueError("data checksum")
        payload += ln[:-1]
    width = 6 if with_intensity else 3
    if len(payload) != n_steps * width:
        raise ValueError(f"payload {len(payload)} != {n_steps * width}")
    vals = decode_chars(bytes(payload), 3)
    if with_intensity:
        vals = vals.reshape(-1, 2)
        return ts, vals[:, 0].copy(), vals[:, 1].copy()
    return ts, vals, None


# ----------------------------------------------------------------------------- reader
class HokuyoReader:
    def __init__(
        self,
        ip: str,
        port: int,
        writer: StreamWriter | None = None,
        *,
        intensity: bool = True,
        start: int = 0,
        end: int = N_STEPS - 1,
        event=None,
        read_timeout_s: float = 0.3,
        reconnect_after_s: float = 2.0,
    ) -> None:
        self.ip, self.port = ip, port
        self.w = writer
        self.intensity = intensity
        self.start_step, self.end_step = start, end
        self.n_steps = end - start + 1
        self.event = event or (lambda kind, **kw: None)
        self.read_timeout_s = read_timeout_s
        self.reconnect_after_s = reconnect_after_s
        self.info: dict[str, str] = {}
        self.stats = {"scans": 0, "bad_blocks": 0, "timeouts": 0, "reconnects": 0, "other_blocks": 0}
        self._latest: Scan | None = None
        self._cv = threading.Condition()
        self._running = False
        self._sock: socket.socket | None = None
        self._thread: threading.Thread | None = None

    # -- public API ------------------------------------------------------------
    def start(self, wait_first_scan_s: float = 5.0) -> None:
        self._connect()
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True, name="r2s-lidar")
        self._thread.start()
        if wait_first_scan_s and self.wait_new(-1, wait_first_scan_s) is None:
            raise TimeoutError(f"no lidar scan within {wait_first_scan_s}s from {self.ip}:{self.port}")

    def stop(self) -> None:
        self._running = False
        try:
            if self._sock:
                self._sock.sendall(b"QT\n")
        except OSError:
            pass
        if self._thread:
            self._thread.join(timeout=2)
        self._close_sock()

    def latest(self) -> Scan | None:
        with self._cv:
            return self._latest

    def wait_new(self, after_seq: int, timeout: float) -> Scan | None:
        deadline = time.monotonic() + timeout
        with self._cv:
            while self._latest is None or self._latest.seq <= after_seq:
                left = deadline - time.monotonic()
                if left <= 0:
                    return None
                self._cv.wait(left)
            return self._latest

    # -- socket ----------------------------------------------------------------
    def _close_sock(self) -> None:
        if self._sock:
            try:
                self._sock.close()
            except OSError:
                pass
        self._sock = None

    def _request(self, sock: socket.socket, cmd: bytes, buf: bytearray, timeout: float = 1.0) -> bytes:
        """Send a one-shot command and return its reply block (stream must be stopped)."""
        sock.sendall(cmd + b"\n")
        deadline = time.monotonic() + timeout
        while True:
            i = buf.find(b"\n\n")
            if i >= 0:
                block = bytes(buf[:i])
                del buf[: i + 2]
                if block.split(b"\n", 1)[0].strip() == cmd:
                    return block
                continue  # leftover from a previous stream
            if time.monotonic() > deadline:
                raise TimeoutError(f"no reply to {cmd!r}")
            try:
                buf += sock.recv(65536)
            except socket.timeout:
                pass

    def _connect(self) -> None:
        sock = socket.create_connection((self.ip, self.port), timeout=2.0)
        sock.settimeout(0.2)
        buf = bytearray()
        sock.sendall(b"QT\n")
        time.sleep(0.05)
        try:
            while sock.recv(65536):
                pass
        except socket.timeout:
            pass
        if not self.info:
            for cmd in (b"VV", b"PP", b"II"):
                try:
                    self.info[cmd.decode()] = self._request(sock, cmd, buf).decode(errors="replace")
                except Exception as e:
                    self.info[cmd.decode()] = f"error: {e!r}"
        head = b"ME" if self.intensity else b"MD"
        self._head = head
        # MD/ME <start:4><end:4><cluster:2><interval:1><count:2>, count 00 = infinite
        cmd = head + f"{self.start_step:04d}{self.end_step:04d}00000".encode()
        sock.sendall(cmd + b"\n")
        sock.settimeout(self.read_timeout_s)
        self._sock = sock

    # -- loop ------------------------------------------------------------------
    def _loop(self) -> None:
        buf = bytearray()
        t_first = 0
        last_data = time.monotonic()
        seq = 0
        while self._running:
            try:
                chunk = self._sock.recv(65536)
                if not chunk:
                    raise ConnectionError("lidar closed the connection")
            except (socket.timeout, TimeoutError):
                self.stats["timeouts"] += 1
                self.event("lidar_timeout", silent_s=round(time.monotonic() - last_data, 3))
                if time.monotonic() - last_data > self.reconnect_after_s:
                    self._reconnect()
                    buf.clear()
                    last_data = time.monotonic()
                continue
            except OSError as e:
                if not self._running:
                    return
                self.event("lidar_socket_error", error=repr(e))
                time.sleep(0.2)
                self._reconnect()
                buf.clear()
                continue
            t_recv = now_ns()
            last_data = time.monotonic()
            if not buf:
                t_first = t_recv
            buf += chunk
            while True:
                i = buf.find(b"\n\n")
                if i < 0:
                    break
                block = bytes(buf[:i])
                del buf[: i + 2]
                block_t_first = t_first
                t_first = t_recv  # next block's first byte arrived at the latest recv
                block = block.lstrip(b"\n")
                if not block:
                    continue
                if not block.startswith(self._head):
                    self.stats["other_blocks"] += 1
                    continue
                parts = block.split(b"\n", 2)
                if len(parts) < 3:  # command ack ("00P") or error status, not a scan
                    if len(parts) == 2 and parts[1][:2] != b"00":
                        self.event("lidar_status", status=parts[1].decode(errors="replace"))
                    continue
                try:
                    ts, ranges, inten = parse_scan_block(block, self.intensity, self.n_steps)
                except ValueError as e:
                    self.stats["bad_blocks"] += 1
                    self.event("lidar_bad_block", error=str(e))
                    continue
                seq += 1
                scan = Scan(seq, t_recv, block_t_first, ts, ranges, inten)
                self.stats["scans"] += 1
                if self.w is not None:
                    row = dict(t_ns=t_recv, t_first_ns=block_t_first, sensor_ts_ms=ts, seq=seq, ranges=ranges)
                    if inten is not None:
                        row["intensity"] = inten
                    self.w.append(**row)
                with self._cv:
                    self._latest = scan
                    self._cv.notify_all()

    def _reconnect(self) -> None:
        self._close_sock()
        while self._running:
            try:
                self._connect()
                self.stats["reconnects"] += 1
                self.event("lidar_reconnect")
                return
            except OSError as e:
                self.event("lidar_reconnect_failed", error=repr(e))
                time.sleep(0.5)


def beam_angles_rad(n: int = N_STEPS) -> np.ndarray:
    return np.deg2rad(ANGLE_MIN_DEG + STEP_DEG * np.arange(n))


def front_min_mm(ranges: np.ndarray, half_width: int = 60, center: int = FRONT_INDEX) -> float:
    """Minimum valid range in ``[center-half_width, center+half_width]``; inf if none valid."""
    w = ranges[max(center - half_width, 0) : center + half_width + 1].astype(np.int64)
    w = w[(w >= 21) & (w < 65533)]
    return float(w.min()) if w.size else float("inf")
