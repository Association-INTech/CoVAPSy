"""Raspberry Pi state: model, temperature, clock, throttling (all best-effort)."""

from __future__ import annotations

import os
import platform
import subprocess
import threading
import time
from pathlib import Path

from .recorder import StreamWriter, now_ns

# vcgencmd get_throttled bits
THROTTLE_BITS = {
    0: "under_voltage_now",
    1: "freq_capped_now",
    2: "throttled_now",
    3: "soft_temp_limit_now",
    16: "under_voltage_occurred",
    17: "freq_capped_occurred",
    18: "throttled_occurred",
    19: "soft_temp_limit_occurred",
}


def _read(path: str) -> str | None:
    try:
        return Path(path).read_text().strip().strip("\x00")
    except OSError:
        return None


def cpu_temp_c() -> float:
    v = _read("/sys/class/thermal/thermal_zone0/temp")
    return float(v) / 1000.0 if v else float("nan")


def cpu_freq_mhz(cpu: int = 0) -> float:
    v = _read(f"/sys/devices/system/cpu/cpu{cpu}/cpufreq/scaling_cur_freq")
    return float(v) / 1000.0 if v else float("nan")


def throttled() -> int:
    try:
        out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=1).stdout
        return int(out.strip().split("=")[1], 16)
    except Exception:
        return -1


def decode_throttled(v: int) -> list[str]:
    if v < 0:
        return ["unknown"]
    return [name for bit, name in THROTTLE_BITS.items() if v & (1 << bit)]


def _git(*args: str) -> str | None:
    try:
        from . import REPO_ROOT

        return subprocess.run(["git", "-C", str(REPO_ROOT), *args], capture_output=True, text=True, timeout=3).stdout.strip()
    except Exception:
        return None


def _versions() -> dict:
    out = {}
    for mod in ("numpy", "scipy", "onnxruntime", "smbus", "smbus2", "gpiozero"):
        try:
            m = __import__(mod)
            out[mod] = getattr(m, "__version__", "?")
        except Exception:
            out[mod] = None
    return out


def snapshot() -> dict:
    thr = throttled()
    return {
        "hostname": platform.node(),
        "model": _read("/proc/device-tree/model"),
        "kernel": platform.release(),
        "python": platform.python_version(),
        "cpu_count": os.cpu_count(),
        "governor": _read("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor"),
        "freq_mhz": cpu_freq_mhz(),
        "freq_max_mhz": (float(_read("/sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq") or "nan") / 1000.0),
        "temp_c": cpu_temp_c(),
        "throttled": thr,
        "throttled_flags": decode_throttled(thr),
        "loadavg": os.getloadavg(),
        "git_commit": _git("rev-parse", "HEAD"),
        "git_dirty": bool(_git("status", "--porcelain")),
        "versions": _versions(),
    }


class SysMonitor(threading.Thread):
    """Logs temp / freq / throttling / load to stream ``sys`` at ``period_s``."""

    def __init__(self, writer: StreamWriter, period_s: float = 1.0) -> None:
        super().__init__(daemon=True, name="r2s-sysmon")
        self.w = writer
        self.period_s = period_s
        self._halt = threading.Event()

    def run(self) -> None:
        while not self._halt.is_set():
            self.w.append(
                t_ns=now_ns(),
                temp_c=cpu_temp_c(),
                freq_mhz=cpu_freq_mhz(),
                throttled=throttled(),
                load1=os.getloadavg()[0],
            )
            self._halt.wait(self.period_s)

    def stop(self) -> None:
        self._halt.set()


def _burn(ev) -> None:
    x = 0
    while not ev.is_set():
        x = (x * 1103515245 + 12345) & 0xFFFFFFFF


def cpu_stress(n_procs: int, stop: threading.Event) -> list:
    """Spin ``n_procs`` busy processes (to emulate camera/backend load). Returns processes."""
    import multiprocessing as mp

    ev = mp.Event()
    procs = [mp.Process(target=_burn, args=(ev,), daemon=True) for _ in range(n_procs)]
    for p in procs:
        p.start()

    def _waiter():
        stop.wait()
        ev.set()

    threading.Thread(target=_waiter, daemon=True).start()
    time.sleep(0.2)
    return procs
