"""Real2Sim measurement suite for the CoVAPSy car.

Run from ``src/high_level``::

    python -m test_suite --help

Every sensor/actuator stream is logged *asynchronously at its own native rate*
with a ``time.monotonic_ns()`` stamp per sample (lidar ~40 Hz, I2C writes ~1 kHz,
I2C reads at whatever sleep you choose, commands on change, sys stats 1 Hz).
Nothing is sampled inside a 25 ms loop: alignment onto lidar frames is done
offline (``analysis.io.asof``) and always keeps the *age* of the aligned value,
because that age distribution is itself a Real2Sim parameter.

The production code is not modified. ``high_level`` is imported through a stub
package so that ``high_level/__init__`` (which pulls the whole server, GPIO,
OLED...) is never executed: only ``autotech_constant.py`` and ``driver.py``
are loaded.
"""

from __future__ import annotations

import importlib.util
import sys
import types
from pathlib import Path

HL_ROOT = Path(__file__).resolve().parents[1]  # src/high_level
HL_SRC = HL_ROOT / "src"
REPO_ROOT = HL_ROOT.parents[1]
DEFAULT_OUT = REPO_ROOT / "Logs" / "real2sim"


def _install_high_level_stub() -> None:
    if "high_level" in sys.modules:
        return
    pkg = types.ModuleType("high_level")
    pkg.__path__ = [str(HL_SRC / "high_level")]  # submodules resolve, __init__ never runs
    sys.modules["high_level"] = pkg


_install_high_level_stub()

from high_level import autotech_constant as C  # noqa: E402


def load_driver_module():
    """Load ``programs/utils/driver.py`` without executing ``programs/__init__``."""
    name = "r2s_production_driver"
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, HL_SRC / "programs" / "utils" / "driver.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


__all__ = ["C", "DEFAULT_OUT", "HL_ROOT", "HL_SRC", "REPO_ROOT", "load_driver_module"]
