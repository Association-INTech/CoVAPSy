"""Shared test setup for the simulation package.

The tests run without Webots: `src/` is put on sys.path and the Webots
`controller` module is replaced by a stub, so only pure-Python code is exercised.
"""

import importlib
import os
import sys
import types
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SRC))
sys.path.insert(0, str(SRC / "webots" / "controllers"))

if "controller" not in sys.modules:
    _stub = types.ModuleType("controller")
    for _name in ("Supervisor", "Robot", "Camera", "Lidar", "TouchSensor", "Node"):
        setattr(_stub, _name, type(_name, (), {}))
    sys.modules["controller"] = _stub

# Architectures we train and deploy. Others in config.ARCH_LIST are tested as xfail.
SUPPORTED_ARCHS = ["resmemo", "cameo"]
UNSUPPORTED_ARCHS = ["res", "alex"]


def load_config(arch: str):
    """(Re)load simulation.config for `arch`.

    config reads AUTOTECH_ARCH at import time. Reloading updates the module
    object in place, so every `from simulation import config as c` sees it.
    """
    os.environ["AUTOTECH_ARCH"] = arch
    import simulation.config as c

    return importlib.reload(c)


@pytest.fixture
def config_for():
    old = os.environ.get("AUTOTECH_ARCH")
    yield load_config
    if old is None:
        os.environ.pop("AUTOTECH_ARCH", None)
    else:
        os.environ["AUTOTECH_ARCH"] = old
