"""Tests for the 2D-camera path of programs/utils/driver.py.

Contract (from simulation/src/utils/camera.py + extractors/_2Dmodel.py + onnx_utils.export_onnx):
  * ONNX metadata keys written by export_onnx: "vertical_resolution", "horizontal_resolution".
  * 2D "Cam" frame = RGB image (H, W, 3), RAW pixels in [0, 255], flattened row-major (HWC)
    -> length H*W*3. The extractor itself divides by 255 and permutes to CHW.
  * vertical_resolution == 1  -> 1D camera (one value per column), NOT 2D.

Assumption to confirm: the driver receives the camera image as Camera.get_last_image()
returns it, i.e. an (H, W, 3) uint8 array, and does the conversion itself.

Run:  cd src/high_level && uv run --with pytest pytest tests -q
"""
import importlib.util
import sys
from pathlib import Path

import numpy as np
import onnx
import pytest
from onnx import TensorProto, helper

_SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(_SRC))
# `high_level/__init__.py` also pulls in server -> car.py; register a bare package so
# only high_level.autotech_constant is executed.
import types

_hl = types.ModuleType("high_level")
_hl.__path__ = [str(_SRC / "high_level")]
sys.modules.setdefault("high_level", _hl)
# Load the file directly: `import programs...` runs programs/__init__.py -> car.py,
# which currently fails on `from simulation import config` (separate issue).
_spec = importlib.util.spec_from_file_location(
    "driver", _SRC / "programs/utils/driver.py")
dr = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(dr)

T, H, W = 3, 4, 5


def _make_model(tmp_path, inputs: dict[str, int], props: dict[str, str]) -> str:
    """Tiny ONNX model: named inputs (B, T, S) -> constant (1, 32) output."""
    vis = [helper.make_tensor_value_info(n, TensorProto.FLOAT, ["batch_size", T, s])
           for n, s in inputs.items()]
    out = helper.make_tensor_value_info("output", TensorProto.FLOAT, [1, 32])
    const = helper.make_node(
        "Constant", [], ["output"],
        value=helper.make_tensor("v", TensorProto.FLOAT, [1, 32], [0.0] * 32),
    )
    model = helper.make_model(helper.make_graph([const], "g", vis, [out]),
                              opset_imports=[helper.make_opsetid("", 17)])
    model.ir_version = 8
    helper.set_model_props(model, props)
    onnx.save(model, tmp_path / "m.onnx")
    return "m.onnx"


class _Spy:
    """Wraps the ORT session to record the feeds the driver sends."""
    def __init__(self, sess):
        self.sess, self.feeds = sess, []

    def run(self, out, feeds):
        self.feeds.append({k: v.copy() for k, v in feeds.items()})
        return self.sess.run(out, feeds)


@pytest.fixture
def load(tmp_path, monkeypatch):
    monkeypatch.setattr(dr, "MODEL_PATH", str(tmp_path))

    def _load(inputs, props):
        d = dr.Driver()
        d.load_model(_make_model(tmp_path, inputs, props))
        d.ai_session = _Spy(d.ai_session)
        return d
    return _load


SIM_2D_PROPS = {"vertical_resolution": str(H), "horizontal_resolution": str(W)}


def _image():
    # distinct value per (row, col, channel) so any layout mix-up is visible
    return (np.arange(H * W * 3) % 256).astype(np.uint8).reshape(H, W, 3)


# --- 1. metadata ---------------------------------------------------------------

def test_cam_shape_read_from_sim_export_metadata(load):
    d = load({"Cam": H * W * 3}, SIM_2D_PROPS)
    assert d._model_specs.cam_shape == (H, W)
    assert d._model_specs.needs_camera_2d


def test_1d_camera_model_is_not_classified_as_2d(load):
    d = load({"Lidar": 16, "Cam": W},
             {"vertical_resolution": "1", "horizontal_resolution": str(W)})
    assert d._model_specs.needs_camera_1d
    assert not d._model_specs.needs_camera_2d


# --- 2. what actually reaches ONNX ----------------------------------------------

def test_2d_frame_is_raw_hwc_flattened(load):
    d = load({"Cam": H * W * 3}, SIM_2D_PROPS)
    img = _image()
    d.step(camera_data=img)
    sent = d.ai_session.feeds[-1]["Cam"]
    assert sent.shape == (1, T, H * W * 3)
    assert sent.dtype == np.float32
    np.testing.assert_array_equal(sent[0, -1], img.astype(np.float32).reshape(-1))


def test_2d_frame_not_prenormalised(load):
    d = load({"Cam": H * W * 3}, SIM_2D_PROPS)
    img = np.full((H, W, 3), 200, dtype=np.uint8)
    d.step(camera_data=img)
    assert d.ai_session.feeds[-1]["Cam"].max() == pytest.approx(200.0)  # extractor does /255


def test_first_call_seeds_whole_context_with_first_frame(load):
    d = load({"Cam": H * W * 3}, SIM_2D_PROPS)
    img = _image()
    d.step(camera_data=img)
    ctx = d.ai_session.feeds[-1]["Cam"][0]
    for t in range(T):
        np.testing.assert_array_equal(ctx[t], img.astype(np.float32).reshape(-1))


def test_context_slides_on_second_call(load):
    d = load({"Cam": H * W * 3}, SIM_2D_PROPS)
    a, b = _image(), 255 - _image()
    d.step(camera_data=a)
    d.step(camera_data=b)
    ctx = d.ai_session.feeds[-1]["Cam"][0]
    np.testing.assert_array_equal(ctx[-1], b.astype(np.float32).reshape(-1))
    np.testing.assert_array_equal(ctx[-2], a.astype(np.float32).reshape(-1))


# --- 3. edge cases --------------------------------------------------------------

def test_wrong_image_size_is_rejected(load):
    d = load({"Cam": H * W * 3}, SIM_2D_PROPS)
    with pytest.raises((ValueError, dr.DriverError)):
        d.step(camera_data=np.zeros((H + 1, W, 3), dtype=np.uint8))


def test_same_size_but_chw_layout_is_rejected(load):
    # (3, H, W) has the same number of elements as (H, W, 3): must not slip through silently
    d = load({"Cam": H * W * 3}, SIM_2D_PROPS)
    with pytest.raises((ValueError, dr.DriverError)):
        d.step(camera_data=np.zeros((3, H, W), dtype=np.uint8))
