# Tests

Two test suites, one per package, plus a runner that prints judge-style results live.

| Suite | Folder | Python env | Needs Webots / the car? |
|---|---|---|---|
| simulation | `src/simulation/tests/` | `uv run --group dev` (pytest is in the `dev` group) | No. `conftest.py` stubs Webots' `controller` module |
| high_level | `src/high_level/tests/` | `uv run --with pytest` | No. Fake ONNX models are built on the fly |

## Running them

From the repo root:

```bash
python testing/run_tests.py              # both suites
python testing/run_tests.py sim          # simulation only
python testing/run_tests.py hl           # high_level only
python testing/run_tests.py sim -k onnx  # anything after the suite name is passed to pytest
python testing/run_tests.py hl -v        # print the full traceback under each failure
```

Output, one line per test as it finishes:

```
━━━ high_level ━━━  (src/high_level/tests)
   running 8 test(s)

 ✓ OK [1/8] test_driver_cam2d.py::test_cam_shape_read_from_sim_export_metadata   13 ms
 ✗ WA [2/8] test_driver_cam2d.py::test_2d_frame_is_raw_hwc_flattened              1 ms
        │ AssertionError: Arrays are not equal
        │ @ test_driver_cam2d.py:121
 ...
   ✗ Rejected   7/8 passed, first failure on test 2   in 0.3s
     rerun it: -k "test_2d_frame_is_raw_hwc_flattened"   (add -v for the traceback)
```

| Mark | Meaning |
|---|---|
| `✓ OK` | passed |
| `✗ WA` | an assertion failed ("wrong answer") |
| `! RE` | crashed before or after the test body (fixture, import or collection error) |
| `~ XF` | expected failure (`@pytest.mark.xfail`). Doesn't count against the verdict |
| `? XP` | marked xfail but passed. The mark can probably be removed |
| `- SK` | skipped |

The exit code is `0` only when every selected suite is *Accepted*, so you can use the runner in CI or a git hook. Colours turn off automatically when the output isn't a terminal, or when you set `NO_COLOR=1`.

Plain pytest works too: `cd src/simulation && uv run --group dev pytest`. The pretty output comes from `testing/judge_plugin.py`, which the runner loads with `-p judge_plugin`.

## What each test checks

### simulation (`src/simulation/tests/`)

`conftest.py` puts `src/` and the Webots controllers folder on `sys.path`, replaces Webots' `controller` module with a stub, and provides the `config_for(arch)` fixture. That fixture reloads `simulation.config` with `AUTOTECH_ARCH=arch`, so every test can choose its architecture. Supported architectures: `resmemo` and `cameo`. `res` and `alex` are marked xfail until their extractors are ported to the dict-observation contract.

**`test_camera.py`: the "Cam" observation layout, from Webots bytes to the CNN**
- `test_1d_color_code`: in a 1D camera row, red → `-1`, green → `+1`, blue and black → `0`. This is the same `COLOUR_KEY` contract the car uses.
- `test_2d_layout_reaches_extractor_unchanged`: BGRA bytes → `(H, W, 3)` RGB → flat obs → back to an image without any change. The extractor's reshape and permute produce the original image in `(3, H, W)`.
- `test_2d_extractor_sees_left_right`: a marker on the left half of the image is still on the left inside the first CNN layer. This catches the layout bugs where the number of values matches but the pixels get scrambled.

**`test_maps.py`: track bookkeeping shared by the supervisor, VehicleEnv and PitWall**
- `test_checkpoint_counts_match_tracks`: there's one checkpoint list per map, and each list has the length declared in `config.N_CHECKPOINTS_PER_MAP`.
- `test_map_index`: a fixed `map_id` gives every rank the same map. `map_id=None` spreads the ranks over the maps.

**`test_pipeline.py`: config → extractor → ONNX export → onnxruntime, for each architecture**
- `test_config_loads`: the config imports, `active_obs` is a subset of `OBS_SPECS`, and `obs_size` is consistent with them.
- `test_supervisor_gets_collision`: `"Collision"` is in `active_obs` with size 1. The supervisor indexes it directly.
- `test_extractor_forward`: the extractor runs on a dummy dict observation and returns finite features of the declared size.
- `test_onnx_export_matches_torch[arch-PPO|SAC]`: the exported ONNX keeps the input names in `active_obs` order and drops `Collision`. Its outputs match the PyTorch model within `1e-4`.
- `test_penalties_are_negative`: the collision and bump rewards are negative, since a positive value would reward crashing.

### high_level (`src/high_level/tests/`)

**`test_driver_cam2d.py`: the 2D camera path of `programs/utils/driver.py`.** Each test builds a tiny ONNX model (named inputs `(B, T, S)`, constant output), loads it through `Driver.load_model`, and wraps the session to record exactly what the driver sends to onnxruntime.
- `test_cam_shape_read_from_sim_export_metadata`: `cam_shape` comes from the `vertical_resolution` and `horizontal_resolution` metadata that `export_onnx` writes.
- `test_1d_camera_model_is_not_classified_as_2d`: `vertical_resolution == 1` → 1D camera, not 2D.
- `test_2d_frame_is_raw_hwc_flattened`: an `(H, W, 3)` uint8 image reaches ONNX as float32, HWC row-major, length `H*W*3`.
- `test_2d_frame_not_prenormalised`: pixels stay in `[0, 255]`, because the extractor does the `/255` itself.
- `test_first_call_seeds_whole_context_with_first_frame`: the first `step` fills all `T` context frames with the first image.
- `test_context_slides_on_second_call`: the newest frame goes last and the previous one moves to `T-2`.
- `test_wrong_image_size_is_rejected` / `test_same_size_but_chw_layout_is_rejected`: a wrong image size, or a `(3, H, W)` image with the right number of values, raises an error instead of silently scrambling pixels.

The test loads `driver.py` by file path, and it registers a bare `high_level` package. The reason: importing `programs` or `high_level` normally goes through `server.py` and `car.py`, which need the car's hardware stack. This keeps the driver tests runnable on any laptop.

## Adding a test

- Put it in the suite of the package it tests. Name the file `test_*.py` and the function `test_*`.
- Simulation tests: take the `config_for` fixture and call `c = config_for("resmemo")` instead of importing `simulation.config` directly, because the module is reloaded between tests.
- A test for a known-broken feature (e.g. reverse while it's being rewritten) should be marked `@pytest.mark.xfail(reason="...")` rather than deleted. It shows up as `~ XF` and starts showing `? XP` once the feature works.
