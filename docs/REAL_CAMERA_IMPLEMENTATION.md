# Real Camera implementation

## Scope

This document describes the complete change set merged as PR #48,
“Camera only training and driving implementation.” It compares the PR base
`5f46728` with its head `3074dc0`, covering all 35 changed files. It includes
the camera-model training and inference path and the supporting simulation,
vehicle, and configuration changes included in that PR.

This is not a description of the later `opti_hyperparam` work. In particular,
the Optuna PPO optimizer and its follow-up working-tree edits are outside this
scope.

## Overview

The implementation adds a camera-image policy path alongside the existing
LiDAR and fused LiDAR/camera paths:

1. Webots captures RGB camera frames and includes them in the existing
   vehicle-to-training-process observation stream.
2. The Gymnasium environment constructs the observation shape according to the
   configured extractor and converts image observations into normalized
   channel-first tensors.
3. Stable-Baselines3 can train an image CNN policy, export it to ONNX, and
   attach sensor-type and resolution metadata to the model.
4. The high-level driver reads model metadata, checks the ONNX input shape,
   formats a camera frame, and turns the model's steering/speed outputs into
   vehicle commands.
5. Vehicle-level reverse and collision handling remains part of the driving
   control flow; selecting a camera policy does not remove all other sensor
   dependencies from the car software.

## Simulation and training

### Observation selection and preprocessing

[`src/simulation/src/simulation/config.py`](../src/simulation/src/simulation/config.py)
uses extractor class attributes to determine the selected model's sensor type,
camera and LiDAR resolutions, observation dimensions, and context size. At
the Real Camera PR head (`3074dc0`), the configured default was
`CameraOnlyExtractor`. That extractor declares:

- `input_type = "image"`
- `camera_horizontal_resolution = 200`
- `camera_vertical_resolution = 100`
- `lidar_horizontal_resolution = 0`
- `n_sensors = 1` (the touch/collision sensor value sent over the simulator
  protocol; it is not an image channel)

The common environment also supports LiDAR-only and fused LiDAR/one-dimensional
camera extractors. Those are different model inputs from the camera-image
policy; in particular, `DAVE2Extractor` is a 1-D fused LiDAR/camera model, not
the full-image CNN described below.

The current checkout's
[`config.py`](../src/simulation/src/simulation/config.py) has since been
changed to select `DAVE2Extractor`. Therefore, when reproducing the Real Camera
PR's camera-only training setup, select `CameraOnlyExtractor` again.

### Exact camera-image input, end to end

The image model does not receive a camera object, an HWC image, or a flattened
byte string directly. Its observation contract is a `float32` RGB tensor in
channel-height-width (CHW) order, with pixel values scaled to `[0, 1]`.

| Stage | Shape | Representation |
|---|---:|---|
| Webots `getImageArray()` | `(100, 200, 3)` | RGB pixels, values in `[0, 255]` |
| Vehicle-to-supervisor/server message | `(60001,)` | `float32`: 1 touch-sensor value followed by 60,000 flattened RGB values |
| `VehicleEnv.step()` observation | `(3, 100, 200)` | `float32`, RGB channels first, values in `[0, 1]` |
| SB3 policy batch | `(batch, 3, 100, 200)` | Batched model observations |
| ONNX input for one frame | `(1, 3, 100, 200)` | `float32`, input name `input`; first dimension is dynamic batch |

Why the simulator message has 60,001 values: for this extractor the configured
observation size is `n_sensors + lidar_horizontal_resolution +
camera_horizontal_resolution * camera_vertical_resolution * 3`, or
`1 + 0 + 200 * 100 * 3`. The vehicle sends the touch value, an empty LiDAR
array, and the flattened RGB image. The environment discards the touch value
and reshapes the remainder into the image; the touch value is used by the
supervisor for reward/collision handling, not passed into the CNN.

This example shows the exact reshape, channel reorder, and scaling used by the
environment. It creates a synthetic frame with one red pixel at row 50,
column 100:

```python
import numpy as np

# Raw image as provided by the camera: height x width x RGB.
rgb = np.zeros((100, 200, 3), dtype=np.uint8)
rgb[50, 100] = [255, 0, 0]  # red pixel

# The simulation protocol flattens the RGB image after its touch value.
touch_value = np.float32(0.0)
wire_observation = np.concatenate(
    ([touch_value], rgb.astype(np.float32).reshape(-1))
)
assert wire_observation.shape == (60_001,)

# VehicleEnv removes the touch value, restores HWC, changes to CHW,
# and normalizes 8-bit pixel values to [0, 1].
camera_flat = wire_observation[1:]
model_observation = (
    camera_flat.reshape(100, 200, 3).transpose(2, 0, 1) / 255.0
).astype(np.float32)
assert model_observation.shape == (3, 100, 200)
assert model_observation[:, 50, 100].tolist() == [1.0, 0.0, 0.0]

# ONNX Runtime / a batched policy adds the batch dimension.
model_input = model_observation[None, ...]
assert model_input.shape == (1, 3, 100, 200)
```

In the real high-level camera path, the WHEP client decodes BGR frames, converts
them to RGB, resizes them to `(200, 100)` pixels, and returns an HWC image.
`Car.main()` then transposes that image to CHW and divides by 255 before calling
the driver. The driver validates the channel count and spatial dimensions; it
does not resize an incorrectly sized input. This is why the camera stream's
200-by-100 resize must match the model's declared dimensions.

[`src/simulation/src/simulation/vehicle_env.py`](../src/simulation/src/simulation/vehicle_env.py)
builds the Gymnasium observation space for the configured input. In image
mode, it reshapes the camera pixels, converts them from height-width-RGB to
channel-height-width, and scales byte-valued pixels to `[0, 1]`. In
one-dimensional modes, it normalizes LiDAR distances and combines the sensor
channels as required by the selected extractor. Context stacking is retained
for supported one-dimensional extractors.

### Image feature extractor and model export

[`src/simulation/src/extractors/_2Dmodel.py`](../src/simulation/src/extractors/_2Dmodel.py)
adds `CameraOnlyExtractor`, a convolutional image feature extractor configured
for a 200-by-100 RGB observation. It produces a compact feature vector for
Stable-Baselines3's policy and value heads. Its layers are:

1. `Conv2d(3, 16, kernel_size=5, stride=2, padding=2)`, ReLU, max-pool by 2.
2. `Conv2d(16, 32, kernel_size=3, stride=2, padding=1)`, ReLU.
3. `Conv2d(32, 64, kernel_size=3, stride=2, padding=1)`, ReLU.
4. Adaptive average pool to `1 x 1`, flatten, `Linear(64, 64)`, ReLU.

The extractor returns 64 features. The SB3 policy/value networks consume those
features; the camera frame itself is not resized or flattened inside this CNN.
At the Real Camera PR head, the shared policy MLP is configured as three
512-unit layers.

### Other supported model input formats

The Real Camera work also changes or maintains the shared extractor/environment
contract for non-image policies. These examples describe the environment
observation returned per step (before SB3 adds the batch dimension):

| Configured `input_type` | Per-step shape | Values passed to the model |
|---|---:|---|
| `"LiDAR"` | `(1, W)` | LiDAR distances clipped to `[0, 30]` metres and divided by 30 |
| `"LiDAR+Camera"` | `(2, W)` | Channel 0 is normalized LiDAR; channel 1 is the per-column argmax RGB channel mapped red `-1`, green `+1`, blue `0` |
| `"image"` | `(3, 100, 200)` | RGB image, CHW, normalized by 255 |

For example, an illustrative fused row at one horizontal position could be
`[0.5, 1.0]`: normalized LiDAR distance of 15 m in channel 0, and a green
camera classification in channel 1. The `"image"` model instead receives all
three color values at every pixel; it does not receive that reduced
red/green profile.

For the `"LiDAR+Camera"` case, `W` is set by the selected extractor (for
example, `DAVE2Extractor` sets `W = 1024`). The batch shape is then
`(batch, 2, 1024)`. For `"LiDAR"`, the batch shape is `(batch, 1, W)`. The
extractor's `input_type` and dimensions must agree with the environment and
the exported model; changing only the policy name does not convert one input
format into another.

[`src/simulation/src/extractors/cnn_Dave_2.py`](../src/simulation/src/extractors/cnn_Dave_2.py)
adds `DAVE2Extractor`, adapting the NVIDIA DAVE-2 convolutional architecture
to one-dimensional sensor inputs. The extractor modules are exposed through
[`src/simulation/src/extractors/__init__.py`](../src/simulation/src/extractors/__init__.py).
The existing one-dimensional extractors were updated to report their input
type and sensor dimensions consistently; temporal extractor behavior was
adjusted alongside the input/context changes.

[`src/simulation/src/utils/onnx_utils.py`](../src/simulation/src/utils/onnx_utils.py)
exports the trained policy to ONNX and adds metadata describing the input type
and camera dimensions. It also retains an ONNX-vs-PyTorch output check.
[`src/simulation/src/utils/plot_model_io.py`](../src/simulation/src/utils/plot_model_io.py)
was updated to inspect and visualize model inputs and outputs for the revised
sensor shapes.

The PR also adds camera-only ONNX model files under
[`src/high_level/models/`](../src/high_level/models/):
[`model_CameraOnlyExtractor.onnx`](../src/high_level/models/model_CameraOnlyExtractor.onnx)
and its external tensor-data file
[`model_CameraOnlyExtractor.onnx.data`](../src/high_level/models/model_CameraOnlyExtractor.onnx.data).

### Webots sensor stream and training integration

[`src/simulation/src/webots/controllers/controller_vehicle_driver/controller_vehicle_driver.py`](../src/simulation/src/webots/controllers/controller_vehicle_driver/controller_vehicle_driver.py)
reads RGB camera frames and serializes them into the observation stream. In
image mode it uses an empty/zero-filled LiDAR segment to preserve the
established observation protocol; the policy's configured input type
determines which values the Gymnasium environment consumes. For one-dimensional
camera inputs it reduces the camera image to a horizontal color signal.

[`src/simulation/src/utils/camera.py`](../src/simulation/src/utils/camera.py)
adds the simulator-side red/green camera color-profile helper used by
direction/recovery logic.

The training launchers and single-simulation tooling were adjusted for the
new sensor/extractor options:

- [`src/simulation/scripts/launch_train_multiprocessing.py`](../src/simulation/scripts/launch_train_multiprocessing.py)
- [`src/simulation/scripts/launch_one_simu.py`](../src/simulation/scripts/launch_one_simu.py)

## High-level driving and inference

### ONNX model selection and tensor formatting

[`src/high_level/src/programs/utils/driver.py`](../src/high_level/src/programs/utils/driver.py)
adds camera-image model support to the runtime driver. It reads ONNX metadata
and input shapes to distinguish camera-image, LiDAR, fused, and supported
multi-input model formats. For an image model it requires metadata
`input_type=image`, exactly one ONNX input, and a rank-4 or rank-5 input shape.
The ordinary single-frame input is `(batch, 3, 100, 200)`. The code also
supports a temporal image input shaped `(batch, 3, context, height, width)` by
maintaining a rolling context buffer; `CameraOnlyExtractor` in this PR is a
single-frame model, so that rank-5 capability is an input-handling path, not a
claim that the shipped camera-only checkpoint is temporal.

The driver validates that the incoming array is CHW with three channels and
the model's expected height and width. It adds a batch dimension and calls
ONNX Runtime. The model returns 32 values: 16 steering logits followed by 16
speed logits. The driver applies temperature-scaled softmax separately to
each group, then computes a probability-weighted steering angle and speed
using `ANGLE_LOOKUP` and `SPEED_LOOKUP`. In the PR configuration those
lookups span `-18..+18` degrees and `1000..4000` mm/s (`1..4` m/s). Thus, the
32 outputs are not raw degrees or a raw speed; they are action scores mapped
to the configured steering and speed ranges.

[`src/high_level/src/programs/car.py`](../src/high_level/src/programs/car.py)
routes image models through the camera-only policy call and image input path.
That path normalizes the received RGB frame and retains the vehicle's
operational checks and recovery behavior around model inference.

[`src/high_level/src/high_level/autotech_constant.py`](../src/high_level/src/high_level/autotech_constant.py)
and the camera/remote-control entry points were adjusted to support the
resulting model and camera configuration:

- [`src/high_level/src/drivers/camera.py`](../src/high_level/src/drivers/camera.py)
- [`src/high_level/src/programs/camera_proxy.py`](../src/high_level/src/programs/camera_proxy.py)
- [`src/high_level/scripts/vision/cam.py`](../src/high_level/scripts/vision/cam.py)
- [`src/high_level/scripts/remote_control_controller.py`](../src/high_level/scripts/remote_control_controller.py)

The high-level camera client and proxy resize frames to 200-by-100 to match
the image model. The same change set updates the configured camera IP to
`192.168.1.20` and lowers the remote-control script's maximum target speed to
`2`; these are deployment-specific settings to check against the intended
vehicle/network before use.

The camera stream transport itself was already present before this PR; the
implementation integrates image-based model input with the existing camera
path rather than introducing a new streaming protocol.

### Vehicle-model and reverse/collision handling

The high-level car control code includes camera-policy-specific handling while
retaining safety and recovery paths that use other sensors. For example,
collision detection and parts of reverse recovery still depend on LiDAR and/or
ToF data. A camera-only policy therefore describes the model's observation,
not necessarily a hardware configuration with no other sensors.

## Webots worlds and vehicle setup

The camera and vehicle simulation setup was updated in:

- [`src/simulation/src/webots/protos/TT02_2023b.proto`](../src/simulation/src/webots/protos/TT02_2023b.proto)
- [`src/simulation/src/webots/protos/Hokuyo.proto`](../src/simulation/src/webots/protos/Hokuyo.proto)
- [`src/simulation/src/webots/worlds/car.wbt`](../src/simulation/src/webots/worlds/car.wbt)
- [`src/simulation/src/webots/worlds/piste0.wbt`](../src/simulation/src/webots/worlds/piste0.wbt)
- [`src/simulation/src/webots/worlds/piste1.wbt`](../src/simulation/src/webots/worlds/piste1.wbt)
- [`src/simulation/src/webots/worlds/piste2.wbt`](../src/simulation/src/webots/worlds/piste2.wbt)
- [`src/simulation/src/webots/worlds/piste3.wbt`](../src/simulation/src/webots/worlds/piste3.wbt)

The world initializer
[`src/simulation/src/webots/controllers/controller_world_init/controller_world_init.py`](../src/simulation/src/webots/controllers/controller_world_init/controller_world_init.py)
creates each simulated vehicle with camera and LiDAR resolutions from the
simulation config, and assigns a random body color. It passes the configured
`200 x 100` dimensions into the vehicle PROTO, overriding its larger standalone
defaults. The supervisor in
[`src/simulation/src/webots/controllers/controller_world_supervisor/controller_world_supervisor.py`](../src/simulation/src/webots/controllers/controller_world_supervisor/controller_world_supervisor.py)
tracks checkpoint progress and calculates the configurable speed bonus.

These Webots changes accompany the sensor/model work and include modifications
to the simulated vehicle and track worlds; they are part of the PR's net diff,
not all standalone camera functionality.

## File-by-file change list

The PR's 35-file diff is summarized below. The list includes both the core
camera path and associated model, vehicle, world, and project changes shipped
in the same PR.

| File | Exact change in the PR |
|---|---|
| [`src/high_level/models/model_CameraOnlyExtractor.onnx`](../src/high_level/models/model_CameraOnlyExtractor.onnx) | Adds the exported camera-only policy checkpoint. |
| [`src/high_level/models/model_CameraOnlyExtractor.onnx.data`](../src/high_level/models/model_CameraOnlyExtractor.onnx.data) | Adds the checkpoint's external ONNX tensor data. |
| [`src/high_level/pyproject.toml`](../src/high_level/pyproject.toml) | Comments out the `picamera2` dependency. |
| [`src/high_level/scripts/remote_control_controller.py`](../src/high_level/scripts/remote_control_controller.py) | Sets the remote-control IP to `192.168.1.20` and maximum target speed to `2`. |
| [`src/high_level/scripts/vision/cam.py`](../src/high_level/scripts/vision/cam.py) | Adds `(200, 100)` to the camera resolution benchmark cases. |
| [`src/high_level/src/drivers/camera.py`](../src/high_level/src/drivers/camera.py) | Resizes decoded RGB camera frames from `320x240` to `200x100`. |
| [`src/high_level/src/high_level/autotech_constant.py`](../src/high_level/src/high_level/autotech_constant.py) | Changes the configured camera IP from `192.168.1.10` to `192.168.1.20`. |
| [`src/high_level/src/programs/camera_proxy.py`](../src/high_level/src/programs/camera_proxy.py) | Changes default shared camera frame dimensions from `320x240` to `200x100`. |
| [`src/high_level/src/programs/car.py`](../src/high_level/src/programs/car.py) | Adds the image-policy path: retrieves a camera frame, converts HWC RGB to normalized CHW, and dispatches camera models to camera-only inference; retains vehicle recovery/control logic. |
| [`src/high_level/src/programs/utils/driver.py`](../src/high_level/src/programs/utils/driver.py) | Reads ONNX `input_type` metadata; recognizes image model shapes, validates RGB/channel dimensions, supports rank-4 and temporal rank-5 image inputs, and decodes the 32 policy outputs. |
| [`src/simulation/scripts/launch_one_simu.py`](../src/simulation/scripts/launch_one_simu.py) | Removes the temporal extractor import and the prior manual context-frame copy on reset. |
| [`src/simulation/scripts/launch_train_multiprocessing.py`](../src/simulation/scripts/launch_train_multiprocessing.py) | Adds commented NVIDIA PRIME/GLX environment-variable settings. |
| [`src/simulation/src/extractors/_2Dmodel.py`](../src/simulation/src/extractors/_2Dmodel.py) | Adds the 2-D `CameraOnlyExtractor` CNN with RGB image input and 64 output features. |
| [`src/simulation/src/extractors/__init__.py`](../src/simulation/src/extractors/__init__.py) | Exports `CameraOnlyExtractor` for config and training scripts. |
| [`src/simulation/src/extractors/cnn_1d_extractor.py`](../src/simulation/src/extractors/cnn_1d_extractor.py) | Declares sensor dimensions and `"LiDAR+Camera"` input type; removes its old context-axis stripping. |
| [`src/simulation/src/extractors/cnn_1d_resnet_extractor.py`](../src/simulation/src/extractors/cnn_1d_resnet_extractor.py) | Declares input type and dimensions and updates the network's input shape for the revised non-temporal observation format. |
| [`src/simulation/src/extractors/cnn_1d_resnet_no_cam_extractor.py`](../src/simulation/src/extractors/cnn_1d_resnet_no_cam_extractor.py) | Declares `"LiDAR"` input type and dimensions and updates the network input shape. |
| [`src/simulation/src/extractors/cnn_Dave_2.py`](../src/simulation/src/extractors/cnn_Dave_2.py) | Adds a 1-D DAVE-2-style extractor for fused LiDAR and camera-profile input. |
| [`src/simulation/src/extractors/temporal_resnet_extractor.py`](../src/simulation/src/extractors/temporal_resnet_extractor.py) | Updates declared sensor dimensions/input type and the temporal ResNet input/compressor path. |
| [`src/simulation/src/simulation/config.py`](../src/simulation/src/simulation/config.py) | Adds camera-resolution and reward settings, computes observation sizes from the selected extractor, and selects `CameraOnlyExtractor` at the PR head. |
| [`src/simulation/src/simulation/vehicle_env.py`](../src/simulation/src/simulation/vehicle_env.py) | Creates observation spaces by input type and converts flattened RGB data into normalized CHW image observations. |
| [`src/simulation/src/utils/camera.py`](../src/simulation/src/utils/camera.py) | Adds a per-column red/green profile helper for camera images. |
| [`src/simulation/src/utils/onnx_utils.py`](../src/simulation/src/utils/onnx_utils.py) | Adds `input_type`, vertical-resolution, and horizontal-resolution metadata during ONNX export. |
| [`src/simulation/src/utils/plot_model_io.py`](../src/simulation/src/utils/plot_model_io.py) | Adapts model I/O plotting for image observations, including camera-profile visualization. |
| [`src/simulation/src/webots/controllers/controller_vehicle_driver/controller_vehicle_driver.py`](../src/simulation/src/webots/controllers/controller_vehicle_driver/controller_vehicle_driver.py) | Enables the camera, includes raw RGB frames in the training FIFO payload, and supports camera-derived one-dimensional color input and camera-aware direction recovery. |
| [`src/simulation/src/webots/controllers/controller_world_init/controller_world_init.py`](../src/simulation/src/webots/controllers/controller_world_init/controller_world_init.py) | Creates vehicles with configured sensor resolutions and assigns randomized body colors. |
| [`src/simulation/src/webots/controllers/controller_world_supervisor/controller_world_supervisor.py`](../src/simulation/src/webots/controllers/controller_world_supervisor/controller_world_supervisor.py) | Adds checkpoint-distance/time tracking and the configurable speed-based reward bonus. |
| [`src/simulation/src/webots/protos/Hokuyo.proto`](../src/simulation/src/webots/protos/Hokuyo.proto) | Changes default LiDAR horizontal resolution from `1080` to `1081` and noise from `0.000833` to `0.035`; adds a reference note. |
| [`src/simulation/src/webots/protos/TT02_2023b.proto`](../src/simulation/src/webots/protos/TT02_2023b.proto) | Adds camera vertical resolution as a configurable field; wires both camera dimensions to the camera device; adjusts simulated sensor positions, vehicle dimensions, steering geometry, and bumper geometry. |
| [`src/simulation/src/webots/worlds/car.wbt`](../src/simulation/src/webots/worlds/car.wbt) | Adds a standalone Webots car world. |
| [`src/simulation/src/webots/worlds/piste0.wbt`](../src/simulation/src/webots/worlds/piste0.wbt) | Updates the Webots track world and scene configuration. |
| [`src/simulation/src/webots/worlds/piste1.wbt`](../src/simulation/src/webots/worlds/piste1.wbt) | Updates the Webots track world and scene configuration. |
| [`src/simulation/src/webots/worlds/piste2.wbt`](../src/simulation/src/webots/worlds/piste2.wbt) | Updates the Webots track world and scene configuration. |
| [`src/simulation/src/webots/worlds/piste3.wbt`](../src/simulation/src/webots/worlds/piste3.wbt) | Updates the Webots track world and scene configuration. |
| [`uv.lock`](../uv.lock) | Regenerates the workspace dependency lock data for the manifest changes. |

## Running and validating

From the repository root, synchronize the UV workspace and run the existing
simulation training launcher:

```bash
uv sync
uv run python src/simulation/scripts/launch_train_multiprocessing.py
```

The intended end-to-end validation is:

1. Train a model in Webots after selecting the desired extractor in
   `src/simulation/src/simulation/config.py`.
2. Export the policy to ONNX and check its recorded input type and image
   dimensions.
3. Load that ONNX file in the high-level driver and confirm its input tensor
   matches the camera resolution and RGB channel order.
4. Test the driving and recovery flow in simulation before any supervised
   physical-vehicle validation.

This document describes the PR's code changes and validation path; it does not
claim that a complete training run or a hardware trial has passed.
