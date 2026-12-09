import logging
import math
from typing import Any, Tuple, cast

import numpy as np
import onnxruntime as ort
import scipy as sp
from matplotlib import pyplot as plt
from onnxruntime import InferenceSession
from scipy.special import softmax

from high_level.autotech_constant import (
    ANGLE_LOOKUP,
    MODEL_PATH,
    SPEED_LOOKUP,
    Temperature_steer,
    Temperature_vitesse,
)

STEER_LOOKUP_DEG = np.rad2deg(np.linspace(-0.4, 0.4, 16, dtype=np.float32))
SPEED_LOOKUP_MM_S = np.linspace(1.0, 9.0, 16, dtype=np.float32) * (1000.0 / 3.6)
# Webots training bins: steer in [-0.4, 0.4] rad, speed in [1.0, 9.0] km/h (or your config speed range)
WEBOTS_STEER_RAD = np.linspace(-0.4, 0.4, 16, dtype=np.float32)
WEBOTS_SPEED_KMH = np.linspace(1.0, 9.0, 16, dtype=np.float32)

class Driver:
    def __init__(self, context_size = 0 , vertical_size = 0, horizontal_size=0):
        self.log = logging.getLogger(__name__)
        self.vertical_size = vertical_size
        self.horizontal_size = horizontal_size
        self.context_size = context_size
        self.context: np.ndarray | None = None
        self.model_kind = None
        self._loaded = False
        self.ai_session: InferenceSession
        self.context: np.ndarray
        self.context_dict: dict[str, np.ndarray]
        self.input_infos = None
        self.nb_inputs = 0
        self.last_angle = 0.0
        self.last_speed = 0.0

        if self.log.isEnabledFor(logging.DEBUG):
            self.fig, self.ax = plt.subplots(4, 1, figsize=(10, 8))
            self.steering_bars = self.ax[0].bar(range(16), np.zeros(16), color="blue")
            self.steering_avg = [
                self.ax[0].plot(
                    [0, 0], [0, 1], color=(i / 3, 1 - i / 3, 0), label="Average"
                )[0]
                for i in range(4)
            ]
            self.ax[0].set_ylim(0, 1)  # Probabilities range from 0 to 1
            self.ax[0].set_title("Steering Action Probabilities")

            # Speed bars
            self.speed_bars = self.ax[1].bar(range(16), np.zeros(16), color="blue")
            self.speed_avg = self.ax[1].plot(
                [0, 0], [0, 1], color="red", label="Average"
            )[0]
            self.ax[1].set_ylim(0, 1)  # Probabilities range from 0 to 1
            self.ax[1].set_title("Speed Action Probabilities")

            # LiDAR img
            self.lidar_img = self.ax[2].imshow(
                np.zeros((128, 128)), cmap="gray", vmin=0, vmax=np.log(31)
            )
            self.ax[2].set_title("LiDAR Image")

            # Camera img
            self.camera_img = self.ax[3].imshow(
                np.zeros((128, 128, 3)), cmap="RdYlGn", vmin=-1, vmax=1
            )
            self.ax[3].set_title("Camera Image")

    def load_model(self, model: str):
        if self._loaded:
            return

        self.log.info("Loading AI model...")
        self.ai_session = ort.InferenceSession(MODEL_PATH + "/" + model)
        self.input_infos = self.ai_session.get_inputs()
        self.nb_inputs = len(self.input_infos)

        metadata = self.ai_session.get_modelmeta().custom_metadata_map
        self.input_type = metadata.get("input_type")

        for i, info in enumerate(self.input_infos):
            self.log.info(
                f"Input {i}: name={info.name}, shape={info.shape}, type={info.type}"
            )

        first_shape = self.input_infos[0].shape

        if self.input_type == "image":
            if self.nb_inputs != 1 or len(first_shape) not in (4, 5):
                raise ValueError(
                    "Camera image models must have exactly one rank-4 or rank-5 input, "
                    f"got nb_inputs={self.nb_inputs}, shape={first_shape}"
                )
            if isinstance(first_shape[1], int) and first_shape[1] != 3:
                raise ValueError(
                    f"Camera image model must have 3 channels, got {first_shape[1]}"
                )
            self.model_kind = "camera"
            self.vertical_size = first_shape[-2]
            self.horizontal_size = first_shape[-1]
            if len(first_shape) == 5:
                context_size = first_shape[2]
                if not isinstance(context_size, int) or context_size < 1:
                    raise ValueError(
                        "Temporal camera models must have a fixed positive context "
                        f"dimension, got {context_size}"
                    )
                self.context_size = context_size
                self.context = None
            else:
                self.context_size = 1
        elif len(first_shape) == 2:
            self.model_kind = "lidar_only"
            self.horizontal_size = first_shape[-1]
        elif len(first_shape) == 4 and self.nb_inputs == 1:
            self.model_kind = "fused"
            self.context_size = (
                first_shape[-2] if isinstance(first_shape[-2], int) else 1
            )
            self.horizontal_size = first_shape[-1]
            self.context = np.zeros(
                [2, self.context_size, self.horizontal_size], dtype=np.float32
            )
        elif len(first_shape) == 3:
            self.model_kind = "dict_inputs"
            self.context_size = int(first_shape[1])
            # Find horizontal resolution from Lidar/Cam input (or first input)
            self.horizontal_size = max(int(info.shape[-1]) for info in self.input_infos)
            self.context_dict = {
                info.name: np.zeros((1, int(info.shape[1]), int(info.shape[2])), dtype=np.float32)
                for info in self.input_infos
            }
        else:
            raise ValueError(
                f"Unsupported model format: nb_inputs={self.nb_inputs}, shape={first_shape}"
            )

        self._loaded = True
        self.log.info(f"AI model loaded with {self.nb_inputs} real input(s)")

    def _resize_1d(self, arr: np.ndarray, target_width: int) -> np.ndarray:
        arr = np.asarray(arr, dtype=np.float32).reshape(-1)
        if arr.size == 0:
            return np.zeros(target_width, dtype=np.float32)
        if arr.size == target_width:
            return arr.astype(np.float32, copy=False)
        zoom_factor = target_width / arr.size
        return sp.ndimage.zoom(arr, zoom_factor, order=1).astype(np.float32, copy=False)

    def _resize_lidar_like_webots(self, lidar_data: np.ndarray) -> np.ndarray:
        """
        Like Webots:
        convert in meters, replace nan with 0, inf with 30, and resize to horizontal_size
        """
        lidar_m = np.asarray(lidar_data, dtype=np.float32).reshape(-1)
        lidar_m = np.nan_to_num(lidar_m, nan=0.0, posinf=30.0, neginf=0.0)
        lidar_m = np.clip(lidar_m, 0.0, 30.0)
        lidar_m = self._resize_1d(lidar_m, self.horizontal_size)
        return lidar_m

    def _resize_camera_like_webots(self, camera_data: np.ndarray) -> np.ndarray:
        """
        Like Webots:
        float32, nan/inf cleaned, and resized to horizontal_size
        """
        cam = np.asarray(camera_data, dtype=np.float32).reshape(-1)
        cam = np.nan_to_num(cam, nan=0.0, posinf=1.0, neginf=-1.0)
        cam = self._resize_1d(cam, self.horizontal_size)
        return cam

    def ai(
        self, lidar_data: np.ndarray, camera_data: np.ndarray
    ) -> Tuple[float, float]:
        if getattr(self, "model_kind", None) == "dict_inputs":
            return self.ai_update_lidar_camera(lidar_data, camera_data)
        return self.ai_update_lidar(lidar_data)

    def omniscient(self, lidar_data: np.ndarray, camera_data: np.ndarray) -> Tuple[float, float]:
        return self.ai_update_lidar_camera(lidar_data, camera_data)

    def get_nb_inputs(self) -> int:
        if not self._loaded:
            raise RuntimeError("Driver not initialized (AI model not loaded)")
        return self.nb_inputs

    def reset(self):
        self.last_angle = 0.0
        self.last_speed = 0.0
        if getattr(self, "model_kind", None) == "dict_inputs" and self.input_infos is not None:
            self.context_dict = {
                info.name: np.zeros((1, int(info.shape[1]), int(info.shape[2])), dtype=np.float32)
                for info in self.input_infos
            }
        else:
            self.context = np.zeros(
                [2, self.context_size, self.horizontal_size], dtype=np.float32
            )


    def camera_only(self, image: np.ndarray) -> Tuple[float, float]:
        return self.camera_image(image)

    def ai_update_lidar_camera(
        self, lidar_data_m: np.ndarray, camera_data: np.ndarray
    ) -> Tuple[float, float]:
        if not self._loaded or self.input_infos is None:
            raise RuntimeError("Driver not initialized (AI model not loaded)")

        # 1. Clean & resize sensors
        lidar_data_m = self._resize_lidar_like_webots(lidar_data_m)[::-1]
        lidar_data_m[np.where(lidar_data_m == 0)] = 30.0
        camera_data = self._resize_camera_like_webots(camera_data)

        # 2. Update context & run ONNX depending on model_kind
        if self.model_kind == "dict_inputs":
            # Map possible ONNX input names to current 1D step arrays
            step_sources = {
                "Lidar": lidar_data_m,
                "lidar": lidar_data_m,
                "Cam": camera_data,
                "cam": camera_data,
                "Collision": np.zeros((1,), dtype=np.float32),
                "Speed_Cmd": np.array([self.last_speed], dtype=np.float32),
                "Steer_Cmd": np.array([self.last_angle], dtype=np.float32),
            }
            for info in self.input_infos:
                name = info.name
                expected_w = int(info.shape[-1])
                # Fallback if SB3 exported positional names like "input.1", "input.2"
                if name in step_sources:
                    raw_1d = step_sources[name]
                elif expected_w == self.horizontal_size:
                    raw_1d = lidar_data_m if info == self.input_infos[0] else camera_data
                else:
                    raw_1d = np.zeros((expected_w,), dtype=np.float32)
                new_frame = np.asarray(raw_1d, dtype=np.float32).reshape(1, 1, expected_w)
                self.context_dict[name] = np.concatenate(
                [self.context_dict[name][:, 1:, :], new_frame], axis=1) # drops oldest frame
                

            vect = cast(
                np.ndarray,
                self.ai_session.run(None, self.context_dict)[0],
            )[0]

        elif self.model_kind == "fused":
            new_frame = np.stack([lidar_data_m, camera_data], axis=0)[:, None, :]  # (2,1,W)
            self.context = np.concatenate([self.context[:, 1:], new_frame], axis=1)
            input_name = self.input_infos[0].name
            vect = cast(
                np.ndarray,
                self.ai_session.run(None, {input_name: self.context[None]})[0],
            )[0]
        else:
            return self.ai_update_lidar(lidar_data_m)

        # 3. Decode action: continuous SAC (2 values in [-1, 1]) or discrete PPO (32 logits)
        if vect.size == 2:
            steer_norm = float(np.clip(vect[0], -1.0, 1.0))
            speed_norm = float(np.clip(vect[1], -1.0, 1.0))
            angle = float(ANGLE_LOOKUP[0] + (steer_norm + 1.0) * 0.5 * (ANGLE_LOOKUP[-1] - ANGLE_LOOKUP[0]))
            vitesse = float(SPEED_LOOKUP[0] + (speed_norm + 1.0) * 0.5 * (SPEED_LOOKUP[-1] - SPEED_LOOKUP[0]))
            # Store in Webots units (rad in [-0.4, 0.4] and km/h in [1.0, 9.0]) for Speed_Cmd / Steer_Cmd
            self.last_angle = steer_norm * 0.4
            self.last_speed = 5.0 + speed_norm * 4.0
        else:
            vect_dir, vect_prop = vect[:16], vect[16:]
            vect_dir = softmax(vect_dir / Temperature_steer)
            vect_prop = softmax(vect_prop / Temperature_vitesse)

            vitesse = float(sum(SPEED_LOOKUP * vect_prop))
            angle = float(sum(ANGLE_LOOKUP * vect_dir))

            # Store in Webots units (rad in [-0.4, 0.4] and km/h in [1.0, 9.0]) for Speed_Cmd / Steer_Cmd!
            self.last_angle = float(sum(WEBOTS_STEER_RAD * vect_dir))
            self.last_speed = float(sum(WEBOTS_SPEED_KMH * vect_prop))
        return angle, vitesse

    def camera_image(self, image: np.ndarray) -> Tuple[float, float]:
        if not self._loaded or self.input_infos is None:
            raise RuntimeError("Driver not initialized (AI model not loaded)")
        if self.model_kind != "camera":
            raise RuntimeError("Loaded model is not a camera image model")

        image = np.asarray(image, dtype=np.float32)
        if image.ndim != 3 or image.shape[0] != 3:
            raise ValueError(f"Expected RGB image in CHW format, got {image.shape}")

        model_input = self.input_infos[0]
        expected_shape = model_input.shape[1:]
        expected_image_shape = (
            expected_shape[0],
            expected_shape[-2],
            expected_shape[-1],
        )
        for actual, expected in zip(image.shape, expected_image_shape):
            if isinstance(expected, int) and actual != expected:
                raise ValueError(
                    f"Camera image shape {image.shape} does not match model input "
                    f"{expected_shape}"
                )

        if len(model_input.shape) == 5:
            if self.context is None:
                self.context = np.zeros(
                    (3, self.context_size, *image.shape[1:]), dtype=np.float32
                )
            self.context = np.concatenate(
                [self.context[:, 1:, :, :], image[:, None, :, :]], axis=1
            )
            model_input_data = self.context[np.newaxis, ...]
        else:
            model_input_data = image[np.newaxis, ...]

        outputs = self.ai_session.run(
            None, {model_input.name: model_input_data}
        )
        actions = np.asarray(outputs[0], dtype=np.float32).reshape(-1)
        if actions.size != 32:
            raise ValueError(f"Expected 32 policy outputs, got {actions.size}")

        steer_probs = softmax(actions[:16] / Temperature_steer)
        speed_probs = softmax(actions[16:] / Temperature_vitesse)
        angle = float(np.dot(ANGLE_LOOKUP, steer_probs))
        speed = float(np.dot(SPEED_LOOKUP, speed_probs))
        return angle, speed
