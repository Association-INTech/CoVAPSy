import logging
from dataclasses import dataclass
from typing import cast

import numpy as np
import onnxruntime as ort
import scipy as sp
from onnxruntime import InferenceSession
from scipy.special import softmax

from high_level.autotech_constant import (
    MAX_ANGLE,
    MAX_IA_SPEED,
    MIN_ANGLE,
    MODEL_PATH,
    Temperature_steer,
    Temperature_vitesse,
)

# Webots training bins: steer in [-0.4, 0.4] rad, speed in [1.0, 9.0] km/h (or your config speed range)
WEBOTS_STEER_RAD = np.linspace(-0.4, 0.4, 16, dtype=np.float32)
WEBOTS_SPEED_KMH = np.linspace(1.0, 9.0, 16, dtype=np.float32)

@dataclass(frozen=True)
class ModelSpec:
    path: str
    inputs: dict[str, tuple[int, int]]      # name -> (T, S)
    context_size: int                        # T
    lidar_res: int | None                    # S of "Lidar"
    cam_res: int | None                      # S of "Cam" (1D) or W*H*3 (2D)
    cam_shape: tuple[int, int] | None        # (H, W) if 2D camera, else None
    continuous: bool                         # SAC (2 outputs) vs PPO (32 logits)
    dt: float                                # seconds between frames (default 0.025)
    @property 
    def needs_lidar(self) -> bool:
        return "Lidar" in self.inputs.keys()
    @property
    def needs_camera_1d(self) -> bool:
        return "Cam" in self.inputs.keys() and self.cam_shape is None
    @property
    def needs_camera_2d(self) -> bool:
        return "Cam" in self.inputs.keys() and self.cam_shape is not None
    @property
    def needs_camera(self) -> bool:
        return self.needs_camera_1d or self.needs_camera_2d

@dataclass(frozen=True)
class Action:
    steer_rad: float            
    speed_kmh: float
    def to_car(self) -> tuple[float, float]: # (direction_deg, target_speed_mm_s), clamped to MAX_ANGLE / MAX_IA_SPEED
        direction_deg = np.clip(np.rad2deg(self.steer_rad), MIN_ANGLE, MAX_ANGLE)
        target_speed_mm_s = np.clip(self.speed_kmh * (1000.0 / 3.6), 0.0, MAX_IA_SPEED)
        return direction_deg, target_speed_mm_s
class DriverError(RuntimeError):# bad shape, NaN output, not loaded
    pass

class Driver:
    def __init__(self, model_path: str = MODEL_PATH) -> None:
        self.log = logging.getLogger(__name__)
        self._model_specs: ModelSpec | None = None              # raises DriverError if not loaded
        self._loaded = False

        self.ai_session: InferenceSession
        self.context_dict: dict[str, np.ndarray]
        self._seeded = False

        self.last_angle = 0.0
        self.last_speed = 0.0

        # if self.log.isEnabledFor(logging.DEBUG):
        #     #self.fig, self.ax = plt.subplots(4, 1, figsize=(10, 8))
        #     self.steering_bars = self.ax[0].bar(range(16), np.zeros(16), color="blue")
        #     self.steering_avg = [
        #         self.ax[0].plot(
        #             [0, 0], [0, 1], color=(i / 3, 1 - i / 3, 0), label="Average"
        #         )[0]
        #         for i in range(4)
        #     ]
        #     self.ax[0].set_ylim(0, 1)  # Probabilities range from 0 to 1
        #     self.ax[0].set_title("Steering Action Probabilities")

        #     # Speed bars
        #     self.speed_bars = self.ax[1].bar(range(16), np.zeros(16), color="blue")
        #     self.speed_avg = self.ax[1].plot(
        #         [0, 0], [0, 1], color="red", label="Average"
        #     )[0]
        #     self.ax[1].set_ylim(0, 1)  # Probabilities range from 0 to 1
        #     self.ax[1].set_title("Speed Action Probabilities")

        #     # LiDAR img
        #     self.lidar_img = self.ax[2].imshow(
        #         np.zeros((128, 128)), cmap="gray", vmin=0, vmax=np.log(31)
        #     )
        #     self.ax[2].set_title("LiDAR Image")

        #     # Camera img
        #     self.camera_img = self.ax[3].imshow(
        #         np.zeros((128, 128, 3)), cmap="RdYlGn", vmin=-1, vmax=1
        #     )
        #     self.ax[3].set_title("Camera Image")

    def load_model(self, model: str):
        if self._loaded:
            return

        self.log.info("Loading AI model...")
        self.ai_session = ort.InferenceSession(MODEL_PATH + "/" + model)
        self.input_infos = self.ai_session.get_inputs() # dict of input names and shapes
        self.nb_inputs = len(self.input_infos)

        metadata = self.ai_session.get_modelmeta().custom_metadata_map
        self.log.info(f"Model metadata: {metadata}")
        # we get the active inputs from the input_infos names.
        inputs = {info.name: (info.shape[1], info.shape[-1]) for info in self.input_infos}

        self._model_specs = ModelSpec(
            path=MODEL_PATH + "/" + model,
            inputs=inputs,
            context_size=int(self.input_infos[0].shape[1]),
            lidar_res=int(inputs["Lidar"][1]) if "Lidar" in inputs else None,
            cam_res=int(inputs["Cam"][1]) if "Cam" in inputs else None,
            cam_shape=(int(metadata.get("vertical_resolution", 0)), int(metadata.get("horizontal_resolution", 0))) if int(metadata.get("vertical_resolution", 0)) > 1 else None,
            continuous=metadata.get("continuous", "false").lower() == "true",
            dt=float(metadata.get("dt", 0.025)),
        )

        
        for i, info in enumerate(self.input_infos):
            self.log.info(
                f"Input {i}: name={info.name}, shape={info.shape}, type={info.type}"
            )
        self.context_dict = {
            # we fill all context with the first frame for each input
            info.name : np.zeros((1, int(info.shape[1]), int(info.shape[2])), dtype=np.float32)
            for info in self.input_infos
        }
        self._loaded = True
        self.log.info(f"AI model loaded with {self.nb_inputs} real input(s)")

        # first_shape = self.input_infos[0].shape
        
        #         if self.input_type == "image":
        #             if self.nb_inputs != 1 or len(first_shape) not in (4, 5):
        #                 raise ValueError(
        #                     "Camera image models must have exactly one rank-4 or rank-5 input, "
        #                     f"got nb_inputs={self.nb_inputs}, shape={first_shape}"
        #                 )
        #             if isinstance(first_shape[1], int) and first_shape[1] != 3:
        #                 raise ValueError(
        #                     f"Camera image model must have 3 channels, got {first_shape[1]}"
        #                 )
        #             self.model_kind = "camera"
        #             self.vertical_size = first_shape[-2]
        #             self.horizontal_size = first_shape[-1]
        #             if len(first_shape) == 5:
        #                 context_size = first_shape[2]
        #                 if not isinstance(context_size, int) or context_size < 1:
        #                     raise ValueError(
        #                         "Temporal camera models must have a fixed positive context "
        #                         f"dimension, got {context_size}"
        #                     )
        #                 self.context_size = context_size
        #                 self.context = None
        #             else:
        #                 self.context_size = 1
        #         elif len(first_shape) == 2:
        #             self.model_kind = "lidar_only"
        #             self.horizontal_size = first_shape[-1]
        #         elif len(first_shape) == 4 and self.nb_inputs == 1:
        #             self.model_kind = "fused"
        #             self.context_size = (
        #                 first_shape[-2] if isinstance(first_shape[-2], int) else 1
        #             )
        #             self.horizontal_size = first_shape[-1]
        #             self.context = np.zeros(
        #                 [2, self.context_size, self.horizontal_size], dtype=np.float32
        #             )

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
        lidar_m = np.asarray(lidar_data, dtype=np.float32).reshape(-1) / 1000.0
        lidar_m = np.nan_to_num(lidar_m, nan=0.0, posinf=30.0, neginf=0.0)
        lidar_m = np.where(lidar_m <= 0.0, 30.0, lidar_m)
        lidar_m = np.clip(lidar_m, 0.0, 30.0)
        lidar_m = self._resize_1d(lidar_m, self._model_specs.lidar_res if self._model_specs.lidar_res is not None else lidar_m.size)
        return lidar_m

    def _resize_camera_like_webots(self, camera_data: np.ndarray) -> np.ndarray:
        """
        Like Webots:
        float32, nan/inf cleaned, and resized to horizontal_size
        """
        cam = np.asarray(camera_data, dtype=np.float32).reshape(-1)
        cam = np.nan_to_num(cam, nan=0.0, posinf=1.0, neginf=-1.0)
        cam = np.clip(cam, -1.0, 1.0)
        cam = self._resize_1d(cam, self._model_specs.cam_res if self._model_specs.cam_res is not None else cam.size)
        return cam
    def _resize_camera_image_like_webots(self, camera_image: np.ndarray) -> np.ndarray:
        """
        Like Webots:
        float32, nan/inf cleaned, and resized to (H*W*3) 1D frame
        """
        cam = np.asarray(camera_image, dtype=np.float32)
        if cam.ndim != 3 or cam.shape[2] != 3:
            raise ValueError(f"Expected RGB image in HWC format, got {cam.shape}")
        cam = np.nan_to_num(cam, nan=0.0, posinf=255.0, neginf=0.0)
        cam = np.clip(cam, 0.0, 255.0)
        # squeeze to 1D frame for ONNX input
        cam = cam.reshape(-1)
        # here specifically we don't resize 1d as we want it to be H * W * 3
        return cam

    def reset(self):
        self.last_angle = 0.0
        self.last_speed = 0.0
        self._seeded = False
        if self.input_infos is not None:
            self.context_dict = {
                info.name: np.zeros((1, int(info.shape[1]), int(info.shape[2])), dtype=np.float32)
                for info in self.input_infos
            }

    def _push(self, name: str, frame: np.ndarray) -> None:
        if name not in self.context_dict:
            raise ValueError(f"Input name '{name}' not found in context_dict")
        expected_shape = self.context_dict[name].shape[2]
        if frame.size != expected_shape:
            raise ValueError(
                f"Frame size {frame.size} does not match expected size {expected_shape} for input '{name}'"
            )
        new_frame = frame.reshape(1, 1, expected_shape)
        self.context_dict[name] = np.concatenate(
            [self.context_dict[name][:, 1:, :], new_frame], axis=1
        )  # drops oldest frame

    def _decode(self, vect: np.ndarray) -> Action:
        if vect.size == 2:
            steer_norm = float(np.clip(vect[0], -1.0, 1.0))
            speed_norm = float(np.clip(vect[1], -1.0, 1.0))
            angle = float(steer_norm * 0.4)
            vitesse = float(5.0 + speed_norm * 4.0)
        else:
            vect_dir, vect_prop = vect[:16], vect[16:]
            vect_dir = softmax(vect_dir / Temperature_steer)
            vect_prop = softmax(vect_prop / Temperature_vitesse)
            vitesse = float(WEBOTS_SPEED_KMH @ vect_prop)
            angle = float(WEBOTS_STEER_RAD @ vect_dir)
    
        self.last_angle = angle
        self.last_speed = vitesse
        return Action(steer_rad=angle, speed_kmh=vitesse)

    def step(
        self, lidar_data_m: np.ndarray | None = None, camera_data: np.ndarray | None = None
    ) -> tuple[float, float]:
        if not self._loaded or self.input_infos is None:
            raise RuntimeError("Driver not initialized (AI model not loaded)")

        # Clean & resize sensors
        if self._model_specs.needs_lidar:
            if lidar_data_m is None:
                raise ValueError("Lidar data is required for this model")
            lidar_data_m = self._resize_lidar_like_webots(lidar_data_m)[::-1]
        if self._model_specs.needs_camera_1d:
            if camera_data is None:
                raise ValueError("Camera data is required for this model")
            camera_data = self._resize_camera_like_webots(camera_data)
        if self._model_specs.needs_camera_2d:
            # overwrites camera data if 2D cam
            if camera_data is None:
                raise ValueError("Camera data is required for this model")
            camera_data = self._resize_camera_image_like_webots(camera_data)

        # Update context & run ONNX depending on model_kind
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
        if not(self._seeded):
            for name in self._model_specs.inputs.keys():
                if name in step_sources:
                    # fill all context with the first frame for each input
                    for i in range(self._model_specs.context_size):
                        self._push(name, step_sources[name])
            self._seeded = True
        else:
            for info in self.input_infos:
                name = info.name
                expected_w = int(info.shape[-1])
                # Fallback if SB3 exported positional names like "input.1", "input.2"
                if name in step_sources:
                    raw_1d = step_sources[name]
                else:
                    raw_1d = np.zeros((expected_w,), dtype=np.float32)
                self._push(name, raw_1d)
        vect = cast(
            np.ndarray,
            self.ai_session.run(None, self.context_dict)[0],
        )[0]
        return self._decode(vect).to_car()

    # def camera_image(self, image: np.ndarray) -> Tuple[float, float]:
    #     if not self._loaded or self.input_infos is None:
    #         raise RuntimeError("Driver not initialized (AI model not loaded)")
    #     if self.model_kind != "camera":
    #         raise RuntimeError("Loaded model is not a camera image model")

    #     image = np.asarray(image, dtype=np.float32)
    #     if image.ndim != 3 or image.shape[0] != 3:
    #         raise ValueError(f"Expected RGB image in CHW format, got {image.shape}")

    #     model_input = self.input_infos[0]
    #     expected_shape = model_input.shape[1:]
    #     expected_image_shape = (
    #         expected_shape[0],
    #         expected_shape[-2],
    #         expected_shape[-1],
    #     )
    #     for actual, expected in zip(image.shape, expected_image_shape):
    #         if isinstance(expected, int) and actual != expected:
    #             raise ValueError(
    #                 f"Camera image shape {image.shape} does not match model input "
    #                 f"{expected_shape}"
    #             )

    #     if len(model_input.shape) == 5:
    #         if self.context is None:
    #             self.context = np.zeros(
    #                 (3, self.context_size, *image.shape[1:]), dtype=np.float32
    #             )
    #         self.context = np.concatenate(
    #             [self.context[:, 1:, :, :], image[:, None, :, :]], axis=1
    #         )
    #         model_input_data = self.context[np.newaxis, ...]
    #     else:
    #         model_input_data = image[np.newaxis, ...]

    #     outputs = self.ai_session.run(
    #         None, {model_input.name: model_input_data}
    #     )
    #     actions = np.asarray(outputs[0], dtype=np.float32).reshape(-1)
    #     if actions.size != 32:
    #         raise ValueError(f"Expected 32 policy outputs, got {actions.size}")

    #     steer_probs = softmax(actions[:16] / Temperature_steer)
    #     speed_probs = softmax(actions[16:] / Temperature_vitesse)
    #     angle = float(np.dot(ANGLE_LOOKUP, steer_probs))
    #     speed = float(np.dot(SPEED_LOOKUP, speed_probs))
    #     return angle, speed
