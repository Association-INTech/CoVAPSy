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
    def  __init__(self, context_size = 0, vertical_size = 0, horizontal_size = 0):
        self.log = logging.getLogger(__name__)

        self.context_size = context_size
        self.vertical_size = vertical_size
        self.horizontal_size = horizontal_size

        self._loaded = False
        self.ai_session: InferenceSession
        self.context_dict: dict[str, np.ndarray]
        self.input_infos = None
        self.nb_inputs = 0
        self.last_angle = 0.0
        self.last_speed = 0.0

        """ 
        This only is for logging and plotting, is not necessary to the sim
        """
        # if self.log.isEnabledFor(logging.DEBUG):
        #     self.fig, self.ax = plt.subplots(4, 1, figsize=(10, 8))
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
            # self.log.info("Loading AI model")
            self.ai_session = ort.InferenceSession(MODEL_PATH + "/" + model)
            self.input_infos = self.ai_session.get_inputs()
            self.nb_inputs = len(self.input_infos)

            for i, info in enumerate(self.input_infos):
                self.log.info(
                    f"Input {i}: name={info.name}, shape={info.shape}, type={info.type}"
                )
            shapes = {i.name: i.shape for i in self.input_infos}   # name -> [B, T, S]
            ts = {int(s[1]) for s in shapes.values()}
            assert len(ts) == 1, f"inconsistent context size across inputs: {ts}"
            # self.model_kind or input_type is dict and only dict
            self.context_size = ts.pop()
            self.horizontal_size = max(int(info.shape[-1]) for info in self.input_infos)
            self.context_dict = {
                info.name: np.zeros((1, t, int(info.shape[2])), dtype=np.float32)
                for info in self.input_infos
            }
            if "Lidar" in shapes:
                # 1D: lidar and cam share S
                self.horizontal_size = int(shapes["Lidar"][2])
                self.vertical_size = 1
                if "Cam" in shapes:
                    assert int(shapes["Cam"][2]) == self.horizontal_size
            else:
                # camera-only: Cam size is W*H*3
                meta = self.ai_session.get_modelmeta().custom_metadata_map
                self.horizontal_size = int(meta["horizontal_resolution"])
                self.vertical_size = int(meta["vertical_resolution"])
                assert int(shapes["Cam"][2]) == self.horizontal_size * self.vertical_size * 3

            self._loaded = True     
            self.log.info(f"AI model loaded with {self.nb_inputs} real input(s)") 
