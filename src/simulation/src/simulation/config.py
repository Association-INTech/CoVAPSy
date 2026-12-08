# just a file that lets us define some constants that are used in multiple files the simulation
import logging
from pathlib import Path
from typing import Any, Dict
import numpy as np

import torch.nn as nn
from torch.cuda import is_available

from extractors import (  # noqa: F401
    CNN1DExtractor,
    CNN1DResNetExtractor,
    CNN1DResNetNoCamExtractor,
    DAVE2Extractor,
    CameraOnlyExtractor,
    TemporalResNetExtractor,
)

# Webots environments config
use_generated_map = False  # whether to use a generated map or a pre-defined one 
map_seed = None  # None: random seed
complexity,size = 8, 3
  # compexity: higher = more turns, size: higher = basically more floor space occupied. Recommended: (4,2)
n_map = 4
n_simulations = 1
n_vehicles = 2
n_stupid_vehicles = 0
n_actions_steering = 16
n_actions_speed = 16
lidar_max_range = 30
respawn_on_crash = True  # whether to go backwards or to respawn when crashing

context_size = 1  # number of previous observations to feed to the model (1 means no memory)
extra_context_channels = 0  # number of extra channels to add to the context (e.g. speed, steering angle, etc.)


# Rewards
speed_window = 10     # average the speed over the last 10 checkpoints
speed_bonus = 0.5  # extra reward at reference speed (the checkpoint reward is 1.0)
collision_reward = -5.0  # penalty for colliding with another vehicle or obstacle
step_reward = 0.0  # reward for taking a step 
checkpoint_reward = 1.0  # reward for passing a checkpoint


# Camera config
camera_refresh_rate_divider = 4  # the camera is refreshed every sensorTime / camera



# Training config
device = "cuda" if is_available() else "cpu"
save_dir = Path("~/.cache/autotech").expanduser()
total_timesteps = 500_000
ppo_args: Dict[str, Any] = dict(
  n_steps = 2**6,
  gamma = 1 - 0.004492404390159105,
  learning_rate = 7.239904840471984e-05,
  ent_coef = 0.0001735993674923954,
  n_epochs = 4,
  batch_size = 2**5,
  clip_range = 0.17747378510375375,
  device = device,
  normalize_advantage = True,
  verbose = 1,
)



# Common extractor shared between the policy and value networks
# (cf: https://stable-baselines3.readthedocs.io/en/master/guide/custom_policy.html)
ExtractorClass = DAVE2Extractor  # CNN1DExtractor, CNN1DResNetExtractor, CNN1DResNetNoCamExtractor, DAVE2Extractor, CameraOnlyExtractor, TemporalResNetExtractor
context_size = getattr(ExtractorClass, "context_size", 1)
lidar_horizontal_resolution = ExtractorClass.lidar_horizontal_resolution
camera_horizontal_resolution = ExtractorClass.camera_horizontal_resolution
camera_vertical_resolution = ExtractorClass.camera_vertical_resolution
input_type = ExtractorClass.input_type
n_sensors = ExtractorClass.n_sensors

camera_data_size = (
    camera_horizontal_resolution * camera_vertical_resolution * 3
    if input_type == "image"
    else camera_horizontal_resolution
)
observation_data_size = n_sensors + lidar_horizontal_resolution + camera_data_size
observation_dtype = np.uint8 if input_type == "image" else np.float32

if (
    lidar_horizontal_resolution != camera_horizontal_resolution
    and camera_horizontal_resolution != 0
    and input_type != "image"
):
    raise NotImplementedError(
        "Unhomogenous lidar and camera shape is only supported if camera_horizontal_resolution == 0"
    )

# Architecture of the model
policy_kwargs: Dict[str, Any] = dict(
    features_extractor_class=ExtractorClass,
    activation_fn=nn.ReLU,
    # Architecture of the MLP heads for the Value and Policy networks
    net_arch=[512, 512, 512],
)



# Logging config
LOG_LEVEL = logging.ERROR  # Available levels: DEBUG, INFO, WARNING, ERROR, CRITICAL, NOTSET
FORMATTER = logging.Formatter("%(asctime)s - %(name)s - %(levelname)s - %(message)s")
