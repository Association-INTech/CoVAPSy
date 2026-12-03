import logging
import os
import subprocess
from typing import Dict, Tuple

import gymnasium as gym
import numpy as np

from webots import webots_path

from . import config as c

ObsType = np.ndarray  # float32 array
ActType = np.ndarray  # int64 array


class VehicleEnv(gym.Env):
    """
    Gymnasium environment representing a single vehicle controlled inside
    a Webots simulation.

    Creating an instance of this environment sets up all required IPC
    mechanisms (named pipes) and may spawn a new Webots process, depending
    on the vehicle index.

    Communication is organized as a closed control loop:

    VehicleEnv
        |
        |   action
        ▼
    controller_vehicle_driver
        |
        |   observation
        ▼
    controller_world_supervisor (shared by vehicle of the same simulation)
        |
        |   observation, reward, done, truncated
        ▼
    VehicleEnv
    """

    def __init__(self, simulation_rank: int, vehicle_rank: int, max_steps = None):
        super().__init__()
        self.simulation_rank = simulation_rank
        self.vehicle_rank = vehicle_rank
        self.proc = None

        self.max_steps = max_steps
        self.episode_steps = 0

        self.handler = logging.FileHandler(
            f"/tmp/autotech/vehicle_{self.simulation_rank}_{self.vehicle_rank}.log"
        )
        self.handler.setFormatter(c.FORMATTER)
        self.log = logging.getLogger(
            f"SERVER_{self.simulation_rank}_{self.vehicle_rank}"
        )
        self.log.setLevel(level=c.LOG_LEVEL)
        self.log.addHandler(self.handler)

        self.log.info("Initialisation started")

        if c.input_type != "image":
            # 2 channels if camera_horizontal_resolution != 0
            # 1 channel otherwise
            observation_shape = [
                1 + (c.camera_horizontal_resolution != 0),
                c.lidar_horizontal_resolution,
            ]
            if c.context_size > 1:
                observation_shape.insert(1, c.context_size)
            box_min = np.zeros(
                observation_shape,
                dtype=np.float32,
            )
            if c.camera_horizontal_resolution:
                box_min[1] = -1
            box_max = np.full(observation_shape, 1, dtype=np.float32)

            self.observation_space = gym.spaces.Box(box_min, box_max, dtype=np.float32)
        else:
            shape = (
                3,
                c.camera_vertical_resolution,
                c.camera_horizontal_resolution,
            )
            self.observation_space = gym.spaces.Box(
                0.0, 1.0, shape=shape, dtype=np.float32
            )

        self.action_space = gym.spaces.MultiDiscrete(
            [c.n_actions_steering, c.n_actions_speed]
        )

        if not os.path.exists("/tmp/autotech"):
            os.mkdir("/tmp/autotech")

        self.log.debug("Creation of the pipes")

        os.mkfifo(f"/tmp/autotech/{simulation_rank}_{vehicle_rank}toserver.pipe")
        os.mkfifo(f"/tmp/autotech/serverto{simulation_rank}_{vehicle_rank}.pipe")
        os.mkfifo(f"/tmp/autotech/{simulation_rank}_{vehicle_rank}tosupervisor.pipe")

        #  --mode=fast --minimize --no-rendering --batch --stdout
        if vehicle_rank == 0:
            if c.use_generated_map:
                # génération d'une piste (seed aléatoire si c.map_seed est None)
                from .generation import create_world_wbt

                world_path = f"{webots_path}/worlds/generated_{simulation_rank}.wbt"
                seed = create_world_wbt(world_path, c.map_seed,c.complexity,c.size)
                print(f"[simulation {simulation_rank}] map seed = {seed}")
            else:
                world_path = f"{webots_path}/worlds/piste{simulation_rank % c.n_map}.wbt"

            self.proc = subprocess.Popen(
                [
                    "webots",
                    world_path,
                    "--mode=fast",
                    "--minimize",
                    "--batch",
                    # "--no-rendering",
                ]
            )

            with open("/tmp/autotech/simulationranks", "a") as f:
                f.write(f"{self.proc.pid} {simulation_rank}_{vehicle_rank}\n")

        self.log.debug("Connection to the vehicle")
        self.fifo_w = open(
            f"/tmp/autotech/serverto{simulation_rank}_{vehicle_rank}.pipe", "wb"
        )
        self.log.debug("Connection to the supervisor")
        self.fifo_r = open(
            f"/tmp/autotech/{simulation_rank}_{vehicle_rank}toserver.pipe", "rb"
        )

        self.log.info("Initialisation finished\n")

    def reset(self, seed: int | None = None, **options) -> Tuple[ObsType, Dict]:
        # basically useless function

        # 2 channels if camera_horizontal_resolution != 0
        # 1 channel otherwise
        if c.input_type != "image":
            observation_shape = [
                1 + (c.camera_horizontal_resolution != 0),
                c.lidar_horizontal_resolution,
            ]
            if c.context_size > 1:
                observation_shape.insert(1, c.context_size)
            obs = np.zeros(observation_shape, dtype=np.float32)
            if c.context_size > 1:
                self.context = obs
        else:
            obs = np.zeros(
                [
                    3,
                    c.camera_vertical_resolution,
                    c.camera_horizontal_resolution,
                ],
                dtype=np.float32,
            )

        info = {}
        self.episode_steps = 0
        self.log.info("reset finished\n")
        return obs, info

    def step(self, action: ActType):
        self.log.info("Starting step")
        self.log.info("sending action=%r", action)
        action_bytes = action.tobytes()
        self.fifo_w.write(action_bytes)
        self.fifo_w.flush()

        # communication with the supervisor
        self.log.info(
            "Waiting for (obs, reward, done, truncated) from SUPERVISOR_%s_%s",
            self.simulation_rank,
            self.vehicle_rank,
        )
        observation_bytes = self.fifo_r.read(
            np.dtype(np.float32).itemsize * c.observation_data_size
        )
        cur_state = np.frombuffer(
            observation_bytes,
            dtype=np.float32,
        )
        self.log.info("received cur_state=%r", cur_state)
        reward = np.frombuffer(
            self.fifo_r.read(np.dtype(np.float32).itemsize), dtype=np.float32
        )[0]  # scalar
        self.log.info("received reward=%r", reward)
        done = np.frombuffer(
            self.fifo_r.read(np.dtype(np.bool_).itemsize), dtype=np.bool_
        )[0]  # scalar
        self.log.info("received done=%r", done)
        truncated = np.frombuffer(
            self.fifo_r.read(np.dtype(np.bool_).itemsize), dtype=np.bool_
        )[0]  # scalar
        self.log.info("received truncated=%r", truncated)
        info = {}

        self.episode_steps += 1
        if self.max_steps is not None and self.episode_steps >= self.max_steps:
            truncated = True
        if done or truncated:
            self.episode_steps = 0
        cur_state = np.nan_to_num(cur_state[c.n_sensors :], nan=0.0, posinf=1.0)

        if c.input_type == "LiDAR":
            lidar_obs = cur_state[: c.lidar_horizontal_resolution]
            lidar_obs = np.clip(lidar_obs, 0.0, c.lidar_max_range)
            lidar_obs = lidar_obs / c.lidar_max_range
            frame = lidar_obs[None, :]

            self.log.info("step over")
            return self._with_context(frame), reward, done, truncated, info

        elif c.input_type == "LiDAR+Camera":
            lidar_obs = cur_state[: c.lidar_horizontal_resolution]
            lidar_obs = np.clip(lidar_obs, 0.0, c.lidar_max_range)
            lidar_obs = lidar_obs / c.lidar_max_range

            camera_obs = cur_state[c.lidar_horizontal_resolution :]

            frame = np.stack([lidar_obs, camera_obs], axis=0)

            self.log.info("step over")
            return self._with_context(frame), reward, done, truncated, info

        elif c.input_type == "image":
            camera_obs = cur_state[c.lidar_horizontal_resolution :]
            camera_obs = camera_obs.reshape(
                c.camera_vertical_resolution,
                c.camera_horizontal_resolution,
                3,
            )
            obs = camera_obs.transpose(2, 0, 1) / 255.0

            self.log.info("step over")

            return obs, reward, done, truncated, info

    def _with_context(self, frame: np.ndarray) -> np.ndarray:
        if c.context_size <= 1:
            return frame

        self.context = np.concatenate(
            [self.context[:, 1:, :], frame[:, None, :]], axis=1
        )
        return self.context
    
    def close(self):
        """Close Webots, communication pipes and remove FIFO files."""
    
        # Terminate Webots if this environment launched it
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()
    
            try:
                self.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
    
        # Close communication pipes
        if hasattr(self, "fifo_w"):
            self.fifo_w.close()
    
        if hasattr(self, "fifo_r"):
            self.fifo_r.close()
    
        # Remove FIFO files
        pipe_paths = [
            f"/tmp/autotech/{self.simulation_rank}_{self.vehicle_rank}toserver.pipe",
            f"/tmp/autotech/serverto{self.simulation_rank}_{self.vehicle_rank}.pipe",
            f"/tmp/autotech/{self.simulation_rank}_{self.vehicle_rank}tosupervisor.pipe",
        ]
    
        for pipe_path in pipe_paths:
            try:
                os.unlink(pipe_path)
            except FileNotFoundError:
                pass
            
        # Close log handler
        self.log.removeHandler(self.handler)
        self.handler.close()