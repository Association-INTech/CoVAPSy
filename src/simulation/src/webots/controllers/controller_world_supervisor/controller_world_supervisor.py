import json
import logging

import numpy as np
from controller import Supervisor

from simulation import config as c
from utils.simulation_rank import get_simulation_rank

# I cannot use relative imports because the file is directly launched by webots
from webots import webots_path
from webots.controllers.controller_world_supervisor import (
    Checkpoint,
    CheckpointManager,
    checkpoints,
)

from collections import deque

supervisor = Supervisor()

checkpoint_positions = [
    [-0.314494, -2.47211, 0.0391],
    [1.11162, -2.56708, 0.0391],
    [2.54552, -2.27446, 0.0391],
    [3.58779, -1.38814, 0.0391],
    [3.58016, -0.0800134, 0.0391],
    [3.23981, 1.26309, 0.0391],
    [2.8261, 1.99783, 0.0391],
    [3.18851, 2.71151, 0.0391],
    [3.6475, 4.09688, 0.0391],
    [3.1775, 4.44688, 0.0391],
    [2.58692, 4.5394, 0.0391],
    [1.52457, 4.3991, 0.0391],
    [0.659969, 3.57074, 0.0391],
    [0.000799585, 2.90417, 0.0391],
    [0.0727115, 1.81299, 0.0391],
    [0.788956, 1.22248, 0.0391],
    [1.24749, 0.288391, 0.0391],
    [0.88749, -0.281609, 0.0391],
    [0.0789172, -0.557653, 0.0391],
    [-0.832859, -0.484867, 0.0391],
    [-1.79723, 0.408769, 0.0391],
    [-1.7446, 1.3386, 0.0391],
    [-1.92104, 2.72452, 0.0391],
    [-2.96264, 2.96666, 0.0391],
    [-4.19027, 2.74619, 0.0391],
    [-4.34725, 1.7503, 0.0391],
    [-4.26858, 0.259482, 0.0391],
    [-4.20936, -1.06968, 0.0391],
    [-4.0021, -2.35518, 0.0391],
    [-2.89371, -2.49154, 0.0391],
    [-2.01029, -2.51669, 0.0391],
]

simulation_rank = get_simulation_rank()


def get_checkpoints():
    """
    Returns the checkpoints for the current simulation rank.
    If use_generated_map is True, it loads the checkpoints from generation.py.
    Otherwise, it returns the predefined checkpoints for the simulation rank.
    """
    if c.use_generated_map:
        with open(f"{webots_path}/worlds/generated_{simulation_rank}.json") as f:
            data = json.load(f)
        return [Checkpoint(theta, x, y) for theta, x, y in data["checkpoints"]]
    return checkpoints[simulation_rank % c.n_map]


class WebotsVehicleManager:
    """
    One environment for each vehicle

    n: index of the vehicle
    supervisor: the supervisor of the simulation
    """

    def __init__(self, vehicle_rank: int):
        self.vehicle_rank = vehicle_rank
        self.checkpoint_manager = CheckpointManager(
            supervisor, get_checkpoints(), vehicle_rank
        )

        self.v_min = 1
        self.v_max = 9
        basicTimeStep = int(supervisor.getBasicTimeStep())
        self.sensorTime = basicTimeStep // 4

        # negative value so that the first reset is not skipped
        self.last_reset = -1e6

        self.simulation_rank = get_simulation_rank()

        self.handler = logging.FileHandler(
            f"/tmp/autotech/vehicle_{self.simulation_rank}_{self.vehicle_rank}.log"
        )
        self.handler.setFormatter(c.FORMATTER)
        self.log = logging.getLogger(
            f"SUPERVISOR_{self.simulation_rank}_{self.vehicle_rank}"
        )
        self.log.setLevel(level=c.LOG_LEVEL)
        self.log.addHandler(self.handler)

        self.log.debug("Connection to the vehicle")
        self.fifo_r = open(
            f"/tmp/autotech/{self.simulation_rank}_{self.vehicle_rank}tosupervisor.pipe",
            "rb",
        )
        self.log.debug("Connection to the server")
        self.fifo_w = open(
            f"/tmp/autotech/{simulation_rank}_{vehicle_rank}toserver.pipe", "wb"
        )

        self.translation_field = supervisor.getFromDef(
            f"TT02_{self.vehicle_rank}"
        ).getField("translation")  # may cause access issues ...
        self.rotation_field = supervisor.getFromDef(
            f"TT02_{self.vehicle_rank}"
        ).getField("rotation")  # may cause access issues ...

        # (time, x, y) at each checkpoint passed; window of N checkpoints = N intervals
        self.passed = deque(maxlen=c.speed_window + 1)
        self.v_ref = self.v_max / 3.6   # km/h -> m/s, the top speed the car can command

    # returns the lidar data of all vehicles
    def observe(self):
        expected_bytes = np.dtype(c.observation_dtype).itemsize * c.observation_data_size
        self.log.info(
            "Waiting for obs from VEHICLE_%s_%s",
            self.simulation_rank,
            self.vehicle_rank,
        )
        obs_bytes = self.fifo_r.read(expected_bytes)
        obs = np.frombuffer(obs_bytes, dtype=c.observation_dtype)
        self.log.debug("observing obs=%r", obs)
        return obs

    # reset the gym environment reset
    def reset(self, seed=None):
        self.log.info("reseting vehicle")
        # this has to be done otherwise thec cars will shiver for a while sometimes when respawning and idk why
        if supervisor.getTime() - self.last_reset >= 1e-1:
            self.log.debug("getting info from vehicle")
            self.last_reset = supervisor.getTime()

            vehicle = supervisor.getFromDef(f"TT02_{self.vehicle_rank}")
            self.log.debug("resetting vehicle physics")
            self.checkpoint_manager.reset(seed)
            trans = self.checkpoint_manager.getTranslation()
            rot = self.checkpoint_manager.getRotation()

            self.translation_field.setSFVec3f(trans)
            self.rotation_field.setSFRotation(rot)
            self.checkpoint_manager.update()

            self.passed.clear()

            vehicle.resetPhysics()
            self.log.info("vehicle reset done")

        obs = np.zeros(c.observation_data_size, dtype=c.observation_dtype)
        info = {}
        return obs, info


    def speed_bonus(self):
        """Average speed (m/s) over the last checkpoints, mapped to [0, 1.5] * c.speed_bonus"""
        if len(self.passed) < 2:
            return 0.0
        pts = np.array(self.passed)                       # shape (n, 3): t, x, y
        dt = pts[-1, 0] - pts[0, 0]
        dist = np.linalg.norm(np.diff(pts[:, 1:], axis=0), axis=1).sum()
        v = dist / max(dt, 1e-3)
        return c.speed_bonus * float(np.clip(v / self.v_ref, 0.0, 1.5))

    # step function of the gym environment
    def step(self):
        # we should add a beacon sensor pointing upwards to detect the beacon
        self.log.debug("getting observation")
        obs = self.observe()
        self.log.info("observed obs=%r", obs)
        sensor_data = obs[: c.n_sensors]
        reward = 0
        done = np.False_
        truncated = np.False_

        x, y, z = self.translation_field.getSFVec3f()
        t = supervisor.getTime()
        if not self.passed:                      # first step after a reset: start the window at the spawn point
                self.passed.append((t, x, y))
        b_past_checkpoint = self.checkpoint_manager.update(x, y)
        (b_collided,) = sensor_data  # unpack sensor data

        if z < -10:
            reward = np.float32(0.0)
            done = np.True_
        elif b_collided:
            reward = np.float32(c.collision_reward)
            done = np.bool_(c.respawn_on_crash)
        elif b_past_checkpoint:
            self.passed.append((t, x, y))
            reward = np.float32(c.checkpoint_reward + self.speed_bonus())
            done = np.False_
        else:
            reward = np.float32(c.step_reward)
            done = np.False_

        return obs, reward, done, truncated, {}


def main():
    envs = [WebotsVehicleManager(i) for i in range(c.n_vehicles)]

    supervisor.step()

    for i, e in enumerate(envs):
        e.reset(i)

    for i in range(c.n_vehicles, c.n_vehicles + c.n_stupid_vehicles):
        (
            supervisor.getFromDef(f"TT02_{i}")
            .getField("translation")
            .setSFVec3f(checkpoint_positions[i])
        )

    last_moved = np.zeros(c.n_stupid_vehicles)

    while supervisor.step() != -1:
        for e in envs:
            e.log.info("starting new step")

            obs, reward, done, truncated, info = e.step()
            if done:
                obs, info = e.reset()

            e.log.info("sending obs=%r", obs)
            obs_bytes = obs.tobytes()
            e.fifo_w.write(obs_bytes)
            e.log.info("sending reward=%r", reward)
            e.fifo_w.write(reward.tobytes())
            e.log.info("sending done=%r", done)
            e.fifo_w.write(done.tobytes())
            e.log.info("sending truncated=%r", truncated)
            e.fifo_w.write(truncated.tobytes())
            e.fifo_w.flush()

            e.log.info("finished sending everything")

        for i in range(c.n_stupid_vehicles):
            tr_field = supervisor.getFromDef(f"TT02_{c.n_vehicles + i}").getField(
                "translation"
            )
            speed = np.linalg.norm(tr_field.getSFVec3f())

            if speed >= 0.1:
                last_moved[i] = supervisor.getTime()
            else:
                envs[i].log.debug("did not move")

            if supervisor.getTime() - last_moved[i]:
                envs[i].log.info(
                    "resetting position because did not move for more than 1s"
                )
                tr_field.setSFVec3f(checkpoint_positions[0])


if __name__ == "__main__":
    main()
