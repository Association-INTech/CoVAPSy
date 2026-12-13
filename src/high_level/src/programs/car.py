import logging
import os
import time
from dataclasses import dataclass
from enum import Enum, auto
from threading import Thread

import numpy as np

from drivers.camera import Camera
from drivers.lidar import Lidar

# from drivers.tof import ToF
from high_level.autotech_constant import (
    FREQUENCY_CRASH_DETECTION,
    LIMIT_CRASH_POINT,
    MAX_ANGLE,
    MAX_IA_SPEED,
    MODEL_PATH,
)
from programs.camera_proxy import CameraProxy

from .program import Program
from .utils import Driver, back_methods, reverse_methods


class State(Enum):
    DRIVING = auto()
    BACKING = auto()
    REVERSE = auto()

@dataclass
class Sensors:
    t: float # time.monotonic() timestamp of the last update
    lidar_mm: np.ndarray | Lidar | None = None
    cam: np.ndarray | Camera | None = None # H x W x 3 RGB uint8
    speed_mm_s: float | None = None # arduino_I2C.current_speed in mm/s



class CrashCar:
    def __init__(self, server) -> None:
        self.log = logging.getLogger(__name__)
        self.server = server
        self.crashed = False
        self.state = 0
        self.deadzone = 40  # mm Distance under which the car considers that it is in a crash situation even if the lidar contour is not penetrated, 
        # to avoid issues with the lidar contour not being perfectly accurate and to add a safety margin
        # Load reference lidar contour once
        try:
            self.reference_lidar = np.load(
                "/home/intech/CoVAPSy/src/high_level/src/programs/data/min_lidar.npy"
            )[
                :1080
            ]  # Load only the first 1080 values to match the lidar data used by the AI
            self.log.info("Reference lidar contour loaded")
            Thread(target=self.has_Crashed, daemon=True).start()
        except Exception as e:
            self.log.error(f"Unable to load reference lidar contour: {e}")
            raise

    def has_Crashed(self) -> bool:

        while self.server.lidar is None:
            self.log.debug("Lidar not yet ready for crash detection")
            time.sleep(0.1)
        while True:
            current = self.server.lidar.r_distance[:1080]

            if current is None or len(current) != len(self.reference_lidar):
                self.log.warning(
                    str(len(current) if current is not None else "None")
                    + " lidar points received, expected "
                    + str(len(self.reference_lidar))
                )
                self.crashed = False
            else:
                # Points that are inside the vehicle contour
                penetration_mask = (current > 0) & (
                    current < self.reference_lidar + self.deadzone
                )

                penetration_count = np.sum(penetration_mask)

                self.log.debug(f"Penetration points: {penetration_count}")

                if penetration_count >= LIMIT_CRASH_POINT:
                    # self.log.info("Crash detected via contour penetration")
                    self.crashed = True
                else:
                    self.crashed = False
            time.sleep(FREQUENCY_CRASH_DETECTION)  # time between two crash detection


class Car:
    def __init__(self, driver, server) -> None:
        # outputs read by Ai
        self.log = logging.getLogger(__name__)
        self.server = server
        self.driver = driver
        self.state = State.DRIVING
        self.specs = self.driver._model_specs


        self.target_speed = 0  # Speed in millimeters per second
        self.direction = 0  # Steering angle in degrees
        self.id_worst_zone = 0
        self.state_entered_at = time.monotonic()

        self.reverse_count = 0
        self.crash_time = time.time()
        self.times_not_working = time.time()
        self.stuck = 0
        self.not_working = False
        self.reverse_turn_attempted = False
        self.is_reverse = False
        self.timeout = 0
        

        self.log.info("Car initialization complete")

    # dynamic access to sensors
    @property
    def camera(self) -> CameraProxy:
        return self.server.camera

    @property
    def lidar(self) -> Lidar:
        return self.server.lidar

    # @property
    # def tof(self) -> ToF:
    #     return self.server.tof

    def stop(self) -> None:
        self.target_speed = 0
        self.direction = 0
        self.log.info("Motor stop")


    def _read_sensors(self) -> Sensors:
        s = Sensors(t=time.monotonic())
        # LIDAR DATA HANDLING
        if self.specs.needs_lidar:
            # retrieve lidar data. We only take the first 1080 values and ignore the last one for simplicity for the ai
            if self.lidar is None:
                self.log.debug("Sensors not yet ready")
                if time.time() - self.crash_time > 5:
                    self.stop()
                return
            s.lidar_mm = self.lidar.r_distance.copy()  # retrieve lidar values
            self.log.debug(
                f"Min Lidar: {min(s.lidar_mm)}, Max Lidar: {max(s.lidar_mm)}"
            )
        # CAMERA DATA HANDLING
        if self.specs.needs_camera:
            if self.camera is None :
                self.log.debug("Camera not yet ready")
                # if lasts too long, stop the car
                if time.time() - self.crash_time > 5:
                    self.stop()
                    return
            if self.specs.needs_camera_2d:
                s.cam = self.camera.get_last_image() # retrieve camera data in RGB int8 format for 2D cam
            else:
                s.cam = self.camera.camera_matrix() # values in {-1, 0, 1} for 1D cam
        return s

    def update_state(self, s: Sensors) -> None:
        start_time = s.t
        if self.state == State.DRIVING and self.server.camera_red_or_green.is_reverse and not self.reverse_turn_attempted:
            self.is_reverse = True
            self.state_entered_at = start_time
            self.state = State.REVERSE
        elif self.state == State.DRIVING and self.server.crash_car.crashed and self.server.arduino_I2C.current_speed < 1000:
            self._enter_backing(s)
            self.log.info(f"Worst intrusion zone: {self.id_worst_zone}")
            self.state_entered_at = start_time
            self.state = State.BACKING
        elif self.state == State.REVERSE:
            if self.is_reverse :
                # still need to turn
                if start_time - self.state_entered_at > 5:
                    self.stop()
                    self.log.warning("U-turn timed out before camera detected forward")
                    self.driver.reset()
            else:
                self.log.info("U-turn complete; camera detected forward")
                self.state_entered_at = start_time
                self.state = State.DRIVING
        elif self.state == State.BACKING:
            if not(back_methods.too_close(s.lidar_mm, self.direction)):
                self.driver.reset()
                if start_time - self.state_entered_at > 5:
                    self.stop()
                else:
                    self.state_entered_at = start_time
                    self.state = State.DRIVING
            else:
                self.state = State.BACKING
        else:
            self.state_entered_at = start_time
            self.state = State.DRIVING


    def _enter_backing(self, s: Sensors) -> None:
        self.id_worst_zone = back_methods.update_worst_zone(self, s.lidar_mm, self.server.crash_car.reference_lidar)

    def _apply(self, dir, spd) -> None:
        self.direction = dir
        self.target_speed = spd

    def _drive(self, s: Sensors) -> tuple[float, float]:
        # clip the actions to the limits of the car
        dir, spd = self.driver.step(s.lidar_mm, s.cam)
        dir = np.clip(dir, -MAX_ANGLE, MAX_ANGLE)
        spd = np.clip(spd, -MAX_IA_SPEED, MAX_IA_SPEED)
        return dir, spd 
    
    def _uturn(self, s:Sensors) -> tuple[float, float]:
        dir, spd = reverse_methods.reverse_car()
        return dir, spd

    def _backing(self, s:Sensors):
        dir, spd = back_methods.back(self, s.lidar_mm, s.cam)
        return dir, spd

    def main(self) -> None:

        s = self._read_sensors()
        if s is None: return
        if self.server.arduino_I2C.current_speed == 0 and not self.not_working:
            self.times_not_working = time.time()
            self.not_working = True
        if self.server.arduino_I2C.current_speed > 0:
            self.not_working = False
        if (
            self.server.crash_car.crashed
            and self.server.arduino_I2C.current_speed < 1000
        ):
            self.crash_time = time.time()
        self.update_state(s)                
        match self.state:
            case State.DRIVING: dir, spd = self._drive(s)
            case State.BACKING: dir, spd = self._backing(s)       # ToF guard here
            case State.REVERSE:   dir, spd = self._uturn(s)
        self._apply(dir, spd)   
        """if self.not_working and time.time() - self.times_not_working > 3:
            self.log.info("Car seems to be stuck, trying to reverse")

            if self.stuck == 0:
                self.direction = MIN_ANGLE
                self.target_speed = MAX_IA_SPEED
            elif self.stuck == 1:
                self.direction = MAX_ANGLE
                self.target_speed = MAX_IA_SPEED
            elif self.stuck == 2:
                self.direction = 0
                self.target_speed = MAX_IA_SPEED
            elif self.stuck == 3:
                self.direction = MIN_ANGLE
                self.target_speed = BACKWARD_IA_SPEED
            elif self.stuck == 1:
                self.direction = MAX_ANGLE
                self.target_speed = BACKWARD_IA_SPEED
            elif self.stuck == 2:
                self.direction = 0
                self.target_speed = BACKWARD_IA_SPEED"""
        """
        if self.camera.is_running_in_reversed():
            self.reverse_count += 1
        else:
            self.reverse_count = 0
        if self.reverse_count > 2:
            self.turn_around()
            self.reverse_count = 0

        if self.server.crash_car.crashed:
            self.log.info("Obstacle detected")
            color = self.camera.is_green_or_red(lidar_data)
            if color == 0:
                small_distances = [
                    d for d in self.lidar.r_distance if 0 < d < CRASH_DIST
                ]
                if len(small_distances) == 0:
                    self.log.info("No obstacle detected")
                    return
                min_index = np.argmin(small_distances)
                direction = (
                    MAX_ANGLE if min_index < 540 else -MAX_ANGLE
                )  # 540 is the middle of the lidar
                color = direction / direction
                self.log.info("Obstacle detected, Lidar Fallback")
            if color == -1:
                self.log.info("Red obstacle detected")
            if color == 1:
                self.log.info("Green obstacle detected")
            angle = -color * MAX_ANGLE
            self.target_speed = -2
            self.direction = angle"""


class AIProgram(Program):
    def __init__(self, server) -> None:
        super().__init__()
        self.log = logging.getLogger(__name__)
        self.server = server
        self.driver = None
        self.GR86 = None
        self.running = False
        self.controls_car = True
        self.control_site = False
        try:
            self.models = [
                model for model in os.listdir(MODEL_PATH) if model.endswith(".onnx")
            ]
        except Exception as e:
            self.log.error(f"Error retrieving models: {e}")
        self.nb_models = len(self.models)
        self.id_model = self.nb_models
        # start with the last model which is the fallback for not running

    @property
    def target_speed(self) -> float:
        if self.GR86 is None:
            return 0.0
        return self.GR86.target_speed

    @property
    def direction(self) -> float:
        if self.GR86 is None:
            return 0.0
        return self.GR86.direction

    def run(self) -> None:
        next_t = time.monotonic()
        try:
            if self.GR86 is not None:
                while self.running:
                    self.GR86.main()
                    next_t += self.driver._model_specs.dt
                    sleep_time = next_t - time.monotonic()
                    if sleep_time < 0:
                        self.log.warning(
                            f"AI loop is taking too long: {-sleep_time:.3f}s behind schedule"
                        )
                        next_t = time.monotonic()
                    else:
                        time.sleep(sleep_time)
        except Exception as e:
            self.log.error(f"AI error: {e}")
            self.running = False
            raise
        finally:
            self.GR86.stop()


    def initializeai(self, model: str) -> None:
        self.driver = Driver()
        self.model = model
        self.driver.load_model(model)
        self.GR86 = Car(self.driver, self.server)
        self.specs = self.driver.model_specs  # Get the active input specs from the driver

    def start(self, given_model: str | None = None) -> None:
        
        if self.models is None or self.running == True:
            self.log.error("No models available for AI or already running")
            return
        if given_model is not None:
            self.initializeai(given_model)
            self.log.info(f"Starting AI with model {given_model}")
            self.control_site = True
        if not self.control_site:  # if the site is not controlling the car, we select the model ourselves else we wait for the site to select the model to avoid conflicts
            try:
                self.id_model = (self.id_model + 1) % (self.nb_models)
                self.log.info(f"Selected model: {self.models[self.id_model]}")
                model = self.models[self.id_model]
                self.initializeai(model)

            except Exception as e:
                self.log.error(f"Unable to start AI: {e}")
                self.driver = None
                self.GR86 = None
                return
        if self.server.camera is None and (self.specs.needs_camera_1d or self.specs.needs_camera_2d):
            self.log.error("Camera not initialized")
            return
        if self.server.lidar is None and self.specs.needs_lidar:
            self.log.error("Lidar not initialized")
            return
        self.running = True
        Thread(target=self.run, daemon=True).start()

        

    def kill(self) -> None:
        self.running = False
        if self.GR86 is not None:
            self.GR86.stop()

    def display(self) -> str:
        text = self.__class__.__name__
        if self.running:
            text += "*"
        if not self.running:
            for model in self.models:
                text += f"\n   {model[-8:]}..."  # display only the last 8 char because model has overlapping prefixes

        else:
            for model in self.models:
                if model == self.models[self.id_model % self.nb_models]:
                    text += f"\n -> {model[-8:]}..."
                else:
                    text += f"\n   {model[-8:]}..."
        return text