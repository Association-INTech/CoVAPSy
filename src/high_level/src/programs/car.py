import logging
import os
import time
from threading import Thread
from typing import Optional
import cv2

import numpy as np

from drivers import Lidar
from drivers.camera import Camera
from drivers.tof import ToF

# Import constants from HL.Autotech_constant to share them between files and ease of use
from high_level.autotech_constant import (
    LIDAR_DATA_AMPLITUDE,
    LIDAR_DATA_OFFSET,
    LIDAR_DATA_SIGMA,
    MAX_IA_SPEED,
    MAX_ANGLE,
    MIN_ANGLE,
    MODEL_PATH,
    LIDAR_RESOLUTION,
    FOV_DEG,
)

# Constants for the crash and the back
from high_level.autotech_back_constant import (
    FORWARD_SPEED,
    BACK_SPEED,
    CRASH_MARGIN,
    CRASH_COOLDOWN,
    CRASH_MAX_DURATION,
    TOF_REAR_STOP,
    LIDAR_X,
    BOX_HALF_WIDTH,
    BOX_REAR_X,
    BOX_FRONT_X,
    X_WHEELS,
    ZONE_FRONT_HALF_WIDTH,
    LIMIT_CRASH_RATIO_ZONE0,
    LIMIT_CRASH_RATIO_ZONE4,
    LIMIT_CRASH_SCORE_FRONT,
    LIMIT_CRASH_BALANCE,
    CRASH_PAUSE_TIME,
    CRASH_SIDE_STEER_TIME,
    CRASH_SIDE_REALIGN_TIME,
    CRASH_CORNER_STRAIGHT_TIME,
    CRASH_CORNER_BACK_TIME,
    CRASH_CORNER_REALIGN_TIME,
    CRASH_FRONT_BACK_TIME,
    CRASH_FRONT_REALIGN_TIME,
    LIDAR_N_RAYS,
    CRASH_DETECTION_PERIOD,
    CRASH_CONSECUTIVE_DETECTIONS,
    CRASH_STALL_SPEED,
)

GREEN_WALL_SIDE = -1  # +1 = left, -1 = right (race rules: green on the right, red on the left). TODO: compute it with the camera at the start of the race

# Steering: if the car turns the wrong way, swap these two values (every maneuver follows)
STEER_LEFT = MAX_ANGLE
STEER_RIGHT = MIN_ANGLE

from programs.camera_proxy import CameraProxy, COLOUR_KEY

from .program import Program
from .utils import Driver

class Crashcar :
    ZONE_0 = {  # Right side
        "x_min": BOX_REAR_X - CRASH_MARGIN, "x_max": X_WHEELS,
        "y_min": -(BOX_HALF_WIDTH + CRASH_MARGIN), "y_max": -(BOX_HALF_WIDTH - CRASH_MARGIN),
    }
    ZONE_1 = {  # Front right corner (wheel)
        "x_min": X_WHEELS, "x_max": BOX_FRONT_X + CRASH_MARGIN,
        "y_min": -(BOX_HALF_WIDTH + CRASH_MARGIN), "y_max": -ZONE_FRONT_HALF_WIDTH,
    }
    ZONE_2 = {  # Front
        "x_min": X_WHEELS + 0.03, "x_max": BOX_FRONT_X + CRASH_MARGIN,
        "y_min": -ZONE_FRONT_HALF_WIDTH, "y_max": ZONE_FRONT_HALF_WIDTH,
    }
    ZONE_3 = {  # Front left corner (wheel)
        "x_min": X_WHEELS, "x_max": BOX_FRONT_X + CRASH_MARGIN,
        "y_min": ZONE_FRONT_HALF_WIDTH, "y_max": BOX_HALF_WIDTH + CRASH_MARGIN,
    }
    ZONE_4 = {  # Left side
        "x_min": BOX_REAR_X - CRASH_MARGIN, "x_max": X_WHEELS,
        "y_min": (BOX_HALF_WIDTH - CRASH_MARGIN), "y_max": (BOX_HALF_WIDTH + CRASH_MARGIN),
    }

    ZONES = (ZONE_0, ZONE_1, ZONE_2, ZONE_3, ZONE_4)

    def __init__(self, n_rays: int, fov_rad: float, server) -> None:
        self.server = server
        self.log = logging.getLogger(__name__)
        self.crashed = False
        self.crash_zone = None
        self.n = n_rays
        ang = -fov_rad / 2 + np.arange(n_rays) * fov_rad / (n_rays - 1) # The angle between two LiDAR beams
        self._cos, self._sin = np.cos(ang), np.sin(ang)

        # Number of rays passing through each zone
        t = np.arange(0.0, 1.0, 0.005, dtype=np.float32)
        px = LIDAR_X + self._cos[:, None] * t[None, :]
        py = self._sin[:, None] * t[None, :]
        self._rays_per_zone = np.array(
            [
                np.count_nonzero(
                    (
                        (px >= z["x_min"]) & (px <= z["x_max"])
                        & (py >= z["y_min"]) & (py <= z["y_max"])
                    ).any(axis=1)
                )
                for z in self.ZONES
            ],
            dtype=np.float32,
        )
        self._xmin = np.array([z["x_min"] for z in self.ZONES])[:, None]
        self._xmax = np.array([z["x_max"] for z in self.ZONES])[:, None]
        self._ymin = np.array([z["y_min"] for z in self.ZONES])[:, None]
        self._ymax = np.array([z["y_max"] for z in self.ZONES])[:, None]
        self.last_ratios = np.zeros(len(self.ZONES))
        self.consecutive = 0

    def detect(self, lidar_m: np.ndarray):
        r = np.asarray(lidar_m, dtype=np.float32)
        if r.size != self.n:
            self.log.warning(f"Lidar size {r.size} != n_rays {self.n}")
            return False, None
        ok = np.isfinite(r) & (r > 0)
        x = r * self._cos + LIDAR_X
        y = r * self._sin
        inside = (
            (x >= self._xmin) & (x <= self._xmax)
            & (y >= self._ymin) & (y <= self._ymax)
            & ok
        )
        ratios = inside.sum(axis=1) / np.maximum(self._rays_per_zone, 1)
        self.last_ratios = ratios

        zone = self.classify(ratios)
        return zone is not None, zone

    @staticmethod
    def front_score(ratios) -> float:
        """Total occupancy of the three front zones (right corner, front, left corner)."""
        return float(ratios[1] + ratios[2] + ratios[3])

    @staticmethod
    def classify(ratios):
        """Return the crash zone (0 to 4), or None if there is no crash."""
        # Sides: the ratio of the zone alone is enough
        right = ratios[0] > LIMIT_CRASH_RATIO_ZONE0
        left = ratios[4] > LIMIT_CRASH_RATIO_ZONE4
        if right or left:
            return 0 if ratios[0] >= ratios[4] else 4

        # Front: a wall is spread over zones 1, 2 and 3 depending on its angle, so the sum tells if there is a crash
        if Crashcar.front_score(ratios) <= LIMIT_CRASH_SCORE_FRONT:
            return None

        # and the left/right balance tells in which zone
        balance = ratios[3] - ratios[1]
        if balance > LIMIT_CRASH_BALANCE:
            return 3
        if balance < -LIMIT_CRASH_BALANCE:
            return 1
        return 2

    def update(self, lidar_m) -> None:
        """Analyse one scan and update crashed / crash_zone (also used by test_recule)."""
        try:
            detected, zone = self.detect(lidar_m)
        except Exception as e:
            self.log.error(f"Crash detection error: {e}")
            detected, zone = False, None
        # A crash is only declared after CRASH_CONSECUTIVE_DETECTIONS detections in a row (filters the Lidar noise)
        self.consecutive = self.consecutive + 1 if detected else 0
        if self.consecutive >= CRASH_CONSECUTIVE_DETECTIONS:
            self.crash_zone = zone
            self.crashed = True
        else:
            self.crash_zone = None
            self.crashed = False

    def has_Crashed(self) -> None:
        while self.server.lidar is None:
            self.log.debug("Lidar not yet ready for crash detection")
            time.sleep(0.1)
        while True:
            try:
                lidar_m = np.asarray(self.server.lidar.r_distance) / 1000
            except Exception as e:
                self.log.error(f"Lidar read error: {e}")
                lidar_m = np.empty(0)  # wrong size: counted as no detection
            self.update(lidar_m)
            time.sleep(CRASH_DETECTION_PERIOD)  # time between two crash detections


class Car:
    def __init__(self, driving_strategy, server, input_type) -> None:
        self.log = logging.getLogger(__name__)
        self.target_speed = 0  # Speed in millimeters per second
        self.direction = 0  # Steering angle in degrees
        self.server = server
        self.reverse_count = 0
        self.driving = driving_strategy
        self.input_type = input_type  # "image" for the camera only car, otherwise Lidar + camera
        self.state = 0
        self.crash_time = time.time()
        self.times_not_working = time.time()
        self.stuck = 0
        self.not_working = False
        self.reverse_turn_attempted = False
        self.maneuver = [] # liste d'étapes (direction, vitesse, durée)
        self.maneuver_step = 0
        self.maneuver_start = 0.0
        self.step_start = 0.0
        self.last_maneuver_end = 0.0
        self.wall_color_at_crash = COLOUR_KEY["none"]

        self.log.info("Car initialization complete")

    # dynamic access to sensors
    @property
    def camera(self) -> CameraProxy:
        return self.server.camera

    @property
    def lidar(self) -> Lidar:
        return self.server.lidar

    @property
    def tof(self) -> ToF:
        return self.server.tof

    def stop(self) -> None:
        self.target_speed = 0
        self.direction = 0
        self.log.info("Motor stop")

    def turn_around(self) -> None:
        """Turn the car around."""
        self.log.info("Turning around")

        self.target_speed = 0
        self.direction = MAX_ANGLE
        self.target_speed = -2  # blocing call
        time.sleep(1.8)  # Wait for the car to turn around
        if self.server.camera_red_or_green.is_reverse:
            self.turn_around()

    def plan_maneuver(self, zone, lidar_m):
        """
        Return the list of steps (direction, speed, duration) for a crash zone.
        In reverse, steering right turns the nose to the left (and the opposite).
        A step with a speed of 0 lets the car stop and the wheels turn before moving.
        """
        fwd, back, pause = FORWARD_SPEED, BACK_SPEED, CRASH_PAUSE_TIME

        # Sides: the car is along the wall. Move away from it, then steer back to be parallel to it again
        if zone in (0, 4):
            away, toward = (STEER_LEFT, STEER_RIGHT) if zone == 0 else (STEER_RIGHT, STEER_LEFT)
            return [(away, 0, pause),
                    (away, fwd, CRASH_SIDE_STEER_TIME),
                    (toward, fwd, CRASH_SIDE_REALIGN_TIME)]

        # Front corners: straight back to free the wheel, turn the nose away from the wall in reverse, then leave
        if zone in (1, 3):
            away, toward = (STEER_LEFT, STEER_RIGHT) if zone == 1 else (STEER_RIGHT, STEER_LEFT)
            return [(0, 0, pause),
                    (0, back, CRASH_CORNER_STRAIGHT_TIME),
                    (toward, back, CRASH_CORNER_BACK_TIME),
                    (away, 0, pause),
                    (away, fwd, CRASH_CORNER_REALIGN_TIME)]

        # Front: choose the side to go to, long reverse that turns the nose to this side, then leave
        if zone == 2:
            go, other = (STEER_LEFT, STEER_RIGHT) if self.exit_side(lidar_m) > 0 else (STEER_RIGHT, STEER_LEFT)
            return [(other, 0, pause),
                    (other, back, CRASH_FRONT_BACK_TIME),
                    (go, 0, pause),
                    (go, fwd, CRASH_FRONT_REALIGN_TIME)]

        return []

    def exit_side(self, lidar_m) -> int:
        """Side to go to after a front crash: +1 = left, -1 = right."""
        color = self.wall_color_at_crash
        if color != 0:
            # The wall in front must end up on its own side, so the car goes to the other side
            wall_side = GREEN_WALL_SIDE if color > 0 else -GREEN_WALL_SIDE
            return -wall_side
        # Unknown color: go to the freest side (first half of the Lidar = right, second half = left)
        lidar_m = np.asarray(lidar_m, dtype=np.float32)
        half = len(lidar_m) // 2
        right, left = lidar_m[:half], lidar_m[half:]
        right = right[np.isfinite(right) & (right > 0)]
        left = left[np.isfinite(left) & (left > 0)]
        r_free = float(np.mean(right)) if right.size else 0.0
        l_free = float(np.mean(left)) if left.size else 0.0
        return 1 if l_free > r_free else -1

    def start_maneuver(self, zone, lidar_m):
        now = time.time()
        self.wall_color_at_crash = COLOUR_KEY["none"]
        if zone == 2:
            try:
                self.wall_color_at_crash = self.camera.wall_color()
            except Exception as e:
                self.log.error(f"Wall color unavailable: {e}")
        self.maneuver = self.plan_maneuver(zone, lidar_m)
        self.log.info(
            f"Crash zone {zone}, color={self.wall_color_at_crash}, plan={self.maneuver}"
        )
        if not self.maneuver:
            return
        self.maneuver_step = 0
        self.maneuver_start = self.step_start = now
        self.state = 1

    def end_maneuver(self):
        self.state = 0
        self.maneuver = []
        self.last_maneuver_end = time.time()

    def run_maneuver(self):
        now = time.time()
        if now - self.maneuver_start > CRASH_MAX_DURATION:
            self.log.warning("Maneuver timeout")
            self.end_maneuver()
            return 0, 0

        direction, speed, duration = self.maneuver[self.maneuver_step]

        # ToF broken: uncomment when the rear ToF is repaired
        # if speed < 0 and (self.tof is None or self.tof.distance < TOF_REAR_STOP):
        #     self.log.warning("Maneuver stopped: rear ToF unavailable or obstacle behind")
        #     self.end_maneuver()
        #     return 0, 0

        if now - self.step_start > duration:
            self.maneuver_step += 1
            if self.maneuver_step >= len(self.maneuver):
                self.log.info("Maneuver finished")
                self.end_maneuver()
                return 0, 0
            self.step_start = now
            # The new step is applied at the next call, after the ToF check
            return self.maneuver[self.maneuver_step][0], 0
        return direction, speed

    """
    def reverse_car(self):
        zone_gauche = self.lidar.r_distance[Border_zone.ZONE1[0] : Border_zone.ZONE1[1]]
        zone_gauche_valid = zone_gauche[np.isfinite(zone_gauche) & (zone_gauche > 0)]
        zone_droite = self.lidar.r_distance[Border_zone.ZONE3[0] : Border_zone.ZONE3[1]]
        zone_droite_valid = zone_droite[np.isfinite(zone_droite) & (zone_droite > 0)]
        nearest_droite = np.average(
            np.sort(zone_droite_valid)[:10]
        )  # take the average of the 10 nearest points to reduce noise
        nearest_gauche = np.average(
            np.sort(zone_gauche_valid)[:10]
        )  # take the average of the 10 nearest points to reduce noise

        if nearest_droite > nearest_gauche:
            direction_1 = MIN_ANGLE
            direction_2 = MAX_ANGLE
        else:
            direction_1 = MAX_ANGLE
            direction_2 = MIN_ANGLE
        self.log.info("Reversing due to red light")

        self.target_speed = BACKWARD_IA_SPEED
        self.direction = direction_1
        t = time.time()
        ok = True
        self.log.info(
            "reversing for 1.5 seconds or until an obstacle is detected behind the car"
        )
        while (
            time.time() - t < 2
            and self.tof.distance > 20
            and ok
            and not self.server.camera_red_or_green.is_not_reverse
        ):  # reverse for a maximum of 1.5 seconds or until an obstacle is detected behind the car
            if time.time() - t > 1 and self.server.arduino_I2C.current_speed == 0:
                ok = False

        self.log.info("Stopped reversing after 1.5 seconds")

        self.target_speed = 1000
        self.direction = direction_2
        t = time.time()
        straight_mm = np.average(
            self.lidar.r_distance[
                len(self.lidar.r_distance) // 2 - 10 : len(self.lidar.r_distance) // 2
                + 10
            ]
        )
        while (
            time.time() - t < 1
            and straight_mm > 50
            and not self.server.camera_red_or_green.is_not_reverse
        ):  # reverse for a maximum of 1.5 seconds or until an obstacle is detected behind the car
            straight_mm = np.average(
                self.lidar.r_distance[
                    len(self.lidar.r_distance) // 2 - 10 : len(self.lidar.r_distance)
                    // 2
                    + 10
                ]
            )  # take the average of 20 points around the middle to reduce noise
            pass
        self.log.info("Stopped moving forward after 1 second")
    """

    #TODO : implement an actual back function that only relies on camera and not LiDAR
    def back_camera(self):
        # ToF broken: uncomment when the rear ToF is repaired
        # if self.tof is None or self.tof.distance <= 20:
        #     self.log.warning("Reverse skipped: rear ToF unavailable or obstacle too close")
        #     self.state = 0
        #     return 0, 0

        self.log.info("Backing up briefly; camera policy will choose the next action")
        self.direction = 0
        self.target_speed = -500  # mm/s

        deadline = time.monotonic() + 1.0
        try:
            while time.monotonic() < deadline:
                # ToF broken: uncomment when the rear ToF is repaired
                # if self.tof.distance <= 20:
                #     self.log.warning("Reverse stopped: rear obstacle too close")
                #     break
                time.sleep(0.05)
        finally:
            self.stop()
            self.state = 0

        return 0, 0

    def reverse_camera(self) -> None:
        timeout = 5.0
        deadline = time.monotonic() + timeout
        self.log.info("Starting camera-guided U-turn")
        self.direction = MAX_ANGLE
        self.target_speed = 500  # mm/s
        try:
            while (
                self.server.camera_red_or_green.is_reverse
                and time.monotonic() < deadline
            ):
                time.sleep(0.05)
            if self.server.camera_red_or_green.is_reverse:
                self.log.warning("U-turn timed out before camera detected forward")
            else:
                self.log.info("U-turn complete; camera detected forward")
        finally:
            self.stop()

    def main(self) -> None:
        if self.input_type == "image":
            self.main_camera()
        else:
            self.main_lidar()

    def main_camera(self) -> None:
        """Camera only car (no Lidar)."""
        if self.camera is None:
            self.log.debug("Camera not yet ready")
            return
        camera_data = self.camera.get_last_image()  # retrieve camera data
        # shape = (3, self.camera_vertical_resolution, self.camera_horizontal_resolution)
        camera_data = camera_data.transpose(2, 0, 1).astype(np.float32) / 255.0

        if self.server.arduino_I2C.current_speed == 0 and not self.not_working:
            self.times_not_working = time.time()
            self.not_working = True

        if self.server.arduino_I2C.current_speed > 0:
            self.not_working = False

        if self.server.camera_red_or_green.is_reverse:
            if not self.reverse_turn_attempted:
                self.reverse_turn_attempted = True
                self.reverse_camera()
            else:
                self.stop()
            return
        else:
            self.reverse_turn_attempted = False
        self.ancien_state = self.state

        # TODO : camera only crash detection (the Lidar Crashcar is not created for this car)
        crash_car = self.server.crash_car
        if (
            crash_car is not None
            and crash_car.crashed
            and self.server.arduino_I2C.current_speed < 1000
        ):
            self.crash_time = time.time()
            self.state = 1

        if self.state == 1:
            self.direction, self.target_speed = self.back_camera()
            if time.time() - self.crash_time > 2:
                self.crash_time = time.time()
                self.state = 0
        else:
            self.direction, self.target_speed = self.driving(camera_data)

    def main_lidar(self) -> None:
        """Car with Lidar + camera."""
        # retrieve lidar data. We only take the first 1080 values and ignore the last one for simplicity for the ai
        if self.camera is None or self.lidar is None:
            self.log.debug("Sensors not yet ready")
            return
        lidar_data = self.lidar.r_distance.copy()
        lidar_data_m = lidar_data / 1000  # convert to meters
        camera_data = self.camera.camera_matrix()  # retrieve camera data

        if self.server.arduino_I2C.current_speed == 0 and not self.not_working:
            self.times_not_working = time.time()
            self.not_working = True

        if self.server.arduino_I2C.current_speed > 0:
            self.not_working = False


#        if self.server.camera_red_or_green.is_reverse:
#            self.reverse_car()

        crash_car = self.server.crash_car
        crash_zone = crash_car.crash_zone

        stalled = (
            self.target_speed > 0
            and abs(self.server.arduino_I2C.current_speed) < CRASH_STALL_SPEED
        )

        if (
            self.state == 0
            and crash_car.crashed
            and crash_zone is not None
            and stalled
            and time.time() - self.last_maneuver_end > CRASH_COOLDOWN
        ):
            self.start_maneuver(crash_zone, lidar_data_m)

        if self.state == 1:
            self.direction, self.target_speed = self.run_maneuver()
        else:
            self.direction, self.target_speed = self.driving(lidar_data_m, camera_data)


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
            self.models = []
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
        while self.running:
            try:
                if self.GR86 is not None:
                    self.GR86.main()
            except Exception as e:
                self.log.error(f"AI error: {e}")
                self.running = False
                raise

    def initializeai(self, model: str) -> None:
        self.driver = Driver()
        self.model = model
        self.driver.load_model(model)

        if self.driver.model_kind == "camera":
            driving_strategy = self.driver.camera_only
        else:
            driving_strategy = self.driver.omniscent

        self.GR86 = Car(driving_strategy, self.server, input_type=self.driver.input_type)

        # Lidar crash detection only for the car with a Lidar (its thread would wait forever otherwise)
        if self.driver.input_type != "image":
            self.server.crash_car = Crashcar(LIDAR_N_RAYS, np.deg2rad(FOV_DEG), self.server)
            Thread(target=self.server.crash_car.has_Crashed, daemon=True).start()

    def start(self, model_give: Optional[str] = None) -> None:

        if self.server.camera is None or self.server.lidar is None:
            self.log.error("Sensors not initialized")
            return
        if self.models is None:
            self.log.error("No models available for AI")
            return
        if model_give is not None:
            self.initializeai(model_give)
            self.log.info(f"Starting AI with model {model_give}")
            self.control_site = True
            return
        elif not self.control_site:  # if the site is not controlling the car, we select the model ourselves else we wait for the site to select the model to avoid conflicts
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

        self.running = True
        Thread(target=self.run, daemon=True).start()

    def kill(self) -> None:
        self.running = False

    def display(self) -> str:
        text = self.__class__.__name__
        if self.running:
            text += "*"
        if not self.running:
            for model in self.models:
                text += f"\n   {model[:8]}..."  # display only the first 8 characters of the model name to avoid cuttoff

        else:
            for model in self.models:
                if model == self.models[self.id_model % self.nb_models]:
                    text += f"\n -> {model[:8]}..."
                else:
                    text += f"\n   {model[:8]}..."
        return text


"""
if __name__ == '__main__': # non functional
    Format= '%(asctime)s:%(name)s:%(levelname)s:%(message)s'
    if input("Press D to start in debug mode or any other key to start in normal mode") in ("D", "d"):
        logging.basicConfig(level=logging.DEBUG, format=Format)
    else:
        logging.basicConfig(level=logging.INFO, format=Format)
    bp2 = Button("GPIO6")
    try:
        Schumacher = Driver(128, 128)
        GR86 = Car(Schumacher,None,None)
        GR86._initialize_camera()
        GR86._initialize_lidar()
        logging.info("Initialization complete")
        if input("Press D to start or any other key to quit") in ("D", "d") or bp2.is_pressed:
            logging.info("Start")
            while True:
                GR86.main()
        else:
            raise Exception("The program was stopped by the user")
    except KeyboardInterrupt:
        GR86.stop()
        logging.info("The program was stopped by the user")

    except Exception as e: # catch all exceptions to stop the car
        GR86.stop()
        logging.error("Unknown error")
        raise e # re-raise the exception to see the error message
    """
