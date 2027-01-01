from programs import Program
import numpy as np
import logging
import threading
import time

from high_level.autotech_constant import FOV_DEG
from high_level.autotech_back_constant import (
    LIDAR_N_RAYS,
    CRASH_DETECTION_PERIOD,
    LIMIT_CRASH_RATIO_ZONE0,
    LIMIT_CRASH_RATIO_ZONE4,
    LIMIT_CRASH_SCORE_FRONT,
    BOX_FRONT_X,
    BOX_HALF_WIDTH,
    CRASH_MARGIN,
    ZONE_FRONT_HALF_WIDTH,
    CAMERA_X,
    CAMERA_HFOV,
    CAMERA_COLOR_THRESHOLD,
    CAMERA_BOTTOM_ROWS,
    CAMERA_TOUCH_COLUMN_RATIO,
    CALIBRATION_LIDAR_WAIT,
)
from programs.car import Car, Crashcar

LOG_PERIOD = 0.2
MANEUVER_HOLD_TIME = 1.0  # the crash must last this long before the car moves (time to take your hands off)
MANEUVER_PERIOD = 0.02  # period of the maneuver loop
# Lidar calibration only:
# MEASURE_SAMPLES = 50  # number of different Lidar scans in one measure
# MEASURE_MAX_STD = 0.05  # above, the car or the wall probably moved during the measure

ZONE_NAMES = ("right side", "front right corner", "front", "front left corner", "left side")


class CameraZones:
    def __init__(self, width: int, height: int) -> None:
        self.width = width
        self.height = height
        y_side = BOX_HALF_WIDTH + CRASH_MARGIN
        y_front = ZONE_FRONT_HALF_WIDTH
        c_left_side = self.column(y_side)
        c_left_front = self.column(y_front)
        c_right_front = self.column(-y_front)
        c_right_side = self.column(-y_side)
        self.zones = {
            "left": (0, c_left_side),
            "z3": (c_left_side, c_left_front),
            "z2": (c_left_front, c_right_front),
            "z1": (c_right_front, c_right_side),
            "right": (c_right_side, width),
        }

    def column(self, y: float) -> int:
        dx = BOX_FRONT_X - CAMERA_X
        u = 0.5 * self.width * (1 - (y / dx) / np.tan(CAMERA_HFOV / 2))
        return int(np.clip(round(u), 0, self.width))

    def analyse(self, image: np.ndarray) -> dict:
        img = image.astype(np.int16)
        red = img[:, :, 0] - img[:, :, 1] > CAMERA_COLOR_THRESHOLD
        green = img[:, :, 1] - img[:, :, 0] > CAMERA_COLOR_THRESHOLD
        wall = red | green

        bottom = wall[-CAMERA_BOTTOM_ROWS:, :]
        touching = bottom.mean(axis=0) > CAMERA_TOUCH_COLUMN_RATIO

        wall_from_bottom = wall[::-1, :]
        has_wall = wall_from_bottom.any(axis=0)
        first_wall = np.argmax(wall_from_bottom, axis=0)
        boundary = np.where(has_wall, self.height - 1 - first_wall, -1)

        ratios = {}
        boundaries = {}
        for name, (c0, c1) in self.zones.items():
            if c1 > c0:
                ratios[name] = float(touching[c0:c1].mean())
                b = boundary[c0:c1]
                b = b[b >= 0]
                boundaries[name] = int(np.median(b)) if b.size else -1
            else:
                ratios[name] = 0.0
                boundaries[name] = -1

        half = self.width // 2
        red_bottom = red[-CAMERA_BOTTOM_ROWS:, :]
        green_bottom = green[-CAMERA_BOTTOM_ROWS:, :]
        colours = {
            "L_red": float(red_bottom[:, :half].mean()),
            "L_green": float(green_bottom[:, :half].mean()),
            "R_red": float(red_bottom[:, half:].mean()),
            "R_green": float(green_bottom[:, half:].mean()),
        }
        return {"ratios": ratios, "boundaries": boundaries, "colours": colours}


class Test_recule(Program):
    def __init__(self, server):
        super().__init__()
        self.log = logging.getLogger(__name__)
        self.server = server
        self.controls_car = True
        self.running = False
        self.crash_car = None
        self.camera_zones = None
        self.command = (0.0, 0.0)  # (direction, speed), only changed by the maneuver test

    @property
    def target_speed(self) -> float:
        return float(self.command[1]) if self.running else 0.0

    @property
    def direction(self) -> float:
        return float(self.command[0]) if self.running else 0.0

    @property
    def lidar(self):
        return self.server.lidar

    @property
    def camera(self):
        return self.server.camera

    def measured_speed(self) -> float:
        arduino = self.server.arduino_I2C
        return float(arduino.current_speed) if arduino is not None else float("nan")

    def lidar_ready(self) -> bool:
        # r_distance is filled with zeros until the first scan
        return self.lidar is not None and bool(np.any(self.lidar.r_distance))

    def wait_sensors(self) -> bool:
        """
        Return True if the Lidar is ready (maneuver test, the camera is optional).
        Without Lidar, wait for the camera, needed by the camera calibration.
        """
        deadline = time.time() + CALIBRATION_LIDAR_WAIT
        while self.running and not self.lidar_ready() and time.time() < deadline:
            time.sleep(0.1)

        warned = False
        while self.running and not self.lidar_ready() and self.camera is None:
            if not warned:
                self.log.warning(
                    "CRASH_TEST: no Lidar and camera not ready, waiting (see the Initialization screen for errors)"
                )
                warned = True
            time.sleep(0.1)
        return self.lidar_ready()

    def main(self) -> None:
        has_lidar = self.wait_sensors()
        if not self.running:
            return
        if has_lidar:
            self.log.info("CRASH_TEST: Lidar found, maneuver test")
            self.main_maneuver()
        else:
            self.log.info("CRASH_TEST: no Lidar, camera calibration")
            self.main_camera()

    def main_maneuver(self) -> None:
        """
        Test one maneuver of car.py (same code as in race): the car waits without moving,
        does the maneuver of the zone when a crash is detected, then does not move anymore.
        Start the program again to do another test.
        """
        self.command = (0.0, 0.0)
        try:
            self.crash_car = Crashcar(LIDAR_N_RAYS, np.deg2rad(FOV_DEG), self.server)
            car = Car(None, self.server, input_type="lidar")
            if car.tof is None:
                self.log.warning("MANEUVER_TEST: no rear ToF, maneuvers with reverse will be stopped")
            self.log.info("MANEUVER_TEST: car stopped, waiting for a crash")

            # 1. Wait for a crash that lasts MANEUVER_HOLD_TIME
            crash_start = None
            while True:
                if not self.running:
                    return
                lidar_m = np.asarray(self.lidar.r_distance, dtype=np.float32) / 1000
                self.crash_car.update(lidar_m)
                if not self.crash_car.crashed:
                    crash_start = None
                elif crash_start is None:
                    crash_start = time.time()
                elif time.time() - crash_start >= MANEUVER_HOLD_TIME:
                    break
                time.sleep(CRASH_DETECTION_PERIOD)

            # 2. Do the maneuver
            zone = self.crash_car.crash_zone
            self.log.info(f"MANEUVER_TEST: CRASH zone={zone} ({ZONE_NAMES[zone]}) | {self.describe()}")
            car.start_maneuver(zone, lidar_m)
            last_step = None
            while self.running and car.state == 1:
                self.command = car.run_maneuver()
                if car.state == 1 and car.maneuver_step != last_step:
                    last_step = car.maneuver_step
                    direction, speed, duration = car.maneuver[last_step]
                    self.log.info(
                        f"MANEUVER_TEST: step {last_step + 1}/{len(car.maneuver)} "
                        f"direction={direction} speed={speed} duration={duration}s"
                    )
                time.sleep(MANEUVER_PERIOD)
            self.log.info("MANEUVER_TEST: end, the car does not move anymore. Start again for another test")
        except Exception as e:
            self.log.error(f"MANEUVER_TEST error, car stopped: {e}")
        finally:
            # 3. Do not move anymore
            self.command = (0.0, 0.0)

    def describe(self) -> str:
        """Values used by the crash rule, with their limits ('*' = limit exceeded)."""
        r = self.crash_car.last_ratios
        score = self.crash_car.front_score(r)

        def check(value, limit):
            return f"{value:.2f}/{limit:.2f}{'*' if value > limit else ' '}"

        return (
            f"right z0={check(r[0], LIMIT_CRASH_RATIO_ZONE0)} "
            f"left z4={check(r[4], LIMIT_CRASH_RATIO_ZONE4)} "
            f"front z1+z2+z3={check(score, LIMIT_CRASH_SCORE_FRONT)} "
            f"(z1={r[1]:.2f} z2={r[2]:.2f} z3={r[3]:.2f}) balance z3-z1={r[3] - r[1]:+.2f}"
        )

    # ---- Crash detection test (the car never moves). To use it again: uncomment this part, then call
    # self.main_lidar() instead of self.main_maneuver() in main()

    # def main_lidar(self) -> None:
    #     """Test the crash detection of car.py (same code as in race). The car never moves."""
    #     self.crash_car = Crashcar(LIDAR_N_RAYS, np.deg2rad(FOV_DEG), self.server)
    #     self.log.info("CRASH_TEST: car stopped, waiting for a crash")
    #
    #     previous_zone = None
    #     last_log = 0.0
    #     while self.running:
    #         try:
    #             self.crash_car.update(np.asarray(self.lidar.r_distance, dtype=np.float32) / 1000)
    #             zone = self.crash_car.crash_zone
    #
    #             # Only crashes are logged: at the start, then if the zone changes (at most every LOG_PERIOD)
    #             if zone is None:
    #                 previous_zone = None
    #             elif previous_zone is None or (
    #                 zone != previous_zone and time.time() - last_log >= LOG_PERIOD
    #             ):
    #                 self.log.info(f"CRASH_TEST: CRASH zone={zone} ({ZONE_NAMES[zone]}) | {self.describe()}")
    #                 previous_zone = zone
    #                 last_log = time.time()
    #         except Exception as e:
    #             self.log.error(f"CRASH_TEST error: {e}")
    #         time.sleep(CRASH_DETECTION_PERIOD)

    # ---- Lidar calibration (used to choose the limits). To use it again: uncomment this part and the
    # MEASURE_ constants, then call self.main_lidar_calibration() instead of self.main_maneuver() in main()

    # def main_lidar_calibration(self) -> None:
    #     self.crash_car = Crashcar(LIDAR_N_RAYS, np.deg2rad(FOV_DEG), self.server)
    #     self.log.info(
    #         "CRASH_TEST: car stopped, rays per zone = %s",
    #         self.crash_car._rays_per_zone.astype(int).tolist(),
    #     )
    #
    #     samples = []
    #     previous = None
    #     measure = 0
    #     last_warning = time.time()
    #     last_scan = time.time()
    #     while self.running:
    #         try:
    #             lidar_m = np.asarray(self.lidar.r_distance, dtype=np.float32) / 1000
    #             # The loop can be faster than the Lidar: do not count the same scan twice
    #             if previous is None or not np.array_equal(lidar_m, previous, equal_nan=True):
    #                 previous = lidar_m
    #                 last_scan = time.time()
    #                 if lidar_m.size == LIDAR_N_RAYS:
    #                     self.crash_car.detect(lidar_m)
    #                     samples.append(self.crash_car.last_ratios.copy())
    #                 else:
    #                     self.log.warning(f"CRASH_TEST: Lidar size {lidar_m.size} != {LIDAR_N_RAYS}")
    #             elif time.time() - last_scan > 2 and time.time() - last_warning > 2:
    #                 last_warning = time.time()
    #                 self.log.warning("CRASH_TEST: no new Lidar scan")
    #
    #             if len(samples) >= MEASURE_SAMPLES:
    #                 measure += 1
    #                 self.log_measure(measure, np.array(samples))
    #                 samples = []
    #         except Exception as e:
    #             self.log.error(f"CRASH_TEST error: {e}")
    #         time.sleep(CRASH_DETECTION_PERIOD)
    #
    # def log_measure(self, measure: int, samples: np.ndarray) -> None:
    #     """Log mean, std and min/max of one measure (one row per scan, one column per zone)."""
    #     mean = samples.mean(axis=0)
    #     std = samples.std(axis=0)
    #     detections = [self.crash_car.classify(s) for s in samples]
    #     crash_rate = np.mean([z is not None for z in detections])
    #
    #     zones = " ".join(f"z{i}={m:.3f}+-{s:.3f}" for i, (m, s) in enumerate(zip(mean, std)))
    #     unstable = " UNSTABLE, do not use" if std.max() > MEASURE_MAX_STD else ""
    #     self.log.info(
    #         f"CRASH_TEST #{measure} {zones} | "
    #         f"min={samples.min(axis=0).round(3).tolist()} max={samples.max(axis=0).round(3).tolist()} | "
    #         f"zone={self.crash_car.classify(mean)} crash_scans={crash_rate:.0%}{unstable}"
    #     )

    def main_camera(self) -> None:
        previous = None
        last_log = 0.0
        while self.running:
            try:
                image = np.asarray(self.camera.get_last_image())
                height, width = image.shape[:2]
                if self.camera_zones is None or self.camera_zones.width != width:
                    self.camera_zones = CameraZones(width, height)
                    self.log.info(
                        "CAM_TEST: image %dx%d, columns per zone = %s",
                        width,
                        height,
                        self.camera_zones.zones,
                    )

                result = self.camera_zones.analyse(image)
                gray = image.astype(np.float32).mean(axis=2)
                diff = float(np.abs(gray - previous).mean()) if previous is not None else float("nan")
                previous = gray

                now = time.time()
                if now - last_log >= LOG_PERIOD:
                    last_log = now
                    ratios = " ".join(f"{k}={v:.2f}" for k, v in result["ratios"].items())
                    boundaries = " ".join(f"{k}={v}" for k, v in result["boundaries"].items())
                    colours = " ".join(f"{k}={v:.2f}" for k, v in result["colours"].items())
                    self.log.info(
                        f"CAM_TEST touch[{ratios}] | boundary_row[{boundaries}] | "
                        f"colour[{colours}] | diff={diff:.2f} speed={self.measured_speed():.0f}"
                    )
            except Exception as e:
                self.log.error(f"CAM_TEST error: {e}")
            time.sleep(CRASH_DETECTION_PERIOD)

    def start(self):
        if self.running:
            return
        self.running = True
        threading.Thread(target=self.main, daemon=True).start()

    def kill(self):
        self.running = False