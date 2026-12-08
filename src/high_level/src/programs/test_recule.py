from programs import Program
import numpy as np
import logging
import threading
import time

from high_level.autotech_constant import FOV_DEG
from high_level.autotech_back_constant import (
    LIDAR_N_RAYS,
    CRASH_DETECTION_PERIOD,
    CRASH_CONSECUTIVE_DETECTIONS,
    LIMIT_CRASH_RATIO_ZONE0,
    LIMIT_CRASH_RATIO_ZONE1,
    LIMIT_CRASH_RATIO_ZONE2,
    LIMIT_CRASH_RATIO_ZONE3,
    LIMIT_CRASH_RATIO_ZONE4,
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
from programs.car import Crashcar

LOG_PERIOD = 0.2
LIMITS = (
    LIMIT_CRASH_RATIO_ZONE0,
    LIMIT_CRASH_RATIO_ZONE1,
    LIMIT_CRASH_RATIO_ZONE2,
    LIMIT_CRASH_RATIO_ZONE3,
    LIMIT_CRASH_RATIO_ZONE4,
)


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

    @property
    def target_speed(self) -> float:
        return 0.0

    @property
    def direction(self) -> float:
        return 0.0

    @property
    def lidar(self):
        return self.server.lidar

    @property
    def camera(self):
        return self.server.camera

    def measured_speed(self) -> float:
        arduino = self.server.arduino_I2C
        return float(arduino.current_speed) if arduino is not None else float("nan")

    def wait_sensors(self) -> bool:
        warned = False
        while self.running and self.camera is None:
            if not warned:
                self.log.warning("CRASH_TEST: camera not ready, start Initialization first")
                warned = True
            time.sleep(0.1)
        deadline = time.time() + CALIBRATION_LIDAR_WAIT
        while self.running and self.lidar is None and time.time() < deadline:
            time.sleep(0.1)
        return self.lidar is not None

    def main(self) -> None:
        has_lidar = self.wait_sensors()
        if not self.running:
            return
        if has_lidar:
            self.log.info("CRASH_TEST: Lidar found, Lidar calibration")
            self.main_lidar()
        else:
            self.log.info("CRASH_TEST: no Lidar, camera calibration")
            self.main_camera()

    def main_lidar(self) -> None:
        self.crash_car = Crashcar(LIDAR_N_RAYS, np.deg2rad(FOV_DEG), self.server)
        self.log.info(
            "CRASH_TEST: car stopped, rays per zone = %s",
            self.crash_car._rays_per_zone.astype(int).tolist(),
        )

        consecutive = 0
        last_log = 0.0
        while self.running:
            try:
                lidar_m = np.asarray(self.lidar.r_distance, dtype=np.float32) / 1000
                detected, zone = self.crash_car.detect(lidar_m)
                consecutive = consecutive + 1 if detected else 0
                crashed = consecutive >= CRASH_CONSECUTIVE_DETECTIONS

                now = time.time()
                if now - last_log >= LOG_PERIOD:
                    last_log = now
                    zones = " ".join(
                        f"z{i}={r:.2f}{'*' if r > lim else ' '}"
                        for i, (r, lim) in enumerate(zip(self.crash_car.last_ratios, LIMITS))
                    )
                    self.log.info(
                        f"CRASH_TEST {zones} | detected={detected} zone={zone} "
                        f"consecutive={consecutive} crashed={crashed}"
                    )
            except Exception as e:
                self.log.error(f"CRASH_TEST error: {e}")
            time.sleep(CRASH_DETECTION_PERIOD)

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
