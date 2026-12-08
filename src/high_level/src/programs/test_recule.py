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
)
from programs.car import Crashcar

LOG_PERIOD = 0.2  # s
LIMITS = (
    LIMIT_CRASH_RATIO_ZONE0,
    LIMIT_CRASH_RATIO_ZONE1,
    LIMIT_CRASH_RATIO_ZONE2,
    LIMIT_CRASH_RATIO_ZONE3,
    LIMIT_CRASH_RATIO_ZONE4,
)


class Test_recule(Program):
    """Calibration of the crash zones: the car never moves (speed and direction always 0),
    the ratio of each of the 5 crash zones is logged.

    On the car:  journalctl -u autotech_init -f | grep CRASH_TEST
    A '*' after a ratio means it is above the threshold of its zone in autotech_back_constant.py.
    """

    def __init__(self, server):
        super().__init__()
        self.log = logging.getLogger(__name__)
        self.server = server
        self.controls_car = True
        self.running = False
        self.crash_car = None

    @property
    def target_speed(self) -> float:
        return 0.0 

    @property
    def direction(self) -> float:
        return 0.0

    @property
    def lidar(self):
        return self.server.lidar

    def main(self) -> None:
        # attendre que le lidar soit prêt
        warned = False
        while self.running and self.lidar is None:
            if not warned:
                self.log.warning("CRASH_TEST: Lidar not ready, start Initialization first")
                warned = True
            time.sleep(0.1)
        if not self.running:
            return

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

    def start(self):
        if self.running:
            return
        self.running = True
        threading.Thread(target=self.main, daemon=True).start()

    def kill(self):
        self.running = False