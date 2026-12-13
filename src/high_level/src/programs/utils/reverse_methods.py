import numpy as np

# Import constants from HL.Autotech_constant to share them between files and ease of use
from high_level.autotech_constant import (
    BACKWARD_IA_SPEED,
    MAX_ANGLE,
    MIN_ANGLE,
)


class Border_zone:
    ZONE1 = [750, 1080]
    ZONE2 = [540, 749]
    ZONE3 = [330, 540]
    ZONE4 = [0, 330]

class ReverseMethods:
    def __init__(self, server):
        self.server = server

    # OLD REVERSE METHOD, NOT USED ANYMORE
    """ def turn_around(self) -> None:
        self.car.log.info("Turning around")

        self.car.target_speed = 0
        self.car.direction = MAX_ANGLE
        self.car.target_speed = -2  # blocing call
        time.sleep(1.8)  # Wait for the car to turn around
        if self.car.server.camera_red_or_green.is_reverse:
            self.car.turn_around() """
    def reverse_car(self) -> tuple[int, int, int]:
        zone_gauche = self.server.lidar.r_distance[Border_zone.ZONE1[0] : Border_zone.ZONE1[1]]
        zone_gauche_valid = zone_gauche[np.isfinite(zone_gauche) & (zone_gauche > 0)]
        zone_droite = self.server.lidar.r_distance[Border_zone.ZONE3[0] : Border_zone.ZONE3[1]]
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

        target_speed = BACKWARD_IA_SPEED
        direction = direction_1
        self.log.info(
            "reversing for 1.5 seconds or until an obstacle is detected behind the car"
        )
        self.car.target_speed = 1000
        self.car.direction = direction_2
        t = time.time()
        straight_mm = np.average(
            self.car.lidar.r_distance[
                len(self.car.lidar.r_distance) // 2 - 10 : len(self.car.lidar.r_distance) // 2
                + 10
            ]
        )
        while (
            time.time() - t < 1
            and straight_mm > 50
            and not self.car.server.camera_red_or_green.is_not_reverse
        ):  # reverse for a maximum of 1.5 seconds or until an obstacle is detected behind the car
            straight_mm = np.average(
                self.car.lidar.r_distance[
                    len(self.car.lidar.r_distance) // 2 - 10 : len(self.car.lidar.r_distance)
                    // 2
                    + 10
                ]
            )  # take the average of 20 points around the middle to reduce noise
        self.car.log.info("Stopped moving forward after 1 second")

    def reverse_camera(self) -> None:
        self.car.log.info("Starting camera-guided U-turn")
        self.car.direction = MAX_ANGLE
        self.car.target_speed = 500  # mm/s
