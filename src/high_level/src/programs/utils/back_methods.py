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


def too_close(lidar_mm, dir):
    R = 0.83
    lidar_m = np.asarray(lidar_mm, dtype=np.float32) / 1000.0

    if lidar_m.size == 0:
        return True

    length = len(lidar_m)
    straight = np.average(
        lidar_m[length // 2 - 10 : length // 2 + 10]
    )  # take the average of 20 points around the middle to reduce noise

    zone = lidar_m[length // 2 :] if dir else lidar_m[: length // 2]

    # We keep only valid distances (greater than 0 and finite) for the nearest calculation to avoid issues with invalid lidar readings. If there are no valid readings, we consider it as too close to be safe.
    valid_zone = zone[np.isfinite(zone) & (zone > 0)]

    if valid_zone.size == 0:
        return True

    nearest = np.average(
        np.sort(valid_zone)[:10]
    )  # take the average of the 10 nearest points to reduce noise

    # straight can also be invalid, we consider it as too close in that case to be safe
    if not np.isfinite(straight) or straight <= 0:
        return True

    cos = nearest / straight

    # we never know
    if not np.isfinite(cos):
        return True

    # we also never know
    cos = np.clip(cos, -1.0, 1.0)

    theta = np.arccos(cos)
    L = R * (1 - np.sin(theta))
    return nearest < L

def _zone_penetration_score(car, current_mm, ref_mm, start, end):
    current_zone = np.asarray(current_mm[start:end], dtype=np.float32)
    ref_zone = np.asarray(ref_mm[start:end], dtype=np.float32)

    valid = (
        np.isfinite(current_zone)
        & np.isfinite(ref_zone)
        & (current_zone > 0)
        & (ref_zone > 0)
    )

    if not np.any(valid):
        return 0.0, 0, 0.0

    current_zone = current_zone[valid]
    ref_zone = ref_zone[valid]

    # même logique que CrashCar
    penetration = (ref_zone + car.server.crash_car.deadzone) - current_zone
    penetration = penetration[penetration > 0]

    if penetration.size == 0:
        return 0.0, 0, 0.0

    penetration_count = penetration.size
    penetration_sum = float(np.sum(penetration))
    penetration_max = float(np.max(penetration))

    # score simple et robuste
    score = penetration_sum

    return score, penetration_count, penetration_max

def update_worst_zone(car, lidar_mm, ref):
    # UPDATE BACK METHOD, THIS ONLY WORKS WITH LIDAR ATM
    zone_bounds = [
        Border_zone.ZONE1,
        Border_zone.ZONE2,
        Border_zone.ZONE3,
        Border_zone.ZONE4,
    ]
    zone_scores = []
    zone_counts = []
    zone_max_pen = []

    for start, end in zone_bounds:
        score, count, max_pen = _zone_penetration_score(
            car, lidar_mm, ref, start, end
        )
        zone_scores.append(score)
        zone_counts.append(count)
        zone_max_pen.append(max_pen)

    car.log.debug(
        f"Back zone scores={zone_scores}, counts={zone_counts}, max_pen={zone_max_pen}"
    )

    return int(np.argmax(zone_scores))

def back(car, lidar_m, cam) -> tuple[int, int, int]:
    # sécurité arrière
    # if self.tof.distance < 9:
    #     self.log.info("Obstacle detected by ToF")
    #     self.state = 0
    #     return 0, 0

    # conversion en mm pour matcher reference_lidar
    id_worst_zone = car.id_worst_zone
    # On garde la logique de direction, mais basée sur la vraie zone "dangereuse"
    if id_worst_zone == 0:
        # obstacle surtout dans ZONE1
        angle, speed = 0, MAX_ANGLE, 2000

    if id_worst_zone == 3:
        # obstacle surtout dans ZONE4
        angle, speed = 0, MIN_ANGLE, 2000

    if id_worst_zone == 1:
        # zone intermédiaire gauche/droite selon ta convention caméra
        dir = sum(cam[: len(cam) // 2]) > 0
        if not too_close(lidar_m, dir):
            angle, speed = 0, 0, 0
        if dir:
            angle, speed = 0, MAX_ANGLE, BACKWARD_IA_SPEED
        else:
            angle, speed = 0, MIN_ANGLE, BACKWARD_IA_SPEED

    if id_worst_zone == 2:
        dir = sum(cam[len(cam) // 2 :]) > 0
        if not too_close(lidar_m, dir):
            angle, speed = 0, 0, 0
        if dir:
            angle, speed = 0, MAX_ANGLE, BACKWARD_IA_SPEED
        else:
            angle, speed = 0, MIN_ANGLE, BACKWARD_IA_SPEED
    return angle, speed

# TODO : implement an actual back function that only relies on camera and not LiDAR
# the helper calls stop when it should not be able to, that needs a future change
def back_camera(car):
    if car.tof is None or car.tof.distance <= 20:
        car.log.warning("Reverse skipped: rear ToF unavailable or obstacle too close")
        return 0, 0, 0

    car.log.info("Backing up briefly; camera policy will choose the next action")
    return 0, 0, 0

    # S = sum(cam)

    # dir = S > 0
    # self.car.log.info("je suis en arriere")
    # if dir:
    #     # turn to the right
    #     if too_close(lidar_m, dir):
    #         return MAX_ANGLE, BACKWARD_IA_SPEED
    #     else:
    #         self.car.state = 0
    #         return (
    #             MAX_ANGLE,
    #             BACKWARD_IA_SPEED,
    #         )  # the ai takes distances in meters not in mm
    # else:
    #     if too_close(lidar_m, dir):
    #         return MIN_ANGLE, BACKWARD_IA_SPEED
    #     else:
    #         self.car.state = 0
    #         return MIN_ANGLE, BACKWARD_IA_SPEED

    
    
    


    