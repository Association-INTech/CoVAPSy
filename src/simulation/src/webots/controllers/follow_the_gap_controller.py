import math
from typing import Tuple
import numpy as np


def farthest_distants(self, lidar_data: np.ndarray) -> Tuple[float, float]:
    # Initialize variables
    lidar_data_mm = [0.0] * 360  # Assuming 360 degrees for the lidar data
    filter_size = 15
    max_value = 0
    max_index = 0
    closest_distance = float("inf")
    average_distance = 0
    valid_distance_count = 0

    # Translate lidar angles to table angles
    for angle in range(len(lidar_data_mm)):
        if 135 < angle < 225:
            lidar_data_mm[angle] = float("nan")
        else:
            lidar_data_mm[angle] = lidar_data[540 + (-angle * 4)]

    # Find the maximum value in the lidar data
    for i in range(-45, 45):
        sum_values = sum(
            lidar_data_mm[n] for n in range(i - filter_size, i + filter_size)
        )
        if sum_values > max_value:
            max_value = sum_values
            max_index = i
    # print("max_value =", max_value, "max_index =", max_index)

    # Calculate the average distance and find the closest object
    for i in range(-45, 45):
        current_distance = lidar_data_mm[i]
        if current_distance != 0:
            average_distance += current_distance
            valid_distance_count += 1
            if current_distance < closest_distance:
                closest_distance = current_distance
    average_distance = (
        average_distance / valid_distance_count if valid_distance_count != 0 else 0
    )

    speed = average_distance * 0.002
    print("speed =", speed)
    speed = 2.0

    # Calculate the steering angle
    if speed >= 0.057:
        try:
            target_angle = (max_index / 180) * math.pi
            val = (1.35 * target_angle) / speed
            print("val =", val)
            steering_angle = (math.atan(val) / math.pi) * 180
        except Exception as e:
            steering_angle = 0.0
            print("error calculating angle:", e)
    else:
        steering_angle = 0.0

    return steering_angle, speed