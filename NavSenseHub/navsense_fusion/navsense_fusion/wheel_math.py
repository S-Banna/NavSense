from __future__ import annotations

import math


def integrate_wheel_delta(
    x: float,
    y: float,
    yaw: float,
    left_ticks: int,
    right_ticks: int,
    dt: float,
    metres_per_pulse: float,
    track_width: float,
) -> tuple[float, float, float, float, float]:
    if dt <= 0.0:
        raise ValueError("dt must be positive")
    if metres_per_pulse <= 0.0 or track_width <= 0.0:
        raise ValueError("wheel calibration values must be positive")

    left_distance = left_ticks * metres_per_pulse
    right_distance = right_ticks * metres_per_pulse
    distance = (left_distance + right_distance) * 0.5
    delta_yaw = (right_distance - left_distance) / track_width
    midpoint_yaw = yaw + delta_yaw * 0.5

    x += distance * math.cos(midpoint_yaw)
    y += distance * math.sin(midpoint_yaw)
    yaw = math.atan2(math.sin(yaw + delta_yaw), math.cos(yaw + delta_yaw))
    return x, y, yaw, distance / dt, delta_yaw / dt
