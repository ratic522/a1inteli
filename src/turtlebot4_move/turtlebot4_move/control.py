"""Pure control calculations for RC-car visual following."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class FollowerTuning:
    """Tunable gains and limits for the follower controller."""

    target_distance_m: float
    distance_deadband_m: float
    center_deadband: float
    turn_only_threshold: float
    linear_kp: float
    angular_kp: float
    maximum_linear_speed: float
    maximum_angular_speed: float


def clamp(value: float, lower: float, upper: float) -> float:
    """Clamp a number to an inclusive range."""
    return max(lower, min(upper, value))


def normalize_angle(angle: float) -> float:
    """Wrap an angle to the range from negative pi to positive pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


def compensate_horizontal_error(
    horizontal_error: float,
    reference_yaw: float,
    current_yaw: float,
    horizontal_fov_rad: float,
) -> float:
    """Compensate a delayed pixel error using rotation since image capture."""
    tangent_half_fov = math.tan(horizontal_fov_rad * 0.5)
    visual_bearing = -math.atan(horizontal_error * tangent_half_fov)
    yaw_change = normalize_angle(current_yaw - reference_yaw)
    current_bearing = normalize_angle(visual_bearing - yaw_change)
    corrected_error = -math.tan(current_bearing) / tangent_half_fov
    return clamp(corrected_error, -1.5, 1.5)


def calculate_command(
    horizontal_error: float,
    distance_m: float,
    tuning: FollowerTuning,
) -> tuple[float, float]:
    """Return linear-x and angular-z commands for a visible target."""
    absolute_error = abs(horizontal_error)

    angular_z = clamp(
        -tuning.angular_kp * horizontal_error,
        -tuning.maximum_angular_speed,
        tuning.maximum_angular_speed,
    )
    if absolute_error <= tuning.center_deadband:
        angular_z = 0.0

    distance_error = distance_m - tuning.target_distance_m
    if distance_error <= tuning.distance_deadband_m:
        return 0.0, angular_z
    if absolute_error >= tuning.turn_only_threshold:
        return 0.0, angular_z

    alignment_scale = 1.0 - absolute_error / tuning.turn_only_threshold
    linear_x = clamp(
        tuning.linear_kp * distance_error * alignment_scale,
        0.0,
        tuning.maximum_linear_speed,
    )
    return linear_x, angular_z
