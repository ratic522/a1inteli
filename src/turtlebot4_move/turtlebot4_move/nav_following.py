"""Pure geometry and replanning helpers for Nav2 visual following."""

from __future__ import annotations

import math


def observation_to_map(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    horizontal_error: float,
    forward_depth_m: float,
    horizontal_fov_rad: float,
    camera_yaw_offset_rad: float = 0.0,
) -> tuple[float, float]:
    """Project a depth observation into map coordinates.

    ``horizontal_error`` is -1 at the left image edge and +1 at the right.
    The depth produced by the OAK-D node is treated as forward optical depth.
    """
    if forward_depth_m <= 0.0:
        raise ValueError("forward_depth_m must be positive")
    if not 0.0 < horizontal_fov_rad < math.pi:
        raise ValueError("horizontal_fov_rad must be between zero and pi")
    values = (robot_x, robot_y, robot_yaw, horizontal_error)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("observation values must be finite")

    bearing = -math.atan(
        horizontal_error * math.tan(horizontal_fov_rad * 0.5)
    )
    bearing += camera_yaw_offset_rad
    planar_range = forward_depth_m / max(math.cos(bearing), 1.0e-6)
    map_bearing = robot_yaw + bearing
    return (
        robot_x + planar_range * math.cos(map_bearing),
        robot_y + planar_range * math.sin(map_bearing),
    )


def goal_changed(
    previous: tuple[float, float] | None,
    current: tuple[float, float],
    minimum_distance_m: float,
) -> bool:
    """Return whether a goal moved far enough to justify replanning."""
    if minimum_distance_m < 0.0:
        raise ValueError("minimum_distance_m must be nonnegative")
    if previous is None:
        return True
    distance = math.hypot(
        current[0] - previous[0], current[1] - previous[1]
    )
    return distance + 1.0e-9 >= minimum_distance_m


def search_step_yaw(horizontal_error: float, step_angle_rad: float) -> float:
    """Return a search step toward the target's last image direction."""
    if not math.isfinite(horizontal_error):
        raise ValueError("horizontal_error must be finite")
    if not 0.0 < step_angle_rad <= math.pi:
        raise ValueError("step_angle_rad must be in the range (0, pi]")
    # Positive image error is camera-right; ROS positive yaw turns left.
    return -step_angle_rad if horizontal_error > 0.0 else step_angle_rad
