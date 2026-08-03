"""Geometry helpers for stopping in front of an RC car."""

from __future__ import annotations

import math


def calculate_standoff_goal(
    robot_x: float,
    robot_y: float,
    car_x: float,
    car_y: float,
    stop_distance: float,
) -> tuple[float, float, float, float]:
    """Return goal x, y, yaw and current robot-to-car distance."""
    if stop_distance <= 0.0:
        raise ValueError("stop_distance must be positive")
    values = (robot_x, robot_y, car_x, car_y)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("robot and car coordinates must be finite")

    dx = car_x - robot_x
    dy = car_y - robot_y
    distance = math.hypot(dx, dy)
    if distance < 1.0e-6:
        raise ValueError("robot and RC car positions overlap")

    goal_x = car_x - stop_distance * dx / distance
    goal_y = car_y - stop_distance * dy / distance
    goal_yaw = math.atan2(dy, dx)
    return goal_x, goal_y, goal_yaw, distance
