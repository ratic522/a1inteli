"""Tests for the pure follower control calculations."""

import math

from turtlebot4_move.control import (
    FollowerTuning,
    calculate_command,
    compensate_horizontal_error,
)


TUNING = FollowerTuning(
    target_distance_m=0.8,
    distance_deadband_m=0.1,
    center_deadband=0.08,
    turn_only_threshold=0.25,
    linear_kp=0.4,
    angular_kp=0.8,
    maximum_linear_speed=0.15,
    maximum_angular_speed=0.4,
)


def test_centered_distant_target_moves_forward() -> None:
    linear_x, angular_z = calculate_command(0.0, 2.0, TUNING)
    assert linear_x == 0.15
    assert angular_z == 0.0


def test_off_center_target_turns_without_forward_motion() -> None:
    linear_x, angular_z = calculate_command(0.5, 2.0, TUNING)
    assert linear_x == 0.0
    assert angular_z < 0.0


def test_close_target_stops_forward_motion() -> None:
    linear_x, angular_z = calculate_command(0.0, 0.85, TUNING)
    assert linear_x == 0.0
    assert angular_z == 0.0


def test_odometry_compensates_rotation_during_inference() -> None:
    field_of_view = math.radians(69.0)
    visual_error = 0.4
    required_yaw_change = -math.atan(
        visual_error * math.tan(field_of_view * 0.5)
    )
    corrected = compensate_horizontal_error(
        visual_error,
        0.0,
        required_yaw_change,
        field_of_view,
    )
    assert abs(corrected) < 1.0e-9


def test_odometry_detects_rotation_overshoot() -> None:
    field_of_view = math.radians(69.0)
    visual_error = 0.4
    required_yaw_change = -math.atan(
        visual_error * math.tan(field_of_view * 0.5)
    )
    corrected = compensate_horizontal_error(
        visual_error,
        0.0,
        required_yaw_change * 1.5,
        field_of_view,
    )
    assert corrected < 0.0
