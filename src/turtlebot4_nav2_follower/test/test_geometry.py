"""Tests for projection, filtering, and moving-goal calculations."""

import math

import pytest

from turtlebot4_nav2_follower.geometry import (
    CameraModel,
    calculate_follow_goal,
    goal_needs_update,
    plausible_target_jump,
    project_pixel_to_optical_frame,
    search_direction_toward_target,
    smooth_point,
)


CAMERA = CameraModel(
    width=640,
    height=480,
    fx=400.0,
    fy=400.0,
    cx=320.0,
    cy=240.0,
)


def test_center_pixel_projects_to_optical_axis() -> None:
    point = project_pixel_to_optical_frame(
        160.0,
        120.0,
        2.0,
        320,
        240,
        CAMERA,
    )
    assert point == pytest.approx((0.0, 0.0, 2.0))


def test_projection_scales_preview_into_calibration_resolution() -> None:
    point = project_pixel_to_optical_frame(
        240.0,
        120.0,
        2.0,
        320,
        240,
        CAMERA,
    )
    assert point == pytest.approx((0.8, 0.0, 2.0))


def test_follow_goal_keeps_requested_stand_off() -> None:
    goal = calculate_follow_goal(0.0, 0.0, 3.0, 4.0, 1.0)
    assert goal.x == pytest.approx(2.4)
    assert goal.y == pytest.approx(3.2)
    assert goal.yaw == pytest.approx(math.atan2(4.0, 3.0))
    assert math.hypot(3.0 - goal.x, 4.0 - goal.y) == pytest.approx(1.0)


def test_close_target_does_not_create_reverse_goal() -> None:
    goal = calculate_follow_goal(2.0, -1.0, 2.2, -1.0, 0.8)
    assert goal.x == pytest.approx(2.0)
    assert goal.y == pytest.approx(-1.0)
    assert goal.target_distance == pytest.approx(0.2)


def test_goal_update_uses_translation_rotation_and_age() -> None:
    previous = calculate_follow_goal(0.0, 0.0, 2.0, 0.0, 0.8)
    unchanged = calculate_follow_goal(0.0, 0.0, 2.0, 0.0, 0.8)
    assert not goal_needs_update(
        previous,
        unchanged,
        elapsed_sec=1.0,
        distance_threshold=0.25,
        yaw_threshold=math.radians(15.0),
        maximum_age_sec=1.0,
    )
    slow_change = calculate_follow_goal(0.0, 0.0, 2.1, 0.0, 0.8)
    assert goal_needs_update(
        previous,
        slow_change,
        elapsed_sec=1.0,
        distance_threshold=0.25,
        yaw_threshold=math.radians(15.0),
        maximum_age_sec=1.0,
    )


def test_jump_filter_allows_motion_over_time_but_rejects_outlier() -> None:
    assert plausible_target_jump(0.0, 0.0, 0.5, 0.0, 0.1, 3.0, 0.35)
    assert not plausible_target_jump(
        0.0,
        0.0,
        2.0,
        0.0,
        0.1,
        3.0,
        0.35,
    )


def test_smooth_point_applies_exponential_average() -> None:
    filtered = smooth_point((0.0, 0.0, 1.0), (2.0, 4.0, 3.0), 0.5)
    assert filtered == pytest.approx((1.0, 2.0, 2.0))


def test_search_starts_toward_last_seen_side() -> None:
    assert search_direction_toward_target(0.0, 0.0, 0.0, 1.0, 1.0) == 1.0
    assert search_direction_toward_target(0.0, 0.0, 0.0, 1.0, -1.0) == -1.0
