"""Tests for Nav2 following geometry."""

import math

import pytest

from turtlebot4_move.nav_following import (
    goal_changed,
    observation_to_map,
    search_step_yaw,
)


def test_center_observation_projects_forward() -> None:
    point = observation_to_map(1.0, 2.0, 0.0, 0.0, 3.0, math.radians(69))
    assert point == pytest.approx((4.0, 2.0))


def test_right_image_observation_projects_to_robot_right() -> None:
    point = observation_to_map(0.0, 0.0, 0.0, 0.5, 2.0, math.radians(90))
    assert point[0] == pytest.approx(2.0)
    assert point[1] == pytest.approx(-1.0)


def test_projection_respects_robot_yaw() -> None:
    point = observation_to_map(
        0.0, 0.0, math.pi / 2.0, 0.0, 2.0, math.radians(69)
    )
    assert point == pytest.approx((0.0, 2.0), abs=1.0e-8)


def test_goal_change_threshold() -> None:
    assert goal_changed(None, (1.0, 1.0), 0.2)
    assert not goal_changed((1.0, 1.0), (1.1, 1.1), 0.2)
    assert goal_changed((1.0, 1.0), (1.2, 1.0), 0.2)


def test_search_step_turns_toward_last_image_direction() -> None:
    step = math.radians(45.0)
    assert search_step_yaw(-0.5, step) == pytest.approx(step)
    assert search_step_yaw(0.5, step) == pytest.approx(-step)
    assert search_step_yaw(0.0, step) == pytest.approx(step)
