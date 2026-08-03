import math

import pytest

from rc_car_perception.standoff import calculate_standoff_goal


def test_standoff_goal_is_between_robot_and_car_and_faces_car():
    goal_x, goal_y, yaw, distance = calculate_standoff_goal(
        robot_x=0.0,
        robot_y=0.0,
        car_x=3.0,
        car_y=4.0,
        stop_distance=1.0,
    )

    assert distance == pytest.approx(5.0)
    assert goal_x == pytest.approx(2.4)
    assert goal_y == pytest.approx(3.2)
    assert math.hypot(3.0 - goal_x, 4.0 - goal_y) == pytest.approx(1.0)
    assert yaw == pytest.approx(math.atan2(4.0, 3.0))


def test_standoff_goal_moves_away_if_robot_is_too_close():
    goal_x, goal_y, yaw, _ = calculate_standoff_goal(
        robot_x=0.5,
        robot_y=0.0,
        car_x=1.0,
        car_y=0.0,
        stop_distance=0.8,
    )

    assert goal_x == pytest.approx(0.2)
    assert goal_y == pytest.approx(0.0)
    assert yaw == pytest.approx(0.0)


def test_standoff_goal_rejects_overlapping_positions():
    with pytest.raises(ValueError, match="overlap"):
        calculate_standoff_goal(1.0, 2.0, 1.0, 2.0, 0.8)
