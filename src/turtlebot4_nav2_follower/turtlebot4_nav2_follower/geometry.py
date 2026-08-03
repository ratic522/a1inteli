"""Pure geometry and filtering helpers for visual Nav2 following."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class CameraModel:
    """Pinhole intrinsics and the image size they describe."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float


@dataclass(frozen=True)
class FollowGoal:
    """A planar stand-off goal facing the observed target."""

    x: float
    y: float
    yaw: float
    target_distance: float


def normalize_angle(angle: float) -> float:
    """Wrap an angle to the range from negative pi to positive pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


def search_direction_toward_target(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    target_x: float,
    target_y: float,
) -> float:
    """Choose positive-left or negative-right rotation toward a lost target."""
    target_yaw = math.atan2(target_y - robot_y, target_x - robot_x)
    relative_bearing = normalize_angle(target_yaw - robot_yaw)
    return 1.0 if relative_bearing >= 0.0 else -1.0


def project_pixel_to_optical_frame(
    pixel_x: float,
    pixel_y: float,
    depth_z: float,
    image_width: int,
    image_height: int,
    camera: CameraModel,
) -> tuple[float, float, float]:
    """
    Back-project an RGB pixel into an optical-frame 3-D point.

    The RGB preview and CameraInfo can have different resolutions. The
    pixel is therefore scaled into the CameraInfo calibration resolution
    before applying the pinhole projection.
    """
    values = (
        pixel_x,
        pixel_y,
        depth_z,
        camera.fx,
        camera.fy,
        camera.cx,
        camera.cy,
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError('Projection values must be finite')
    if depth_z <= 0.0:
        raise ValueError('depth_z must be positive')
    if image_width <= 0 or image_height <= 0:
        raise ValueError('Image dimensions must be positive')
    if camera.width <= 0 or camera.height <= 0:
        raise ValueError('CameraInfo dimensions must be positive')
    if camera.fx <= 0.0 or camera.fy <= 0.0:
        raise ValueError('Camera focal lengths must be positive')

    calibration_x = pixel_x * camera.width / float(image_width)
    calibration_y = pixel_y * camera.height / float(image_height)
    optical_x = (calibration_x - camera.cx) * depth_z / camera.fx
    optical_y = (calibration_y - camera.cy) * depth_z / camera.fy
    return optical_x, optical_y, depth_z


def calculate_follow_goal(
    robot_x: float,
    robot_y: float,
    target_x: float,
    target_y: float,
    stand_off_distance: float,
) -> FollowGoal:
    """Place a goal between the robot and target at a safe stand-off."""
    if stand_off_distance < 0.0:
        raise ValueError('stand_off_distance must be nonnegative')

    delta_x = target_x - robot_x
    delta_y = target_y - robot_y
    distance = math.hypot(delta_x, delta_y)
    if distance <= 1.0e-9:
        return FollowGoal(robot_x, robot_y, 0.0, distance)

    yaw = math.atan2(delta_y, delta_x)
    travel = max(0.0, distance - stand_off_distance)
    return FollowGoal(
        x=robot_x + travel * math.cos(yaw),
        y=robot_y + travel * math.sin(yaw),
        yaw=yaw,
        target_distance=distance,
    )


def goal_needs_update(
    previous: FollowGoal | None,
    current: FollowGoal,
    elapsed_sec: float,
    distance_threshold: float,
    yaw_threshold: float,
    maximum_age_sec: float,
) -> bool:
    """Return whether a moving Nav2 goal should be refreshed."""
    if previous is None:
        return True
    translation = math.hypot(current.x - previous.x, current.y - previous.y)
    rotation = abs(normalize_angle(current.yaw - previous.yaw))
    refresh_translation = distance_threshold * 0.25
    refresh_rotation = yaw_threshold * 0.25
    return (
        translation >= distance_threshold
        or rotation >= yaw_threshold
        or (
            elapsed_sec >= maximum_age_sec
            and (
                translation >= refresh_translation
                or rotation >= refresh_rotation
            )
        )
    )


def plausible_target_jump(
    previous_x: float,
    previous_y: float,
    current_x: float,
    current_y: float,
    elapsed_sec: float,
    maximum_speed: float,
    position_tolerance: float,
) -> bool:
    """Reject map-coordinate jumps that a real RC car cannot explain."""
    elapsed = max(0.0, elapsed_sec)
    allowed = position_tolerance + maximum_speed * elapsed
    distance = math.hypot(current_x - previous_x, current_y - previous_y)
    return distance <= allowed


def smooth_point(
    previous: tuple[float, float, float] | None,
    current: tuple[float, float, float],
    alpha: float,
) -> tuple[float, float, float]:
    """Apply an exponential moving average to a 3-D point."""
    if not 0.0 < alpha <= 1.0:
        raise ValueError('alpha must be in the range (0, 1]')
    if previous is None:
        return current
    return tuple(
        alpha * new_value + (1.0 - alpha) * old_value
        for old_value, new_value in zip(previous, current)
    )
