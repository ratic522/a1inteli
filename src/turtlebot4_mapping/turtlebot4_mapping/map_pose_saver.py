"""Save the robot pose in the map frame for later AMCL initialization."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class MapPoseSaver(Node):
    """Wait for a stable map pose and save it beside the occupancy map."""

    def __init__(self) -> None:
        super().__init__('map_pose_saver')
        self.declare_parameter('output_file', '')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('timeout_sec', 30.0)
        self.declare_parameter('stable_duration_sec', 1.0)
        self.declare_parameter('position_tolerance_m', 0.02)
        self.declare_parameter('yaw_tolerance_deg', 2.0)

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

    @staticmethod
    def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
        sin_yaw = 2.0 * (w * z + x * y)
        cos_yaw = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(sin_yaw, cos_yaw)

    @staticmethod
    def _angle_difference(first: float, second: float) -> float:
        return math.atan2(
            math.sin(first - second),
            math.cos(first - second),
        )

    def _current_pose(self) -> tuple[float, float, float]:
        map_frame = str(self.get_parameter('map_frame').value)
        robot_frame = str(self.get_parameter('robot_frame').value)
        transform = self.tf_buffer.lookup_transform(
            map_frame,
            robot_frame,
            Time(),
            timeout=Duration(seconds=0.2),
        )
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = self._yaw_from_quaternion(
            rotation.x,
            rotation.y,
            rotation.z,
            rotation.w,
        )
        return translation.x, translation.y, yaw

    def _write_pose(self, pose: tuple[float, float, float]) -> None:
        output_file = Path(str(self.get_parameter('output_file').value))
        if not output_file.name:
            raise RuntimeError('output_file parameter is empty')

        output_file.parent.mkdir(parents=True, exist_ok=True)
        x, y, yaw = pose
        data = {
            'frame_id': str(self.get_parameter('map_frame').value),
            'robot_frame': str(self.get_parameter('robot_frame').value),
            'x': x,
            'y': y,
            'yaw': yaw,
            'yaw_deg': math.degrees(yaw),
        }
        temporary_file = output_file.with_suffix(output_file.suffix + '.tmp')
        with temporary_file.open('w', encoding='utf-8') as stream:
            json.dump(data, stream, indent=2)
            stream.write('\n')
        os.replace(temporary_file, output_file)
        self.get_logger().info(
            'Saved navigation start pose: '
            f'x={x:.3f}, y={y:.3f}, yaw={math.degrees(yaw):.1f} deg '
            f'-> {output_file}'
        )

    def save_when_stable(self) -> None:
        """Save after the robot pose remains within tolerance for a moment."""
        timeout = float(self.get_parameter('timeout_sec').value)
        stable_duration = float(
            self.get_parameter('stable_duration_sec').value
        )
        position_tolerance = float(
            self.get_parameter('position_tolerance_m').value
        )
        yaw_tolerance = math.radians(
            float(self.get_parameter('yaw_tolerance_deg').value)
        )
        deadline = time.monotonic() + timeout
        stable_since: float | None = None
        anchor: tuple[float, float, float] | None = None
        latest: tuple[float, float, float] | None = None

        self.get_logger().info(
            'Waiting for a stable map -> base_link transform...'
        )
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                latest = self._current_pose()
            except TransformException:
                continue

            now = time.monotonic()
            if anchor is None:
                anchor = latest
                stable_since = now
                continue

            distance = math.hypot(latest[0] - anchor[0], latest[1] - anchor[1])
            yaw_change = abs(self._angle_difference(latest[2], anchor[2]))
            if distance > position_tolerance or yaw_change > yaw_tolerance:
                anchor = latest
                stable_since = now
                continue

            if stable_since is not None and now - stable_since >= stable_duration:
                self._write_pose(latest)
                return

        raise RuntimeError(
            'Could not get a stable map -> base_link pose; stop the robot and '
            'confirm that SLAM is running'
        )


def main() -> None:
    """Run the one-shot map pose saver."""
    rclpy.init()
    node = MapPoseSaver()
    exit_code = 0
    try:
        node.save_when_stable()
    except (KeyboardInterrupt, RuntimeError) as error:
        if str(error):
            node.get_logger().error(str(error))
        exit_code = 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == '__main__':
    main()
