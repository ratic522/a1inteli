"""Reset TurtleBot 4 odometry before starting a new SLAM map."""

from __future__ import annotations

import math
import time

from irobot_create_msgs.srv import ResetPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class MappingInitializer(Node):
    """Wait until stationary, reset odometry, and verify the zero pose."""

    def __init__(self) -> None:
        super().__init__('mapping_initializer')
        self.declare_parameter('reset_odom', True)
        self.declare_parameter('service_timeout_sec', 30.0)
        self.declare_parameter('stationary_timeout_sec', 60.0)
        self.declare_parameter('stable_duration_sec', 1.0)
        self.declare_parameter('linear_speed_tolerance', 0.02)
        self.declare_parameter('angular_speed_tolerance', 0.03)
        self.declare_parameter('verification_timeout_sec', 5.0)

        self.latest_odometry: Odometry | None = None
        self.odometry_count = 0
        self.create_subscription(
            Odometry,
            'odom',
            self._odometry_callback,
            qos_profile_sensor_data,
        )
        self.reset_pose_client = self.create_client(ResetPose, 'reset_pose')

    def _odometry_callback(self, message: Odometry) -> None:
        self.latest_odometry = message
        self.odometry_count += 1

    @staticmethod
    def _yaw(message: Odometry) -> float:
        orientation = message.pose.pose.orientation
        sin_yaw = 2.0 * (
            orientation.w * orientation.z
            + orientation.x * orientation.y
        )
        cos_yaw = 1.0 - 2.0 * (
            orientation.y * orientation.y
            + orientation.z * orientation.z
        )
        return math.atan2(sin_yaw, cos_yaw)

    def _is_stationary(self) -> bool:
        if self.latest_odometry is None:
            return False
        twist = self.latest_odometry.twist.twist
        linear_speed = math.hypot(twist.linear.x, twist.linear.y)
        angular_speed = abs(twist.angular.z)
        linear_tolerance = float(
            self.get_parameter('linear_speed_tolerance').value
        )
        angular_tolerance = float(
            self.get_parameter('angular_speed_tolerance').value
        )
        return (
            linear_speed <= linear_tolerance
            and angular_speed <= angular_tolerance
        )

    def _wait_until_stationary(self) -> None:
        timeout = float(self.get_parameter('stationary_timeout_sec').value)
        stable_duration = float(
            self.get_parameter('stable_duration_sec').value
        )
        deadline = time.monotonic() + timeout
        stable_since: float | None = None
        self.get_logger().info(
            'Waiting for the robot to remain stationary before odom reset...'
        )
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if not self._is_stationary():
                stable_since = None
                continue
            if stable_since is None:
                stable_since = time.monotonic()
            elif time.monotonic() - stable_since >= stable_duration:
                return
        raise RuntimeError(
            'Robot did not become stationary or /odom was not received'
        )

    def _call_reset_pose(self) -> int:
        timeout = float(self.get_parameter('service_timeout_sec').value)
        self.get_logger().info('Waiting for /reset_pose service...')
        if not self.reset_pose_client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('reset_pose service is unavailable')

        request = ResetPose.Request()
        request.pose.position.x = 0.0
        request.pose.position.y = 0.0
        request.pose.position.z = 0.0
        request.pose.orientation.x = 0.0
        request.pose.orientation.y = 0.0
        request.pose.orientation.z = 0.0
        request.pose.orientation.w = 1.0
        odometry_count_before_reset = self.odometry_count
        future = self.reset_pose_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done():
            raise RuntimeError('reset_pose service call failed')
        try:
            response = future.result()
        except Exception as error:
            raise RuntimeError(
                f'reset_pose service call failed: {error}'
            ) from error
        if response is None:
            raise RuntimeError('reset_pose service returned no response')
        return odometry_count_before_reset

    def _wait_for_zero_pose(self, previous_count: int) -> None:
        timeout = float(
            self.get_parameter('verification_timeout_sec').value
        )
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.odometry_count <= previous_count:
                continue
            if self.latest_odometry is None:
                continue
            position = self.latest_odometry.pose.pose.position
            yaw = self._yaw(self.latest_odometry)
            if math.hypot(position.x, position.y) <= 0.05 and abs(yaw) <= 0.05:
                self.get_logger().info(
                    'Odometry reset verified: x=0, y=0, yaw=0 deg.'
                )
                return
        raise RuntimeError('Odometry did not report the reset zero pose')

    def run(self) -> None:
        """Perform the optional, verified odometry reset."""
        if not bool(self.get_parameter('reset_odom').value):
            self.get_logger().warning(
                'Odometry reset disabled; starting SLAM with the current odom.'
            )
            return
        self._wait_until_stationary()
        previous_count = self._call_reset_pose()
        self._wait_for_zero_pose(previous_count)


def main() -> None:
    """Run the mapping startup gate."""
    rclpy.init()
    node = MappingInitializer()
    try:
        while rclpy.ok():
            try:
                node.run()
                break
            except RuntimeError as error:
                node.get_logger().error(f'{error}; retrying in 1 second')
                end_time = time.monotonic() + 1.0
                while rclpy.ok() and time.monotonic() < end_time:
                    rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
