"""Detect an RC car and follow it with conservative velocity commands."""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rc_car_perception.detector import V2Yolo11CarDepth
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan

from .control import (
    FollowerTuning,
    calculate_command,
    compensate_horizontal_error,
)


@dataclass(frozen=True)
class TargetObservation:
    """Most recent usable RC-car observation."""

    horizontal_error: float
    distance_m: float
    received_at: float
    reference_yaw: float | None


@dataclass(frozen=True)
class OdometrySample:
    """Yaw sample indexed by both ROS time and local receive time."""

    ros_time: float
    yaw: float


class RcCarFollower(V2Yolo11CarDepth):
    """Add closed-loop velocity control to the existing perception node."""

    def __init__(self, model_path: Path) -> None:
        super().__init__(
            alignment_method="coordinate_scale",
            default_model_path=model_path,
        )

        self.declare_parameter("enable_motion", False)
        self.declare_parameter("enable_linear_motion", False)
        self.declare_parameter("cmd_vel_topic", "/robot1/cmd_vel")
        self.declare_parameter("scan_topic", "/robot1/scan")
        self.declare_parameter("odometry_topic", "/robot1/odom")
        self.declare_parameter("control_rate_hz", 10.0)
        self.declare_parameter("target_timeout_sec", 0.60)
        self.declare_parameter("scan_timeout_sec", 0.75)
        self.declare_parameter("odometry_timeout_sec", 0.50)
        self.declare_parameter("require_scan", True)
        self.declare_parameter("require_odometry", True)
        self.declare_parameter("image_odometry_max_delta_sec", 0.20)
        self.declare_parameter("camera_horizontal_fov_deg", 69.0)
        self.declare_parameter("front_scan_half_angle_deg", 20.0)
        self.declare_parameter("obstacle_stop_distance_m", 0.45)
        self.declare_parameter("target_distance_m", 0.80)
        self.declare_parameter("distance_deadband_m", 0.10)
        self.declare_parameter("center_deadband", 0.10)
        self.declare_parameter("turn_only_threshold", 0.25)
        self.declare_parameter("linear_kp", 0.40)
        self.declare_parameter("angular_kp", 0.50)
        self.declare_parameter("maximum_linear_speed", 0.15)
        self.declare_parameter("maximum_angular_speed", 0.25)

        self.target_timeout_sec = self._positive_parameter("target_timeout_sec")
        self.scan_timeout_sec = self._positive_parameter("scan_timeout_sec")
        self.odometry_timeout_sec = self._positive_parameter(
            "odometry_timeout_sec"
        )
        self.require_scan = self._bool_parameter("require_scan")
        self.require_odometry = self._bool_parameter("require_odometry")
        self.image_odometry_max_delta_sec = self._positive_parameter(
            "image_odometry_max_delta_sec"
        )
        self.camera_horizontal_fov = math.radians(
            self._positive_parameter("camera_horizontal_fov_deg")
        )
        self.front_scan_half_angle = math.radians(
            self._positive_parameter("front_scan_half_angle_deg")
        )
        self.obstacle_stop_distance_m = self._positive_parameter(
            "obstacle_stop_distance_m"
        )
        self.tuning = FollowerTuning(
            target_distance_m=self._positive_parameter("target_distance_m"),
            distance_deadband_m=self._nonnegative_parameter(
                "distance_deadband_m"
            ),
            center_deadband=self._nonnegative_parameter("center_deadband"),
            turn_only_threshold=self._positive_parameter(
                "turn_only_threshold"
            ),
            linear_kp=self._positive_parameter("linear_kp"),
            angular_kp=self._positive_parameter("angular_kp"),
            maximum_linear_speed=self._positive_parameter(
                "maximum_linear_speed"
            ),
            maximum_angular_speed=self._positive_parameter(
                "maximum_angular_speed"
            ),
        )
        if self.tuning.center_deadband >= self.tuning.turn_only_threshold:
            raise ValueError(
                "center_deadband must be smaller than turn_only_threshold"
            )

        self._data_lock = threading.Lock()
        self._frame_targets: list[tuple[float, float]] = []
        self._frame_reference_yaw: float | None = None
        self._target: TargetObservation | None = None
        self._front_obstacle_distance = math.inf
        self._last_scan_received_at = 0.0
        self._latest_odometry_yaw: float | None = None
        self._last_odometry_received_at = 0.0
        self._odometry_history: deque[OdometrySample] = deque(maxlen=200)
        self._last_state = ""

        cmd_vel_topic = self._string_parameter("cmd_vel_topic")
        scan_topic = self._string_parameter("scan_topic")
        odometry_topic = self._string_parameter("odometry_topic")
        self.cmd_vel_publisher = self.create_publisher(Twist, cmd_vel_topic, 10)

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.motion_feedback_callback_group = MutuallyExclusiveCallbackGroup()
        self.scan_subscription = self.create_subscription(
            LaserScan,
            scan_topic,
            self.scan_callback,
            sensor_qos,
            callback_group=self.motion_feedback_callback_group,
        )
        self.odometry_subscription = self.create_subscription(
            Odometry,
            odometry_topic,
            self.odometry_callback,
            sensor_qos,
            callback_group=self.motion_feedback_callback_group,
        )

        control_rate_hz = self._positive_parameter("control_rate_hz")
        self.control_callback_group = MutuallyExclusiveCallbackGroup()
        self.control_timer = self.create_timer(
            1.0 / control_rate_hz,
            self.control_callback,
            callback_group=self.control_callback_group,
        )

        self.get_logger().info(f"Velocity output: {cmd_vel_topic}")
        self.get_logger().info(f"Safety scan: {scan_topic}")
        self.get_logger().info(f"Latency compensation odometry: {odometry_topic}")
        self.get_logger().info(
            "Motion starts DISARMED. Set enable_motion=true only after "
            "the robot is undocked and the area is clear."
        )

    def _positive_parameter(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if value <= 0.0:
            raise ValueError(f"{name} must be positive")
        return value

    def _nonnegative_parameter(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if value < 0.0:
            raise ValueError(f"{name} must be nonnegative")
        return value

    def _bool_parameter(self, name: str) -> bool:
        return bool(self.get_parameter(name).value)

    def _string_parameter(self, name: str) -> str:
        value = str(self.get_parameter(name).value)
        if not value:
            raise ValueError(f"{name} must not be empty")
        return value

    def rgb_callback(self, message: Any) -> None:
        """Collect target boxes while the parent processes one RGB frame."""
        self._frame_targets = []
        self._frame_reference_yaw = self._yaw_at_image_time(message)
        super().rgb_callback(message)

    def _yaw_at_image_time(self, message: Any) -> float | None:
        image_stamp = (
            float(message.header.stamp.sec)
            + float(message.header.stamp.nanosec) * 1.0e-9
        )
        with self._data_lock:
            latest_yaw = self._latest_odometry_yaw
            history = tuple(self._odometry_history)
        if image_stamp <= 0.0 or not history:
            return latest_yaw

        nearest = min(
            history,
            key=lambda sample: abs(sample.ros_time - image_stamp),
        )
        if abs(nearest.ros_time - image_stamp) <= (
            self.image_odometry_max_delta_sec
        ):
            return nearest.yaw
        return latest_yaw

    def _draw_distance(
        self,
        image: Any,
        box: Any,
        sample_roi: tuple[int, int, int, int],
        class_name: str,
        confidence: float,
        distance_m: float | None,
    ) -> None:
        """Intercept usable RC-car boxes while preserving detector drawing."""
        V2Yolo11CarDepth._draw_distance(
            image,
            box,
            sample_roi,
            class_name,
            confidence,
            distance_m,
        )
        normalized_name = class_name.lower().replace("_", "").replace(" ", "")
        if normalized_name not in {"rccar", "car"} or distance_m is None:
            return

        image_width = float(image.shape[1])
        center_x = (float(box[0]) + float(box[2])) * 0.5
        horizontal_error = (center_x - image_width * 0.5) / (image_width * 0.5)
        self._frame_targets.append((distance_m, horizontal_error))

    def _publish_nearest_distance(self, distance_m: float | None) -> None:
        """Update the control observation after each completed inference."""
        super()._publish_nearest_distance(distance_m)
        now = time.monotonic()
        target = None
        if self._frame_targets:
            target_distance, horizontal_error = min(
                self._frame_targets,
                key=lambda item: item[0],
            )
            target = TargetObservation(
                horizontal_error=horizontal_error,
                distance_m=target_distance,
                received_at=now,
                reference_yaw=self._frame_reference_yaw,
            )
        with self._data_lock:
            self._target = target

    def scan_callback(self, message: LaserScan) -> None:
        """Keep the closest finite obstacle in the forward scan sector."""
        closest = math.inf
        angle = message.angle_min
        for distance in message.ranges:
            wrapped_angle = math.atan2(math.sin(angle), math.cos(angle))
            if (
                abs(wrapped_angle) <= self.front_scan_half_angle
                and math.isfinite(distance)
                and distance >= message.range_min
                and distance <= message.range_max
            ):
                closest = min(closest, float(distance))
            angle += message.angle_increment

        with self._data_lock:
            self._front_obstacle_distance = closest
            self._last_scan_received_at = time.monotonic()

    def odometry_callback(self, message: Odometry) -> None:
        """Store yaw history for delayed-image rotation compensation."""
        orientation = message.pose.pose.orientation
        sin_yaw = 2.0 * (
            orientation.w * orientation.z
            + orientation.x * orientation.y
        )
        cos_yaw = 1.0 - 2.0 * (
            orientation.y * orientation.y
            + orientation.z * orientation.z
        )
        yaw = math.atan2(sin_yaw, cos_yaw)
        ros_time = (
            float(message.header.stamp.sec)
            + float(message.header.stamp.nanosec) * 1.0e-9
        )
        now = time.monotonic()
        with self._data_lock:
            self._latest_odometry_yaw = yaw
            self._last_odometry_received_at = now
            self._odometry_history.append(OdometrySample(ros_time, yaw))

    def control_callback(self) -> None:
        """Publish a bounded command or a fail-safe stop command."""
        now = time.monotonic()
        with self._data_lock:
            target = self._target
            obstacle_distance = self._front_obstacle_distance
            scan_age = now - self._last_scan_received_at
            current_yaw = self._latest_odometry_yaw
            odometry_age = now - self._last_odometry_received_at

        if not bool(self.get_parameter("enable_motion").value):
            self._publish_stop("DISARMED")
            return
        if self.require_scan and scan_age > self.scan_timeout_sec:
            self._publish_stop("NO_SCAN")
            return
        if self.require_odometry and (
            current_yaw is None or odometry_age > self.odometry_timeout_sec
        ):
            self._publish_stop("NO_ODOMETRY")
            return
        if target is None or now - target.received_at > self.target_timeout_sec:
            self._publish_stop("TARGET_LOST")
            return

        corrected_error = target.horizontal_error
        if target.reference_yaw is not None and current_yaw is not None:
            corrected_error = compensate_horizontal_error(
                target.horizontal_error,
                target.reference_yaw,
                current_yaw,
                self.camera_horizontal_fov,
            )

        linear_x, angular_z = calculate_command(
            corrected_error,
            target.distance_m,
            self.tuning,
        )
        state = "FOLLOW"
        if abs(corrected_error) >= self.tuning.turn_only_threshold:
            state = "ALIGN"
        elif target.distance_m <= (
            self.tuning.target_distance_m + self.tuning.distance_deadband_m
        ):
            state = "HOLD_DISTANCE"

        if (
            linear_x > 0.0
            and obstacle_distance <= self.obstacle_stop_distance_m
        ):
            linear_x = 0.0
            state = "OBSTACLE_STOP"
        elif linear_x > 0.0 and not bool(
            self.get_parameter("enable_linear_motion").value
        ):
            linear_x = 0.0
            state = "ROTATION_ONLY"

        command = Twist()
        command.linear.x = linear_x
        command.angular.z = angular_z
        self.cmd_vel_publisher.publish(command)
        self._report_state(
            state,
            f"target={target.distance_m:.2f}m, error={corrected_error:+.2f}, "
            f"cmd=({linear_x:.2f}m/s, {angular_z:.2f}rad/s)",
        )

    def _publish_stop(self, state: str) -> None:
        self.cmd_vel_publisher.publish(Twist())
        self._report_state(state, "publishing zero velocity")

    def _report_state(self, state: str, detail: str) -> None:
        if state != self._last_state:
            self.get_logger().info(f"Follower state: {state} ({detail})")
            self._last_state = state

    def destroy_node(self) -> bool:
        """Request a stop before destroying the ROS node."""
        publisher_exists = hasattr(self, "cmd_vel_publisher")
        if publisher_exists and rclpy.ok(context=self.context):
            self.cmd_vel_publisher.publish(Twist())
        return super().destroy_node()


def main() -> None:
    """Run perception and control in a two-thread executor."""
    rclpy.init()
    node: RcCarFollower | None = None
    executor: MultiThreadedExecutor | None = None
    try:
        package_share = Path(get_package_share_directory("rc_car_perception"))
        node = RcCarFollower(package_share / "models" / "best.pt")
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
