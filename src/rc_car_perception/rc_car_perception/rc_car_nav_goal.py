"""Create a safe Nav2 standoff goal from a fixed-camera RC-car point."""

from __future__ import annotations

import math
import time
from collections import deque

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PointStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .standoff import calculate_standoff_goal


class RcCarNavGoal(Node):
    """Filter RC-car positions and prepare a robot-facing standoff goal."""

    def __init__(self) -> None:
        super().__init__("rc_car_nav_goal")
        self.declare_parameter(
            "car_point_topic", "/external_camera/rc_car_map_point"
        )
        self.declare_parameter(
            "marker_topic", "/external_camera/standoff_markers"
        )
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("navigate_action", "navigate_to_pose")
        self.declare_parameter("stop_distance_m", 0.8)
        self.declare_parameter("stable_sample_count", 5)
        self.declare_parameter("maximum_sample_spread_m", 0.15)
        self.declare_parameter("detection_timeout_sec", 1.0)
        self.declare_parameter("automatic_initial_goal", False)
        self.declare_parameter("automatic_replanning", False)
        self.declare_parameter("minimum_replan_distance_m", 0.25)
        self.declare_parameter("minimum_replan_interval_sec", 1.5)

        self.map_frame = str(self.get_parameter("map_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.stop_distance = self._positive("stop_distance_m")
        self.stable_sample_count = int(
            self.get_parameter("stable_sample_count").value
        )
        self.maximum_sample_spread = self._positive(
            "maximum_sample_spread_m"
        )
        self.detection_timeout = self._positive("detection_timeout_sec")
        self.minimum_replan_distance = self._positive(
            "minimum_replan_distance_m"
        )
        self.minimum_replan_interval = self._positive(
            "minimum_replan_interval_sec"
        )
        if self.stable_sample_count < 2:
            raise ValueError("stable_sample_count must be at least two")

        self.samples: deque[tuple[float, float, float]] = deque(
            maxlen=self.stable_sample_count
        )
        self.latest_goal: tuple[float, float, float] | None = None
        self.latest_car: tuple[float, float] | None = None
        self.latest_robot: tuple[float, float] | None = None
        self.latest_detection_time = 0.0
        self.last_goal_sent: tuple[float, float] | None = None
        self.last_goal_sent_time = 0.0
        self.goal_in_progress = False
        self.initial_goal_sent = False
        self.markers_visible = False

        car_topic = str(self.get_parameter("car_point_topic").value)
        marker_topic = str(self.get_parameter("marker_topic").value)
        action_name = str(self.get_parameter("navigate_action").value)
        self.create_subscription(
            PointStamped, car_topic, self.car_point_callback, 10
        )
        self.marker_publisher = self.create_publisher(
            MarkerArray, marker_topic, 10
        )
        handoff_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.goal_succeeded_publisher = self.create_publisher(
            Bool, "rc_car_nav_goal/succeeded", handoff_qos
        )
        self.send_goal_service = self.create_service(
            Trigger, "send_rc_car_goal", self.send_goal_callback
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.action_client = ActionClient(self, NavigateToPose, action_name)
        self.timer = self.create_timer(0.1, self.timer_callback)

        self.get_logger().info(
            f"Marker-only safety mode is active. Call "
            f"{self.get_namespace()}/send_rc_car_goal to send one goal."
        )

    def _positive(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if value <= 0.0:
            raise ValueError(f"{name} must be positive")
        return value

    def car_point_callback(self, message: PointStamped) -> None:
        if message.header.frame_id != self.map_frame:
            self.get_logger().warning(
                f"Ignoring car point in {message.header.frame_id!r}; "
                f"expected {self.map_frame!r}."
            )
            return
        point = (float(message.point.x), float(message.point.y))
        if not all(math.isfinite(value) for value in point):
            return
        now = time.monotonic()
        self.latest_detection_time = now
        self.samples.append((point[0], point[1], now))

    def _stable_car_position(self) -> tuple[float, float] | None:
        if len(self.samples) < self.stable_sample_count:
            return None
        now = time.monotonic()
        if now - self.samples[-1][2] > self.detection_timeout:
            self.samples.clear()
            return None
        coordinates = np.asarray(
            [(sample[0], sample[1]) for sample in self.samples],
            dtype=np.float64,
        )
        median = np.median(coordinates, axis=0)
        spread = np.linalg.norm(coordinates - median, axis=1).max()
        if spread > self.maximum_sample_spread:
            return None
        return float(median[0]), float(median[1])

    def _robot_position(self) -> tuple[float, float] | None:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                Time(),
                timeout=Duration(seconds=0.1),
            )
        except TransformException:
            return None
        translation = transform.transform.translation
        return float(translation.x), float(translation.y)

    def timer_callback(self) -> None:
        car = self._stable_car_position()
        robot = self._robot_position()
        if car is None or robot is None:
            self.latest_goal = None
            self._clear_markers()
            return
        try:
            goal_x, goal_y, goal_yaw, _ = calculate_standoff_goal(
                robot[0], robot[1], car[0], car[1], self.stop_distance
            )
        except ValueError:
            self.latest_goal = None
            self._clear_markers()
            return
        self.latest_car = car
        self.latest_robot = robot
        self.latest_goal = (goal_x, goal_y, goal_yaw)
        self._publish_markers(robot, car, self.latest_goal)

        if bool(self.get_parameter("automatic_initial_goal").value):
            self._maybe_send_initial_goal()
        elif bool(self.get_parameter("automatic_replanning").value):
            self._maybe_send_automatic_goal()

    def _maybe_send_initial_goal(self) -> None:
        if (
            self.initial_goal_sent
            or self.goal_in_progress
            or self.latest_goal is None
            or not self.action_client.server_is_ready()
        ):
            return
        self.initial_goal_sent = True
        self.get_logger().info(
            "Stable homography target found; sending the initial goal."
        )
        self._dispatch_goal()

    def _maybe_send_automatic_goal(self) -> None:
        if self.goal_in_progress or self.latest_goal is None:
            return
        now = time.monotonic()
        if now - self.last_goal_sent_time < self.minimum_replan_interval:
            return
        if self.last_goal_sent is not None:
            change = math.hypot(
                self.latest_goal[0] - self.last_goal_sent[0],
                self.latest_goal[1] - self.last_goal_sent[1],
            )
            if change < self.minimum_replan_distance:
                return
        self._dispatch_goal()

    def send_goal_callback(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        del request
        if self.goal_in_progress:
            response.success = False
            response.message = "A Nav2 goal is already in progress."
            return response
        if self.latest_goal is None:
            response.success = False
            response.message = (
                "No stable RC-car goal. Check detection and map->base_link TF."
            )
            return response
        if not self.action_client.wait_for_server(timeout_sec=1.0):
            response.success = False
            response.message = "NavigateToPose action server is unavailable."
            return response
        self._dispatch_goal()
        response.success = True
        response.message = "One RC-car standoff goal was submitted."
        return response

    def _dispatch_goal(self) -> None:
        if self.latest_goal is None:
            return
        goal_x, goal_y, goal_yaw = self.latest_goal
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = goal_x
        goal.pose.pose.position.y = goal_y
        goal.pose.pose.orientation.z = math.sin(goal_yaw * 0.5)
        goal.pose.pose.orientation.w = math.cos(goal_yaw * 0.5)
        self.goal_in_progress = True
        self.last_goal_sent = (goal_x, goal_y)
        self.last_goal_sent_time = time.monotonic()
        future = self.action_client.send_goal_async(goal)
        future.add_done_callback(self._goal_response_callback)
        self.get_logger().info(
            f"Submitted standoff goal ({goal_x:.2f}, {goal_y:.2f}), "
            f"yaw={math.degrees(goal_yaw):.1f} deg"
        )

    def _goal_response_callback(self, future: object) -> None:
        try:
            goal_handle = future.result()
        except Exception as error:
            self.goal_in_progress = False
            self.get_logger().error(f"Goal submission failed: {error}")
            return
        if not goal_handle.accepted:
            self.goal_in_progress = False
            self.get_logger().warning("Nav2 rejected the standoff goal.")
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._goal_result_callback)
        self.get_logger().info("Nav2 accepted the standoff goal.")

    def _goal_result_callback(self, future: object) -> None:
        self.goal_in_progress = False
        try:
            status = int(future.result().status)
        except Exception as error:
            self.get_logger().error(f"Goal result failed: {error}")
            return
        self.get_logger().info(f"Standoff goal finished with status={status}")
        succeeded = Bool()
        succeeded.data = status == GoalStatus.STATUS_SUCCEEDED
        self.goal_succeeded_publisher.publish(succeeded)
        if succeeded.data:
            self.get_logger().info(
                "Homography goal succeeded; requesting follower handoff."
            )

    def _publish_markers(
        self,
        robot: tuple[float, float],
        car: tuple[float, float],
        goal: tuple[float, float, float],
    ) -> None:
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        markers.markers.append(
            self._point_marker(0, "robot", robot, (0.1, 0.4, 1.0))
        )
        markers.markers.append(
            self._point_marker(1, "rc_car", car, (1.0, 0.1, 0.1))
        )

        goal_marker = Marker()
        goal_marker.header.frame_id = self.map_frame
        goal_marker.header.stamp = self.get_clock().now().to_msg()
        goal_marker.ns = "standoff"
        goal_marker.id = 2
        goal_marker.type = Marker.ARROW
        goal_marker.action = Marker.ADD
        goal_marker.pose.position.x = goal[0]
        goal_marker.pose.position.y = goal[1]
        goal_marker.pose.position.z = 0.10
        goal_marker.pose.orientation.z = math.sin(goal[2] * 0.5)
        goal_marker.pose.orientation.w = math.cos(goal[2] * 0.5)
        goal_marker.scale.x = 0.45
        goal_marker.scale.y = 0.12
        goal_marker.scale.z = 0.12
        goal_marker.color.r = 0.1
        goal_marker.color.g = 1.0
        goal_marker.color.b = 0.2
        goal_marker.color.a = 0.95
        markers.markers.append(goal_marker)

        line = Marker()
        line.header = goal_marker.header
        line.ns = "standoff"
        line.id = 3
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.04
        line.color.r = 1.0
        line.color.g = 1.0
        line.color.a = 0.8
        for x, y in (robot, (goal[0], goal[1]), car):
            point = Point()
            point.x = x
            point.y = y
            line.points.append(point)
        markers.markers.append(line)
        self.marker_publisher.publish(markers)
        self.markers_visible = True

    def _clear_markers(self) -> None:
        if not self.markers_visible:
            return
        clear = Marker()
        clear.action = Marker.DELETEALL
        marker_array = MarkerArray()
        marker_array.markers.append(clear)
        self.marker_publisher.publish(marker_array)
        self.markers_visible = False

    def _point_marker(
        self,
        marker_id: int,
        namespace: str,
        position: tuple[float, float],
        color: tuple[float, float, float],
    ) -> Marker:
        marker = Marker()
        marker.header.frame_id = self.map_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = namespace
        marker.id = marker_id
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = position[0]
        marker.pose.position.y = position[1]
        marker.pose.position.z = 0.10
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.20
        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = 0.95
        return marker


def main() -> None:
    rclpy.init()
    node = RcCarNavGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
