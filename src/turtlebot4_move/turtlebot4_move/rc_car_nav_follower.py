"""Follow a slowly moving RC car with Nav2."""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import rclpy
from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration as DurationMessage
from nav2_msgs.action import NavigateToPose, Spin
from rc_car_perception.detector import V2Yolo11CarDepth
from rc_car_perception.standoff import calculate_standoff_goal
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from .nav_following import (
    goal_changed,
    observation_to_map,
    search_step_yaw,
)


@dataclass(frozen=True)
class Observation:
    """Nearest usable detection from the latest completed image."""

    horizontal_error: float
    distance_m: float
    received_at: float


class RcCarNavFollower(V2Yolo11CarDepth):
    """Convert depth detections into moving Nav2 standoff goals."""

    def __init__(self, model_path: Path) -> None:
        super().__init__(
            alignment_method="coordinate_scale",
            default_model_path=model_path,
        )
        self.declare_parameter("enable_motion", False)
        self.declare_parameter("activation_topic", "")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("navigate_action", "navigate_to_pose")
        self.declare_parameter("spin_action", "spin")
        self.declare_parameter("target_distance_m", 0.8)
        self.declare_parameter("distance_deadband_m", 0.1)
        self.declare_parameter("target_timeout_sec", 1.0)
        self.declare_parameter("camera_horizontal_fov_deg", 69.0)
        self.declare_parameter("camera_yaw_offset_deg", 0.0)
        self.declare_parameter("minimum_replan_distance_m", 0.20)
        self.declare_parameter("minimum_replan_interval_sec", 1.0)
        self.declare_parameter("initial_search_delay_sec", 5.0)
        self.declare_parameter("search_step_degrees", 45.0)
        self.declare_parameter("search_dwell_sec", 1.5)
        self.declare_parameter("search_max_steps", 8)
        self.declare_parameter("search_confirmation_frames", 3)
        self.declare_parameter("search_step_time_allowance_sec", 10.0)

        self.map_frame = str(self.get_parameter("map_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.target_distance = self._positive("target_distance_m")
        self.distance_deadband = self._nonnegative("distance_deadband_m")
        self.target_timeout = self._positive("target_timeout_sec")
        self.horizontal_fov = math.radians(
            self._positive("camera_horizontal_fov_deg")
        )
        self.camera_yaw_offset = math.radians(
            float(self.get_parameter("camera_yaw_offset_deg").value)
        )
        self.minimum_replan_distance = self._nonnegative(
            "minimum_replan_distance_m"
        )
        self.minimum_replan_interval = self._positive(
            "minimum_replan_interval_sec"
        )
        self.initial_search_delay = self._nonnegative(
            "initial_search_delay_sec"
        )
        self.search_step_angle = math.radians(
            self._positive("search_step_degrees")
        )
        self.search_dwell = self._nonnegative("search_dwell_sec")
        self.search_max_steps = int(
            self.get_parameter("search_max_steps").value
        )
        self.search_confirmation_frames = int(
            self.get_parameter("search_confirmation_frames").value
        )
        self.search_step_time_allowance = self._positive(
            "search_step_time_allowance_sec"
        )
        if self.search_step_angle > math.pi:
            raise ValueError("search_step_degrees must not exceed 180")
        if self.search_max_steps < 1:
            raise ValueError("search_max_steps must be at least one")
        if self.search_confirmation_frames < 1:
            raise ValueError("search_confirmation_frames must be at least one")

        self._observation_lock = threading.Lock()
        self._frame_targets: list[tuple[float, float]] = []
        self._observation: Observation | None = None
        self._consecutive_detections = 0
        self._target_confirmed = False
        self._ever_confirmed_target = False
        self._last_target_error = 0.0
        self._last_goal: tuple[float, float] | None = None
        self._last_goal_time = 0.0
        self._nav_handle: Any | None = None
        self._nav_request_pending = False
        self._nav_cancel_pending = False
        self._navigation_cancel_requested = False
        self._spin_handle: Any | None = None
        self._spin_request_pending = False
        self._spin_cancel_pending = False
        self._spin_cancel_requested = False
        self._ignore_spin_result = False
        self._search_active = False
        self._search_exhausted = False
        self._search_steps_completed = 0
        self._search_step_limit = self.search_max_steps
        self._search_direction_reversed = False
        self._search_dwell_until = 0.0
        self._search_step_yaw = self.search_step_angle
        self._motion_enabled_at: float | None = None
        self._last_state = ""

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.navigate_client = ActionClient(
            self,
            NavigateToPose,
            str(self.get_parameter("navigate_action").value),
        )
        self.spin_client = ActionClient(
            self,
            Spin,
            str(self.get_parameter("spin_action").value),
        )
        self.control_timer = self.create_timer(0.2, self.control_callback)
        activation_topic = str(
            self.get_parameter("activation_topic").value
        ).strip()
        self.activation_subscription = None
        if activation_topic:
            handoff_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.activation_subscription = self.create_subscription(
                Bool,
                activation_topic,
                self._activation_callback,
                handoff_qos,
            )
            self.get_logger().info(
                f"Follower handoff input: {activation_topic}"
            )
        if bool(self.get_parameter("enable_motion").value):
            self.get_logger().warning("Nav2 follower starts ARMED.")
        else:
            self.get_logger().info(
                "Nav2 follower starts DISARMED. Set enable_motion=true after "
                "localization and Nav2 are ready."
            )

    def _activation_callback(self, message: Bool) -> None:
        if not message.data:
            self.get_logger().warning(
                "Homography goal did not succeed; follower remains disabled."
            )
            return
        if bool(self.get_parameter("enable_motion").value):
            return
        result = self.set_parameters(
            [Parameter("enable_motion", Parameter.Type.BOOL, True)]
        )
        if result and result[0].successful:
            self._motion_enabled_at = None
            self.get_logger().warning(
                "Homography goal succeeded; Nav2 follower is now ARMED."
            )
        else:
            reason = result[0].reason if result else "unknown error"
            self.get_logger().error(
                f"Failed to activate follower after handoff: {reason}"
            )

    def _positive(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if value <= 0.0:
            raise ValueError(f"{name} must be positive")
        return value

    def _nonnegative(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if value < 0.0:
            raise ValueError(f"{name} must be nonnegative")
        return value

    def rgb_callback(self, message: Any) -> None:
        self._frame_targets = []
        super().rgb_callback(message)

    def _draw_distance(
        self,
        image: Any,
        box: Any,
        sample_roi: tuple[int, int, int, int],
        class_name: str,
        confidence: float,
        distance_m: float | None,
    ) -> None:
        V2Yolo11CarDepth._draw_distance(
            image,
            box,
            sample_roi,
            class_name,
            confidence,
            distance_m,
        )
        normalized = class_name.lower().replace("_", "").replace(" ", "")
        if distance_m is None:
            return
        width = float(image.shape[1])
        center_x = (float(box[0]) + float(box[2])) * 0.5
        error = (center_x - width * 0.5) / (width * 0.5)
        if normalized in {"rccar", "car"}:
            self._frame_targets.append((float(distance_m), error))

    def _publish_nearest_distance(self, distance_m: float | None) -> None:
        super()._publish_nearest_distance(distance_m)
        if not self._frame_targets:
            with self._observation_lock:
                self._consecutive_detections = 0
            return
        distance, error = min(self._frame_targets, key=lambda item: item[0])
        now = time.monotonic()
        with self._observation_lock:
            self._observation = Observation(error, distance, now)
            self._last_target_error = error
            self._consecutive_detections += 1
            if self._consecutive_detections >= (
                self.search_confirmation_frames
            ):
                self._target_confirmed = True
                self._ever_confirmed_target = True

    def _robot_pose(self) -> tuple[float, float, float] | None:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                Time(),
                timeout=Duration(seconds=0.05),
            )
        except TransformException:
            return None
        translation = transform.transform.translation
        orientation = transform.transform.rotation
        sin_yaw = 2.0 * (
            orientation.w * orientation.z + orientation.x * orientation.y
        )
        cos_yaw = 1.0 - 2.0 * (
            orientation.y * orientation.y + orientation.z * orientation.z
        )
        return (
            float(translation.x),
            float(translation.y),
            math.atan2(sin_yaw, cos_yaw),
        )

    def control_callback(self) -> None:
        if not bool(self.get_parameter("enable_motion").value):
            self._motion_enabled_at = None
            self._request_navigation_cancel()
            self._request_spin_cancel()
            self._report("DISARMED")
            return

        now = time.monotonic()
        if self._motion_enabled_at is None:
            self._motion_enabled_at = now
        with self._observation_lock:
            observation = self._observation
            confirmed = self._target_confirmed
            ever_confirmed = self._ever_confirmed_target
        visible = confirmed and observation is not None and (
            now - observation.received_at <= self.target_timeout
        )
        if not visible:
            with self._observation_lock:
                self._target_confirmed = False
        if visible:
            self._search_exhausted = False
            if self._search_is_in_motion():
                self._request_spin_cancel()
                self._report("SEARCH_TARGET_FOUND_CANCELING")
                return
            if self._nav_cancel_pending or self._navigation_cancel_requested:
                self._report("TARGET_FOUND_WAIT_NAV_CANCEL")
                return
            self._reset_search_cycle()
            self._follow_visible_target(now)
            return

        self._request_navigation_cancel()
        if not ever_confirmed:
            self._report("WAITING_FOR_FIRST_TARGET")
            return
        if now - self._motion_enabled_at < self.initial_search_delay:
            self._report("INITIAL_TARGET_WAIT")
            return
        self._run_search(now)

    def _follow_visible_target(self, now: float) -> None:
        with self._observation_lock:
            observation = self._observation
        if observation is None:
            return
        robot = self._robot_pose()
        if robot is None:
            self._report("NO_MAP_TF")
            return
        try:
            car_x, car_y = observation_to_map(
                robot[0],
                robot[1],
                robot[2],
                observation.horizontal_error,
                observation.distance_m,
                self.horizontal_fov,
                self.camera_yaw_offset,
            )
            goal_x, goal_y, goal_yaw, distance = calculate_standoff_goal(
                robot[0],
                robot[1],
                car_x,
                car_y,
                self.target_distance,
            )
        except ValueError as error:
            self.get_logger().warning(f"Invalid follow goal: {error}")
            return

        if distance <= self.target_distance + self.distance_deadband:
            self._request_navigation_cancel()
            self._report("HOLD_DISTANCE")
            return
        goal_xy = (goal_x, goal_y)
        if now - self._last_goal_time < self.minimum_replan_interval:
            self._report("FOLLOW")
            return
        if not goal_changed(
            self._last_goal, goal_xy, self.minimum_replan_distance
        ):
            self._report("FOLLOW")
            return
        self._send_navigation_goal(goal_x, goal_y, goal_yaw)

    def _send_navigation_goal(
        self, goal_x: float, goal_y: float, goal_yaw: float
    ) -> None:
        if self._nav_request_pending:
            return
        if not self.navigate_client.server_is_ready():
            self._report("NAV2_UNAVAILABLE")
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = goal_x
        goal.pose.pose.position.y = goal_y
        goal.pose.pose.orientation.z = math.sin(goal_yaw * 0.5)
        goal.pose.pose.orientation.w = math.cos(goal_yaw * 0.5)
        self._nav_request_pending = True
        future = self.navigate_client.send_goal_async(goal)
        future.add_done_callback(self._navigation_response)
        self._last_goal = (goal_x, goal_y)
        self._last_goal_time = time.monotonic()
        self._report("FOLLOW")

    def _navigation_response(self, future: Any) -> None:
        self._nav_request_pending = False
        try:
            handle = future.result()
        except Exception as error:
            self.get_logger().error(f"NavigateToPose request failed: {error}")
            return
        if not handle.accepted:
            self.get_logger().warning("Nav2 rejected the follow goal.")
            return
        self._nav_handle = handle
        result = handle.get_result_async()
        result.add_done_callback(
            lambda result_future: self._navigation_result(
                result_future, handle
            )
        )
        if self._navigation_cancel_requested:
            self._request_navigation_cancel()

    def _navigation_result(self, future: Any, handle: Any) -> None:
        del future
        if self._nav_handle is handle:
            self._nav_handle = None
        self._nav_cancel_pending = False

    def _request_navigation_cancel(self) -> None:
        self._navigation_cancel_requested = True
        if self._nav_request_pending or self._nav_cancel_pending:
            return
        if self._nav_handle is None:
            self._navigation_cancel_requested = False
            return
        self._nav_cancel_pending = True
        future = self._nav_handle.cancel_goal_async()
        future.add_done_callback(self._navigation_cancel_response)

    def _navigation_cancel_response(self, future: Any) -> None:
        try:
            future.result()
        except Exception as error:
            self.get_logger().error(f"Navigation cancel failed: {error}")
        self._nav_handle = None
        self._nav_cancel_pending = False
        self._navigation_cancel_requested = False

    def _navigation_is_stopped(self) -> bool:
        return not (
            self._nav_handle is not None
            or self._nav_request_pending
            or self._nav_cancel_pending
            or self._navigation_cancel_requested
        )

    def _run_search(self, now: float) -> None:
        if not self._navigation_is_stopped():
            self._report("SEARCH_WAIT_NAV_CANCEL")
            return
        if self._search_exhausted:
            self._restart_search_cycle(now, "previous search failure")
            return
        if not self._search_active:
            with self._observation_lock:
                last_error = self._last_target_error
            self._search_step_yaw = search_step_yaw(
                last_error,
                self.search_step_angle,
            )
            self._search_active = True
        if self._search_is_in_motion():
            self._report(
                f"SEARCH_SPIN_{self._search_steps_completed + 1}_OF_"
                f"{self._search_step_limit}"
            )
            return
        if now < self._search_dwell_until:
            self._report(
                f"SEARCH_DWELL_{self._search_steps_completed}_OF_"
                f"{self._search_step_limit}"
            )
            return
        if self._search_steps_completed >= self._search_step_limit:
            self._restart_search_cycle(now, "full sweep completed")
            return
        self._send_search_step()

    def _send_search_step(self) -> None:
        if not self.spin_client.server_is_ready():
            self._report("SEARCH_SPIN_UNAVAILABLE")
            return
        goal = Spin.Goal()
        goal.target_yaw = float(self._search_step_yaw)
        seconds = int(self.search_step_time_allowance)
        nanoseconds = int(
            (self.search_step_time_allowance - seconds) * 1.0e9
        )
        goal.time_allowance = DurationMessage(
            sec=seconds,
            nanosec=nanoseconds,
        )
        self._spin_request_pending = True
        future = self.spin_client.send_goal_async(goal)
        future.add_done_callback(self._spin_response)
        self._report(
            f"SEARCH_SPIN_{self._search_steps_completed + 1}_OF_"
            f"{self._search_step_limit}"
        )

    def _spin_response(self, future: Any) -> None:
        self._spin_request_pending = False
        try:
            handle = future.result()
        except Exception as error:
            self._restart_search_cycle(
                time.monotonic(), f"Spin request failed: {error}"
            )
            return
        if not handle.accepted:
            self._restart_search_cycle(
                time.monotonic(), "Nav2 rejected a search step"
            )
            return
        self._spin_handle = handle
        result = handle.get_result_async()
        result.add_done_callback(
            lambda result_future: self._spin_result(result_future, handle)
        )
        if self._spin_cancel_requested:
            self._request_spin_cancel()

    def _spin_result(self, future: Any, handle: Any) -> None:
        if self._spin_handle is handle:
            self._spin_handle = None
        if self._ignore_spin_result:
            self._ignore_spin_result = False
            self._spin_cancel_pending = False
            self._spin_cancel_requested = False
            self._search_active = False
            return
        try:
            status = int(future.result().status)
        except Exception as error:
            self._restart_search_cycle(
                time.monotonic(), f"Spin result failed: {error}"
            )
            return
        if status != GoalStatus.STATUS_SUCCEEDED:
            if (
                status == GoalStatus.STATUS_ABORTED
                and not self._search_direction_reversed
            ):
                self._search_direction_reversed = True
                self._search_step_yaw = -self._search_step_yaw
                # From the current heading, allow a complete sweep in the
                # opposite direction. Previously visited headings may be
                # crossed again before reaching the unseen side.
                self._search_step_limit = (
                    self._search_steps_completed + self.search_max_steps
                )
                self._search_dwell_until = (
                    time.monotonic() + self.search_dwell
                )
                self.get_logger().warning(
                    "Search Spin was aborted; retrying the sweep in the "
                    "opposite direction."
                )
                return
            self._restart_search_cycle(
                time.monotonic(),
                f"Search Spin ended with status={status}",
            )
            return
        self._search_steps_completed += 1
        self._search_dwell_until = time.monotonic() + self.search_dwell

    def _request_spin_cancel(self) -> None:
        self._spin_cancel_requested = True
        if self._spin_request_pending or self._spin_cancel_pending:
            return
        if self._spin_handle is None:
            self._spin_cancel_requested = False
            self._search_active = False
            self._search_steps_completed = 0
            self._search_dwell_until = 0.0
            return
        self._spin_cancel_pending = True
        self._ignore_spin_result = True
        future = self._spin_handle.cancel_goal_async()
        future.add_done_callback(self._spin_cancel_response)

    def _spin_cancel_response(self, future: Any) -> None:
        try:
            future.result()
        except Exception as error:
            self.get_logger().error(f"Spin cancel failed: {error}")
            self._spin_cancel_pending = False
            self._spin_cancel_requested = False
            self._ignore_spin_result = False
            self._search_exhausted = True
            return
        # Keep the search in CANCELING until get_result_async confirms that
        # the Spin action has actually reached a terminal state.
        self._report("SEARCH_TARGET_FOUND_CANCELING")

    def _search_is_in_motion(self) -> bool:
        return (
            self._spin_handle is not None
            or self._spin_request_pending
            or self._spin_cancel_pending
            or self._spin_cancel_requested
        )

    def _reset_search_cycle(self) -> None:
        if self._search_is_in_motion():
            return
        self._search_active = False
        self._search_steps_completed = 0
        self._search_step_limit = self.search_max_steps
        self._search_direction_reversed = False
        self._search_dwell_until = 0.0
        self._search_step_yaw = self.search_step_angle

    def _restart_search_cycle(self, now: float, reason: str) -> None:
        """Schedule another full sweep instead of permanently giving up."""
        self._search_exhausted = False
        self._search_active = False
        self._search_steps_completed = 0
        self._search_step_limit = self.search_max_steps
        self._search_direction_reversed = False
        self._search_dwell_until = now + self.search_dwell
        self._search_step_yaw = self.search_step_angle
        self.get_logger().warning(
            f"{reason}; restarting search after {self.search_dwell:.1f}s."
        )
        self._report("SEARCH_RETRY_DWELL")

    def _report(self, state: str) -> None:
        if state != self._last_state:
            self.get_logger().info(f"Nav follower state: {state}")
            self._last_state = state

    def destroy_node(self) -> bool:
        self._request_navigation_cancel()
        self._request_spin_cancel()
        return super().destroy_node()


def main() -> None:
    """Run the detector and Nav2 action clients concurrently."""
    rclpy.init()
    node: RcCarNavFollower | None = None
    executor: MultiThreadedExecutor | None = None
    try:
        package_share = Path(get_package_share_directory("rc_car_perception"))
        node = RcCarNavFollower(package_share / "models" / "best.pt")
        executor = MultiThreadedExecutor(num_threads=3)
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
