"""Update Nav2 goals for a moving RC car and search after target loss."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from functools import partial
from typing import Any

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration as DurationMessage
from geometry_msgs.msg import PointStamped, PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .geometry import (
    FollowGoal,
    calculate_follow_goal,
    goal_needs_update,
    search_direction_toward_target,
)


@dataclass(frozen=True)
class TargetSample:
    """Latest map target with a local freshness timestamp."""

    x: float
    y: float
    received_at: float


@dataclass(frozen=True)
class RobotPose:
    """Latest robot pose in the map frame."""

    x: float
    y: float
    yaw: float


class Nav2FollowManager(Node):
    """Serialize moving-goal navigation and collision-checked search spins."""

    def __init__(self) -> None:
        super().__init__('nav2_follow_manager')

        self.declare_parameter('enable_navigation', False)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('target_point_topic', 'rc_car/map_point')
        self.declare_parameter('follow_goal_topic', 'rc_car/follow_goal')
        self.declare_parameter('state_topic', 'rc_car/follower_state')
        self.declare_parameter('navigate_action', 'navigate_to_pose')
        self.declare_parameter('spin_action', 'spin')
        self.declare_parameter('control_rate_hz', 10.0)
        self.declare_parameter('target_timeout_sec', 0.80)
        self.declare_parameter('target_distance_m', 0.80)
        self.declare_parameter('distance_deadband_m', 0.12)
        self.declare_parameter('goal_update_distance_m', 0.25)
        self.declare_parameter('goal_update_yaw_deg', 15.0)
        self.declare_parameter('goal_maximum_age_sec', 1.0)
        self.declare_parameter('action_retry_delay_sec', 1.0)
        self.declare_parameter('tf_timeout_sec', 0.05)
        self.declare_parameter('search_delay_sec', 0.70)
        self.declare_parameter('search_step_angle_deg', 60.0)
        self.declare_parameter('search_pause_sec', 0.50)
        self.declare_parameter('search_max_total_angle_deg', 720.0)
        self.declare_parameter('search_retry_delay_sec', 5.0)
        self.declare_parameter('spin_time_allowance_sec', 8.0)

        self.map_frame = self._string_parameter('map_frame')
        self.base_frame = self._string_parameter('base_frame')
        self.target_timeout = self._positive_parameter('target_timeout_sec')
        self.target_distance = self._positive_parameter('target_distance_m')
        self.distance_deadband = self._nonnegative_parameter(
            'distance_deadband_m'
        )
        self.goal_update_distance = self._positive_parameter(
            'goal_update_distance_m'
        )
        self.goal_update_yaw = math.radians(
            self._positive_parameter('goal_update_yaw_deg')
        )
        self.goal_maximum_age = self._positive_parameter(
            'goal_maximum_age_sec'
        )
        self.action_retry_delay = self._positive_parameter(
            'action_retry_delay_sec'
        )
        self.tf_timeout = self._positive_parameter('tf_timeout_sec')
        self.search_delay = self._nonnegative_parameter('search_delay_sec')
        self.search_step_angle = math.radians(
            self._positive_parameter('search_step_angle_deg')
        )
        self.search_pause = self._nonnegative_parameter('search_pause_sec')
        self.search_max_total_angle = math.radians(
            self._positive_parameter('search_max_total_angle_deg')
        )
        self.search_retry_delay = self._nonnegative_parameter(
            'search_retry_delay_sec'
        )
        self.spin_time_allowance = self._positive_parameter(
            'spin_time_allowance_sec'
        )

        target_topic = self._string_parameter('target_point_topic')
        follow_goal_topic = self._string_parameter('follow_goal_topic')
        state_topic = self._string_parameter('state_topic')
        navigate_action = self._string_parameter('navigate_action')
        spin_action = self._string_parameter('spin_action')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.target_subscription = self.create_subscription(
            PointStamped,
            target_topic,
            self.target_callback,
            10,
        )
        self.follow_goal_publisher = self.create_publisher(
            PoseStamped,
            follow_goal_topic,
            10,
        )
        self.state_publisher = self.create_publisher(String, state_topic, 10)
        self.navigation_client = ActionClient(
            self,
            NavigateToPose,
            navigate_action,
        )
        self.spin_client = ActionClient(self, Spin, spin_action)

        control_rate = self._positive_parameter('control_rate_hz')
        self.control_timer = self.create_timer(
            1.0 / control_rate,
            self.control_callback,
        )

        self._target: TargetSample | None = None
        self._target_ever_seen = False
        self._lost_since: float | None = None
        self._last_goal: FollowGoal | None = None
        self._last_goal_sent_at = 0.0
        self._next_navigation_send_at = 0.0
        self._last_state = ''
        self._last_warning_at = 0.0
        self._shutting_down = False

        self._next_navigation_token = 1
        self._latest_navigation_token = 0
        self._navigation_send_in_progress = False
        self._navigation_handles: dict[int, Any] = {}
        self._navigation_cancel_requested: set[int] = set()

        self._spin_send_in_progress = False
        self._spin_handle: Any | None = None
        self._spin_cancel_requested = False
        self._search_direction = 1.0
        self._search_swept_angle = 0.0
        self._next_spin_at = 0.0

        self.get_logger().info(f'RC-car target input: {target_topic}')
        self.get_logger().info(f'Nav2 action: {navigate_action}')
        self.get_logger().info(f'Nav2 search action: {spin_action}')
        self.get_logger().info(
            'No Twist publisher is used; all motion is requested through Nav2.'
        )
        if not self._navigation_enabled():
            self.get_logger().info(
                'Navigation is DISABLED. Coordinates and stand-off goals '
                'will be published for validation only.'
            )

    def _positive_parameter(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if value <= 0.0:
            raise ValueError(f'{name} must be positive')
        return value

    def _nonnegative_parameter(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if value < 0.0:
            raise ValueError(f'{name} must be nonnegative')
        return value

    def _string_parameter(self, name: str) -> str:
        value = str(self.get_parameter(name).value)
        if not value:
            raise ValueError(f'{name} must not be empty')
        return value

    def _navigation_enabled(self) -> bool:
        return bool(self.get_parameter('enable_navigation').value)

    def target_callback(self, message: PointStamped) -> None:
        """Accept only finite target points expressed in the map frame."""
        if message.header.frame_id != self.map_frame:
            self._warn(
                f'Ignoring target in frame {message.header.frame_id!r}; '
                f'expected {self.map_frame!r}'
            )
            return
        if not math.isfinite(message.point.x) or not math.isfinite(
            message.point.y
        ):
            self._warn('Ignoring non-finite RC-car target coordinates')
            return
        self._target = TargetSample(
            x=float(message.point.x),
            y=float(message.point.y),
            received_at=time.monotonic(),
        )
        self._target_ever_seen = True

    def control_callback(self) -> None:
        """Advance the tracking, stop, and search state machine."""
        now = time.monotonic()
        if self._shutting_down:
            self._request_navigation_cancel()
            self._request_spin_cancel()
            return

        target_is_fresh = self._target_is_fresh(now)
        if not self._navigation_enabled():
            self._request_navigation_cancel()
            self._request_spin_cancel()
            self._lost_since = None
            self._report_state('LOCATE_ONLY')
            if target_is_fresh:
                self._publish_validation_goal()
            return

        if not target_is_fresh:
            self._handle_target_loss(now)
            return

        if self._lost_since is not None:
            self._lost_since = None
            self._last_goal = None
            self._search_swept_angle = 0.0
            self.get_logger().info('RC car reacquired; stopping search.')

        if self._spin_handle is not None or self._spin_send_in_progress:
            self._request_spin_cancel()
            self._report_state('REACQUIRED_STOPPING_SEARCH')
            return

        robot = self._lookup_robot_pose()
        target = self._target
        if robot is None or target is None:
            self._report_state('WAITING_FOR_TF')
            return

        goal = calculate_follow_goal(
            robot.x,
            robot.y,
            target.x,
            target.y,
            self.target_distance,
        )
        pose = self._goal_pose_message(goal)
        self.follow_goal_publisher.publish(pose)

        if goal.target_distance <= (
            self.target_distance + self.distance_deadband
        ):
            self._request_navigation_cancel()
            self._last_goal = None
            self._report_state('HOLD_DISTANCE')
            return

        if not self.navigation_client.server_is_ready():
            self._report_state('WAITING_FOR_NAV2')
            return

        elapsed = now - self._last_goal_sent_at
        if (
            not self._navigation_send_in_progress
            and now >= self._next_navigation_send_at
            and goal_needs_update(
                self._last_goal,
                goal,
                elapsed,
                self.goal_update_distance,
                self.goal_update_yaw,
                self.goal_maximum_age,
            )
        ):
            self._send_navigation_goal(goal, pose, now)
        self._report_state('TRACKING')

    def _publish_validation_goal(self) -> None:
        robot = self._lookup_robot_pose()
        target = self._target
        if robot is None or target is None:
            return
        goal = calculate_follow_goal(
            robot.x,
            robot.y,
            target.x,
            target.y,
            self.target_distance,
        )
        self.follow_goal_publisher.publish(self._goal_pose_message(goal))

    def _target_is_fresh(self, now: float) -> bool:
        return self._target is not None and (
            now - self._target.received_at <= self.target_timeout
        )

    def _handle_target_loss(self, now: float) -> None:
        self._request_navigation_cancel()
        self._last_goal = None
        if not self._target_ever_seen:
            self._report_state('WAITING_FOR_TARGET')
            return

        if self._lost_since is None:
            self._lost_since = now
            self._set_initial_search_direction()
            self._search_swept_angle = 0.0
            self._next_spin_at = now + self.search_delay
            self.get_logger().warning(
                'RC car lost; canceling navigation and holding position.'
            )

        if self._navigation_busy():
            self._report_state('LOST_STOPPING_NAVIGATION')
            return
        if now < self._next_spin_at:
            self._report_state('LOST_HOLD')
            return
        if self._spin_handle is not None or self._spin_send_in_progress:
            self._report_state('SEARCHING')
            return
        if not self.spin_client.server_is_ready():
            self._report_state('WAITING_FOR_SPIN_SERVER')
            return

        self._send_search_spin()
        self._report_state('SEARCHING')

    def _set_initial_search_direction(self) -> None:
        target = self._target
        robot = self._lookup_robot_pose()
        if target is None or robot is None:
            self._search_direction = 1.0
            return
        self._search_direction = search_direction_toward_target(
            robot.x,
            robot.y,
            robot.yaw,
            target.x,
            target.y,
        )

    def _send_navigation_goal(
        self,
        goal: FollowGoal,
        pose: PoseStamped,
        now: float,
    ) -> None:
        request = NavigateToPose.Goal()
        request.pose = pose
        token = self._next_navigation_token
        self._next_navigation_token += 1
        self._latest_navigation_token = token
        self._navigation_send_in_progress = True
        self._last_goal = goal
        self._last_goal_sent_at = now
        future = self.navigation_client.send_goal_async(request)
        future.add_done_callback(
            partial(self._navigation_response_callback, token=token)
        )

    def _navigation_response_callback(self, future: Any, token: int) -> None:
        self._navigation_send_in_progress = False
        try:
            goal_handle = future.result()
        except Exception as error:
            if token == self._latest_navigation_token:
                self._last_goal = None
                self._next_navigation_send_at = (
                    time.monotonic() + self.action_retry_delay
                )
            self._warn(f'NavigateToPose request failed: {error}')
            return
        if not goal_handle.accepted:
            if token == self._latest_navigation_token:
                self._last_goal = None
                self._next_navigation_send_at = (
                    time.monotonic() + self.action_retry_delay
                )
            self._warn('NavigateToPose goal was rejected by Nav2')
            return

        self._navigation_handles[token] = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            partial(self._navigation_result_callback, token=token)
        )
        if (
            self._shutting_down
            or not self._target_is_fresh(time.monotonic())
            or not self._navigation_enabled()
        ):
            self._cancel_navigation_handle(token, goal_handle)

    def _navigation_result_callback(self, future: Any, token: int) -> None:
        self._navigation_handles.pop(token, None)
        self._navigation_cancel_requested.discard(token)
        try:
            status = int(future.result().status)
        except Exception as error:
            self._warn(f'NavigateToPose result failed: {error}')
            return
        if status == GoalStatus.STATUS_ABORTED:
            self._next_navigation_send_at = (
                time.monotonic() + self.action_retry_delay
            )
            self._warn('Nav2 aborted an RC-car follow goal')
        if (
            token == self._latest_navigation_token
            and not self._navigation_handles
            and not self._navigation_send_in_progress
        ):
            self._last_goal = None

    def _request_navigation_cancel(self) -> None:
        for token, goal_handle in tuple(self._navigation_handles.items()):
            self._cancel_navigation_handle(token, goal_handle)

    def _cancel_navigation_handle(self, token: int, goal_handle: Any) -> None:
        if token in self._navigation_cancel_requested:
            return
        self._navigation_cancel_requested.add(token)
        future = goal_handle.cancel_goal_async()
        future.add_done_callback(
            partial(self._navigation_cancel_callback, token=token)
        )

    def _navigation_cancel_callback(self, future: Any, token: int) -> None:
        try:
            response = future.result()
        except Exception as error:
            self._navigation_cancel_requested.discard(token)
            self._warn(f'NavigateToPose cancellation failed: {error}')
            return
        if not response.goals_canceling:
            self._navigation_cancel_requested.discard(token)

    def _navigation_busy(self) -> bool:
        return bool(
            self._navigation_send_in_progress or self._navigation_handles
        )

    def _send_search_spin(self) -> None:
        request = Spin.Goal()
        request.target_yaw = float(
            self._search_direction * self.search_step_angle
        )
        request.time_allowance = DurationMessage(
            sec=int(self.spin_time_allowance),
            nanosec=int(self.spin_time_allowance % 1.0 * 1.0e9),
        )
        self._spin_send_in_progress = True
        future = self.spin_client.send_goal_async(request)
        future.add_done_callback(self._spin_response_callback)

    def _spin_response_callback(self, future: Any) -> None:
        self._spin_send_in_progress = False
        try:
            goal_handle = future.result()
        except Exception as error:
            self._warn(f'Spin request failed: {error}')
            self._next_spin_at = time.monotonic() + self.search_pause
            return
        if not goal_handle.accepted:
            self._warn('Search Spin goal was rejected by Nav2')
            self._next_spin_at = time.monotonic() + self.search_pause
            return

        self._spin_handle = goal_handle
        self._spin_cancel_requested = False
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._spin_result_callback)
        if (
            self._shutting_down
            or self._target_is_fresh(time.monotonic())
            or not self._navigation_enabled()
        ):
            self._request_spin_cancel()

    def _spin_result_callback(self, future: Any) -> None:
        self._spin_handle = None
        self._spin_cancel_requested = False
        try:
            status = int(future.result().status)
        except Exception as error:
            self._warn(f'Spin result failed: {error}')
            status = GoalStatus.STATUS_ABORTED

        now = time.monotonic()
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._search_swept_angle += self.search_step_angle
        elif not self._target_is_fresh(now):
            self._search_direction *= -1.0
            self._next_spin_at = now + self.search_retry_delay
            self._warn(
                'Search Spin did not complete; trying the opposite direction '
                'after a stopped delay.'
            )
            return
        if self._search_swept_angle >= self.search_max_total_angle:
            self._search_swept_angle = 0.0
            self._next_spin_at = now + self.search_retry_delay
            self.get_logger().warning(
                'Search sweep finished without a target; remaining stopped '
                'before another sweep.'
            )
        else:
            self._next_spin_at = now + self.search_pause

    def _request_spin_cancel(self) -> None:
        if self._spin_handle is None or self._spin_cancel_requested:
            return
        self._spin_cancel_requested = True
        future = self._spin_handle.cancel_goal_async()
        future.add_done_callback(self._spin_cancel_callback)

    def _spin_cancel_callback(self, future: Any) -> None:
        try:
            response = future.result()
        except Exception as error:
            self._spin_cancel_requested = False
            self._warn(f'Spin cancellation failed: {error}')
            return
        if not response.goals_canceling:
            self._spin_cancel_requested = False

    def _lookup_robot_pose(self) -> RobotPose | None:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                Time(),
                timeout=Duration(seconds=self.tf_timeout),
            )
        except TransformException as error:
            self._warn(f'Robot map pose is unavailable: {error}')
            return None

        orientation = transform.transform.rotation
        sin_yaw = 2.0 * (
            orientation.w * orientation.z
            + orientation.x * orientation.y
        )
        cos_yaw = 1.0 - 2.0 * (
            orientation.y * orientation.y
            + orientation.z * orientation.z
        )
        return RobotPose(
            x=float(transform.transform.translation.x),
            y=float(transform.transform.translation.y),
            yaw=math.atan2(sin_yaw, cos_yaw),
        )

    def _goal_pose_message(self, goal: FollowGoal) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = goal.x
        pose.pose.position.y = goal.y
        pose.pose.orientation.z = math.sin(goal.yaw * 0.5)
        pose.pose.orientation.w = math.cos(goal.yaw * 0.5)
        return pose

    def _report_state(self, state: str) -> None:
        if state == self._last_state:
            return
        message = String()
        message.data = state
        self.state_publisher.publish(message)
        self.get_logger().info(f'Nav2 RC-car follower state: {state}')
        self._last_state = state

    def _warn(self, message: str, interval_sec: float = 2.0) -> None:
        now = time.monotonic()
        if now - self._last_warning_at >= interval_sec:
            self.get_logger().warning(message)
            self._last_warning_at = now

    def request_stop(self) -> None:
        """Cancel both Nav2 actions before process shutdown."""
        self._shutting_down = True
        self._request_navigation_cancel()
        self._request_spin_cancel()

    def has_active_actions(self) -> bool:
        """Return whether shutdown still needs to process action callbacks."""
        return bool(
            self._navigation_busy()
            or self._spin_send_in_progress
            or self._spin_handle is not None
        )


def main() -> None:
    """Run the lightweight Nav2 action manager."""
    rclpy.init()
    node = Nav2FollowManager()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.request_stop()
        except KeyboardInterrupt:
            pass
        deadline = time.monotonic() + 2.0
        while (
            rclpy.ok()
            and node.has_active_actions()
            and time.monotonic() < deadline
        ):
            try:
                executor.spin_once(timeout_sec=0.05)
            except KeyboardInterrupt:
                break
        try:
            executor.shutdown(timeout_sec=1.0)
        except KeyboardInterrupt:
            pass
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except KeyboardInterrupt:
                pass


if __name__ == '__main__':
    main()
