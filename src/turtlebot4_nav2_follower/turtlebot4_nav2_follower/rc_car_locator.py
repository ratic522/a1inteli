"""Detect an RC car and publish its filtered position in the map frame."""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration as DurationMessage
from geometry_msgs.msg import PointStamped
from rc_car_perception.detector import V2Yolo11CarDepth
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from .geometry import (
    CameraModel,
    plausible_target_jump,
    project_pixel_to_optical_frame,
    smooth_point,
)


@dataclass(frozen=True)
class PixelDetection:
    """One usable YOLO box paired with a depth estimate."""

    center_x: float
    center_y: float
    depth_m: float
    image_width: int
    image_height: int


@dataclass(frozen=True)
class CameraCalibration:
    """Camera model with the optical frame supplied by CameraInfo."""

    model: CameraModel
    frame_id: str


class RcCarLocator(V2Yolo11CarDepth):
    """Extend the existing detector with pinhole projection and TF."""

    def __init__(self, model_path: Path) -> None:
        super().__init__(
            alignment_method='coordinate_scale',
            default_model_path=model_path,
        )

        self.declare_parameter(
            'camera_info_topic',
            'oakd/rgb/preview/camera_info',
        )
        self.declare_parameter('camera_frame_override', '')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('target_point_topic', 'rc_car/map_point')
        self.declare_parameter('target_marker_topic', 'rc_car/target_marker')
        self.declare_parameter('tf_timeout_sec', 0.10)
        self.declare_parameter('minimum_confirmations', 2)
        self.declare_parameter('filter_alpha', 0.55)
        self.declare_parameter('maximum_target_speed_mps', 3.0)
        self.declare_parameter('jump_tolerance_m', 0.35)
        self.declare_parameter('marker_lifetime_sec', 1.0)

        self.camera_info_topic = self._string_parameter('camera_info_topic')
        self.camera_frame_override = str(
            self.get_parameter('camera_frame_override').value
        )
        self.map_frame = self._string_parameter('map_frame')
        self.tf_timeout_sec = self._positive_parameter('tf_timeout_sec')
        self.minimum_confirmations = int(
            self.get_parameter('minimum_confirmations').value
        )
        self.filter_alpha = float(self.get_parameter('filter_alpha').value)
        self.maximum_target_speed = self._positive_parameter(
            'maximum_target_speed_mps'
        )
        self.jump_tolerance = self._nonnegative_parameter(
            'jump_tolerance_m'
        )
        self.marker_lifetime = self._positive_parameter(
            'marker_lifetime_sec'
        )

        if self.minimum_confirmations < 1:
            raise ValueError('minimum_confirmations must be at least 1')
        if not 0.0 < self.filter_alpha <= 1.0:
            raise ValueError('filter_alpha must be in the range (0, 1]')

        self._calibration_lock = threading.Lock()
        self._calibration: CameraCalibration | None = None
        self._frame_detections: list[PixelDetection] = []
        self._consecutive_detections = 0
        self._filtered_point: tuple[float, float, float] | None = None
        self._last_filtered_at = 0.0
        self._last_locator_warning_at = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.camera_info_subscription = self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.camera_info_callback,
            qos_profile_sensor_data,
        )
        target_point_topic = self._string_parameter('target_point_topic')
        marker_topic = self._string_parameter('target_marker_topic')
        self.target_point_publisher = self.create_publisher(
            PointStamped,
            target_point_topic,
            10,
        )
        self.target_marker_publisher = self.create_publisher(
            Marker,
            marker_topic,
            10,
        )

        self.get_logger().info(f'CameraInfo input: {self.camera_info_topic}')
        self.get_logger().info(f'Map target output: {target_point_topic}')
        self.get_logger().info(f'RViz marker output: {marker_topic}')
        self.get_logger().info(
            'Locator only calculates coordinates; it never commands motion.'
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

    def camera_info_callback(self, message: CameraInfo) -> None:
        """Store the calibrated pinhole model used by the RGB stream."""
        if message.width <= 0 or message.height <= 0:
            self._warn_locator('CameraInfo has invalid image dimensions')
            return
        model = CameraModel(
            width=int(message.width),
            height=int(message.height),
            fx=float(message.k[0]),
            fy=float(message.k[4]),
            cx=float(message.k[2]),
            cy=float(message.k[5]),
        )
        if model.fx <= 0.0 or model.fy <= 0.0:
            self._warn_locator('CameraInfo has invalid focal lengths')
            return
        frame_id = self.camera_frame_override or message.header.frame_id
        if not frame_id:
            self._warn_locator('CameraInfo frame_id is empty')
            return

        calibration = CameraCalibration(model=model, frame_id=frame_id)
        with self._calibration_lock:
            first_calibration = self._calibration is None
            self._calibration = calibration
        if first_calibration:
            self.get_logger().info(
                'Camera calibration ready: '
                f'{model.width}x{model.height}, fx={model.fx:.1f}, '
                f'fy={model.fy:.1f}, frame={frame_id}'
            )

    def rgb_callback(self, message: Any) -> None:
        """Reset the candidate list before processing one RGB frame."""
        self._frame_detections = []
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
        """Capture RC-car box centers while preserving debug drawing."""
        V2Yolo11CarDepth._draw_distance(
            image,
            box,
            sample_roi,
            class_name,
            confidence,
            distance_m,
        )
        normalized_name = class_name.lower().replace('_', '').replace(' ', '')
        if normalized_name not in {'rccar', 'car'} or distance_m is None:
            return

        center_x = (float(box[0]) + float(box[2])) * 0.5
        center_y = (float(box[1]) + float(box[3])) * 0.5
        self._frame_detections.append(
            PixelDetection(
                center_x=center_x,
                center_y=center_y,
                depth_m=float(distance_m),
                image_width=int(image.shape[1]),
                image_height=int(image.shape[0]),
            )
        )

    def _publish_nearest_distance(self, distance_m: float | None) -> None:
        """Convert the nearest completed detection into a map point."""
        rc_car_distance = (
            min(candidate.depth_m for candidate in self._frame_detections)
            if self._frame_detections
            else None
        )
        super()._publish_nearest_distance(rc_car_distance)
        if not self._frame_detections:
            self._consecutive_detections = 0
            return

        detection = min(
            self._frame_detections,
            key=lambda candidate: candidate.depth_m,
        )
        with self._calibration_lock:
            calibration = self._calibration
        if calibration is None:
            self._warn_locator(
                f'Waiting for CameraInfo on {self.camera_info_topic}'
            )
            return

        try:
            optical_xyz = project_pixel_to_optical_frame(
                detection.center_x,
                detection.center_y,
                detection.depth_m,
                detection.image_width,
                detection.image_height,
                calibration.model,
            )
            camera_point = PointStamped()
            camera_point.header.frame_id = calibration.frame_id
            camera_point.header.stamp = Time().to_msg()
            camera_point.point.x = optical_xyz[0]
            camera_point.point.y = optical_xyz[1]
            camera_point.point.z = optical_xyz[2]
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                calibration.frame_id,
                Time(),
                timeout=Duration(seconds=self.tf_timeout_sec),
            )
            map_point = do_transform_point(camera_point, transform)
        except (TransformException, ValueError) as error:
            self._warn_locator(f'RC-car map projection failed: {error}')
            return

        now = time.monotonic()
        raw_point = (
            float(map_point.point.x),
            float(map_point.point.y),
            float(map_point.point.z),
        )
        if self._filtered_point is not None and not plausible_target_jump(
            self._filtered_point[0],
            self._filtered_point[1],
            raw_point[0],
            raw_point[1],
            now - self._last_filtered_at,
            self.maximum_target_speed,
            self.jump_tolerance,
        ):
            self._warn_locator(
                'Rejected an implausible RC-car coordinate jump',
                interval_sec=1.0,
            )
            return

        self._filtered_point = smooth_point(
            self._filtered_point,
            raw_point,
            self.filter_alpha,
        )
        self._last_filtered_at = now
        self._consecutive_detections += 1
        if self._consecutive_detections < self.minimum_confirmations:
            return

        output = PointStamped()
        output.header.frame_id = self.map_frame
        output.header.stamp = self.get_clock().now().to_msg()
        output.point.x = self._filtered_point[0]
        output.point.y = self._filtered_point[1]
        output.point.z = self._filtered_point[2]
        self.target_point_publisher.publish(output)
        self._publish_marker(output)

    def _publish_marker(self, point: PointStamped) -> None:
        marker = Marker()
        marker.header = point.header
        marker.ns = 'rc_car_target'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position = point.point
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.22
        marker.scale.y = 0.22
        marker.scale.z = 0.22
        marker.color.r = 1.0
        marker.color.g = 0.15
        marker.color.b = 0.05
        marker.color.a = 0.95
        marker.lifetime = DurationMessage(
            sec=int(self.marker_lifetime),
            nanosec=int(self.marker_lifetime % 1.0 * 1.0e9),
        )
        self.target_marker_publisher.publish(marker)

    def _warn_locator(
        self,
        message: str,
        interval_sec: float = 2.0,
    ) -> None:
        now = time.monotonic()
        if now - self._last_locator_warning_at >= interval_sec:
            self.get_logger().warning(message)
            self._last_locator_warning_at = now


def main() -> None:
    """Run the detector and TF locator in a responsive ROS executor."""
    rclpy.init()
    node: RcCarLocator | None = None
    executor: SingleThreadedExecutor | None = None
    try:
        package_share = Path(get_package_share_directory('rc_car_perception'))
        node = RcCarLocator(package_share / 'models' / 'best.pt')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if executor is not None:
            try:
                executor.shutdown(timeout_sec=1.0)
            except KeyboardInterrupt:
                pass
        if node is not None:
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
