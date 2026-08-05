"""Detect floor objects in a fixed camera and publish map-frame positions."""

from __future__ import annotations

import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import CompressedImage, Image
from ultralytics import YOLO
from visualization_msgs.msg import Marker, MarkerArray

from .detector import DEFAULT_MODEL_PATH
from .homography import load_calibration, pixel_to_map


Detection = tuple[int, str, float, float, float, float, float]


class FixedCameraHomographyDetector(Node):
    """Convert bounding-box floor contacts to the map frame."""

    def __init__(self) -> None:
        super().__init__("fixed_camera_homography_detector")
        self.bridge = CvBridge()
        self.last_warning_time = 0.0

        self.declare_parameter("model_path", str(DEFAULT_MODEL_PATH))
        self.declare_parameter("homography_path", "")
        self.declare_parameter("image_topic", "/external_camera/image_raw")
        self.declare_parameter("compressed_input", False)
        self.declare_parameter("confidence", 0.70)
        self.declare_parameter("point_confidence", 0.70)
        self.declare_parameter("image_size", 640)
        self.declare_parameter("device", "")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter(
            "point_topic", "/external_camera/rc_car_map_point"
        )
        self.declare_parameter(
            "marker_topic", "/external_camera/detection_markers"
        )
        self.declare_parameter(
            "annotated_topic", "/external_camera/homography/image_raw"
        )

        model_path = Path(self._string_parameter("model_path")).expanduser()
        calibration_path_value = self._string_parameter("homography_path")
        if not calibration_path_value:
            raise ValueError(
                "homography_path is required. Run homography_calibrator first."
            )
        calibration_path = Path(calibration_path_value).expanduser()
        self.image_topic = self._string_parameter("image_topic")
        self.compressed_input = self._bool_parameter("compressed_input")
        self.confidence = self._double_parameter("confidence")
        self.point_confidence = self._double_parameter("point_confidence")
        self.image_size = self._integer_parameter("image_size")
        self.device = self._string_parameter("device")
        self.map_frame = self._string_parameter("map_frame")

        if not model_path.is_file():
            raise FileNotFoundError(f"YOLO weights not found: {model_path}")
        self.homography, self.calibration_width, self.calibration_height = (
            load_calibration(calibration_path)
        )
        self.model = YOLO(str(model_path))
        if self.model.task != "detect":
            raise ValueError(
                f"Expected detection weights, got {self.model.task!r}"
            )
        names = self.model.names
        self.class_names = (
            dict(enumerate(names)) if isinstance(names, list) else names
        )
        self.target_class_ids = []
        self.rc_car_class_ids = []
        for class_id, class_name in self.class_names.items():
            normalized = class_name.lower().replace("_", "").replace(" ", "")
            if normalized in {"rccar", "car", "dummy"}:
                self.target_class_ids.append(int(class_id))
            if normalized in {"rccar", "car"}:
                self.rc_car_class_ids.append(int(class_id))
        if not self.target_class_ids:
            raise ValueError(
                f"RCcar/car/dummy classes not found: {self.class_names}"
            )
        if not self.rc_car_class_ids:
            raise ValueError(
                f"RCcar/car classes not found: {self.class_names}"
            )

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        message_type = CompressedImage if self.compressed_input else Image
        self.subscription = self.create_subscription(
            message_type, self.image_topic, self.image_callback, sensor_qos
        )
        self.point_publisher = self.create_publisher(
            PointStamped, self._string_parameter("point_topic"), 10
        )
        self.marker_publisher = self.create_publisher(
            MarkerArray, self._string_parameter("marker_topic"), 10
        )
        self.image_publisher = self.create_publisher(
            Image,
            self._string_parameter("annotated_topic"),
            sensor_qos,
        )

        self.get_logger().info(f"Fixed camera input: {self.image_topic}")
        self.get_logger().info(
            "Calibration resolution: "
            f"{self.calibration_width}x{self.calibration_height}"
        )
        self.get_logger().info(
            f"Publishing coordinates in frame: {self.map_frame}"
        )

    def _string_parameter(self, name: str) -> str:
        return self.get_parameter(name).get_parameter_value().string_value

    def _bool_parameter(self, name: str) -> bool:
        return self.get_parameter(name).get_parameter_value().bool_value

    def _double_parameter(self, name: str) -> float:
        return self.get_parameter(name).get_parameter_value().double_value

    def _integer_parameter(self, name: str) -> int:
        return self.get_parameter(name).get_parameter_value().integer_value

    def _warn_throttled(self, message: str, interval_sec: float = 2.0) -> None:
        now = time.monotonic()
        if now - self.last_warning_time >= interval_sec:
            self.get_logger().warning(message)
            self.last_warning_time = now

    def _decode(self, message: CompressedImage | Image) -> np.ndarray:
        if isinstance(message, CompressedImage):
            return self.bridge.compressed_imgmsg_to_cv2(message, "bgr8")
        return self.bridge.imgmsg_to_cv2(message, "bgr8")

    def _predict(self, frame: np.ndarray) -> Any:
        options: dict[str, Any] = {
            "source": frame,
            "classes": self.rc_car_class_ids,
            "conf": self.confidence,
            "imgsz": self.image_size,
            "max_det": 1,
            "verbose": False,
        }
        if self.device:
            options["device"] = self.device
        return self.model.predict(**options)[0]

    def image_callback(self, message: CompressedImage | Image) -> None:
        try:
            frame = self._decode(message)
        except Exception as error:
            self._warn_throttled(f"Image conversion failed: {error}")
            return
        height, width = frame.shape[:2]
        calibration_size = (
            self.calibration_width,
            self.calibration_height,
        )
        if (width, height) != calibration_size:
            self._warn_throttled(
                f"Input is {width}x{height}, but calibration is "
                f"{self.calibration_width}x"
                f"{self.calibration_height}; refusing "
                "to publish incorrect map coordinates."
            )
            return
        try:
            result = self._predict(frame)
            annotated = result.plot()
        except Exception as error:
            self._warn_throttled(f"YOLO inference failed: {error}")
            return

        detections: list[Detection] = []
        boxes = result.boxes
        if boxes is not None and len(boxes) > 0:
            for box, confidence, class_id in zip(
                boxes.xyxy.cpu().numpy(),
                boxes.conf.cpu().numpy(),
                boxes.cls.cpu().numpy().astype(int),
            ):
                x1, _y1, x2, y2 = [float(value) for value in box]
                u, v = (x1 + x2) * 0.5, y2
                try:
                    map_x, map_y = pixel_to_map(u, v, self.homography)
                except ValueError as error:
                    self._warn_throttled(str(error))
                    continue
                class_name = self.class_names.get(class_id, str(class_id))
                detections.append(
                    (
                        class_id,
                        class_name,
                        float(confidence),
                        u,
                        v,
                        map_x,
                        map_y,
                    )
                )
                contact_pixel = (int(round(u)), int(round(v)))
                cv2.circle(
                    annotated, contact_pixel, 6, (0, 0, 255), -1
                )
                cv2.putText(
                    annotated, f"map ({map_x:.2f}, {map_y:.2f})",
                    (int(round(u)) + 8, max(20, int(round(v)) - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2,
                    cv2.LINE_AA,
                )

        rc_cars = [
            item
            for item in detections
            if item[0] in self.rc_car_class_ids
            and item[2] >= self.point_confidence
        ]
        if rc_cars:
            best = max(rc_cars, key=lambda item: item[2])
            point = PointStamped()
            point.header.stamp = message.header.stamp
            point.header.frame_id = self.map_frame
            point.point.x = best[5]
            point.point.y = best[6]
            point.point.z = 0.0
            self.point_publisher.publish(point)

        self._publish_markers(detections, message)
        output = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
        output.header = message.header
        self.image_publisher.publish(output)

    def _publish_markers(
        self,
        detections: list[Detection],
        source_message: CompressedImage | Image,
    ) -> None:
        marker_array = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        marker_array.markers.append(clear)
        for index, detection in enumerate(detections):
            _, class_name, confidence, _u, _v, map_x, map_y = detection
            marker = Marker()
            marker.header.stamp = source_message.header.stamp
            marker.header.frame_id = self.map_frame
            marker.ns = "external_camera_detections"
            marker.id = index
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = map_x
            marker.pose.position.y = map_y
            marker.pose.position.z = 0.10
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = 0.20
            marker.color.r = 1.0 if class_name.lower() != "dummy" else 0.2
            marker.color.g = 0.2 if class_name.lower() != "dummy" else 0.6
            marker.color.b = 0.2
            marker.color.a = 0.9
            marker.text = f"{class_name} {confidence:.2f}"
            marker_array.markers.append(marker)
        self.marker_publisher.publish(marker_array)


def main() -> None:
    rclpy.init()
    node: FixedCameraHomographyDetector | None = None
    try:
        node = FixedCameraHomographyDetector()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
