"""Publish a fixed USB webcam as a ROS 2 raw image topic."""

from __future__ import annotations

from pathlib import Path
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class WebcamPublisher(Node):
    """Capture a fixed V4L2 camera at the calibrated resolution."""

    def __init__(self) -> None:
        super().__init__("fixed_webcam_publisher")
        self.declare_parameter("camera_index", 2)
        self.declare_parameter("width", 1280)
        self.declare_parameter("height", 720)
        self.declare_parameter("fps", 30.0)
        self.declare_parameter("image_topic", "/external_camera/image_raw")
        self.declare_parameter("frame_id", "external_camera")

        camera_index = int(self.get_parameter("camera_index").value)
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        fps = float(self.get_parameter("fps").value)
        image_topic = str(self.get_parameter("image_topic").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        if self.width <= 0 or self.height <= 0 or fps <= 0.0:
            raise ValueError("width, height, and fps must be positive")

        self.bridge = CvBridge()
        self.publisher = self.create_publisher(
            Image, image_topic, qos_profile_sensor_data
        )
        self.preferred_camera_index = camera_index
        self.fps = fps
        self.image_topic = image_topic
        self.last_reconnect_attempt = 0.0
        self.last_warning_time = 0.0
        self.capture, selected_index, self.pending_frame = self._open_camera(
            camera_index, self.width, self.height, fps
        )
        actual_height, actual_width = self.pending_frame.shape[:2]
        if (actual_width, actual_height) != (self.width, self.height):
            self.capture.release()
            raise RuntimeError(
                f"Camera returned {actual_width}x{actual_height}, expected "
                f"the calibrated {self.width}x{self.height}."
            )

        self.capture_running = True
        self.capture_thread = threading.Thread(
            target=self.capture_loop,
            name="fixed_webcam_capture",
            daemon=True,
        )
        self.capture_thread.start()
        self.get_logger().info(
            f"Publishing /dev/video{selected_index} at "
            f"{self.width}x{self.height} to {image_topic}"
        )

    @staticmethod
    def _camera_name(index: int) -> str:
        try:
            return Path(
                f"/sys/class/video4linux/video{index}/name"
            ).read_text(encoding="utf-8", errors="ignore").strip()
        except OSError:
            return ""

    @classmethod
    def _open_camera(
        cls,
        preferred_index: int,
        width: int,
        height: int,
        fps: float,
    ) -> tuple[cv2.VideoCapture, int, np.ndarray]:
        existing = [
            index
            for index in range(10)
            if Path(f"/dev/video{index}").exists()
        ]
        usb_webcams = [
            index
            for index in existing
            if "web camera" in cls._camera_name(index).lower()
            or "webcam" in cls._camera_name(index).lower()
        ]
        candidates: list[int] = []
        if preferred_index in existing:
            candidates.append(preferred_index)
        for index in usb_webcams:
            if index not in candidates:
                candidates.append(index)

        for index in candidates:
            capture = cv2.VideoCapture(index, cv2.CAP_V4L2)
            if not capture.isOpened():
                capture.release()
                continue
            capture.set(
                cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG")
            )
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            capture.set(cv2.CAP_PROP_FPS, fps)
            ok, frame = capture.read()
            if not ok or frame is None:
                capture.release()
                continue
            actual_height, actual_width = frame.shape[:2]
            if (actual_width, actual_height) != (width, height):
                capture.release()
                continue
            return capture, index, frame

        names = {
            index: cls._camera_name(index) for index in existing
        }
        raise RuntimeError(
            f"No usable {width}x{height} USB webcam found; "
            f"preferred={preferred_index}, devices={names}. Close other "
            "webcam programs and reconnect the USB camera if necessary."
        )

    def capture_loop(self) -> None:
        frame = self.pending_frame
        self.pending_frame = None
        while self.capture_running and rclpy.ok():
            if frame is not None:
                self._publish_image(frame)
                frame = None
            if self.capture is None:
                frame = self._try_reconnect()
                time.sleep(0.05)
                continue
            ok, captured = self.capture.read()
            if ok and captured is not None:
                frame = captured
                continue
            if not self.capture_running or not rclpy.ok():
                break
            self._warn_throttled(
                "Webcam disappeared or stopped producing frames; "
                "searching for the USB camera again."
            )
            self.capture.release()
            self.capture = None

    def _publish_image(self, frame: np.ndarray) -> None:
        message = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frame_id
        self.publisher.publish(message)

    def _warn_throttled(self, message: str, interval_sec: float = 2.0) -> None:
        now = time.monotonic()
        if now - self.last_warning_time >= interval_sec:
            self.get_logger().warning(message)
            self.last_warning_time = now

    def _try_reconnect(self) -> np.ndarray | None:
        now = time.monotonic()
        if now - self.last_reconnect_attempt < 1.0:
            return None
        self.last_reconnect_attempt = now
        try:
            capture, selected_index, frame = self._open_camera(
                self.preferred_camera_index,
                self.width,
                self.height,
                self.fps,
            )
        except RuntimeError as error:
            self._warn_throttled(str(error))
            return None
        self.capture = capture
        self.get_logger().info(
            f"Reconnected /dev/video{selected_index} at "
            f"{self.width}x{self.height}"
        )
        return frame

    def destroy_node(self) -> None:
        self.capture_running = False
        if self.capture is not None:
            self.capture.release()
        if self.capture_thread.is_alive():
            self.capture_thread.join(timeout=2.0)
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node: WebcamPublisher | None = None
    try:
        node = WebcamPublisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
