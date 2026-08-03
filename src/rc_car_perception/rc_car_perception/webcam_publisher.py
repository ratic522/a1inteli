"""Publish a fixed USB webcam as a ROS 2 raw image topic."""

from __future__ import annotations

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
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
        self.publisher = self.create_publisher(Image, image_topic, 10)
        self.capture = cv2.VideoCapture(camera_index, cv2.CAP_V4L2)
        self.capture.set(
            cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG")
        )
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.capture.set(cv2.CAP_PROP_FPS, fps)
        if not self.capture.isOpened():
            raise RuntimeError(
                f"Could not open /dev/video{camera_index}. Close other webcam "
                "programs and check the camera index."
            )

        ok, frame = self.capture.read()
        if not ok or frame is None:
            self.capture.release()
            raise RuntimeError(f"Could not read /dev/video{camera_index}")
        actual_height, actual_width = frame.shape[:2]
        if (actual_width, actual_height) != (self.width, self.height):
            self.capture.release()
            raise RuntimeError(
                f"Camera returned {actual_width}x{actual_height}, expected "
                f"the calibrated {self.width}x{self.height}."
            )

        self.timer = self.create_timer(1.0 / fps, self.publish_frame)
        self.get_logger().info(
            f"Publishing /dev/video{camera_index} at "
            f"{self.width}x{self.height} to {image_topic}"
        )

    def publish_frame(self) -> None:
        ok, frame = self.capture.read()
        if not ok or frame is None:
            self.get_logger().warning("Failed to read a webcam frame")
            return
        message = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frame_id
        self.publisher.publish(message)

    def destroy_node(self) -> None:
        self.capture.release()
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
