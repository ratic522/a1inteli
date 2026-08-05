"""Shared YOLO11 v2 car-depth node supporting three image alignment methods."""

from __future__ import annotations

import math
import threading
import time
from pathlib import Path
from typing import Any

import cv2
import message_filters
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Float32
from ultralytics import YOLO


DEFAULT_MODEL_PATH = (
    Path(get_package_share_directory("rc_car_perception")) / "models" / "best.pt"
)

DEFAULT_RGB_TOPIC = "/robot1/oakd/rgb/image_raw/compressed"
PREVIEW_RGB_TOPIC = "/robot1/oakd/rgb/preview/image_raw"
DEFAULT_DEPTH_TOPIC = "/robot1/oakd/stereo/image_raw"
DEFAULT_IMAGE_OUTPUT_TOPIC = "/robot1/yolo/v2_car_depth/image_raw"
DEFAULT_DISTANCE_OUTPUT_TOPIC = "/robot1/yolo/v2_car_distance_m"
PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"

ALIGNMENT_CONFIGS = {
    "original": {
        "node_name": "v2_depth_method1_original",
        "rgb_topic": DEFAULT_RGB_TOPIC,
        "image_output": "/robot1/yolo/compare/original/image_raw",
        "distance_output": "/robot1/yolo/compare/original/distance_m",
        "rgb_message_type": CompressedImage,
    },
    "resize_rgb": {
        "node_name": "v2_depth_method2_resize_rgb",
        "rgb_topic": PREVIEW_RGB_TOPIC,
        "image_output": "/robot1/yolo/compare/resize_rgb/image_raw",
        "distance_output": "/robot1/yolo/compare/resize_rgb/distance_m",
        "rgb_message_type": Image,
    },
    "resize_depth": {
        "node_name": "v2_depth_method3_resize_depth",
        "rgb_topic": PREVIEW_RGB_TOPIC,
        "image_output": "/robot1/yolo/compare/resize_depth/image_raw",
        "distance_output": "/robot1/yolo/compare/resize_depth/distance_m",
        "rgb_message_type": Image,
    },
    "coordinate_scale": {
        "node_name": "v2_depth_method4_coordinate_scale",
        "rgb_topic": PREVIEW_RGB_TOPIC,
        "image_output": "/robot1/yolo/compare/coordinate_scale/image_raw",
        "distance_output": "/robot1/yolo/compare/coordinate_scale/distance_m",
        "rgb_message_type": Image,
    },
}


def stamp_to_seconds(message: Any) -> float:
    stamp = message.header.stamp
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


class V2Yolo11CarDepth(Node):
    def __init__(
        self,
        alignment_method: str = "original",
        default_model_path: Path | None = None,
    ) -> None:
        if alignment_method not in ALIGNMENT_CONFIGS:
            raise ValueError(
                f"Unknown alignment method {alignment_method!r}; "
                f"choose one of {tuple(ALIGNMENT_CONFIGS)}"
            )
        config = ALIGNMENT_CONFIGS[alignment_method]
        super().__init__(config["node_name"])
        self.alignment_method = alignment_method
        self.bridge = CvBridge()
        self.latest_depth_m: np.ndarray | None = None
        self.latest_depth_stamp = 0.0
        self.latest_depth_received_at = 0.0
        self._depth_lock = threading.Lock()
        self.frame_count = 0
        self.smoothed_fps = 0.0
        self.last_frame_started_at = 0.0
        self.last_warning_time = 0.0
        self._sync_pair_lock = threading.Lock()
        self._sync_pair_event = threading.Event()
        self._sync_stop_event = threading.Event()
        self._pending_synced_pair: tuple[
            CompressedImage | Image,
            CompressedImage | Image,
            float,
        ] | None = None
        self._sync_worker_thread: threading.Thread | None = None
        self._latest_sync_rgb: (
            tuple[CompressedImage | Image, float] | None
        ) = None
        self._latest_sync_depth: (
            tuple[CompressedImage | Image, float] | None
        ) = None
        self._last_exact_sync_at = time.monotonic()
        self._last_queued_rgb_message: CompressedImage | Image | None = None
        self._last_sync_fallback_log_time = 0.0

        model_path = default_model_path or DEFAULT_MODEL_PATH
        self.declare_parameter("model_path", str(model_path))
        self.declare_parameter("confidence", 0.70)
        self.declare_parameter("image_size", 448)
        self.declare_parameter("maximum_detections", 300)
        self.declare_parameter("device", "")
        self.declare_parameter("depth_roi_ratio", 0.30)
        self.declare_parameter("minimum_depth_m", 0.05)
        self.declare_parameter("maximum_depth_m", 10.0)
        self.declare_parameter("maximum_depth_age_sec", 0.50)
        self.declare_parameter("synchronize_rgb_depth", False)
        self.declare_parameter("sync_queue_size", 3)
        self.declare_parameter("sync_slop_sec", 0.20)
        self.declare_parameter("sync_fallback_timeout_sec", 0.50)
        self.declare_parameter("sync_fallback_arrival_slop_sec", 0.25)
        self.declare_parameter("rgb_topic", config["rgb_topic"])
        self.declare_parameter("depth_topic", DEFAULT_DEPTH_TOPIC)
        self.declare_parameter("image_output_topic", config["image_output"])
        self.declare_parameter(
            "distance_output_topic", config["distance_output"]
        )

        self.model_path = Path(
            self.get_parameter("model_path").get_parameter_value().string_value
        ).expanduser()
        self.confidence = (
            self.get_parameter("confidence").get_parameter_value().double_value
        )
        self.image_size = (
            self.get_parameter("image_size").get_parameter_value().integer_value
        )
        self.maximum_detections = int(
            self.get_parameter("maximum_detections").value
        )
        self.device = self.get_parameter("device").get_parameter_value().string_value
        self.depth_roi_ratio = (
            self.get_parameter("depth_roi_ratio").get_parameter_value().double_value
        )
        self.minimum_depth_m = (
            self.get_parameter("minimum_depth_m").get_parameter_value().double_value
        )
        self.maximum_depth_m = (
            self.get_parameter("maximum_depth_m").get_parameter_value().double_value
        )
        self.maximum_depth_age_sec = (
            self.get_parameter("maximum_depth_age_sec")
            .get_parameter_value()
            .double_value
        )
        self.synchronize_rgb_depth = bool(
            self.get_parameter("synchronize_rgb_depth").value
        )
        self.sync_queue_size = int(
            self.get_parameter("sync_queue_size").value
        )
        self.sync_slop_sec = float(self.get_parameter("sync_slop_sec").value)
        self.sync_fallback_timeout_sec = float(
            self.get_parameter("sync_fallback_timeout_sec").value
        )
        self.sync_fallback_arrival_slop_sec = float(
            self.get_parameter("sync_fallback_arrival_slop_sec").value
        )
        self.rgb_topic = (
            self.get_parameter("rgb_topic").get_parameter_value().string_value
        )
        self.depth_topic = (
            self.get_parameter("depth_topic").get_parameter_value().string_value
        )
        self.image_output_topic = (
            self.get_parameter("image_output_topic")
            .get_parameter_value()
            .string_value
        )
        self.distance_output_topic = (
            self.get_parameter("distance_output_topic")
            .get_parameter_value()
            .string_value
        )

        if not self.model_path.is_file():
            raise FileNotFoundError(f"YOLO weights not found: {self.model_path}")
        if not 0.0 < self.depth_roi_ratio <= 1.0:
            raise ValueError("depth_roi_ratio must be in the range (0, 1].")
        if self.sync_queue_size <= 0:
            raise ValueError("sync_queue_size must be positive.")
        if self.maximum_detections <= 0:
            raise ValueError("maximum_detections must be positive.")
        if self.sync_slop_sec < 0.0:
            raise ValueError("sync_slop_sec must be nonnegative.")
        if self.sync_fallback_timeout_sec <= 0.0:
            raise ValueError("sync_fallback_timeout_sec must be positive.")
        if self.sync_fallback_arrival_slop_sec <= 0.0:
            raise ValueError(
                "sync_fallback_arrival_slop_sec must be positive."
            )

        self.get_logger().info(f"Loading YOLO11 v2: {self.model_path}")
        self.model = YOLO(str(self.model_path))
        if self.model.task != "detect":
            raise ValueError(
                f"Expected a detection checkpoint, got task={self.model.task!r}"
            )
        self.target_class_ids = self._find_target_class_ids(self.model.names)
        self.class_names = (
            dict(enumerate(self.model.names))
            if isinstance(self.model.names, list)
            else self.model.names
        )

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        depth_message_type = (
            CompressedImage
            if self.depth_topic.endswith("/compressedDepth")
            else Image
        )
        rgb_message_type = (
            CompressedImage
            if self.rgb_topic.endswith("/compressed")
            else config["rgb_message_type"]
        )
        self.depth_subscription = None
        self.rgb_subscription = None
        self.depth_filter = None
        self.rgb_filter = None
        self.rgb_depth_synchronizer = None
        if self.synchronize_rgb_depth:
            # The synchronized callback only replaces one pending pair. YOLO runs
            # in a worker so slow inference cannot fill a ROS callback queue with
            # seconds-old images.
            self.rgb_filter = message_filters.Subscriber(
                self,
                rgb_message_type,
                self.rgb_topic,
                qos_profile=sensor_qos,
            )
            self.depth_filter = message_filters.Subscriber(
                self,
                depth_message_type,
                self.depth_topic,
                qos_profile=sensor_qos,
            )
            self.rgb_depth_synchronizer = (
                message_filters.ApproximateTimeSynchronizer(
                    [self.rgb_filter, self.depth_filter],
                    queue_size=self.sync_queue_size,
                    slop=self.sync_slop_sec,
                )
            )
            self.rgb_depth_synchronizer.registerCallback(
                self._synced_rgb_depth_callback
            )
            self.rgb_filter.registerCallback(self._sync_rgb_input_callback)
            self.depth_filter.registerCallback(
                self._sync_depth_input_callback
            )
            self._sync_worker_thread = threading.Thread(
                target=self._sync_worker,
                name=f"{self.get_name()}_latest_pair",
                daemon=True,
            )
            self._sync_worker_thread.start()
        else:
            # YOLO inference is much slower than copying one depth frame. Separate
            # callback groups let a MultiThreadedExecutor keep depth current while
            # RGB inference is running.
            self.depth_callback_group = MutuallyExclusiveCallbackGroup()
            self.rgb_callback_group = MutuallyExclusiveCallbackGroup()
            self.depth_subscription = self.create_subscription(
                depth_message_type,
                self.depth_topic,
                self.depth_callback,
                sensor_qos,
                callback_group=self.depth_callback_group,
            )
            self.rgb_subscription = self.create_subscription(
                rgb_message_type,
                self.rgb_topic,
                self.rgb_callback,
                sensor_qos,
                callback_group=self.rgb_callback_group,
            )
        self.image_publisher = self.create_publisher(
            Image,
            self.image_output_topic,
            sensor_qos,
        )
        self.distance_publisher = self.create_publisher(
            Float32,
            self.distance_output_topic,
            10,
        )

        self.get_logger().info(
            f"Target classes: "
            f"{[(class_id, self.class_names[class_id]) for class_id in self.target_class_ids]}"
        )
        self.get_logger().info(f"Confidence threshold: {self.confidence:.2f}")
        self.get_logger().info(f"Alignment method: {self.alignment_method}")
        self.get_logger().info(f"RGB input: {self.rgb_topic}")
        self.get_logger().info(f"Depth input: {self.depth_topic}")
        if self.synchronize_rgb_depth:
            self.get_logger().info(
                "RGB-depth synchronization: enabled "
                f"(queue={self.sync_queue_size}, "
                f"slop={self.sync_slop_sec:.3f}s, "
                "latest matched pair only, "
                f"arrival fallback={self.sync_fallback_timeout_sec:.2f}s)"
            )
        else:
            self.get_logger().info("RGB-depth synchronization: disabled")
        self.get_logger().info(f"rqt_image_view: {self.image_output_topic}")
        self.get_logger().info(
            f"rqt_plot: {self.distance_output_topic}/data"
        )

    @staticmethod
    def _find_target_class_ids(names: dict[int, str] | list[str]) -> list[int]:
        name_map = dict(enumerate(names)) if isinstance(names, list) else names
        target_ids: list[int] = []
        for class_id, class_name in name_map.items():
            normalized = class_name.lower().replace("_", "").replace(" ", "")
            if normalized in {"rccar", "car", "dummy"}:
                target_ids.append(int(class_id))
        if not target_ids:
            raise ValueError(
                f"RCcar/dummy classes were not found in model classes: {name_map}"
            )
        return target_ids

    def _warn_throttled(self, message: str, interval_sec: float = 2.0) -> None:
        now = time.monotonic()
        if now - self.last_warning_time >= interval_sec:
            self.get_logger().warning(message)
            self.last_warning_time = now

    def depth_callback(self, message: CompressedImage | Image) -> None:
        """Convert raw 16UC1 or compressedDepth uint16 millimeters to meters."""
        depth_mm = self._decode_depth(message)
        if depth_mm is not None:
            self._store_depth(depth_mm, message)

    def _decode_depth(
        self, message: CompressedImage | Image
    ) -> np.ndarray | None:
        """Decode raw or compressedDepth data without blocking a ROS callback."""
        if isinstance(message, Image):
            try:
                depth_mm = self.bridge.imgmsg_to_cv2(
                    message, desired_encoding="passthrough"
                )
            except Exception as error:
                self._warn_throttled(f"Raw depth conversion failed: {error}")
                return None
            if depth_mm.dtype != np.uint16 or depth_mm.ndim != 2:
                self._warn_throttled(
                    f"Raw depth has unexpected shape/dtype: "
                    f"{depth_mm.shape}, {depth_mm.dtype}; expected 2-D uint16."
                )
                return None
            return depth_mm

        # Optional compressedDepth path when depth_topic is overridden.
        if "16UC1" not in message.format or "compressedDepth" not in message.format:
            self._warn_throttled(
                f"Unsupported compressed depth format: {message.format!r}; "
                "expected '16UC1; compressedDepth'."
            )
            return None

        # compressed_depth_image_transport prepends a small configuration header.
        # Locate the PNG signature instead of relying on a version-specific header size.
        compressed_data = bytes(message.data)
        png_offset = compressed_data.find(PNG_SIGNATURE)
        if png_offset < 0:
            self._warn_throttled("PNG payload was not found in compressedDepth data.")
            return None

        png_array = np.frombuffer(compressed_data[png_offset:], dtype=np.uint8)
        depth_mm = cv2.imdecode(png_array, cv2.IMREAD_UNCHANGED)
        if depth_mm is None:
            self._warn_throttled("OpenCV failed to decode the compressedDepth PNG.")
            return None
        if depth_mm.dtype != np.uint16 or depth_mm.ndim != 2:
            self._warn_throttled(
                f"Decoded depth has unexpected shape/dtype: "
                f"{depth_mm.shape}, {depth_mm.dtype}; expected 2-D uint16."
            )
            return None

        return depth_mm

    def _store_depth(
        self,
        depth_mm: np.ndarray,
        message: CompressedImage | Image,
        received_at: float | None = None,
    ) -> None:
        """Atomically replace the depth image and its timing metadata."""
        depth_m = depth_mm.astype(np.float32) / 1000.0
        stamp = stamp_to_seconds(message)
        if received_at is None:
            received_at = time.monotonic()
        with self._depth_lock:
            self.latest_depth_m = depth_m
            self.latest_depth_stamp = stamp
            self.latest_depth_received_at = received_at

    def _synced_rgb_depth_callback(
        self,
        rgb_message: CompressedImage | Image,
        depth_message: CompressedImage | Image,
    ) -> None:
        """Keep only the newest time-matched pair for the inference worker."""
        received_at = time.monotonic()
        with self._sync_pair_lock:
            self._last_exact_sync_at = received_at
            if rgb_message is self._last_queued_rgb_message:
                return
            self._last_queued_rgb_message = rgb_message
            self._pending_synced_pair = (
                rgb_message,
                depth_message,
                received_at,
            )
            self._sync_pair_event.set()

    def _sync_rgb_input_callback(
        self, message: CompressedImage | Image
    ) -> None:
        """Track RGB arrival so header-sync stalls can fall back safely."""
        with self._sync_pair_lock:
            self._latest_sync_rgb = (message, time.monotonic())
        self._try_queue_arrival_fallback()

    def _sync_depth_input_callback(
        self, message: CompressedImage | Image
    ) -> None:
        """Track depth arrival so header-sync stalls can fall back safely."""
        with self._sync_pair_lock:
            self._latest_sync_depth = (message, time.monotonic())
        self._try_queue_arrival_fallback()

    def _try_queue_arrival_fallback(self) -> None:
        """Pair locally co-arriving frames when sensor header clocks diverge."""
        now = time.monotonic()
        used_fallback = False
        arrival_delta = 0.0
        with self._sync_pair_lock:
            if now - self._last_exact_sync_at < self.sync_fallback_timeout_sec:
                return
            if self._latest_sync_rgb is None or self._latest_sync_depth is None:
                return
            rgb_message, rgb_received_at = self._latest_sync_rgb
            depth_message, depth_received_at = self._latest_sync_depth
            arrival_delta = abs(rgb_received_at - depth_received_at)
            if arrival_delta > self.sync_fallback_arrival_slop_sec:
                return
            if rgb_message is self._last_queued_rgb_message:
                return
            self._last_queued_rgb_message = rgb_message
            self._pending_synced_pair = (
                rgb_message,
                depth_message,
                max(rgb_received_at, depth_received_at),
            )
            self._sync_pair_event.set()
            used_fallback = True

        if (
            used_fallback
            and now - self._last_sync_fallback_log_time >= 5.0
        ):
            self.get_logger().warning(
                "RGB/depth header synchronization stalled; using latest "
                f"locally matched pair (arrival delta={arrival_delta:.3f}s)."
            )
            self._last_sync_fallback_log_time = now

    def _sync_worker(self) -> None:
        """Decode and infer outside executor callbacks, dropping queued history."""
        while not self._sync_stop_event.is_set():
            self._sync_pair_event.wait(timeout=0.1)
            if self._sync_stop_event.is_set():
                break

            with self._sync_pair_lock:
                pair = self._pending_synced_pair
                self._pending_synced_pair = None
                if pair is None:
                    self._sync_pair_event.clear()
                    continue

            rgb_message, depth_message, received_at = pair
            depth_mm = self._decode_depth(depth_message)
            if depth_mm is not None:
                self._store_depth(depth_mm, depth_message, received_at)
                self.rgb_callback(rgb_message)

            with self._sync_pair_lock:
                if self._pending_synced_pair is None:
                    self._sync_pair_event.clear()

    def destroy_node(self) -> bool:
        """Stop the synchronized inference worker before destroying ROS handles."""
        self._sync_stop_event.set()
        self._sync_pair_event.set()
        worker = self._sync_worker_thread
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=2.0)
        return super().destroy_node()

    def _predict(self, frame: np.ndarray) -> Any:
        options: dict[str, Any] = {
            "source": frame,
            "classes": self.target_class_ids,
            "conf": self.confidence,
            "imgsz": self.image_size,
            "max_det": self.maximum_detections,
            "verbose": False,
        }
        if self.device:
            options["device"] = self.device
        return self.model.predict(**options)[0]

    def _decode_rgb(self, message: CompressedImage | Image) -> np.ndarray:
        if isinstance(message, CompressedImage):
            return self.bridge.compressed_imgmsg_to_cv2(
                message, desired_encoding="bgr8"
            )
        return self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")

    def _align_rgb_and_depth(
        self,
        frame: np.ndarray,
        depth_m: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Apply exactly one of the three comparison alignment strategies."""
        if self.alignment_method in {"original", "coordinate_scale"}:
            return frame, depth_m

        if self.alignment_method == "resize_rgb":
            depth_height, depth_width = depth_m.shape[:2]
            resized_rgb = cv2.resize(
                frame,
                (depth_width, depth_height),
                interpolation=cv2.INTER_LINEAR,
            )
            return resized_rgb, depth_m

        rgb_height, rgb_width = frame.shape[:2]
        resized_depth = cv2.resize(
            depth_m,
            (rgb_width, rgb_height),
            interpolation=cv2.INTER_NEAREST,
        )
        return frame, resized_depth

    def _distance_in_box(
        self,
        xyxy: np.ndarray,
        rgb_shape: tuple[int, ...],
        depth_m: np.ndarray,
    ) -> tuple[float | None, tuple[int, int, int, int]]:
        """Measure median depth in a small central portion of an RGB box."""
        rgb_height, rgb_width = rgb_shape[:2]
        depth_height, depth_width = depth_m.shape[:2]
        x1, y1, x2, y2 = [float(value) for value in xyxy]

        box_width = max(1.0, x2 - x1)
        box_height = max(1.0, y2 - y1)
        center_x = (x1 + x2) * 0.5
        center_y = (y1 + y2) * 0.5
        half_roi_width = max(2.0, box_width * self.depth_roi_ratio * 0.5)
        half_roi_height = max(2.0, box_height * self.depth_roi_ratio * 0.5)

        rgb_roi = (
            max(0, int(round(center_x - half_roi_width))),
            max(0, int(round(center_y - half_roi_height))),
            min(rgb_width, int(round(center_x + half_roi_width))),
            min(rgb_height, int(round(center_y + half_roi_height))),
        )

        scale_x = depth_width / float(rgb_width)
        scale_y = depth_height / float(rgb_height)
        dx1 = max(0, min(depth_width - 1, int(rgb_roi[0] * scale_x)))
        dy1 = max(0, min(depth_height - 1, int(rgb_roi[1] * scale_y)))
        dx2 = max(dx1 + 1, min(depth_width, int(math.ceil(rgb_roi[2] * scale_x))))
        dy2 = max(dy1 + 1, min(depth_height, int(math.ceil(rgb_roi[3] * scale_y))))

        roi = depth_m[dy1:dy2, dx1:dx2]
        valid = roi[
            np.isfinite(roi)
            & (roi >= self.minimum_depth_m)
            & (roi <= self.maximum_depth_m)
        ]
        if valid.size == 0:
            return None, rgb_roi
        return float(np.median(valid)), rgb_roi

    @staticmethod
    def _draw_distance(
        image: np.ndarray,
        box: np.ndarray,
        sample_roi: tuple[int, int, int, int],
        class_name: str,
        confidence: float,
        distance_m: float | None,
    ) -> None:
        x1, y1, x2, y2 = [int(round(value)) for value in box]
        rx1, ry1, rx2, ry2 = sample_roi
        if rx2 > rx1 and ry2 > ry1:
            cv2.rectangle(image, (rx1, ry1), (rx2, ry2), (255, 255, 0), 1)

        distance_text = (
            f"{distance_m:.2f} m" if distance_m is not None else "depth N/A"
        )
        label = f"{class_name} {confidence:.2f} | {distance_text}"
        text_y = min(image.shape[0] - 8, max(22, y2 + 22))
        (text_width, text_height), _ = cv2.getTextSize(
            label, cv2.FONT_HERSHEY_SIMPLEX, 0.62, 2
        )
        cv2.rectangle(
            image,
            (max(0, x1), text_y - text_height - 6),
            (min(image.shape[1] - 1, x1 + text_width + 6), text_y + 4),
            (20, 20, 20),
            -1,
        )
        cv2.putText(
            image,
            label,
            (max(2, x1 + 3), text_y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.62,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )

    def _publish_nearest_distance(self, distance_m: float | None) -> None:
        message = Float32()
        message.data = (
            float(distance_m) if distance_m is not None else float("nan")
        )
        self.distance_publisher.publish(message)

    def rgb_callback(self, message: CompressedImage | Image) -> None:
        started = time.perf_counter()
        frame_interval = (
            started - self.last_frame_started_at
            if self.last_frame_started_at > 0.0
            else 0.0
        )
        self.last_frame_started_at = started
        try:
            frame = self._decode_rgb(message)
        except Exception as error:
            self._warn_throttled(f"RGB conversion failed: {error}")
            return

        with self._depth_lock:
            depth_for_measurement = self.latest_depth_m
            depth_stamp = self.latest_depth_stamp
            depth_received_at = self.latest_depth_received_at

        if depth_for_measurement is None:
            self._warn_throttled("Waiting for the first depth image...")
            self._publish_status_image(frame, message, "WAITING FOR DEPTH")
            self._publish_nearest_distance(None)
            return

        frame, depth_for_measurement = self._align_rgb_and_depth(
            frame,
            depth_for_measurement,
        )

        # The OAK-D RGB/depth header timestamps can have a constant multi-second
        # offset even while both streams arrive live. Use local receive age for
        # freshness and keep the header difference only as a diagnostic value.
        depth_age = time.monotonic() - depth_received_at
        rgb_stamp = stamp_to_seconds(message)
        header_delta = (
            abs(rgb_stamp - depth_stamp)
            if rgb_stamp > 0.0 and depth_stamp > 0.0
            else 0.0
        )
        depth_is_fresh = depth_age <= self.maximum_depth_age_sec
        if not depth_is_fresh:
            self._warn_throttled(
                f"Latest depth was received {depth_age:.3f}s ago "
                f"(limit {self.maximum_depth_age_sec:.3f}s)."
            )

        try:
            result = self._predict(frame)
            annotated = result.plot()
        except Exception as error:
            self._warn_throttled(f"YOLO inference failed: {error}")
            return

        distances: list[float] = []
        boxes = result.boxes
        if boxes is not None and len(boxes) > 0:
            xyxy_rows = boxes.xyxy.cpu().numpy()
            confidences = boxes.conf.cpu().numpy()
            class_ids = boxes.cls.cpu().numpy().astype(int)
            for box, confidence, class_id in zip(
                xyxy_rows, confidences, class_ids
            ):
                distance_m: float | None = None
                sample_roi = (0, 0, 0, 0)
                if depth_is_fresh:
                    distance_m, sample_roi = self._distance_in_box(
                        box,
                        frame.shape,
                        depth_for_measurement,
                    )
                if distance_m is not None:
                    distances.append(distance_m)
                self._draw_distance(
                    annotated,
                    box,
                    sample_roi,
                    self.class_names.get(int(class_id), str(class_id)),
                    float(confidence),
                    distance_m,
                )

        nearest_distance = min(distances) if distances else None
        self._publish_nearest_distance(nearest_distance)

        elapsed = time.perf_counter() - started
        instant_fps = 1.0 / frame_interval if frame_interval > 0.0 else 0.0
        self.smoothed_fps = (
            instant_fps
            if self.smoothed_fps == 0.0
            else self.smoothed_fps * 0.9 + instant_fps * 0.1
        )
        status = (
            f"nearest: {nearest_distance:.2f} m"
            if nearest_distance is not None
            else "nearest: N/A"
        )
        cv2.putText(
            annotated,
            f"{self.alignment_method} | {status} | "
            f"{self.smoothed_fps:.1f} FPS | {elapsed * 1000.0:.0f} ms",
            (10, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.72,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )
        self._publish_image(annotated, message)

        self.frame_count += 1
        if self.frame_count == 1 or self.frame_count % 30 == 0:
            self.get_logger().info(
                f"frame={self.frame_count}, objects={0 if boxes is None else len(boxes)}, "
                f"nearest={status.split(': ', 1)[1]}, depth_age={depth_age:.3f}s, "
                f"header_delta={header_delta:.3f}s, "
                f"fps={self.smoothed_fps:.1f}, inference={elapsed * 1000.0:.0f}ms"
            )

    def _publish_status_image(
        self,
        frame: np.ndarray,
        source_message: CompressedImage | Image,
        status: str,
    ) -> None:
        annotated = frame.copy()
        cv2.putText(
            annotated,
            status,
            (10, 32),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 0, 255),
            2,
            cv2.LINE_AA,
        )
        self._publish_image(annotated, source_message)

    def _publish_image(
        self,
        image: np.ndarray,
        source_message: CompressedImage | Image,
    ) -> None:
        output = self.bridge.cv2_to_imgmsg(image, encoding="bgr8")
        output.header = source_message.header
        self.image_publisher.publish(output)


def main(
    alignment_method: str = "original",
    default_model_path: Path | None = None,
) -> None:
    rclpy.init()
    node: V2Yolo11CarDepth | None = None
    try:
        node = V2Yolo11CarDepth(
            alignment_method=alignment_method,
            default_model_path=default_model_path,
        )
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main("original")
