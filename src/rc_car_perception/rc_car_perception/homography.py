"""Homography calculation, persistence, and point conversion helpers."""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np


def _as_points(points: np.ndarray, name: str) -> np.ndarray:
    array = np.asarray(points, dtype=np.float64)
    if array.ndim != 2 or array.shape[1] != 2:
        raise ValueError(f"{name} must have shape (N, 2), got {array.shape}.")
    if len(array) < 4:
        raise ValueError(
            f"At least four {name} are required, got {len(array)}."
        )
    if not np.isfinite(array).all():
        raise ValueError(f"{name} contain NaN or infinity.")
    return array


def calculate_homography(
    image_points: np.ndarray,
    map_points: np.ndarray,
    ransac_threshold_m: float = 0.05,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return pixel-to-map H, inlier mask, and per-point errors in metres."""
    image = _as_points(image_points, "image_points")
    map_coordinates = _as_points(map_points, "map_points")
    if image.shape != map_coordinates.shape:
        raise ValueError(
            "image_points and map_points must contain the same number "
            "of points."
        )
    if ransac_threshold_m <= 0.0:
        raise ValueError("ransac_threshold_m must be positive.")

    homography, mask = cv2.findHomography(
        image,
        map_coordinates,
        method=cv2.RANSAC,
        ransacReprojThreshold=ransac_threshold_m,
    )
    if homography is None or mask is None:
        raise ValueError(
            "Homography calculation failed. Check that the points are "
            "distinct "
            "and spread across the same floor plane."
        )
    if not np.isfinite(homography).all():
        raise ValueError("Calculated homography contains invalid values.")

    predicted = cv2.perspectiveTransform(
        image.astype(np.float64).reshape(-1, 1, 2), homography
    ).reshape(-1, 2)
    errors_m = np.linalg.norm(predicted - map_coordinates, axis=1)
    return homography, mask.reshape(-1).astype(bool), errors_m


def pixel_to_map(
    u: float, v: float, homography: np.ndarray
) -> tuple[float, float]:
    """Transform one image pixel to map-frame metres."""
    matrix = np.asarray(homography, dtype=np.float64)
    if matrix.shape != (3, 3) or not np.isfinite(matrix).all():
        raise ValueError("homography must be a finite 3x3 matrix.")
    result = cv2.perspectiveTransform(
        np.array([[[u, v]]], dtype=np.float64), matrix
    )[0, 0]
    if not np.isfinite(result).all():
        raise ValueError(f"Pixel ({u}, {v}) maps to an invalid coordinate.")
    return float(result[0]), float(result[1])


def save_calibration(
    path: str | Path,
    homography: np.ndarray,
    image_points: np.ndarray,
    map_points: np.ndarray,
    inlier_mask: np.ndarray,
    errors_m: np.ndarray,
    image_width: int,
    image_height: int,
) -> None:
    """Save calibration data as OpenCV YAML for inspection and reuse."""
    output_path = Path(path).expanduser()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    storage = cv2.FileStorage(str(output_path), cv2.FILE_STORAGE_WRITE)
    if not storage.isOpened():
        raise OSError(f"Could not open calibration output: {output_path}")
    try:
        storage.write("H", np.asarray(homography, dtype=np.float64))
        storage.write(
            "image_points", np.asarray(image_points, dtype=np.float64)
        )
        storage.write("map_points", np.asarray(map_points, dtype=np.float64))
        storage.write("inlier_mask", np.asarray(inlier_mask, dtype=np.uint8))
        storage.write("errors_m", np.asarray(errors_m, dtype=np.float64))
        storage.write("image_width", int(image_width))
        storage.write("image_height", int(image_height))
    finally:
        storage.release()


def load_calibration(path: str | Path) -> tuple[np.ndarray, int, int]:
    """Load H and the image size used while calibrating."""
    calibration_path = Path(path).expanduser()
    if not calibration_path.is_file():
        raise FileNotFoundError(
            f"Homography calibration not found: {calibration_path}"
        )
    storage = cv2.FileStorage(str(calibration_path), cv2.FILE_STORAGE_READ)
    if not storage.isOpened():
        raise ValueError(f"Could not read calibration: {calibration_path}")
    try:
        homography = storage.getNode("H").mat()
        width = int(storage.getNode("image_width").real())
        height = int(storage.getNode("image_height").real())
    finally:
        storage.release()
    if homography is None or homography.shape != (3, 3):
        raise ValueError(
            f"Calibration {calibration_path} has no valid 3x3 H matrix."
        )
    return np.asarray(homography, dtype=np.float64), width, height
