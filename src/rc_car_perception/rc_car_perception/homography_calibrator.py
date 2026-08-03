"""Interactive pixel-to-map homography calibration from a still image."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import cv2
import numpy as np

from .homography import calculate_homography, save_calibration


WINDOW_NAME = "Homography calibration"
HEADER_HEIGHT = 52


def load_map_points(path: str | Path) -> tuple[list[str], np.ndarray]:
    labels: list[str] = []
    points: list[tuple[float, float]] = []
    with Path(path).expanduser().open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(
            row
            for row in stream
            if row.strip() and not row.lstrip().startswith("#")
        )
        required = {"label", "map_x", "map_y"}
        if reader.fieldnames is None or not required.issubset(
            reader.fieldnames
        ):
            raise ValueError("Map point CSV needs columns: label,map_x,map_y")
        for row in reader:
            labels.append(row["label"].strip())
            points.append((float(row["map_x"]), float(row["map_y"])))
    if len(points) < 4:
        raise ValueError(
            f"At least four map points are required, got {len(points)}."
        )
    return labels, np.asarray(points, dtype=np.float64)


def draw_points(
    source: np.ndarray,
    image_points: list[tuple[float, float]],
) -> np.ndarray:
    canvas = source.copy()
    for index, (u, v) in enumerate(image_points):
        point = (int(round(u)), int(round(v)))
        cv2.circle(canvas, point, 6, (0, 0, 255), -1)
        cv2.putText(
            canvas,
            str(index + 1),
            (point[0] + 8, point[1] - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (0, 0, 255),
            2,
            cv2.LINE_AA,
        )
    return canvas


def add_header(
    canvas: np.ndarray,
    image_points: list[tuple[float, float]],
    labels: list[str],
) -> np.ndarray:
    """Place instructions above the image without hiding calibration pixels."""
    next_label = (
        labels[len(image_points)]
        if len(image_points) < len(labels)
        else "DONE"
    )
    help_text = f"Next {len(image_points) + 1}/{len(labels)}: {next_label}"
    header = np.full(
        (HEADER_HEIGHT, canvas.shape[1], 3), 20, dtype=np.uint8
    )
    cv2.putText(
        header,
        help_text,
        (10, 21),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (0, 255, 255),
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        header,
        "left click: add | u: undo | s/Enter: save | q/Esc: quit",
        (10, 43),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (220, 220, 220),
        1,
        cv2.LINE_AA,
    )
    return np.vstack((header, canvas))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Click floor points in the same order as map_points.csv."
    )
    parser.add_argument(
        "--image", required=True, help="Undistorted calibration image"
    )
    parser.add_argument(
        "--map-points", required=True, help="CSV: label,map_x,map_y"
    )
    parser.add_argument("--output", default="homography.yaml")
    parser.add_argument("--ransac-threshold", type=float, default=0.05)
    parser.add_argument(
        "--display-max-width",
        type=int,
        default=1100,
        help="Maximum calibration window image width",
    )
    parser.add_argument(
        "--display-max-height",
        type=int,
        default=620,
        help="Maximum calibration window image height",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    image = cv2.imread(str(Path(args.image).expanduser()), cv2.IMREAD_COLOR)
    if image is None:
        raise FileNotFoundError(f"Could not read image: {args.image}")
    labels, map_points = load_map_points(args.map_points)
    image_points: list[tuple[float, float]] = []
    image_height, image_width = image.shape[:2]
    if args.display_max_width <= 0 or args.display_max_height <= 0:
        raise ValueError("Display maximum width and height must be positive.")
    display_scale = min(
        1.0,
        args.display_max_width / float(image_width),
        args.display_max_height / float(image_height),
    )
    display_size = (
        max(1, int(round(image_width * display_scale))),
        max(1, int(round(image_height * display_scale))),
    )

    def mouse_callback(
        event: int, x: int, y: int, flags: int, param: object
    ) -> None:
        del flags, param
        if (
            event == cv2.EVENT_LBUTTONDOWN
            and y >= HEADER_HEIGHT
            and len(image_points) < len(map_points)
        ):
            image_points.append(
                (
                    float(x) / display_scale,
                    float(y - HEADER_HEIGHT) / display_scale,
                )
            )

    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(WINDOW_NAME, mouse_callback)
    saved = False
    try:
        while True:
            canvas = draw_points(image, image_points)
            if display_scale < 1.0:
                canvas = cv2.resize(
                    canvas, display_size, interpolation=cv2.INTER_AREA
                )
            canvas = add_header(canvas, image_points, labels)
            cv2.imshow(WINDOW_NAME, canvas)
            key = cv2.waitKey(30) & 0xFF
            if key in (ord("q"), 27):
                break
            if key in (ord("u"), 8) and image_points:
                image_points.pop()
            if (
                key in (ord("s"), 10, 13)
                and len(image_points) == len(map_points)
            ):
                homography, inliers, errors = calculate_homography(
                    np.asarray(image_points), map_points, args.ransac_threshold
                )
                save_calibration(
                    args.output,
                    homography,
                    np.asarray(image_points),
                    map_points,
                    inliers,
                    errors,
                    image.shape[1],
                    image.shape[0],
                )
                print(f"Saved: {Path(args.output).expanduser().resolve()}")
                print(f"Inliers: {int(inliers.sum())}/{len(inliers)}")
                print(f"Mean error: {errors[inliers].mean():.3f} m")
                print(f"Max inlier error: {errors[inliers].max():.3f} m")
                for label, error, inlier in zip(labels, errors, inliers):
                    status = "inlier" if inlier else "OUTLIER"
                    print(f"  {label}: {error:.3f} m ({status})")
                saved = True
                break
    finally:
        cv2.destroyAllWindows()
    if not saved:
        print("Calibration cancelled; no file was written.")


if __name__ == "__main__":
    main()
