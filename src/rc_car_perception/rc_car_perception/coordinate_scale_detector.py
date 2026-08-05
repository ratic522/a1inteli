"""ROS2 entry point for preview-RGB/full-depth coordinate scaling."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from .detector import main as run_detector


def main() -> None:
    package_share = Path(get_package_share_directory("rc_car_perception"))
    model_path = package_share / "models" / "best.pt"
    run_detector("coordinate_scale", model_path)


if __name__ == "__main__":
    main()
