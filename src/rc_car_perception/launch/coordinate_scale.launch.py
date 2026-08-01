"""Launch the coordinate-scale RCcar/dummy depth detector."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            Node(
                package="rc_car_perception",
                executable="coordinate_scale_detector",
                name="rc_car_coordinate_scale_detector",
                output="screen",
                parameters=[
                    {
                        "confidence": 0.70,
                        "image_size": 448,
                        "depth_roi_ratio": 0.30,
                        "minimum_depth_m": 0.05,
                        "maximum_depth_m": 10.0,
                        "maximum_depth_age_sec": 0.50,
                    }
                ],
            )
        ]
    )
