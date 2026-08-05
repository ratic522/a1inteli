"""Launch fixed-camera YOLO detection with pixel-to-map homography."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("homography_path"),
            DeclareLaunchArgument(
                "image_topic", default_value="/external_camera/image_raw"
            ),
            DeclareLaunchArgument("compressed_input", default_value="false"),
            Node(
                package="rc_car_perception",
                executable="fixed_camera_homography_detector",
                name="fixed_camera_homography_detector",
                output="screen",
                parameters=[
                    {
                        "homography_path": LaunchConfiguration(
                            "homography_path"
                        ),
                        "image_topic": LaunchConfiguration("image_topic"),
                        "compressed_input": ParameterValue(
                            LaunchConfiguration("compressed_input"),
                            value_type=bool,
                        ),
                        "confidence": 0.70,
                        "image_size": 640,
                        "map_frame": "map",
                    }
                ],
            ),
        ]
    )
