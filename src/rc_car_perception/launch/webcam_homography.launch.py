"""Launch the fixed USB webcam and map-coordinate detector."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    package_share = get_package_share_directory("rc_car_perception")
    default_calibration = f"{package_share}/config/homography.yaml"
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "homography_path", default_value=default_calibration
            ),
            DeclareLaunchArgument("camera_index", default_value="2"),
            DeclareLaunchArgument(
                "automatic_initial_goal",
                default_value="false",
                choices=["true", "false"],
            ),
            DeclareLaunchArgument(
                "show_detection",
                default_value="true",
                choices=["true", "false"],
            ),
            Node(
                package="rc_car_perception",
                executable="fixed_webcam_publisher",
                name="fixed_webcam_publisher",
                output="screen",
                parameters=[
                    {
                        "camera_index": ParameterValue(
                            LaunchConfiguration("camera_index"), value_type=int
                        ),
                        "width": 1280,
                        "height": 720,
                        "fps": 30.0,
                        "image_topic": "/external_camera/image_raw",
                    }
                ],
            ),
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
                        "image_topic": "/external_camera/image_raw",
                        "compressed_input": False,
                        "confidence": 0.40,
                        "point_confidence": 0.70,
                        "image_size": 640,
                        "map_frame": "map",
                    }
                ],
            ),
            Node(
                package="rc_car_perception",
                executable="rc_car_nav_goal",
                namespace="robot1",
                name="rc_car_nav_goal",
                output="screen",
                remappings=[
                    ("/tf", "tf"),
                    ("/tf_static", "tf_static"),
                ],
                parameters=[
                    {
                        "stop_distance_m": 0.8,
                        "automatic_initial_goal": ParameterValue(
                            LaunchConfiguration("automatic_initial_goal"),
                            value_type=bool,
                        ),
                        "automatic_replanning": False,
                    }
                ],
            ),
            Node(
                package="rqt_image_view",
                executable="rqt_image_view",
                name="external_camera_detection_view",
                output="screen",
                condition=IfCondition(
                    LaunchConfiguration("show_detection")
                ),
                arguments=["/external_camera/homography/image_raw"],
            ),
        ]
    )
