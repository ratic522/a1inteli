"""Send one fixed-camera goal, then hand off to OAK-D Nav2 following."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Create the fixed-camera-to-onboard-camera handoff system."""
    perception_share = get_package_share_directory("rc_car_perception")
    move_share = get_package_share_directory("turtlebot4_move")
    default_calibration = f"{perception_share}/config/homography.yaml"

    webcam_system = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            f"{perception_share}/launch/webcam_homography.launch.py"
        ),
        launch_arguments={
            "homography_path": LaunchConfiguration("homography_path"),
            "camera_index": LaunchConfiguration("camera_index"),
            "show_detection": LaunchConfiguration("show_detection"),
            "automatic_initial_goal": "true",
        }.items(),
    )
    onboard_follower = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            f"{move_share}/launch/rc_car_nav_follower.launch.py"
        ),
        launch_arguments={
            "namespace": "robot1",
            "enable_motion": "false",
            "activation_topic": "/robot1/rc_car_nav_goal/succeeded",
            "initial_search_delay_sec": LaunchConfiguration(
                "initial_search_delay_sec"
            ),
        }.items(),
    )
    onboard_detection_view = Node(
        package="rqt_image_view",
        executable="rqt_image_view",
        name="onboard_rc_car_detection_view",
        output="screen",
        condition=IfCondition(LaunchConfiguration("show_detection")),
        arguments=["/robot1/yolo/compare/coordinate_scale/image_raw"],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "homography_path", default_value=default_calibration
            ),
            DeclareLaunchArgument("camera_index", default_value="2"),
            DeclareLaunchArgument(
                "show_detection",
                default_value="true",
                choices=["true", "false"],
            ),
            DeclareLaunchArgument(
                "initial_search_delay_sec", default_value="5.0"
            ),
            webcam_system,
            onboard_follower,
            onboard_detection_view,
        ]
    )
