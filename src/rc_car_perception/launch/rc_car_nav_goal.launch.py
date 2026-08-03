"""Launch marker-first RC-car standoff goal planning."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("namespace", default_value="robot1"),
            Node(
                package="rc_car_perception",
                executable="rc_car_nav_goal",
                namespace=LaunchConfiguration("namespace"),
                name="rc_car_nav_goal",
                output="screen",
                remappings=[
                    ("/tf", "tf"),
                    ("/tf_static", "tf_static"),
                ],
                parameters=[
                    {
                        "car_point_topic": (
                            "/external_camera/rc_car_map_point"
                        ),
                        "marker_topic": (
                            "/external_camera/standoff_markers"
                        ),
                        "map_frame": "map",
                        "base_frame": "base_link",
                        "navigate_action": "navigate_to_pose",
                        "stop_distance_m": 0.8,
                        "stable_sample_count": 5,
                        "maximum_sample_spread_m": 0.15,
                        "detection_timeout_sec": 1.0,
                        "automatic_replanning": False,
                    }
                ],
            ),
        ]
    )
