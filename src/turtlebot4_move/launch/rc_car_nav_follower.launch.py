"""Launch OAK-D RC-car following through Nav2."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Create the safe-by-default Nav2 follower."""
    return LaunchDescription(
        [
            DeclareLaunchArgument("namespace", default_value="robot1"),
            DeclareLaunchArgument(
                "enable_motion",
                default_value="false",
                choices=["true", "false"],
                description="Enable Nav2 RC-car following",
            ),
            DeclareLaunchArgument(
                "activation_topic",
                default_value="",
                description="Bool topic that arms the follower on true",
            ),
            DeclareLaunchArgument(
                "rgb_topic",
                default_value="/robot1/oakd/rgb/preview/image_raw",
                description="Preview RGB Image or CompressedImage topic",
            ),
            DeclareLaunchArgument(
                "depth_topic",
                default_value=(
                    "/robot1/oakd/stereo/image_raw/compressedDepth"
                ),
                description="Raw 16UC1 or compressedDepth topic",
            ),
            DeclareLaunchArgument(
                "initial_search_delay_sec",
                default_value="5.0",
                description="No Spin search during this initial armed period",
            ),
            DeclareLaunchArgument(
                "sync_slop_sec",
                default_value="0.2",
                description="Maximum RGB/depth header timestamp difference",
            ),
            Node(
                package="turtlebot4_move",
                executable="rc_car_nav_follower",
                namespace=LaunchConfiguration("namespace"),
                name="rc_car_nav_follower",
                output="screen",
                remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
                parameters=[
                    {
                        "enable_motion": ParameterValue(
                            LaunchConfiguration("enable_motion"),
                            value_type=bool,
                        ),
                        "activation_topic": LaunchConfiguration(
                            "activation_topic"
                        ),
                        "confidence": 0.85,
                        "image_size": 448,
                        "maximum_detections": 1,
                        "rgb_topic": LaunchConfiguration("rgb_topic"),
                        "depth_topic": LaunchConfiguration("depth_topic"),
                        "synchronize_rgb_depth": True,
                        "sync_queue_size": 3,
                        "sync_slop_sec": ParameterValue(
                            LaunchConfiguration("sync_slop_sec"),
                            value_type=float,
                        ),
                        "sync_fallback_timeout_sec": 0.5,
                        "sync_fallback_arrival_slop_sec": 0.25,
                        "depth_roi_ratio": 0.30,
                        "target_distance_m": 0.80,
                        "distance_deadband_m": 0.10,
                        "target_timeout_sec": 1.0,
                        "camera_horizontal_fov_deg": 69.0,
                        "minimum_replan_distance_m": 0.20,
                        "minimum_replan_interval_sec": 1.0,
                        "initial_search_delay_sec": ParameterValue(
                            LaunchConfiguration("initial_search_delay_sec"),
                            value_type=float,
                        ),
                        "search_step_degrees": 45.0,
                        "search_dwell_sec": 1.5,
                        "search_max_steps": 8,
                        "search_confirmation_frames": 3,
                        "search_step_time_allowance_sec": 10.0,
                        "map_frame": "map",
                        "base_frame": "base_link",
                        "navigate_action": "navigate_to_pose",
                        "spin_action": "spin",
                    }
                ],
            ),
        ]
    )
