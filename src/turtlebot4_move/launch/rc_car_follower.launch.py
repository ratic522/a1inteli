"""Launch the integrated RC-car perception and follower controller."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Create a safe-by-default follower launch description."""
    return LaunchDescription(
        [
            Node(
                package="turtlebot4_move",
                executable="rc_car_follower",
                name="rc_car_follower",
                output="screen",
                parameters=[
                    {
                        "enable_motion": False,
                        "enable_linear_motion": False,
                        "confidence": 0.85,
                        "image_size": 448,
                        "depth_roi_ratio": 0.30,
                        "target_distance_m": 0.80,
                        "center_deadband": 0.10,
                        "angular_kp": 0.50,
                        "maximum_linear_speed": 0.15,
                        "maximum_angular_speed": 0.25,
                        "require_scan": True,
                        "require_odometry": True,
                        "camera_horizontal_fov_deg": 69.0,
                    }
                ],
            )
        ]
    )
