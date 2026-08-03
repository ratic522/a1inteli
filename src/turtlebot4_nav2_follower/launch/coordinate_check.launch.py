"""Launch RC-car detection and map-coordinate validation without motion."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Create the coordinate-only validation launch description."""
    namespace = LaunchConfiguration('namespace')
    camera_info_topic = LaunchConfiguration('camera_info_topic')
    confidence = LaunchConfiguration('confidence')
    minimum_confirmations = LaunchConfiguration('minimum_confirmations')

    locator = Node(
        package='turtlebot4_nav2_follower',
        executable='rc_car_locator',
        namespace=namespace,
        name='rc_car_locator',
        output='screen',
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
        ],
        parameters=[
            {
                'rgb_topic': 'oakd/rgb/preview/image_raw',
                'depth_topic': 'oakd/stereo/image_raw',
                'image_output_topic': 'yolo/nav2_follower/image_raw',
                'distance_output_topic': 'yolo/nav2_follower/distance_m',
                'camera_info_topic': camera_info_topic,
                'confidence': ParameterValue(confidence, value_type=float),
                'image_size': 448,
                'depth_roi_ratio': 0.30,
                'minimum_depth_m': 0.05,
                'maximum_depth_m': 10.0,
                'maximum_depth_age_sec': 0.25,
                'minimum_confirmations': ParameterValue(
                    minimum_confirmations,
                    value_type=int,
                ),
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'namespace',
                default_value='robot1',
                description='TurtleBot 4 ROS namespace',
            ),
            DeclareLaunchArgument(
                'camera_info_topic',
                default_value='oakd/rgb/preview/camera_info',
                description='RGB CameraInfo topic inside the namespace',
            ),
            DeclareLaunchArgument(
                'confidence',
                default_value='0.70',
                description='YOLO confidence threshold',
            ),
            DeclareLaunchArgument(
                'minimum_confirmations',
                default_value='2',
                description='Consecutive detections required before publish',
            ),
            locator,
        ]
    )
