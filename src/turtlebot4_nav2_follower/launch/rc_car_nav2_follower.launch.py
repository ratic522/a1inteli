"""Launch RC-car map localization and the Nav2 follow manager."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Create the safe-by-default Nav2 follower launch description."""
    namespace = LaunchConfiguration('namespace')
    camera_info_topic = LaunchConfiguration('camera_info_topic')
    enable_navigation = LaunchConfiguration('enable_navigation')
    confidence = LaunchConfiguration('confidence')
    target_distance = LaunchConfiguration('target_distance_m')
    search_delay = LaunchConfiguration('search_delay_sec')
    search_step = LaunchConfiguration('search_step_angle_deg')

    tf_remappings = [
        ('/tf', 'tf'),
        ('/tf_static', 'tf_static'),
    ]
    locator = Node(
        package='turtlebot4_nav2_follower',
        executable='rc_car_locator',
        namespace=namespace,
        name='rc_car_locator',
        output='screen',
        remappings=tf_remappings,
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
                'minimum_confirmations': 2,
                'filter_alpha': 0.55,
                'maximum_target_speed_mps': 3.0,
                'jump_tolerance_m': 0.35,
            }
        ],
    )
    manager = Node(
        package='turtlebot4_nav2_follower',
        executable='nav2_follow_manager',
        namespace=namespace,
        name='nav2_follow_manager',
        output='screen',
        remappings=tf_remappings,
        parameters=[
            {
                'enable_navigation': ParameterValue(
                    enable_navigation,
                    value_type=bool,
                ),
                'target_distance_m': ParameterValue(
                    target_distance,
                    value_type=float,
                ),
                'search_delay_sec': ParameterValue(
                    search_delay,
                    value_type=float,
                ),
                'search_step_angle_deg': ParameterValue(
                    search_step,
                    value_type=float,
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
                'enable_navigation',
                default_value='false',
                choices=['true', 'false'],
                description='Allow Nav2 follow and search actions',
            ),
            DeclareLaunchArgument(
                'confidence',
                default_value='0.70',
                description='YOLO confidence threshold',
            ),
            DeclareLaunchArgument(
                'target_distance_m',
                default_value='0.80',
                description='Stand-off distance from the RC car',
            ),
            DeclareLaunchArgument(
                'search_delay_sec',
                default_value='0.70',
                description='Stopped delay before searching after target loss',
            ),
            DeclareLaunchArgument(
                'search_step_angle_deg',
                default_value='60.0',
                description='Each collision-checked Nav2 search rotation',
            ),
            locator,
            manager,
        ]
    )
