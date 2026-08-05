"""Launch TurtleBot 4 SLAM and a namespaced Nav2 RViz view."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Create the TurtleBot 4 mapping launch description."""
    turtlebot4_navigation = get_package_share_directory(
        'turtlebot4_navigation'
    )
    nav2_bringup = get_package_share_directory('nav2_bringup')

    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    sync = LaunchConfiguration('sync')
    rviz = LaunchConfiguration('rviz')
    reset_odom = LaunchConfiguration('reset_odom')

    slam_launch = PathJoinSubstitution(
        [turtlebot4_navigation, 'launch', 'slam.launch.py']
    )
    rviz_launch = PathJoinSubstitution(
        [nav2_bringup, 'launch', 'rviz_launch.py']
    )
    rviz_config = PathJoinSubstitution(
        [nav2_bringup, 'rviz', 'nav2_namespaced_view.rviz']
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_launch),
        launch_arguments={
            'namespace': namespace,
            'use_sim_time': use_sim_time,
            'sync': sync,
        }.items(),
    )
    rviz_view = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rviz_launch),
        condition=IfCondition(rviz),
        launch_arguments={
            'namespace': namespace,
            'use_namespace': 'true',
            'rviz_config': rviz_config,
        }.items(),
    )
    mapping_initializer = Node(
        package='turtlebot4_mapping',
        executable='mapping_initializer',
        namespace=namespace,
        name='mapping_initializer',
        output='screen',
        parameters=[{'reset_odom': reset_odom}],
    )

    def start_mapping(event: object, _context: object) -> list[object]:
        if event.returncode == 0:
            return [
                LogInfo(msg='Odometry is ready; starting SLAM and RViz.'),
                slam,
                rviz_view,
            ]
        return [
            LogInfo(msg='ERROR: Odometry initialization failed; SLAM was not started.'),
            EmitEvent(event=Shutdown(reason='Odometry initialization failed')),
        ]

    start_mapping_after_reset = RegisterEventHandler(
        OnProcessExit(
            target_action=mapping_initializer,
            on_exit=start_mapping,
        )
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'namespace',
                default_value='robot1',
                description='TurtleBot 4 ROS namespace',
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                choices=['true', 'false'],
                description='Use simulation time',
            ),
            DeclareLaunchArgument(
                'sync',
                default_value='true',
                choices=['true', 'false'],
                description='Use synchronous SLAM Toolbox',
            ),
            DeclareLaunchArgument(
                'rviz',
                default_value='true',
                choices=['true', 'false'],
                description='Open RViz with the namespaced Nav2 view',
            ),
            DeclareLaunchArgument(
                'reset_odom',
                default_value='true',
                choices=['true', 'false'],
                description='Reset odometry to zero before starting SLAM',
            ),
            start_mapping_after_reset,
            mapping_initializer,
        ]
    )
