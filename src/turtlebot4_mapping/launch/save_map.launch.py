"""Save the current occupancy grid as a PNG map by default."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Create a configurable PNG-first map saver launch description."""
    package_maps_directory = str(
        Path(__file__).resolve().parents[1] / 'maps'
    )
    map_topic = LaunchConfiguration('map_topic')
    map_name = LaunchConfiguration('map_name')
    output_directory = LaunchConfiguration('output_directory')
    image_format = LaunchConfiguration('image_format')
    namespace = LaunchConfiguration('namespace')
    output_path = PathJoinSubstitution([output_directory, map_name])
    pose_path = PathJoinSubstitution(
        [output_directory, [map_name, '.pose.yaml']]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'map_topic',
                default_value='/robot1/map',
                description='OccupancyGrid topic to save',
            ),
            DeclareLaunchArgument(
                'map_name',
                default_value='my_map',
                description='Output map base name without an extension',
            ),
            DeclareLaunchArgument(
                'output_directory',
                default_value=package_maps_directory,
                description='Directory for the YAML and image files',
            ),
            DeclareLaunchArgument(
                'image_format',
                default_value='png',
                choices=['png', 'pgm', 'bmp'],
                description='Saved occupancy image format',
            ),
            DeclareLaunchArgument(
                'namespace',
                default_value='robot1',
                description='TurtleBot 4 ROS namespace for TF topics',
            ),
            Node(
                package='nav2_map_server',
                executable='map_saver_cli',
                name='turtlebot4_map_saver',
                output='screen',
                arguments=[
                    '-t',
                    map_topic,
                    '-f',
                    output_path,
                    '--fmt',
                    image_format,
                ],
            ),
            Node(
                package='turtlebot4_mapping',
                executable='map_pose_saver',
                namespace=namespace,
                name='map_pose_saver',
                output='screen',
                remappings=[
                    ('/tf', 'tf'),
                    ('/tf_static', 'tf_static'),
                ],
                parameters=[{'output_file': pose_path}],
            ),
        ]
    )
