from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world_path = PathJoinSubstitution([
        FindPackageShare('nmsi_lab'), 'world',
        [LaunchConfiguration('world'), '.world']])

    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='maze',
            description='World name: maze (training) or maze_val (validation)'),
        Node(
            package='stage_ros2',
            executable='stage_ros2',
            name='stage',
            output='screen',
            parameters=[{'world_file': world_path}]
        ),
    ])
