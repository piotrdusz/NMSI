from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nmsi_lab'), 'launch', 'simulation.launch.py'])),
        launch_arguments={'world': LaunchConfiguration('world')}.items())

    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='maze',
            description='World name: maze (training) or maze_val (validation)'),
        DeclareLaunchArgument(
            'output_file', default_value='',
            description='CSV file to write (empty: new dane_<date>_<time>.csv in the current directory)'),
        simulation,
        Node(
            package='nmsi_lab',
            executable='record.py',
            name='record',
            output='screen',
            parameters=[{'output_file': LaunchConfiguration('output_file')}]
        ),
    ])
