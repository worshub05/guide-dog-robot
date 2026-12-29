"""Online async SLAM for the house.

Why this includes another launch file instead of spawning the node:
slam_toolbox's async node is a LIFECYCLE node. Starting it with a plain
launch_ros Node() registers the name in the graph and then leaves it in the
'unconfigured' state forever - no /map publisher, no /scan subscription, and
no log output at all, which is a very quiet way to fail. The transitions to
'configured' and 'active' have to be driven by something. slam_toolbox ships
a launch file that does exactly that, so we pass our parameters to theirs
rather than re-implement the lifecycle handling and keep it in step by hand.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_params_file = LaunchConfiguration('slam_params_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Gazebo publishes /clock; every node must follow it.'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('robo_dog'), 'config', 'slam.yaml']),
            description='Our mapper parameters, derived from the stock ones.'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'])),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'slam_params_file': slam_params_file,
            }.items(),
        ),
    ])
