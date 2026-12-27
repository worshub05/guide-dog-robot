"""Run slam_toolbox against the dog's LiDAR, building a map of the house.

    ros2 launch robo_dog slam.launch.py

Needs, and does not start: the simulation (homestart.sh) and the odom node. slam_toolbox consumes
/scan in the lidar_link frame and odom -> base_link as its motion guess, then publishes map -> odom on
top, which is the correction to the dead reckoning that Day 9 deliberately left drifting.

Drive the dog around to build the map, then save it:
    ros2 run nav2_map_server map_saver_cli -f ~/robodog_ws/maps/home
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('robo_dog')
    params = os.path.join(pkg, 'config', 'slam.yaml')

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[params, {'use_sim_time': LaunchConfiguration('use_sim_time')}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        slam,
    ])
