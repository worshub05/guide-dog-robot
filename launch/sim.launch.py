"""
Start the guide dog simulation (ROS 2 Jazzy + Gazebo Harmonic): the test building, the robot model
(TF tree), the robot itself and the ROS <-> Gazebo bridge.

  ros2 launch guide_dog_robot sim.launch.py                  # robot at the corridor start
  ros2 launch guide_dog_robot sim.launch.py x:=5.0 y:=1.0    # somewhere else
  ros2 launch guide_dog_robot sim.launch.py gui:=false       # no Gazebo window (faster, for tests)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('guide_dog_robot')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    world = os.path.join(pkg, 'worlds', 'building.sdf')
    bridge_config = os.path.join(pkg, 'config', 'bridge.yaml')
    with open(os.path.join(pkg, 'urdf', 'guide_dog.urdf')) as f:
        robot_description = f.read()

    gui = LaunchConfiguration('gui')
    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='0.8'),
        DeclareLaunchArgument('y', default_value='1.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('gui', default_value='true'),

        # Gazebo: -r starts the simulation running; -s (server only) when gui:=false
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': PythonExpression(
                ["'-r ' + ('' if '", gui, "' == 'true' else '-s ') + '", world, "'"])}.items()),

        # publishes the fixed transforms between the robot's parts (base, wheels, LiDAR, camera, handle)
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),

        # put the robot into the world (reads the model from the robot_description topic)
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'guide_dog', '-topic', 'robot_description',
                        '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'), '-z', '0.02',
                        '-Y', LaunchConfiguration('yaw')]),

        # ROS <-> Gazebo topics (config/bridge.yaml)
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': bridge_config, 'use_sim_time': True}]),
    ])
