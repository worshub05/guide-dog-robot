"""Start Gazebo, spawn robo_dog, and load its controllers.

    ros2 launch robo_dog sim.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('robo_dog')
    xacro_file = os.path.join(pkg, 'urdf', 'robo_dog.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    world = LaunchConfiguration('world')
    world_name = LaunchConfiguration('world_name')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world]}.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    # The dog spawns crouched: feet 0.16 m below the hips, plus a 0.02 m foot radius.
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'robo_dog', '-z', '0.22'],
        output='screen',
    )

    # Everything Gazebo sends to ROS: the clock, the IMU, the LiDAR and the depth camera.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                   '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
                   '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                   '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                   '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                   '/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                   '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # Gazebo's own pose of every model, as ROS transforms on /ground_truth.
    # NOT /tf: this is the simulator's truth, for measuring how well the robot's own estimate did.
    ground_truth = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ground_truth_bridge',
        arguments=[['/world/', world_name, '/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V']],
        remappings=[(['/world/', world_name, '/pose/info'], '/ground_truth')],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )

    leg_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['leg_controller'],
        output='screen',
    )

    head_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['head_controller'],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'flat.sdf'),
                              description='Gazebo world file'),
        # The ground-truth topic carries the world NAME, which is set inside the sdf and need not
        # match its filename, so it is its own argument. flat.sdf declares "flat", home.sdf "home".
        DeclareLaunchArgument('world_name', default_value='flat',
                              description='the <world name=...> inside the world file'),
        gazebo,
        robot_state_publisher,
        bridge,
        ground_truth,
        spawn,
        # Controllers can only load after the robot (and its ros2_control plugin) exists.
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[joint_state_broadcaster])),
        RegisterEventHandler(OnProcessExit(target_action=joint_state_broadcaster,
                                           on_exit=[leg_controller])),
        RegisterEventHandler(OnProcessExit(target_action=leg_controller,
                                           on_exit=[head_controller])),
    ])
