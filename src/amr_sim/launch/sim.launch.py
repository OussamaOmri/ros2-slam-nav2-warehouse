"""Start Gazebo with the warehouse, spawn the robot, bridge topics, open RViz."""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    desc = get_package_share_directory('amr_description')
    sim = get_package_share_directory('amr_sim')
    robot_xml = xacro.process_file(os.path.join(desc, 'urdf', 'amr.urdf.xacro')).toxml()
    world = os.path.join(sim, 'worlds', 'warehouse.sdf')
    sim_time = {'use_sim_time': True}

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [PythonExpression(["'-r ' if '", LaunchConfiguration('gui'), "' == 'true' else '-r -s '"]), world],
                          'on_exit_shutdown': 'true'}.items())

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI; false = server only'),
        gazebo,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_xml}, sim_time]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'amr',
                        '-x', '-8.0', '-y', '0.0', '-z', '0.02']),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(sim, 'config', 'bridge.yaml')}, sim_time]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(desc, 'rviz', 'amr.rviz')],
             parameters=[sim_time], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
