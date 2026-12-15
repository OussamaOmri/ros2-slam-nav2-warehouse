"""Simulation + Nav2 (map server, AMCL, planner, MPPI controller) on the saved warehouse map."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim = get_package_share_directory('amr_sim')
    nav = get_package_share_directory('amr_nav')
    bringup = get_package_share_directory('nav2_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('map', default_value=os.path.join(nav, 'maps', 'warehouse.yaml')),
        # scoped group: the sim's rviz:=false must not overwrite our own 'rviz' argument
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(sim, 'launch', 'sim.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui'), 'rviz': 'false'}.items())]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'bringup_launch.py')),
            launch_arguments={'map': LaunchConfiguration('map'), 'use_sim_time': 'true',
                              'params_file': os.path.join(nav, 'config', 'nav2_params.yaml'),
                              'autostart': 'true'}.items()),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(nav, 'rviz', 'nav.rviz')],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
