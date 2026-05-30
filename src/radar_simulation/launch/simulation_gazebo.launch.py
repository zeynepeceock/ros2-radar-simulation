#!/usr/bin/env python3
"""Launch Gazebo world with moving robot and radar simulation nodes."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, TimerAction, DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('radar_simulation')
    params_file = os.path.join(pkg_dir, 'config', 'params.yaml')
    world_file = os.path.join(pkg_dir, 'worlds', 'radar_world.sdf')
    models_path = os.path.join(pkg_dir, 'models')

    use_gui = LaunchConfiguration('gui')

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gazebo_ros'),
                'launch',
                'gazebo.launch.py',
            )
        ),
        launch_arguments={
            'world': world_file,
            'gui': use_gui,
            'verbose': 'false',
        }.items(),
    )

    sim_nodes = [
        Node(
            package='radar_simulation',
            executable='target_node',
            name='target_node',
            output='screen',
            parameters=[params_file],
        ),
        Node(
            package='radar_simulation',
            executable='radar_node',
            name='radar_node',
            output='screen',
            parameters=[params_file],
        ),
        Node(
            package='radar_simulation',
            executable='tracking_node',
            name='tracking_node',
            output='screen',
            parameters=[params_file],
        ),
        Node(
            package='radar_simulation',
            executable='gazebo_sim_node',
            name='gazebo_sim_node',
            output='screen',
            parameters=[params_file],
        ),
        Node(
            package='radar_simulation',
            executable='visualization_node',
            name='visualization_node',
            output='screen',
            parameters=[params_file],
        ),
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Open Gazebo GUI',
        ),
        AppendEnvironmentVariable(
            'GAZEBO_MODEL_PATH',
            models_path,
        ),
        gazebo_launch,
        TimerAction(period=6.0, actions=sim_nodes),
    ])
