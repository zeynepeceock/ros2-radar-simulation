#!/usr/bin/env python3
"""Launch all radar simulation nodes."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('radar_simulation')
    params_file = os.path.join(pkg_dir, 'config', 'params.yaml')

    return LaunchDescription([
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
            executable='visualization_node',
            name='visualization_node',
            output='screen',
            parameters=[params_file],
        ),
    ])
