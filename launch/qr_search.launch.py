#!/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('qr_survivor_search'),
        'config',
        'qr_search.yaml',
    )
    return LaunchDescription([
        Node(
            package='qr_survivor_search',
            executable='qr_search_node',
            name='qr_survivor_search',
            output='screen',
            parameters=[config],
        )
    ])
