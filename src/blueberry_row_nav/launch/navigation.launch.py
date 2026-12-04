import os
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

from blueberry_row_perception.params import node_overrides


def generate_launch_description():
    package_dir = get_package_share_directory('blueberry_row_nav')
    params_file = os.path.join(package_dir, 'config', 'params.yaml')
    nav_section = yaml.safe_load(
        Path(params_file).read_text())['row_navigation']['ros__parameters']

    return LaunchDescription([
        Node(
            package='blueberry_row_perception',
            executable='row_perception',
            name='row_perception',
            output='screen',
            parameters=[{'perception_rate': 20.0},
                        node_overrides(nav_section)],
        ),
        Node(
            package='blueberry_row_nav',
            executable='row_navigation',
            name='row_navigation',
            output='screen',
            parameters=[params_file],
        ),
        Node(
            package='blueberry_row_nav',
            executable='row_navigation_viz',
            name='row_navigation_viz',
            output='screen',
            parameters=[params_file],
        ),
    ])
