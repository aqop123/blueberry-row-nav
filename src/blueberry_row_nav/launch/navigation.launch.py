import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_dir = get_package_share_directory('blueberry_row_nav')
    params_file = os.path.join(package_dir, 'config', 'params.yaml')

    return LaunchDescription([
        Node(
            package='blueberry_row_nav',
            executable='row_navigation',
            name='row_navigation',
            output='screen',
            parameters=[params_file],
        ),
    ])
