import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('laser_bridge')
    default_config = os.path.join(pkg_share, 'config', 'fusion.yaml')

    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='双雷达融合参数文件绝对路径',
    )

    fusion_node = Node(
        package='laser_bridge',
        executable='dual_lidar_fusion_node',
        name='dual_lidar_fusion_node',
        output='screen',
        parameters=[LaunchConfiguration('config_file')],
    )

    return LaunchDescription([config_arg, fusion_node])
