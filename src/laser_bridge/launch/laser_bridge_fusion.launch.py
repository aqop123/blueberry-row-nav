import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('laser_bridge')
    bridge_launch = os.path.join(pkg_share, 'launch', 'laser_bridge.launch.py')
    default_fusion_config = os.path.join(pkg_share, 'config', 'fusion.yaml')
    default_rviz_config = os.path.join(pkg_share, 'config', 'fusion_view.rviz')

    robot_ip_arg = DeclareLaunchArgument(
        'robot_ip', default_value='192.168.1.3',
        description='SEER 底盘控制器 IP 地址')
    bridge_config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=os.path.join(pkg_share, 'config', 'params.yaml'),
        description='桥接驱动参数文件绝对路径')
    config_arg = DeclareLaunchArgument(
        'fusion_config_file', default_value=default_fusion_config,
        description='双雷达融合参数文件绝对路径')
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='是否启动 RViz（同时显示融合点云与两路原始 scan）')
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config_file', default_value=default_rviz_config,
        description='融合点云 RViz 配置文件绝对路径')

    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(bridge_launch),
        launch_arguments={
            'robot_ip': LaunchConfiguration('robot_ip'),
            'config_file': LaunchConfiguration('config_file'),
        }.items(),
    )

    fusion = Node(
        package='laser_bridge',
        executable='dual_lidar_fusion_node',
        name='dual_lidar_fusion_node',
        output='screen',
        parameters=[LaunchConfiguration('fusion_config_file')],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='fusion_view_rviz',
        arguments=['-d', LaunchConfiguration('rviz_config_file')],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        robot_ip_arg,
        bridge_config_arg,
        config_arg,
        rviz_arg,
        rviz_config_arg,
        bridge,
        fusion,
        rviz,
    ])
