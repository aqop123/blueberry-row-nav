import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('laser_bridge')
    default_config = os.path.join(pkg_share, 'config', 'params.yaml')

    robot_ip_arg = DeclareLaunchArgument(
        'robot_ip',
        default_value='192.168.1.3',
        description='SEER 底盘控制器 IP 地址'
    )

    laser_idx_arg = DeclareLaunchArgument(
        'target_laser_idx',
        default_value='0',
        description='选择发布到主 scan 话题的雷达通道编号'
    )

    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='桥接驱动配置文件绝对路径'
    )

    # ---- 机器人静态安装偏置：pin_link（悬臂插销圆心）----
    # 值全部是占位，必须按实车标定后改；也可以不改文件直接传参：
    #   ros2 launch laser_bridge laser_bridge.launch.py pin_x:=0.45
    # 说明：
    #   · 本 launch 是整车的 bring-up 入口，悬臂插销的安装偏置属于
    #     "静态机械偏置"，因此一并放在这里；雷达外参由融合节点发布；
    #   · 必须在检测节点之前启动，否则 reflector_dock_detector 的 target_frame=pin_link
    #     会因 TF 缺失而退回雷达系输出；
    #   · 以后若引入 URDF / robot_state_publisher，把这一段搬进机器人描述即可。
    pin_offset_args = [
        DeclareLaunchArgument('pin_x', default_value='0.701', description='插销圆心相对 base_link 的 x [m]'),
        DeclareLaunchArgument('pin_y', default_value='0.000', description='插销圆心相对 base_link 的 y [m]'),
        DeclareLaunchArgument('pin_z', default_value='0.100', description='插销圆心相对 base_link 的 z [m]'),
        DeclareLaunchArgument('pin_yaw', default_value='0.000', description='插销坐标系相对 base_link 的 yaw [rad]'),
        DeclareLaunchArgument('pin_pitch', default_value='0.000', description='插销坐标系相对 base_link 的 pitch [rad]'),
        DeclareLaunchArgument('pin_roll', default_value='0.000', description='插销坐标系相对 base_link 的 roll [rad]'),
    ]

    pin_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_pin_broadcaster',
        arguments=[
            '--x', LaunchConfiguration('pin_x'),
            '--y', LaunchConfiguration('pin_y'),
            '--z', LaunchConfiguration('pin_z'),
            '--yaw', LaunchConfiguration('pin_yaw'),
            '--pitch', LaunchConfiguration('pin_pitch'),
            '--roll', LaunchConfiguration('pin_roll'),
            '--frame-id', 'base_link',
            '--child-frame-id', 'pin_link'   # 与 docking_server 的 base_frame、检测的 target_frame 一致
        ]
    )

    bridge_node = Node(
        package='laser_bridge',
        executable='laser_bridge_node',
        name='laser_bridge_node',
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {
                'robot_ip': LaunchConfiguration('robot_ip'),
                'target_laser_idx': LaunchConfiguration('target_laser_idx')
            }
        ]
    )

    return LaunchDescription([
        robot_ip_arg,
        laser_idx_arg,
        config_arg,
        *pin_offset_args,
        pin_tf_node,
        bridge_node
    ])