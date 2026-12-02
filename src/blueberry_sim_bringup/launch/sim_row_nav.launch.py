"""One-command Gazebo simulation for blueberry row navigation."""

import os
import shutil
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from blueberry_sim_bringup.world_optimizer import optimize_world_text


def prepare_simulation(context):
    share = Path(get_package_share_directory('blueberry_sim_bringup'))
    setup_path = Path(
        LaunchConfiguration('setup_path').perform(context)).expanduser()
    setup_path.mkdir(parents=True, exist_ok=True)
    shutil.copy(share / 'config' / 'clearpath_ridgeback.yaml',
                setup_path / 'robot.yaml')

    world_name = LaunchConfiguration('world_name').perform(context)
    worlds_dir = share / 'worlds'
    runtime_dir = Path.home() / '.ros' / 'blueberry_sim' / 'worlds'
    runtime_dir.mkdir(parents=True, exist_ok=True)
    world_text = (worlds_dir / world_name).read_text(encoding='utf-8')
    world_text = world_text.replace(
        '@HEIGHTMAP_PATH@', str(worlds_dir / 'virtual_maize_field_heightmap.png'))
    optimize = LaunchConfiguration('optimize_world').perform(context).lower()
    summary = {'heightmap_removed': False, 'static_plants': 0}
    if optimize not in ('false', '0', 'no', 'off'):
        world_text, summary = optimize_world_text(world_text)
    world_file = runtime_dir / world_name
    world_file.write_text(world_text, encoding='utf-8')

    resource_paths = [get_package_share_directory('virtual_maize_field')]
    for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(':'):
        share_dir = Path(prefix) / 'share'
        if share_dir.is_dir():
            resource_paths.append(str(share_dir))
    inherited = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    if inherited:
        resource_paths.append(inherited)
    resource_path = ':'.join(resource_paths)

    use_sim_time = LaunchConfiguration('use_sim_time')
    gz_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory('virtual_maize_field'))
                / 'launch' / 'simulation.launch.py')),
        launch_arguments={
            'world_path': str(runtime_dir),
            'world_name': world_name,
            'use_sim_time': use_sim_time,
            'paused': LaunchConfiguration('paused'),
            'headless': LaunchConfiguration('headless'),
        }.items(),
    )
    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory('clearpath_gz'))
                / 'launch' / 'robot_spawn.launch.py')),
        launch_arguments={
            'setup_path': str(setup_path),
            'world': 'virtual_maize_field',
            'use_sim_time': use_sim_time,
            'rviz': 'false',
            'generate': 'true',
            'x': LaunchConfiguration('spawn_x'),
            'y': LaunchConfiguration('spawn_y'),
            'z': LaunchConfiguration('spawn_z'),
            'yaw': LaunchConfiguration('spawn_yaw'),
        }.items(),
    )
    bridge = Node(
        package='blueberry_sim_bringup',
        executable='feedback_vel_bridge',
        name='feedback_vel_bridge',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'vel_noise_std': LaunchConfiguration('vel_noise_std'),
            'vel_delay_ms': LaunchConfiguration('vel_delay_ms'),
        }],
    )
    ground_truth_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ground_truth_bridge',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'config_file': str(share / 'config' / 'sim_gt_bridge.yaml'),
        }],
    )
    navigation = Node(
        package='blueberry_row_nav',
        executable='row_navigation',
        name='row_navigation',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time},
                    str(share / 'config' / 'sim_nav_params.yaml')],
        remappings=[('/cmd_vel', '/r100_0000/cmd_vel')],
    )
    diagnostics = Node(
        package='blueberry_sim_bringup',
        executable='sim_diagnostics',
        name='sim_diagnostics',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', str(share / 'config' / 'sim_rviz.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[{'use_sim_time': use_sim_time}],
    )
    return [
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', resource_path),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
        LogInfo(msg=['Launching Gazebo world ', str(world_file)]),
        LogInfo(msg=[
            'Cheap world: heightmap removed=',
            str(summary['heightmap_removed']),
            ', static plants=', str(summary['static_plants']),
            ', shadows/clouds/GUI extras disabled']),
        gz_world,
        spawn_robot,
        bridge,
        ground_truth_bridge,
        navigation,
        diagnostics,
        rviz,
    ]


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument(
            'world_name', default_value='blueberry_rows.world',
            description='World file in blueberry_sim_bringup/worlds.'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('paused', default_value='false'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'optimize_world', default_value='true',
            description='Strip expensive heightmap, shadows, clouds and GUI '
                        'extras; keep plants but make them static.'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('setup_path',
                              default_value='~/.ros/blueberry_sim/clearpath'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='-7.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.35'),
        DeclareLaunchArgument('spawn_yaw', default_value='1.5707963267948966'),
        DeclareLaunchArgument('vel_noise_std', default_value='0.005'),
        DeclareLaunchArgument('vel_delay_ms', default_value='40.0'),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=prepare_simulation)])
