"""One-command Gazebo simulation for blueberry row navigation."""

import os
import shutil
import subprocess
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from blueberry_row_perception.params import node_overrides
from blueberry_sim_bringup.prepare import (
    kill_stale_gazebo,
    patch_platform_service,
    prepare_robot_description,
    prepare_world,
)


def prepare_simulation(context):
    kill_stale = (LaunchConfiguration('kill_stale')
                  .perform(context).strip().lower()
                  not in ('false', '0', 'no', 'off'))
    killed_pids = kill_stale_gazebo() if kill_stale else []
    share = Path(get_package_share_directory('blueberry_sim_bringup'))
    setup_path = Path(
        LaunchConfiguration('setup_path').perform(context)).expanduser()
    setup_path.mkdir(parents=True, exist_ok=True)
    robot_config_file = LaunchConfiguration('robot_config').perform(context)
    config_source = (Path(robot_config_file).expanduser()
                     if robot_config_file.startswith('/')
                     else share / 'config' / robot_config_file)
    shutil.copy(config_source, setup_path / 'robot.yaml')

    use_sim_time_value = LaunchConfiguration('use_sim_time').perform(context)
    optimize_robot = (LaunchConfiguration('optimize_robot')
                      .perform(context).strip().lower()
                      not in ('false', '0', 'no', 'off'))
    if optimize_robot:
        prepare_robot_description(setup_path, use_sim_time_value)
    # Drop the stock ros2_control controllers: VelocityControl drives the
    # chassis and the spawner would only time out with a FATAL log line.
    patch_platform_service(setup_path)
    robot_config = yaml.safe_load((setup_path / 'robot.yaml').read_text()) or {}
    robot_namespace = (robot_config.get('system', {}).get('ros2', {})
                       .get('namespace', '') or '')
    robot_namespace = robot_namespace.strip('/')

    world_name = LaunchConfiguration('world_name').perform(context)
    worlds_dir = share / 'worlds'
    optimize_world = (LaunchConfiguration('optimize_world')
                      .perform(context).strip().lower()
                      not in ('false', '0', 'no', 'off'))
    world_file, summary = prepare_world(
        worlds_dir, world_name, optimize_world)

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
            'world_path': str(world_file.parent),
            'world_name': world_name,
            'use_sim_time': use_sim_time,
            'paused': LaunchConfiguration('paused'),
            'headless': LaunchConfiguration('headless'),
        }.items(),
    )
    # Reproduce clearpath_gz/robot_spawn.launch.py locally, but spawn the
    # model with `-string` instead of `-topic robot_description`.  The stock
    # launch starts robot_state_publisher and `ros_gz_sim create -topic` in
    # parallel; create's TRANSIENT_LOCAL subscription often misses the URDF
    # publisher and waits forever.  Passing the expanded URDF inline removes
    # that race entirely.
    robot_name = f'{robot_namespace}/robot' if robot_namespace else 'robot'
    sensor_prefix = (
        f'/world/virtual_maize_field/model/{robot_name}/link/base_link/sensor/')
    spawn_services = []
    for service in ('platform', 'sensors', 'manipulators'):
        service_launch = setup_path / service / 'launch' / f'{service}-service.launch.py'
        if service_launch.exists():
            spawn_services.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(service_launch)),
                launch_arguments={'prefix': sensor_prefix}.items(),
            ))
    urdf_source = setup_path / 'robot.expanded.urdf'
    if not urdf_source.exists():
        expanded = subprocess.run(
            [shutil.which('xacro') or 'xacro', str(setup_path / 'robot.urdf.xacro'),
             f'is_sim:={use_sim_time_value}',
             f'gazebo_controllers:={setup_path / "platform" / "config" / "control.yaml"}',
             f'namespace:={robot_namespace}',
             'use_fake_hardware:=false',
             'use_manipulation_controllers:=false',
             'use_platform_controllers:=true'],
            text=True, capture_output=True, check=True).stdout
        urdf_source.write_text(expanded, encoding='utf-8')
    spawn_robot = GroupAction(spawn_services + [
        Node(
            package='ros_gz_sim',
            executable='create',
            namespace=robot_namespace,
            arguments=[
                '-name', robot_name,
                '-x', LaunchConfiguration('spawn_x'),
                '-y', LaunchConfiguration('spawn_y'),
                '-z', LaunchConfiguration('spawn_z'),
                '-Y', LaunchConfiguration('spawn_yaw'),
                '-string', urdf_source.read_text(encoding='utf-8'),
            ],
            output='screen',
        ),
    ])
    bridge = Node(
        package='blueberry_sim_bringup',
        executable='feedback_vel_bridge',
        name='feedback_vel_bridge',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'vel_noise_std': LaunchConfiguration('vel_noise_std'),
            'vel_delay_ms': LaunchConfiguration('vel_delay_ms'),
            'odom_topic': f'/{robot_namespace}/platform/odom',
            'raw_scan_topic': f'/{robot_namespace}/sensors/lidar2d_0/scan',
            'use_ground_truth': True,
            'truth_frame': f'{robot_namespace}/robot',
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
        remappings=[('/cmd_vel', f'/{robot_namespace}/cmd_vel')],
    )
    nav_section = yaml.safe_load(
        (share / 'config' / 'sim_nav_params.yaml').read_text()
    )['row_navigation']['ros__parameters']
    perception = Node(
        package='blueberry_row_perception',
        executable='row_perception',
        name='row_perception',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'perception_rate': 20.0},
                    node_overrides(nav_section)],
    )
    navigation_viz = Node(
        package='blueberry_row_nav',
        executable='row_navigation_viz',
        name='row_navigation_viz',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time},
                    str(share / 'config' / 'sim_nav_params.yaml')],
    )
    diagnostics = Node(
        package='blueberry_sim_bringup',
        executable='sim_diagnostics',
        name='sim_diagnostics',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )
    tf_relay = Node(
        package='blueberry_sim_bringup',
        executable='tf_relay',
        name='tf_relay',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'source_namespace': f'/{robot_namespace}',
            # Simulation-only: publish odom -> base_link from the ground
            # truth pose so RViz (fixed frame odom) and tf2 see a connected
            # world tree.  The controller never uses this pose.
            'ground_truth_topic': '/sim/ground_truth_tf',
            'truth_frame': f'{robot_namespace}/robot',
            'odom_frame': 'odom',
            'base_frame': 'base_link',
        }],
    )
    # Snapshot the value before the clearpath include runs: that include passes
    # 'rviz': 'false' and, in Humble, include arguments leak into the global
    # launch context, which would otherwise silently disable this node.
    rviz_enabled = (LaunchConfiguration('rviz').perform(context)
                    .strip().lower() in ('true', '1'))
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', str(share / 'config' / 'sim_rviz.rviz')],
        condition=IfCondition('true' if rviz_enabled else 'false'),
        parameters=[{'use_sim_time': use_sim_time}],
    )
    actions = [
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', resource_path),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
        LogInfo(msg=[
            'Stale Gazebo processes terminated: ',
            ', '.join(str(pid) for pid in killed_pids) or 'none']),
        LogInfo(msg=['Launching Gazebo world ', str(world_file)]),
        LogInfo(msg=[
            'Cheap world: heightmap removed=',
            str(summary['heightmap_removed']),
            ', static plants=', str(summary['static_plants']),
            ', shadows/clouds/GUI extras disabled']),
        LogInfo(msg=['Chassis: Ignition native VelocityControl '
                     '(ideal 3-axis omnidirectional motion)']),
        gz_world,
        spawn_robot,
        bridge,
        ground_truth_bridge,
        navigation,
        perception,
        navigation_viz,
        diagnostics,
        tf_relay,
        rviz,
    ]
    return [action for action in actions if action is not None]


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
        DeclareLaunchArgument(
            'robot_config', default_value='clearpath_dingo_do100.yaml',
            description='Clearpath robot yaml in this package, or an absolute '
                        'path. do100 is the mecanum-wheel omnidirectional base.'),
        DeclareLaunchArgument(
            'optimize_robot', default_value='true',
            description='Expand the robot xacro and install the native '
                        'VelocityControl plugin for ideal 3-axis motion.'),
        DeclareLaunchArgument('setup_path',
                              default_value='~/.ros/blueberry_sim/clearpath'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='-7.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.12'),
        DeclareLaunchArgument('spawn_yaw', default_value='1.5707963267948966'),
        DeclareLaunchArgument('vel_noise_std', default_value='0.005'),
        DeclareLaunchArgument('vel_delay_ms', default_value='40.0'),
        DeclareLaunchArgument(
            'kill_stale', default_value='true',
            description='Terminate leftover Gazebo launches before starting. '
                        'Disable when another simulator session must survive.'),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=prepare_simulation)])
