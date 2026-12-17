"""One-command Gazebo simulation for blueberry row navigation."""

import os
import shutil
import subprocess
from pathlib import Path
from typing import List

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
from launch_ros.parameter_descriptions import ParameterValue

from blueberry_greenhouse_navigation.manager.launch_helpers.global_stack import (
    make_global_stack,
)
from blueberry_row_navigation.perception.params import node_overrides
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
    static_plants = (LaunchConfiguration('static_plants')
                     .perform(context).strip().lower()
                     not in ('false', '0', 'no', 'off'))
    world_file, summary = prepare_world(
        worlds_dir, world_name, optimize_world,
        static_plants=static_plants)

    global_navigation = (
        LaunchConfiguration('global_navigation').perform(context)
        .strip().lower() not in ('false', '0', 'no', 'off'))
    global_map_file = (LaunchConfiguration('global_map_file')
                       .perform(context).strip())
    if not global_map_file:
        global_map_file = str(
            Path(get_package_share_directory('blueberry_greenhouse_navigation'))
            / 'config' / 'greenhouse_map_sim.yaml')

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
            'vel_filter_window': LaunchConfiguration('vel_filter_window'),
            'vel_clamp_linear': LaunchConfiguration('vel_clamp_linear'),
            'vel_clamp_angular': LaunchConfiguration('vel_clamp_angular'),
            'odom_topic': f'/{robot_namespace}/platform/odom',
            'raw_scan_topic': f'/{robot_namespace}/sensors/lidar2d_0/scan',
            'raw_scan1_topic': f'/{robot_namespace}/sensors/lidar2d_1/scan',
            'scan0_topic': '/scan_0',
            'scan1_topic': '/scan_1',
            'use_ground_truth': LaunchConfiguration('use_ground_truth'),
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
    fusion = Node(
        package='laser_bridge',
        executable='dual_lidar_fusion_node',
        name='dual_lidar_fusion_node',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            str(share / 'config' / 'sim_fusion.yaml'),
        ],
    )
    row_nav_remap = (('/cmd_vel', '/row_motion_cmd')
                     if global_navigation
                     else ('/cmd_vel', f'/{robot_namespace}/cmd_vel'))
    # The YAML file must come first.  rclcpp applies a node-specific section
    # (``row_navigation:``) after wildcard (``/**``) entries that appear in an
    # earlier parameter file, which would silently discard later wildcard
    # overrides such as ``max_goal_x``.  Putting the file first lets the
    # wildcard dicts below take effect in list order.
    navigation_params = [
        str(share / 'config' / 'sim_nav_params.yaml'),
        {'use_sim_time': use_sim_time},
        {'has_rear_scan': ParameterValue(
            LaunchConfiguration('has_rear_scan'), value_type=bool)},
    ]
    if global_navigation:
        # The arbiter is the only /cmd_vel publisher in global mode and the
        # row stack must be able to accept a full 15 m row plus margin.
        navigation_params.append({'max_goal_x': 50.0})
    navigation = Node(
        package='blueberry_row_navigation',
        executable='row_navigation',
        name='row_navigation',
        output='screen',
        parameters=navigation_params,
        remappings=[row_nav_remap],
    )
    nav_section = yaml.safe_load(
        (share / 'config' / 'sim_nav_params.yaml').read_text()
    )['row_navigation']['ros__parameters']
    perception = Node(
        package='blueberry_row_navigation',
        executable='row_perception',
        name='row_perception',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time},
                    node_overrides(nav_section)],
    )
    navigation_viz = Node(
        package='blueberry_row_navigation',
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
            # The relay makes the namespaced laser TF visible on /tf_static
            # and mirrors it onto laser_0_link / laser_1_link, which the
            # dual-lidar fusion node needs.
            'laser_source_frames': ['lidar2d_0_laser', 'lidar2d_1_laser'],
            'laser_alias_frames': ['laser_0_link', 'laser_1_link'],
            'laser_alias_offsets': ParameterValue(
                LaunchConfiguration('laser_alias_offsets'),
                value_type=List[float]),
            # Simulation-only: publish odom -> base_link from the ground
            # truth pose so RViz (fixed frame odom) and tf2 see a connected
            # world tree.  The controller never uses this pose.
            'ground_truth_topic': (
                '' if global_navigation else '/sim/ground_truth_tf'),
            'truth_frame': f'{robot_namespace}/robot',
            'odom_frame': 'odom',
            'base_frame': 'base_link',
        }],
    )
    global_actions = []
    if global_navigation:
        robot_cmd_topic = (f'/{robot_namespace}/cmd_vel'
                           if robot_namespace else '/cmd_vel')
        planner_params = {
            'robot_half_width': ParameterValue(
                LaunchConfiguration('robot_half_width'), value_type=float),
            'robot_half_length': ParameterValue(
                LaunchConfiguration('robot_half_length'), value_type=float),
            'aisle_start_clearance': ParameterValue(
                LaunchConfiguration('aisle_start_clearance'), value_type=float),
        }
        global_actions = make_global_stack(
            global_map_file, use_sim_time,
            LaunchConfiguration('global_initial_yaw'),
            cmd_vel_topic=robot_cmd_topic,
            planner_params=planner_params)
        global_actions.append(Node(
            package='blueberry_sim_bringup',
            executable='sim_rtk_bridge',
            name='sim_rtk_bridge',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'truth_topic': '/sim/ground_truth_tf',
                'truth_frame': f'{robot_namespace}/robot',
                'output_topic': '/rtk/navsatfix',
                'frame_id': 'gps_link',
                'map_file': global_map_file,
                'fix_type': 3,
                'publish_rate': 10.0,
            }],
        ))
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
            ', dynamic plants=', str(summary['dynamic_plants']),
            ', static plants=', str(summary['static_plants']),
            ', shadows/clouds/GUI extras disabled']),
        LogInfo(msg=['Chassis: Ignition native VelocityControl '
                     '(ideal 3-axis omnidirectional motion)']),
        gz_world,
        spawn_robot,
        bridge,
        ground_truth_bridge,
        fusion,
        navigation,
        perception,
        navigation_viz,
        diagnostics,
        tf_relay,
        *global_actions,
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
                        'extras while keeping every plant.'),
        DeclareLaunchArgument(
            'static_plants', default_value='false',
            description='Keep plants as static bodies instead of dynamic ones. '
                        'Dynamic is the default so the robot can push through '
                        'them; static saves physics time.'),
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
        DeclareLaunchArgument('vel_delay_ms', default_value='20.0'),
        DeclareLaunchArgument('use_ground_truth', default_value='true'),
        DeclareLaunchArgument('has_rear_scan', default_value='true',
                              description='Whether the goal precheck may use '
                                          'rear clearance for reverse goals.'),
        DeclareLaunchArgument('vel_filter_window', default_value='3'),
        DeclareLaunchArgument('vel_clamp_linear', default_value='0.7'),
        DeclareLaunchArgument('vel_clamp_angular', default_value='0.7'),
        DeclareLaunchArgument(
            'laser_alias_offsets', default_value='[0.0, 0.0, 0.0, 0.0]',
            description='Planar (x,y) offsets per laser alias TF: '
                        '[lidar0_x, lidar0_y, lidar1_x, lidar1_y].'),
        DeclareLaunchArgument(
            'global_navigation', default_value='false',
            description='Start the global greenhouse navigation stack and '
                        'remap row_navigation /cmd_vel to /row_motion_cmd.'),
        DeclareLaunchArgument(
            'global_map_file', default_value='',
            description='Greenhouse map for global mode; empty uses '
                        'blueberry_greenhouse_navigation/config/greenhouse_map_sim.yaml.'),
        DeclareLaunchArgument(
            'global_initial_yaw', default_value=LaunchConfiguration('spawn_yaw'),
            description='Known initial heading for the simulated robot.'),
        DeclareLaunchArgument(
            'robot_half_width', default_value='0.26',
            description='Robot half width used for aisle start clearance.'),
        DeclareLaunchArgument(
            'robot_half_length', default_value='0.35',
            description='Robot half length used for aisle start clearance.'),
        DeclareLaunchArgument(
            'aisle_start_clearance', default_value='0.05',
            description='Extra clearance from aisle edges at planning start.'),
        DeclareLaunchArgument(
            'kill_stale', default_value='true',
            description='Terminate leftover Gazebo launches before starting. '
                        'Disable when another simulator session must survive.'),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=prepare_simulation)])
