"""One-command Gazebo simulation for blueberry row navigation."""

import os
import shutil
import signal
import subprocess
import time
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

from blueberry_sim_bringup.world_optimizer import optimize_world_text

GENERATORS = (
    ('clearpath_generator_common', 'generate_description'),
    ('clearpath_generator_common', 'generate_semantic_description'),
    ('clearpath_generator_gz', 'generate_launch'),
    ('clearpath_generator_gz', 'generate_param'),
)

GAZEBO_COMMAND_PATTERNS = (
    'ign gazebo',
    'ign-gazebo',
    'gz sim',
    'gzsim',
    'gzserver',
    'gzclient',
    'gazebo --verbose',
)


def _list_processes():
    result = subprocess.run(
        ['ps', '-eo', 'pid=,ppid=,args='], text=True, capture_output=True)
    if result.returncode != 0:
        return {}
    processes = {}
    for line in result.stdout.splitlines():
        fields = line.strip().split(None, 2)
        if len(fields) == 3:
            processes[int(fields[0])] = (int(fields[1]), fields[2])
    return processes


def _ancestor_pids(pid, processes):
    ancestors = set()
    while pid in processes and pid not in ancestors:
        ancestors.add(pid)
        pid = processes[pid][0]
    return ancestors


def _kill_stale_gazebo():
    """Terminate leftover Gazebo launches before starting a new simulation."""
    processes = _list_processes()
    protected = _ancestor_pids(os.getpid(), processes)
    targets = {
        pid for pid, (_, command) in processes.items()
        if pid not in protected
        and any(pattern in command for pattern in GAZEBO_COMMAND_PATTERNS)
    }
    # A Gazebo process is normally started by a `ros2 launch` that also owns
    # the bridges and other sim nodes.  Kill that whole stale launch tree so
    # no orphaned helpers keep holding ports/topics.
    roots = set(targets)
    for target in targets:
        node = target
        while node in processes and node not in protected:
            ppid, command = processes[node]
            if 'ros2 launch' in command:
                roots.add(node)
            node = ppid
    targets = roots

    changed = True
    while changed:
        changed = False
        for pid, (ppid, _) in processes.items():
            if ppid in targets and pid not in protected and pid not in targets:
                targets.add(pid)
                changed = True

    if not targets:
        return []

    for pid in targets:
        try:
            os.kill(pid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError):
            pass

    deadline = time.monotonic() + 3.0
    remaining = set(targets)
    while remaining and time.monotonic() < deadline:
        for pid in list(remaining):
            try:
                os.kill(pid, 0)
            except (ProcessLookupError, PermissionError):
                remaining.discard(pid)
        if remaining:
            time.sleep(0.1)
    for pid in remaining:
        try:
            os.kill(pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
    return sorted(targets)


def _run_generator(package, executable, setup_path):
    command = ['ros2', 'run', package, executable, '-s', str(setup_path)]
    result = subprocess.run(command, text=True, capture_output=True)
    if result.returncode != 0:
        raise RuntimeError(
            f"{' '.join(command)} failed:\n{result.stdout}{result.stderr}")


def _prepare_robot_description(setup_path, use_sim_time):
    """Expand xacro, replace ros2_control with Ignition's VelocityControl.

    cmd_vel directly drives the base_link for ideal 3-axis omnidirectional
    motion: X, Y and yaw.  Wheel friction physics is bypassed so the
    single-axis navigation can be validated reliably.
    """
    for package, executable in GENERATORS:
        _run_generator(package, executable, setup_path)

    config = yaml.safe_load((setup_path / 'robot.yaml').read_text()) or {}
    namespace = (config.get('system', {}).get('ros2', {})
                 .get('namespace', '') or '')
    control_yaml = setup_path / 'platform' / 'config' / 'control.yaml'

    source = setup_path / 'robot.urdf.xacro'
    command = [
        shutil.which('xacro') or 'xacro',
        str(source),
        f'is_sim:={use_sim_time}',
        f'gazebo_controllers:={control_yaml}',
        f'namespace:={namespace}',
        'use_fake_hardware:=false',
        'use_manipulation_controllers:=false',
        'use_platform_controllers:=true',
    ]
    expanded = subprocess.run(
        command, text=True, capture_output=True, check=True).stdout

    import xml.etree.ElementTree as ET
    root = ET.fromstring(expanded)

    # Remove ros2_control: its mecanum controller cannot move sideways on
    # Ignition 6, and it would fight VelocityControl over the wheel joints.
    for plugin in list(root.iter('plugin')):
        if 'IgnitionROS2ControlPlugin' in plugin.get('name', ''):
            for parent in root.iter():
                if plugin in list(parent):
                    parent.remove(plugin)
                    break

    # Put the system plugin in the root <gazebo> that already has
    # PosePublisher; Clearpath URDFs contain several root-level <gazebo>
    # blocks and only that one is reliably loaded as model plugins.
    gazebo_root = None
    for candidate in root.findall('gazebo'):
        if candidate.get('reference') is not None:
            continue
        if any('PosePublisher' in p.get('name', '')
               for p in candidate.findall('plugin')):
            gazebo_root = candidate
            break
    if gazebo_root is None:
        gazebo_root = ET.SubElement(root, 'gazebo')

    plugin = ET.SubElement(gazebo_root, 'plugin')
    plugin.set('filename', 'ignition-gazebo-velocity-control-system')
    plugin.set('name', 'ignition::gazebo::systems::VelocityControl')
    ET.SubElement(plugin, 'topic').text = f'/model/{namespace}/robot/cmd_vel'

    patched = ET.tostring(root, encoding='unicode')
    source.write_text(patched, encoding='utf-8')
    # Also save the fully expanded URDF for `ros_gz_sim create -string`.
    (setup_path / 'robot.expanded.urdf').write_text(patched, encoding='utf-8')
    return patched


def prepare_simulation(context):
    killed_pids = _kill_stale_gazebo()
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
        _prepare_robot_description(setup_path, use_sim_time_value)
    generate_description = 'false' if optimize_robot else 'true'
    robot_config = yaml.safe_load((setup_path / 'robot.yaml').read_text()) or {}
    robot_namespace = (robot_config.get('system', {}).get('ros2', {})
                       .get('namespace', '') or '')
    robot_namespace = robot_namespace.strip('/')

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
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=prepare_simulation)])
