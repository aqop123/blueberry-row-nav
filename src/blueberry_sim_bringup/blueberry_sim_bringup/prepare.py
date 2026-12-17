"""
Launch-time preparation helpers for the Gazebo row navigation simulation.

Kept separate from the launch description so URDF patching, world
optimisation and stale-process discovery can be unit tested.
"""

import os
import shutil
import signal
import subprocess
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory

from .world_optimizer import optimize_world_text

GENERATORS = (
    ('clearpath_generator_common', 'generate_description'),
    ('clearpath_generator_common', 'generate_semantic_description'),
    ('clearpath_generator_gz', 'generate_launch'),
    ('clearpath_generator_gz', 'generate_param'),
)

_GREENHOUSE_BIN = (
    '/install/blueberry_greenhouse_navigation/lib/'
    'blueberry_greenhouse_navigation/')

GAZEBO_COMMAND_PATTERNS = (
    'ign gazebo',
    'ign-gazebo',
    'gz sim',
    'gzsim',
    'gzserver',
    'gzclient',
    'gazebo --verbose',
)

# A stale launch tree can outlive its `ros2 launch` parent.  These patterns
# identify this workspace's simulation nodes so a new launch can reclaim them.
# In particular, more than one row_navigation_viz would publish conflicting
# odom -> temp_odom transforms and make RViz's frame jump.
STALE_SIM_COMMAND_PATTERNS = GAZEBO_COMMAND_PATTERNS + (
    '/install/blueberry_row_navigation/lib/blueberry_row_navigation/row_navigation',
    '/install/blueberry_row_navigation/lib/blueberry_row_navigation/row_navigation_viz',
    '/install/blueberry_row_navigation/lib/blueberry_row_navigation/row_perception',
    '/install/blueberry_sim_bringup/lib/blueberry_sim_bringup/feedback_vel_bridge',
    '/install/blueberry_sim_bringup/lib/blueberry_sim_bringup/tf_relay',
    '/install/blueberry_sim_bringup/lib/blueberry_sim_bringup/sim_diagnostics',
    '/install/laser_bridge/lib/laser_bridge/dual_lidar_fusion_node',
    '/install/blueberry_sim_bringup/lib/blueberry_sim_bringup/sim_rtk_bridge',
    _GREENHOUSE_BIN + 'global_map_node',
    _GREENHOUSE_BIN + 'rtk_adapter',
    _GREENHOUSE_BIN + 'blueberry_localization',
    _GREENHOUSE_BIN + 'global_planner',
    _GREENHOUSE_BIN + 'motion_arbiter',
    _GREENHOUSE_BIN + 'aisle_controller',
    _GREENHOUSE_BIN + 'row_nav_adapter',
    _GREENHOUSE_BIN + 'navigation_manager',
    '__node:=gps_link_static_tf',
    '__ns:=/do100_0000',
    '__node:=clock_bridge',
    '__node:=ground_truth_bridge',
)


def list_processes():
    """Return ``{pid: (ppid, command)}`` for the current process table."""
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


def ancestor_pids(pid, processes):
    ancestors = set()
    while pid in processes and pid not in ancestors:
        ancestors.add(pid)
        pid = processes[pid][0]
    return ancestors


def gazebo_target_pids(processes, protected):
    """PIDs of stale simulation launches (and their helpers), or an empty set."""
    targets = {
        pid for pid, (_, command) in processes.items()
        if pid not in protected
        and any(pattern in command for pattern in STALE_SIM_COMMAND_PATTERNS)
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
    return targets


def kill_stale_gazebo():
    """Terminate leftover Gazebo launches before starting a new simulation."""
    processes = list_processes()
    protected = ancestor_pids(os.getpid(), processes)
    targets = gazebo_target_pids(processes, protected)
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


def patch_urdf(urdf_text: str, cmd_vel_topic: str) -> str:
    """Replace ros2_control with Ignition's VelocityControl.

    cmd_vel directly drives the base_link for ideal 3-axis omnidirectional
    motion: X, Y and yaw.  Wheel friction physics is bypassed so the
    single-axis navigation can be validated reliably.
    """
    root = ET.fromstring(urdf_text)

    for plugin in list(root.iter('plugin')):
        if 'IgnitionROS2ControlPlugin' in plugin.get('name', ''):
            for parent in root.iter():
                if plugin in list(parent):
                    parent.remove(plugin)
                    break

    if any(p.get('name') == 'ignition::gazebo::systems::VelocityControl'
           for p in root.iter('plugin')):
        return ET.tostring(root, encoding='unicode')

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
    ET.SubElement(plugin, 'topic').text = cmd_vel_topic
    return ET.tostring(root, encoding='unicode')


def _run_generator(package, executable, setup_path):
    command = ['ros2', 'run', package, executable, '-s', str(setup_path)]
    result = subprocess.run(command, text=True, capture_output=True)
    if result.returncode != 0:
        raise RuntimeError(
            f"{' '.join(command)} failed:\n{result.stdout}{result.stderr}")


def prepare_robot_description(setup_path: Path, use_sim_time) -> str:
    """Generate, expand and patch the robot URDF for the simulation.

    Only ``robot.expanded.urdf`` is written; the generator-owned
    ``robot.urdf.xacro`` is left untouched.
    """
    setup_path = Path(setup_path)
    for package, executable in GENERATORS:
        _run_generator(package, executable, setup_path)

    config = yaml.safe_load((setup_path / 'robot.yaml').read_text()) or {}
    namespace = (config.get('system', {}).get('ros2', {})
                 .get('namespace', '') or '')
    control_yaml = setup_path / 'platform' / 'config' / 'control.yaml'

    command = [
        shutil.which('xacro') or 'xacro',
        str(setup_path / 'robot.urdf.xacro'),
        f'is_sim:={use_sim_time}',
        f'gazebo_controllers:={control_yaml}',
        f'namespace:={namespace}',
        'use_fake_hardware:=false',
        'use_manipulation_controllers:=false',
        'use_platform_controllers:=true',
    ]
    expanded = subprocess.run(
        command, text=True, capture_output=True, check=True).stdout
    patched = patch_urdf(expanded, f'/model/{namespace}/robot/cmd_vel')
    (setup_path / 'robot.expanded.urdf').write_text(patched, encoding='utf-8')
    return patched


def prepare_world(worlds_dir: Path, world_name: str, optimize: bool,
                  runtime_dir: Path = None,
                  static_plants: bool = False) -> tuple:
    """Resolve the heightmap placeholder, optionally optimize, write runtime world."""
    worlds_dir = Path(worlds_dir)
    runtime_dir = Path(runtime_dir) if runtime_dir is not None else (
        Path.home() / '.ros' / 'blueberry_sim' / 'worlds')
    runtime_dir.mkdir(parents=True, exist_ok=True)
    world_text = (worlds_dir / world_name).read_text(encoding='utf-8')
    world_text = world_text.replace(
        '@HEIGHTMAP_PATH@',
        str(worlds_dir / 'virtual_maize_field_heightmap.png'))
    summary = {
        'heightmap_removed': False,
        'static_plants': 0,
        'dynamic_plants': 0,
    }
    if optimize:
        world_text, summary = optimize_world_text(
            world_text, static_plants=static_plants)
    world_file = runtime_dir / world_name
    world_file.write_text(world_text, encoding='utf-8')
    return world_file, summary


def without_control_include(text: str) -> str:
    """Remove the ros2_control include from clearpath's platform launch.

    The simulation drives the chassis through Ignition's native
    VelocityControl instead of ros2_control, so the stock control launch only
    produces a 60 s ``controller_manager`` timeout and a FATAL spawner log.
    """
    start = text.find('# Launch clearpath_control/control.launch.py')
    end = text.find('# Launch localization (ekf node)', start)
    if start < 0 or end <= start:
        raise RuntimeError(
            'cannot locate the ros2_control include in platform.launch.py')
    return text[:start] + text[end:]


def without_teleop_joy_include(text: str) -> str:
    """Remove the physical-joystick teleop include from the platform launch.

    There is no joystick in the simulation and autonomous row navigation does
    not use manual teleoperation.
    """
    start = text.find('# Launch clearpath_control/teleop_joy.launch.py')
    end = text.find('\n        ]', start)
    if start < 0 or end <= start:
        raise RuntimeError(
            'cannot locate the teleop_joy include in platform.launch.py')
    if 'launch_file_teleop_joy' not in text[start:end]:
        raise RuntimeError(
            'unexpected teleop_joy block format in platform.launch.py')
    return text[:start] + text[end:]


def patched_platform_launch(text: str) -> str:
    """Apply all local modifications to clearpath's platform launch."""
    return without_teleop_joy_include(without_control_include(text))


def without_imu_filter_action(text: str) -> str:
    """Stop starting imu_filter_madgwick in the generated platform service."""
    line = '    ld.add_action(node_imu_filter_node)'
    if line not in text:
        return text
    return text.replace(
        line, '    # imu_filter_node disabled: no raw IMU/mag data in the sim')


def patch_platform_service(setup_path: Path, clearpath_launch_path=None):
    """Point the generated platform service at a trimmed launch file."""
    setup_path = Path(setup_path)
    service = setup_path / 'platform' / 'launch' / 'platform-service.launch.py'
    if not service.exists():
        return None
    if clearpath_launch_path is None:
        clearpath_launch_path = (
            Path(get_package_share_directory('clearpath_common'))
            / 'launch' / 'platform.launch.py')
    local = setup_path / 'platform' / 'launch' / 'platform_no_control.launch.py'
    local.write_text(
        patched_platform_launch(
            Path(clearpath_launch_path).read_text(encoding='utf-8')),
        encoding='utf-8')

    text = service.read_text(encoding='utf-8')
    old = ("    launch_file_platform = PathJoinSubstitution([\n"
           "        pkg_clearpath_common, 'launch', 'platform.launch.py'])")
    new = f'    launch_file_platform = {str(local)!r}'
    if old not in text:
        if 'platform_no_control.launch.py' not in text:
            raise RuntimeError(
                'unexpected platform-service.launch.py format; cannot skip '
                'the ros2_control controllers')
    else:
        text = text.replace(old, new)
    service.write_text(without_imu_filter_action(text), encoding='utf-8')
    return service
