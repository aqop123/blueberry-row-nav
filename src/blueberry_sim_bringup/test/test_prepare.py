"""Unit tests for the launch-time preparation helpers."""

import xml.etree.ElementTree as ET

from blueberry_sim_bringup.prepare import (
    gazebo_target_pids, patch_platform_service, patch_urdf,
    patched_platform_launch, prepare_world, without_control_include)

ROBOT_URDF = """<robot name="do100">
  <gazebo>
    <plugin filename="libignition-gazebo-ros2-control.so"
            name="ignition::gazebo::systems::IgnitionROS2ControlPlugin"/>
  </gazebo>
  <gazebo>
    <plugin filename="libignition-gazebo-pose-publisher-system.so"
            name="ignition::gazebo::systems::PosePublisher"/>
  </gazebo>
</robot>"""


def plugin_names(text):
    return [plugin.get('name') for plugin in ET.fromstring(text).iter('plugin')]


def test_patch_urdf_swaps_ros2_control_for_velocity_control():
    patched = patch_urdf(ROBOT_URDF, '/model/do100_0000/robot/cmd_vel')
    names = plugin_names(patched)
    assert 'ignition::gazebo::systems::IgnitionROS2ControlPlugin' not in names
    assert 'ignition::gazebo::systems::VelocityControl' in names
    root = ET.fromstring(patched)
    velocity = next(
        plugin for plugin in root.iter('plugin')
        if plugin.get('name') == 'ignition::gazebo::systems::VelocityControl')
    assert velocity.findtext('topic') == '/model/do100_0000/robot/cmd_vel'


def test_patch_urdf_puts_plugin_in_pose_publisher_block():
    patched = patch_urdf(ROBOT_URDF, '/model/ns/robot/cmd_vel')
    root = ET.fromstring(patched)
    for gazebo in root.findall('gazebo'):
        names = [plugin.get('name') for plugin in gazebo.findall('plugin')]
        if 'ignition::gazebo::systems::PosePublisher' in names:
            assert 'ignition::gazebo::systems::VelocityControl' in names
            return
    raise AssertionError('PosePublisher gazebo block missing')


def test_patch_urdf_is_idempotent():
    once = patch_urdf(ROBOT_URDF, '/model/ns/robot/cmd_vel')
    twice = patch_urdf(once, '/model/ns/robot/cmd_vel')
    assert plugin_names(twice).count(
        'ignition::gazebo::systems::VelocityControl') == 1


def test_gazebo_target_pids_keeps_launch_tree_and_skips_protected():
    processes = {
        1: (0, '/sbin/init'),
        10: (1, 'python3 /opt/ros/humble/bin/ros2 launch sim.launch.py'),
        11: (10, 'ign gazebo -r world.sdf'),
        12: (10, 'python3 helper.py'),
        20: (1, 'bash'),
    }
    assert gazebo_target_pids(processes, protected={1}) == {10, 11, 12}


def test_gazebo_target_pids_ignores_unrelated_processes():
    processes = {1: (0, 'init'), 20: (1, 'bash'), 21: (20, 'vim')}
    assert gazebo_target_pids(processes, protected={1}) == set()


def test_gazebo_target_pids_reclaims_orphaned_viz_node():
    processes = {
        1: (0, 'init'),
        30: (1, '/usr/bin/python3 /ws/install/blueberry_row_navigation/lib/'
                'blueberry_row_navigation/row_navigation_viz --ros-args '
                '-r __node:=row_navigation_viz'),
    }
    assert gazebo_target_pids(processes, protected={1}) == {30}


def test_prepare_world_replaces_heightmap_and_optimizes(tmp_path):
    worlds = tmp_path / 'worlds'
    worlds.mkdir()
    world = worlds / 'test.world'
    world.write_text(
        '<sdf version="1.8"><world name="w">'
        '<scene><shadows>true</shadows><sky><clouds/></sky></scene>'
        '<model name="heightmap"><link name="link"/></model>'
        '<model name="blueberry_flat_ground"><link name="link"/></model>'
        '<include><name>maize_01_0000</name></include>'
        '<gui><plugin filename="GzScene3D"/><plugin filename="Other"/></gui>'
        '<plugin filename="x"><uri>@HEIGHTMAP_PATH@</uri></plugin>'
        '</world></sdf>')

    world_file, summary = prepare_world(
        worlds, 'test.world', True, tmp_path / 'runtime')

    assert world_file == tmp_path / 'runtime' / 'test.world'
    text = world_file.read_text()
    assert '@HEIGHTMAP_PATH@' not in text
    root = ET.fromstring(text)
    assert all(model.get('name') != 'heightmap'
               for model in root.iter('model'))
    assert '<static>false</static>' in text
    assert summary['heightmap_removed'] is True
    assert summary['static_plants'] == 0
    assert summary['dynamic_plants'] == 1


def test_prepare_world_can_keep_plants_static(tmp_path):
    worlds = tmp_path / 'worlds'
    worlds.mkdir()
    world = worlds / 'test.world'
    world.write_text(
        '<sdf version="1.8"><world name="w">'
        '<model name="heightmap"><link name="link"/></model>'
        '<model name="blueberry_flat_ground"><link name="link"/></model>'
        '<include><name>maize_01_0000</name></include>'
        '</world></sdf>')

    world_file, summary = prepare_world(
        worlds, 'test.world', True, tmp_path / 'runtime',
        static_plants=True)

    text = world_file.read_text()
    assert '<static>true</static>' in text
    assert summary['static_plants'] == 1
    assert summary['dynamic_plants'] == 0


PLATFORM_LAUNCH = """
    group_platform_action = GroupAction(
        actions=[
            # Launch clearpath_control/control.launch.py which is just
            # robot_localization.
            IncludeLaunchDescription(
              PythonLaunchDescriptionSource(launch_file_control),
            ),

            # Launch localization (ekf node)
            IncludeLaunchDescription(
              PythonLaunchDescriptionSource(launch_file_localization),
            ),

            # Launch clearpath_control/teleop_joy.launch.py which is
            # tele-operation using a physical joystick.
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(launch_file_teleop_joy),
                launch_arguments=[
                  ('setup_path', setup_path),
                  ('use_sim_time', use_sim_time),
                ]
            ),
        ]
    )
"""

SERVICE_LAUNCH = """
    # Declare launch files
    launch_file_platform = PathJoinSubstitution([
        pkg_clearpath_common, 'launch', 'platform.launch.py'])

    node_imu_filter_node = Node(
        name='imu_filter_node',
        executable='imu_filter_madgwick_node',
        package='imu_filter_madgwick',
    )

    ld.add_action(node_platform_description)
    ld.add_action(node_imu_filter_node)
    return ld
"""


def test_without_control_include_drops_ros2_control_only():
    patched = without_control_include(PLATFORM_LAUNCH)
    assert 'control.launch.py' not in patched
    assert 'localization (ekf node)' in patched
    assert 'launch_file_localization' in patched


def test_patched_platform_launch_drops_teleop_joy_too():
    patched = patched_platform_launch(PLATFORM_LAUNCH)
    assert 'control.launch.py' not in patched
    assert 'teleop_joy.launch.py' not in patched
    assert 'launch_file_teleop_joy' not in patched
    assert 'launch_file_localization' in patched


def test_patch_platform_service_points_at_local_launch(tmp_path):
    setup = tmp_path / 'clearpath'
    launch_dir = setup / 'platform' / 'launch'
    launch_dir.mkdir(parents=True)
    service = launch_dir / 'platform-service.launch.py'
    service.write_text(SERVICE_LAUNCH)
    source = tmp_path / 'platform.launch.py'
    source.write_text(PLATFORM_LAUNCH)

    patched = patch_platform_service(setup, source)

    assert patched == service
    local = launch_dir / 'platform_no_control.launch.py'
    assert local.exists()
    assert 'control.launch.py' not in local.read_text()
    assert 'teleop_joy.launch.py' not in local.read_text()
    text = service.read_text()
    assert str(local) in text
    assert 'ld.add_action(node_imu_filter_node)' not in text
    assert 'ld.add_action(node_platform_description)' in text
