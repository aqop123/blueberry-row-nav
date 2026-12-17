"""Shared launch actions for the greenhouse global navigation stack."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PACKAGE = 'blueberry_greenhouse_navigation'


def _load_gps_offsets(localization_yaml):
    """Read the measured antenna lever arm from the localization config."""
    data = yaml.safe_load(Path(localization_yaml).read_text()) or {}
    params = (data.get('blueberry_localization', {})
              .get('ros__parameters', {}))
    return (
        float(params.get('gps_x_offset', 0.0)),
        float(params.get('gps_y_offset', 0.0)),
        float(params.get('gps_z_offset', 0.0)),
    )


def make_global_stack(map_file, use_sim_time, initial_yaw,
                      cmd_vel_topic='/cmd_vel', planner_params=None):
    """Return the global navigation nodes as launch actions."""
    share = Path(get_package_share_directory(PACKAGE))
    config = share / 'config'
    localization_yaml = str(config / 'localization.yaml')
    arbiter_yaml = str(config / 'motion_arbiter.yaml')
    aisle_yaml = str(config / 'aisle_controller.yaml')
    adapter_yaml = str(config / 'row_nav_adapter.yaml')
    manager_yaml = str(config / 'navigation_manager.yaml')
    sim_time = ParameterValue(use_sim_time, value_type=bool)
    planner_params = dict(planner_params or {})
    gps_x, gps_y, gps_z = _load_gps_offsets(localization_yaml)

    return [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='gps_link_static_tf',
            output='screen',
            arguments=[
                f'{gps_x}', f'{gps_y}', f'{gps_z}',
                '0', '0', '0', 'base_link', 'gps_link',
            ],
            parameters=[{'use_sim_time': sim_time}],
        ),
        Node(
            package=PACKAGE,
            executable='global_map_node',
            name='global_map',
            output='screen',
            parameters=[{
                'use_sim_time': sim_time,
                'map_file': ParameterValue(map_file, value_type=str),
            }],
        ),
        Node(
            package=PACKAGE,
            executable='rtk_adapter',
            name='rtk_adapter',
            output='screen',
            parameters=[
                localization_yaml,
                {
                    'use_sim_time': sim_time,
                    'map_file': ParameterValue(map_file, value_type=str),
                },
            ],
        ),
        Node(
            package=PACKAGE,
            executable='blueberry_localization',
            name='blueberry_localization',
            output='screen',
            parameters=[
                localization_yaml,
                {
                    'use_sim_time': sim_time,
                    'initial_yaw': ParameterValue(
                        initial_yaw, value_type=float),
                },
            ],
        ),
        Node(
            package=PACKAGE,
            executable='global_planner',
            name='global_planner',
            output='screen',
            parameters=[
                {
                    'use_sim_time': sim_time,
                    'map_file': ParameterValue(map_file, value_type=str),
                },
                planner_params,
            ],
        ),
        Node(
            package=PACKAGE,
            executable='motion_arbiter',
            name='motion_arbiter',
            output='screen',
            parameters=[
                arbiter_yaml,
                {
                    'use_sim_time': sim_time,
                    'cmd_vel_topic': ParameterValue(
                        cmd_vel_topic, value_type=str),
                },
            ],
        ),
        Node(
            package=PACKAGE,
            executable='aisle_controller',
            name='aisle_controller',
            output='screen',
            parameters=[
                aisle_yaml,
                {'use_sim_time': sim_time},
            ],
        ),
        Node(
            package=PACKAGE,
            executable='row_nav_adapter',
            name='row_nav_adapter',
            output='screen',
            parameters=[
                adapter_yaml,
                {
                    'use_sim_time': sim_time,
                    'map_file': ParameterValue(map_file, value_type=str),
                },
            ],
        ),
        Node(
            package=PACKAGE,
            executable='navigation_manager',
            name='navigation_manager',
            output='screen',
            parameters=[
                manager_yaml,
                {
                    'use_sim_time': sim_time,
                    'map_file': ParameterValue(map_file, value_type=str),
                },
            ],
        ),
    ]
