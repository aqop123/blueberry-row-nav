"""Top-level launch for the global greenhouse navigation system.

Starts the eight global packages, the legacy row_navigation stack with the
mandatory /cmd_vel -> /row_motion_cmd remap and the max_goal_x override.
"""

from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from blueberry_greenhouse_navigation.manager.launch_helpers.global_stack import (
    make_global_stack,
)
from blueberry_row_navigation.perception.params import node_overrides


def generate_launch_description():
    global_map_share = Path(get_package_share_directory('blueberry_greenhouse_navigation'))
    row_nav_share = Path(get_package_share_directory('blueberry_row_navigation'))
    default_map = str(global_map_share / 'config' / 'greenhouse_map.yaml')
    default_row_params = str(row_nav_share / 'config' / 'params.yaml')

    arguments = [
        DeclareLaunchArgument(
            'map_file', default_value=default_map,
            description='Validated greenhouse map YAML.'),
        DeclareLaunchArgument(
            'row_nav_params', default_value=default_row_params,
            description='Existing blueberry_row_navigation params file.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'initial_yaw', default_value='.nan',
            description='Known global heading in rad; .nan uses COG '
                        'calibration.'),
        DeclareLaunchArgument(
            'max_goal_x', default_value='50.0',
            description='row_navigation single-trip limit override.'),
        DeclareLaunchArgument(
            'cmd_vel_topic', default_value='/cmd_vel',
            description='Base velocity topic the motion arbiter drives.'),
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
            'start_row_stack', default_value='true',
            description='Start row_perception / row_navigation.'),
        DeclareLaunchArgument(
            'start_row_viz', default_value='false'),
    ]

    use_sim_time = LaunchConfiguration('use_sim_time')
    sim_time = ParameterValue(use_sim_time, value_type=bool)
    map_file = LaunchConfiguration('map_file')
    row_nav_params = LaunchConfiguration('row_nav_params')
    max_goal_x = LaunchConfiguration('max_goal_x')

    nav_section = yaml.safe_load(
        Path(default_row_params).read_text())['row_navigation'][
            'ros__parameters']

    perception = Node(
        package='blueberry_row_navigation',
        executable='row_perception',
        name='row_perception',
        output='screen',
        parameters=[
            {'use_sim_time': sim_time},
            node_overrides(nav_section),
        ],
        condition=IfCondition(LaunchConfiguration('start_row_stack')),
    )
    row_navigation = Node(
        package='blueberry_row_navigation',
        executable='row_navigation',
        name='row_navigation',
        output='screen',
        parameters=[
            row_nav_params,
            {
                'use_sim_time': sim_time,
                'max_goal_x': ParameterValue(max_goal_x, value_type=float),
            },
        ],
        remappings=[('/cmd_vel', '/row_motion_cmd')],
        condition=IfCondition(LaunchConfiguration('start_row_stack')),
    )
    row_viz = Node(
        package='blueberry_row_navigation',
        executable='row_navigation_viz',
        name='row_navigation_viz',
        output='screen',
        parameters=[
            row_nav_params,
            {'use_sim_time': sim_time},
        ],
        condition=IfCondition(LaunchConfiguration('start_row_viz')),
    )

    planner_params = {
        'robot_half_width': ParameterValue(
            LaunchConfiguration('robot_half_width'), value_type=float),
        'robot_half_length': ParameterValue(
            LaunchConfiguration('robot_half_length'), value_type=float),
        'aisle_start_clearance': ParameterValue(
            LaunchConfiguration('aisle_start_clearance'), value_type=float),
    }
    actions = make_global_stack(
        map_file, use_sim_time, LaunchConfiguration('initial_yaw'),
        cmd_vel_topic=LaunchConfiguration('cmd_vel_topic'),
        planner_params=planner_params)
    actions.extend([perception, row_navigation, row_viz])
    return LaunchDescription(arguments + actions)
