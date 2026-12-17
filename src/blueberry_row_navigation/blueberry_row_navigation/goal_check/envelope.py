"""
Goal-time swept-envelope checks expressed in the robot base frame.

These helpers belong to the goal precheck (they consume the goal-specific
``goal_*_stop_dist`` parameters), so they live here instead of in the generic
geometry module.
"""

from typing import List

from blueberry_row_navigation.common.geometry import Point


def forward_corridor_blocked(points: List[Point], params,
                             delta_x: float,
                             y_offset: float = 0.0) -> bool:
    half_l = params.robot_half_length
    corridor = params.robot_half_width + params.corridor_y_margin
    reach = (half_l + min(delta_x, params.goal_corridor_x_max)
             + params.goal_front_stop_dist)
    return any(
        half_l <= x <= reach and abs(y - y_offset) < corridor
        for x, y in points
    )


def lateral_sweep_blocked(points: List[Point], params,
                          delta_y: float) -> bool:
    half_l = params.robot_half_length
    half_w = params.robot_half_width
    sweep_x = half_l + params.sweep_x_margin
    if delta_y > 0.0:
        low, high = half_w, half_w + delta_y + params.goal_side_stop_dist
    else:
        low, high = -half_w - abs(delta_y) - params.goal_side_stop_dist, -half_w
    return any(low <= y <= high and -sweep_x <= x <= sweep_x
               for x, y in points)
