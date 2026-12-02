"""Parameters owned by the goal precheck package."""

PARAM_SPECS = {
    'scan_timeout': (0.30, float),
    'vel_timeout': (0.25, float),
    'has_rear_scan': (True, bool),
    'max_goal_x': (10.0, float),
    'max_goal_y': (0.80, float),
    'front_stop_dist': (0.45, float),
    'rear_stop_dist': (0.45, float),
    'side_stop_dist': (0.22, float),
}
