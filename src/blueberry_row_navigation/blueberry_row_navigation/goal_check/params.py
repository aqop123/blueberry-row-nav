"""Parameters owned by the goal precheck package."""

PARAM_SPECS = {
    # Sensor freshness used by the precheck (independent of the runtime
    # controller watchdog of the same purpose).
    'goal_scan_timeout': (0.30, float),
    'goal_vel_timeout': (0.25, float),
    'has_rear_scan': (True, bool),
    'max_goal_x': (10.0, float),
    'max_goal_y': (0.80, float),
    # Stop distances used by the full-envelope precheck.
    'goal_front_stop_dist': (0.45, float),
    'goal_rear_stop_dist': (0.45, float),
    'goal_side_stop_dist': (0.22, float),
    # Forward precheck horizon.  Kept separate from the perception ROI so
    # tuning how far a goal is checked does not change the fitting window.
    'goal_corridor_x_max': (3.50, float),
}
