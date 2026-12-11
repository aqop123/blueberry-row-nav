"""Parameters owned by the single-axis controller package."""

PARAM_SPECS = {
    'vx_max': (0.45, float),
    'vy_max': (0.25, float),
    'wz_max': (0.45, float),
    'vx_min': (0.08, float),
    'vy_min': (0.06, float),
    'wz_min': (0.08, float),
    'acc_limit': (0.50, float),
    # Constant deceleration used by the MOVE_X terminal braking envelope.
    # The command is capped by v_brake = sqrt(2*a*(|ex| - x_tol)) so the robot
    # can still stop inside the tolerance band without overshooting.
    'decel_x': (0.30, float),
    # SHIFT_Y LiDAR lateral feedback (plan A: relative-displacement contract).
    # K_C = 0 keeps the pure-odometry behaviour; K_C = 1 trusts the LiDAR
    # d_C feedback fully.  Validate with 1.0 first, then settle on 0.3~0.5.
    'y_lidar_weight': (0.0, float),
    # Clamp on the fused correction added to the odometry error (m).
    'y_lidar_correction_limit': (0.10, float),
    # If |e_lidar - e_odom| exceeds this the scan is treated as bad and the
    # tick falls back to pure odometry.
    'y_lidar_divergence_limit': (0.30, float),
    'kp_yaw': (1.50, float),
    'kd_yaw': (0.25, float),
    'kp_x': (1.00, float),
    'kp_y': (1.20, float),
    'realign_yaw_thresh': (0.055, float),
    'realign_min_remaining': (0.25, float),
    'axis_switch_move_thresh': (0.02, float),
    'axis_switch_confirm_frames': (2, int),
    'axis_switch_timeout': (1.50, float),
    'settle_vel_thresh': (0.02, float),
    'settle_frames': (3, int),
    'settle_timeout': (1.0, float),
    'settle_max_corrections': (2, int),
    'scan_timeout': (0.30, float),
    'vel_timeout': (0.25, float),
    'stall_timeout': (0.50, float),
    'stall_cmd_thresh': (0.05, float),
    'stall_vel_thresh': (0.01, float),
    'front_stop_dist': (0.45, float),
    'front_slow_dist': (1.10, float),
    'rear_stop_dist': (0.45, float),
    'rear_slow_dist': (1.10, float),
    'side_stop_dist': (0.22, float),
}
