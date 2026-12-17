"""Parameters owned by the row perception package."""

from blueberry_row_navigation.common.params import PARAM_SPECS as COMMON_SPECS

PARAM_SPECS = {
    # 感知节点定时器频率上限；实际输出频率还受输入点云频率限制。
    'perception_rate': (20.0, float),
    'row_width': (1.50, float),
    'roi_x_min': (0.25, float),
    'roi_x_max': (3.50, float),
    'roi_y_margin': (0.35, float),
    'lr_split_deadzone': (0.05, float),
    'max_line_angle_deg': (35.0, float),
    'ransac_iters': (30, int),
    'ransac_seed': (7, int),
    'ransac_dist_thresh': (0.06, float),
    'ransac_min_inliers': (10, int),
    'max_fit_rmse': (0.05, float),
    'parallel_angle_tol_deg': (12.0, float),
    'ema_alpha': (0.35, float),
    'single_side_conf_penalty': (0.70, float),
    'width_min': (1.05, float),
    'width_max': (2.05, float),
    'conf_slow_thresh': (0.55, float),
    'conf_stop_thresh': (0.30, float),
    'degraded_speed_scale': (0.50, float),
}

NODE_PARAM_KEYS = tuple(COMMON_SPECS) + tuple(PARAM_SPECS)


def node_overrides(section: dict) -> dict:
    """Pick this node's declared parameters out of a shared YAML section."""
    return {key: section[key] for key in NODE_PARAM_KEYS if key in section}
