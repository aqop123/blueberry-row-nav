"""Parameter declaration helpers shared by all navigation packages."""

from types import SimpleNamespace


PARAM_SPECS = {
    'reference_scan_topic': ('/scan', str),
    'fused_cloud_topic': ('/lidar/points_fused', str),
    # Maximum age of a fused cloud before the single-scan compatibility path
    # is allowed to take over (seconds).
    'cloud_timeout': (0.30, float),
    'laser_x_offset': (0.0, float),
    'laser_y_offset': (0.0, float),
    'laser_yaw_offset': (0.0, float),
    'robot_half_width': (0.30, float),
    'robot_half_length': (0.40, float),
    'rotation_safety_margin': (0.05, float),
    'corridor_y_margin': (0.05, float),
    'sweep_x_margin': (0.05, float),
    'x_tol': (0.02, float),
    'y_tol': (0.015, float),
    'yaw_tol': (0.025, float),
    # Master gate for the envelope-based stop/pause/goal-refusal behaviours
    # (front/side/rear/rotation).  Default off: per the module boundary the
    # navigation stack must not stop for LiDAR points; enable to restore the
    # legacy dynamic-safety checks.
    'envelope_stop_enabled': (False, bool),
}


def merge_specs(*spec_groups):
    merged = {}
    for group in spec_groups:
        for name, spec in group.items():
            if name in merged and merged[name] != spec:
                raise ValueError('conflicting parameter spec: %s' % name)
            merged[name] = spec
    return merged


def declare_parameters(node, *spec_groups):
    merged = merge_specs(*spec_groups)
    for name, (default, _) in merged.items():
        node.declare_parameter(name, default)
    return SimpleNamespace(**{
        name: node.get_parameter(name).value for name in merged
    })


def values_from_specs(*spec_groups, **overrides):
    merged = merge_specs(*spec_groups)
    values = {name: spec[0] for name, spec in merged.items()}
    unknown = set(overrides) - set(values)
    if unknown:
        raise ValueError('unknown parameters: %s' % ', '.join(sorted(unknown)))
    values.update(overrides)
    return SimpleNamespace(**values)
