"""Tests for normal-form line fitting, including vertical rows."""

import math
import random
from types import SimpleNamespace

from sensor_msgs.msg import PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from blueberry_row_navigation.common.geometry import (
    cloud_to_base, compute_envelope, fit_line_ransac, scan_to_base)
from blueberry_row_navigation.common.testing import make_scan


def make_params():
    return SimpleNamespace(
        ransac_min_inliers=10,
        ransac_iters=200,
        ransac_dist_thresh=0.06,
        max_line_angle_deg=35.0,
        max_fit_rmse=0.05,
        ransac_seed=7,
    )


def test_vertical_line_is_fitted():
    points = [
        (0.75 + random.Random(i).uniform(-0.02, 0.02), -3.0 + i * 0.1)
        for i in range(61)
    ]
    line = fit_line_ransac(points, make_params(), random.Random(1))
    assert line.valid
    assert line.inliers == 61
    assert abs(abs(line.angle) - math.pi / 2.0) < 0.05
    assert abs(abs(line.rho) - 0.75) < 0.05
    assert line.rmse < 0.05
    assert abs(line.ny) < 0.01
    assert abs(line.k) > 100.0


def test_horizontal_line_is_fitted():
    points = [
        (-3.0 + i * 0.1, 0.75 + random.Random(i).uniform(-0.02, 0.02))
        for i in range(61)
    ]
    line = fit_line_ransac(points, make_params(), random.Random(1))
    assert line.valid
    assert line.inliers == 61
    assert abs(line.angle) < 0.05
    assert abs(line.rho - 0.75) < 0.05
    assert abs(line.k) < 0.05
    assert abs(line.b - 0.75) < 0.05


def test_reported_inliers_describe_re_fitted_line():
    rng = random.Random(11)
    points = [(-3.0 + i * 0.1, 0.5 + rng.uniform(-0.01, 0.01))
              for i in range(60)]
    points.append((0.0, 2.0))  # outlier
    params = make_params()
    line = fit_line_ransac(points, params, random.Random(1))
    assert line.valid
    assert line.inliers == 60
    assert abs(line.rho - 0.5) < 0.02
    for x, y in line.inlier_points:
        assert abs(line.nx * x + line.ny * y - line.rho) \
            <= params.ransac_dist_thresh + 1e-9


def test_degenerate_covariance_is_not_reported_as_valid():
    # A tiny cluster has a sample separation > 1e-9 but no usable direction.
    points = [(0.5 + i * 1e-8, 0.5) for i in range(20)]
    line = fit_line_ransac(points, make_params(), random.Random(1))
    assert not line.valid


def make_cloud(points):
    fields = [
        PointField(name=name, offset=4 * index,
                   datatype=PointField.FLOAT32, count=1)
        for index, name in enumerate(('x', 'y', 'z'))
    ]
    return point_cloud2.create_cloud(Header(), fields, points)


def test_cloud_to_base_drops_non_finite_points_in_order():
    cloud = make_cloud([
        (1.0, 2.0, 0.0),
        (float('nan'), 0.0, 0.0),
        (0.0, float('inf'), 0.0),
        (3.0, -4.0, 0.0),
    ])
    assert cloud_to_base(cloud) == [(1.0, 2.0), (3.0, -4.0)]


def test_cloud_to_base_requires_both_xy_fields():
    fields = [PointField(name='x', offset=0,
                         datatype=PointField.FLOAT32, count=1)]
    cloud = point_cloud2.create_cloud(Header(), fields, [(1.0,)])
    assert cloud_to_base(cloud) == []


def test_scan_to_base_matches_reference_projection():
    params = SimpleNamespace(
        laser_x_offset=0.10, laser_y_offset=-0.05, laser_yaw_offset=0.20)
    scan = make_scan([0.85, -0.65], count=120)
    actual = scan_to_base(scan, params)

    cy = math.cos(params.laser_yaw_offset)
    sy = math.sin(params.laser_yaw_offset)
    expected = []
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance):
            continue
        if distance < scan.range_min or distance > scan.range_max:
            continue
        angle = scan.angle_min + index * scan.angle_increment
        lx = distance * math.cos(angle)
        ly = distance * math.sin(angle)
        expected.append((
            params.laser_x_offset + lx * cy - ly * sy,
            params.laser_y_offset + lx * sy + ly * cy,
        ))

    assert len(actual) == len(expected)
    for (ax, ay), (ex, ey) in zip(actual, expected):
        assert abs(ax - ex) < 1e-9
        assert abs(ay - ey) < 1e-9


def envelope_params():
    return SimpleNamespace(
        robot_half_length=0.40,
        robot_half_width=0.30,
        rotation_safety_margin=0.05,
        corridor_y_margin=0.05,
        sweep_x_margin=0.05,
    )


def test_compute_envelope_clearances():
    envelope = compute_envelope(
        [(0.0, 0.0), (1.0, 0.0), (-0.9, 0.0),
         (0.0, 0.8), (0.0, -0.7), (0.5, 0.5)],
        envelope_params())
    assert abs(envelope.rot_radius - (math.hypot(0.4, 0.3) + 0.05)) < 1e-12
    assert abs(envelope.rot_min - 0.7) < 1e-9
    assert abs(envelope.front - 0.6) < 1e-9
    assert abs(envelope.rear - 0.5) < 1e-9
    assert abs(envelope.left_clear - 0.5) < 1e-9
    assert abs(envelope.right_clear - 0.4) < 1e-9


def test_compute_envelope_ignores_robot_body_points():
    envelope = compute_envelope([(0.0, 0.0), (0.39, -0.29)], envelope_params())
    assert envelope.rot_min == float('inf')
    assert envelope.front == float('inf')
    assert envelope.rear == float('inf')
    assert envelope.left_clear == float('inf')
    assert envelope.right_clear == float('inf')
