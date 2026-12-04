"""Unit tests for row perception using synthetic LaserScan data."""

import math

from blueberry_row_nav_common.params import PARAM_SPECS as COMMON_SPECS
from blueberry_row_nav_common.params import values_from_specs
from blueberry_row_nav_common.testing import make_scan
from blueberry_row_perception.params import PARAM_SPECS as PERCEPTION_SPECS
from blueberry_row_perception.perception import (
    PERCEP_BOTH_LOST, PERCEP_LEFT_LOST, PERCEP_OK, PERCEP_WIDTH_ABNORMAL,
    RowPerception)


def make_params(**overrides):
    return values_from_specs(COMMON_SPECS, PERCEPTION_SPECS, **overrides)


def test_bilateral_centerline_and_width():
    observation = RowPerception(make_params()).update(make_scan([0.85, -0.65]))
    assert observation.percep_code == PERCEP_OK
    assert observation.centerline_valid
    assert abs(observation.d_C - 0.10) < 0.05
    assert abs(observation.heading_error) < 0.02
    assert abs(observation.corridor_width - 1.50) < 0.05
    assert observation.speed_scale == 1.0


def test_single_side_degradation():
    observation = RowPerception(make_params()).update(make_scan([-0.75]))
    assert observation.percep_code == PERCEP_LEFT_LOST
    assert observation.centerline_valid
    assert observation.speed_scale == 0.5


def test_both_sides_lost():
    observation = RowPerception(make_params()).update(make_scan([]))
    assert observation.percep_code == PERCEP_BOTH_LOST
    assert not observation.percep_ok
    assert observation.speed_scale == 0.0


def test_width_abnormal():
    observation = RowPerception(make_params()).update(make_scan([1.08, -1.08]))
    assert observation.percep_code == PERCEP_WIDTH_ABNORMAL
    assert not observation.percep_ok


def test_envelope_and_rotation_radius():
    observation = RowPerception(make_params()).update(make_scan([0.85, -0.65]))
    envelope = observation.envelope
    assert abs(envelope.rot_radius - (math.hypot(0.4, 0.3) + 0.05)) < 1e-9
    assert envelope.rot_min > envelope.rot_radius
    assert envelope.front == float('inf') or envelope.front > 0.0


def test_ransac_seed_makes_updates_deterministic():
    scan = make_scan([0.85, -0.65])
    first = RowPerception(make_params()).update(scan)
    second = RowPerception(make_params()).update(scan)
    assert first.percep_code == second.percep_code == PERCEP_OK
    assert first.d_C == second.d_C
    assert first.heading_error == second.heading_error
    assert first.left_inliers == second.left_inliers
    assert first.right_inliers == second.right_inliers
    assert first.center_k == second.center_k
    assert first.center_b == second.center_b
