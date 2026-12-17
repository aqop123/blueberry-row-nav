"""Unit tests for row perception using synthetic LaserScan data."""

import math

from sensor_msgs.msg import LaserScan

from blueberry_row_navigation.common.geometry import scan_to_base
from blueberry_row_navigation.common.params import PARAM_SPECS as COMMON_SPECS
from blueberry_row_navigation.common.params import values_from_specs
from blueberry_row_navigation.common.testing import make_scan
from blueberry_row_navigation.perception.params import PARAM_SPECS as PERCEPTION_SPECS
from blueberry_row_navigation.perception.perception import (
    PERCEP_BOTH_LOST, PERCEP_LEFT_LOST, PERCEP_OK, PERCEP_WIDTH_ABNORMAL,
    RowPerception)


def make_params(**overrides):
    return values_from_specs(COMMON_SPECS, PERCEPTION_SPECS, **overrides)


def perception_for_scan(scan, **overrides):
    params = make_params(**overrides)
    return RowPerception(params).update(scan_to_base(scan, params))


def make_vertical_scan(xs, y_limit=3.0, count=1440):
    """Synthesize rows that are vertical in base_link (robot yawed 90 deg)."""
    scan = LaserScan()
    scan.angle_min = -math.pi
    scan.angle_max = math.pi
    scan.angle_increment = 2.0 * math.pi / count
    scan.range_min = 0.05
    scan.range_max = 6.0
    scan.ranges = []
    for index in range(count):
        angle = scan.angle_min + index * scan.angle_increment
        candidates = []
        if abs(math.cos(angle)) > 1e-6:
            for x in xs:
                distance = x / math.cos(angle)
                y = distance * math.sin(angle)
                if 0.05 < distance < 6.0 and abs(y) <= y_limit:
                    candidates.append(distance)
        scan.ranges.append(
            min(candidates) + 0.002 * math.sin(index * 0.37)
            if candidates else float('inf'))
    return scan


def test_bilateral_centerline_and_width():
    observation = perception_for_scan(make_scan([0.85, -0.65]))
    assert observation.percep_code == PERCEP_OK
    assert observation.centerline_valid
    assert abs(observation.d_C - 0.10) < 0.05
    assert abs(observation.heading_error) < 0.02
    assert abs(observation.corridor_width - 1.50) < 0.05
    assert observation.speed_scale == 1.0


def test_single_side_degradation():
    observation = perception_for_scan(make_scan([-0.75]))
    assert observation.percep_code == PERCEP_LEFT_LOST
    assert observation.centerline_valid
    assert observation.speed_scale == 0.5


def test_both_sides_lost():
    observation = perception_for_scan(make_scan([]))
    assert observation.percep_code == PERCEP_BOTH_LOST
    assert not observation.percep_ok
    assert observation.speed_scale == 0.0


def test_width_abnormal():
    observation = perception_for_scan(make_scan([1.08, -1.08]))
    assert observation.percep_code == PERCEP_WIDTH_ABNORMAL
    assert not observation.percep_ok


def test_envelope_and_rotation_radius():
    observation = perception_for_scan(make_scan([0.85, -0.65]))
    envelope = observation.envelope
    assert abs(envelope.rot_radius - (math.hypot(0.4, 0.3) + 0.05)) < 1e-9
    assert envelope.rot_min > envelope.rot_radius
    assert envelope.front == float('inf') or envelope.front > 0.0


def test_ransac_seed_makes_updates_deterministic():
    scan = make_scan([0.85, -0.65])
    first = perception_for_scan(scan)
    second = perception_for_scan(scan)
    assert first.percep_code == second.percep_code == PERCEP_OK
    assert first.d_C == second.d_C
    assert first.heading_error == second.heading_error
    assert first.left_inliers == second.left_inliers
    assert first.right_inliers == second.right_inliers
    assert first.center_k == second.center_k
    assert first.center_b == second.center_b


def test_rows_are_detected_after_ninety_degree_rotation():
    observation = perception_for_scan(
        make_vertical_scan([0.75, -0.75]))
    assert observation.percep_code == PERCEP_OK
    assert observation.left_valid
    assert observation.right_valid
    assert observation.left_inliers >= 10
    assert observation.right_inliers >= 10
    assert abs(observation.corridor_width - 1.50) < 0.05
    assert abs(observation.d_C) < 0.05
    assert abs(abs(observation.heading_error) - math.pi / 2.0) < 0.05
    assert observation.speed_scale == 1.0


def test_ema_heading_averages_across_pi_over_two_seam():
    # +1.55 and -1.55 are the same undirected row orientation only 0.083 rad
    # apart, so the EMA must stay near +-pi/2 instead of wrapping to ~3.1.
    perception = RowPerception(make_params(ema_alpha=0.5))
    perception._update_ema(0.0, 1.55)
    perception._update_ema(0.0, -1.55)
    assert abs(abs(perception.ema_heading) - math.pi / 2.0) < 0.06


def test_fallback_pair_must_straddle_robot_center():
    # Two parallel rows both on the same side of rho=0 are not the left and
    # right edges of the corridor, even if their spacing is plausible.
    perception = RowPerception(make_params())
    points = [(0.5, -3.0 + i * 0.1) for i in range(61)]
    points += [(2.0, -3.0 + i * 0.1) for i in range(61)]
    assert perception._fit_pair_from_all(points) is None


def test_update_reuses_a_list_input_without_copying_it():
    # The observation keeps the caller's points for the envelope/goal check;
    # copying them here would double memory traffic on every update.
    params = make_params()
    points = scan_to_base(make_scan([0.85, -0.65]), params)
    observation = RowPerception(params).update(points)
    assert observation.percep_code == PERCEP_OK
    assert observation.points is points


def test_update_accepts_a_non_list_iterable():
    params = make_params()
    points = scan_to_base(make_scan([0.85, -0.65]), params)
    observation = RowPerception(params).update(iter(points))
    assert observation.percep_code == PERCEP_OK
    assert isinstance(observation.points, list)
    assert len(observation.points) == len(points)
