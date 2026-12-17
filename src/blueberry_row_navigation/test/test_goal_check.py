"""Unit tests for the full-envelope goal precheck."""

import math

from geometry_msgs.msg import PoseStamped, Quaternion

from blueberry_row_navigation.goal_check.goal_check import GoalCheck
from blueberry_row_navigation.common.params import PARAM_SPECS as COMMON_SPECS
from blueberry_row_navigation.common.params import values_from_specs
from blueberry_row_navigation.common.geometry import scan_to_base
from blueberry_row_navigation.common.testing import make_scan
from blueberry_row_navigation.common.types import RowObservation
from blueberry_row_navigation.goal_check.params import PARAM_SPECS as GOAL_SPECS
from blueberry_row_navigation.perception.params import PARAM_SPECS as PERCEPTION_SPECS
from blueberry_row_navigation.perception.perception import RowPerception


def make_params(**overrides):
    return values_from_specs(
        COMMON_SPECS, PERCEPTION_SPECS, GOAL_SPECS, **overrides)


def make_goal(frame_id='base_link', x=0.0, y=0.0, yaw=0.0):
    goal = PoseStamped()
    goal.header.frame_id = frame_id
    goal.pose.position.x = x
    goal.pose.position.y = y
    goal.pose.orientation = Quaternion(
        x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))
    return goal


def check(goal, params=None, observation=None, **overrides):
    params = params or make_params()
    return GoalCheck(params).check(
        goal, observation, now=10.0, scan_time=9.95, vel_time=9.95)


def test_invalid_frame_and_number():
    assert check(make_goal(frame_id='map')).reason == 'INVALID_FRAME'
    assert check(make_goal(frame_id='/base_link')).accepted
    bad = make_goal(x=float('nan'))
    assert check(bad).reason == 'INVALID_NUMBER'


def test_zero_goal_requires_no_sensor():
    result = GoalCheck(make_params()).check(
        make_goal(), None, now=10.0, scan_time=None, vel_time=None)
    assert result.accepted and result.zero_motion


def test_sensor_missing_and_timeout():
    checker = GoalCheck(make_params())
    goal = make_goal(x=1.0)
    result = checker.check(
        goal, None, now=10.0, scan_time=None, vel_time=9.95)
    assert result.reason == 'SENSOR_MISSING'
    result = checker.check(
        goal, None, now=10.0, scan_time=9.0, vel_time=9.95)
    assert result.reason == 'SENSOR_TIMEOUT'
    result = checker.check(
        goal, None, now=10.0, scan_time=9.95, vel_time=9.0)
    assert result.reason == 'SENSOR_TIMEOUT'


def test_lateral_sweep_rejects_midpath_obstacle():
    params = make_params(envelope_stop_enabled=True)
    scan = make_scan([0.85, -0.65])
    scan.ranges[1080] = 0.6
    observation = RowPerception(params).update(scan_to_base(scan, params))
    result = check(make_goal(y=0.5), params=params, observation=observation)
    assert result.reason == 'LATERAL_SWEEP_BLOCKED'


def test_rotation_disc_rejects_near_wall():
    params = make_params(envelope_stop_enabled=True)
    scan = make_scan([0.85, -0.65])
    scan.ranges[960] = 0.45
    observation = RowPerception(params).update(scan_to_base(scan, params))
    result = check(make_goal(yaw=0.5), params=params, observation=observation)
    assert result.reason == 'ROTATION_DISC_BLOCKED'


def test_pure_lateral_skips_rotation_disc_check():
    params = make_params(envelope_stop_enabled=True)
    observation = RowPerception(params).update(
        scan_to_base(make_scan([0.85, -0.65]), params))
    observation.heading_error = 0.2
    # A point just behind the chassis forces the rotation disc closed without
    # blocking forward or lateral travel.
    observation.points.append((-0.5, 0.0))
    # Forward travel still needs alignment -> rotation disc applies.
    assert check(make_goal(x=1.0), params=params,
                 observation=observation).reason == 'ROTATION_DISC_BLOCKED'
    # A pure Y command performs no rotation -> rotation disc must not reject.
    assert check(make_goal(y=0.1), params=params,
                 observation=observation).accepted


def test_envelope_is_recomputed_from_fresh_points():
    params = make_params(envelope_stop_enabled=True)
    observation = RowPerception(params).update(
        scan_to_base(make_scan([0.85, -0.65]), params))
    # A stale serialized envelope looks clear; fresh points contain an
    # obstacle inside the rotation disc and must win.
    observation.envelope.rot_min = float('inf')
    observation.points.append((-0.5, 0.0))
    result = check(make_goal(yaw=0.5), params=params, observation=observation)
    assert result.reason == 'ROTATION_DISC_BLOCKED'


def test_reverse_requires_rear_scan():
    params = make_params(has_rear_scan=False)
    observation = RowPerception(params).update(
        scan_to_base(make_scan([0.85, -0.65]), params))
    result = check(make_goal(x=-1.0), params=params, observation=observation)
    assert result.reason == 'NO_REAR_SCAN'


def test_goal_limit_and_valid_translation():
    params = make_params()
    observation = RowPerception(params).update(
        scan_to_base(make_scan([0.85, -0.65]), params))
    assert check(make_goal(x=20.0), observation=observation).reason == \
        'GOAL_LIMIT_EXCEEDED'
    result = check(make_goal(x=1.0, y=0.1, yaw=0.3), observation=observation)
    assert result.accepted and abs(result.yaw - 0.3) < 1e-6


def row_observation(points):
    return RowObservation(
        percep_ok=True, centerline_valid=True, points=points)


def test_forward_is_checked_after_the_lateral_shift():
    # The obstacle is straight ahead in the current pose, but the commanded
    # +Y shift puts the robot beside it, so forward travel is feasible.
    result = check(
        make_goal(x=1.0, y=0.6), params=make_params(envelope_stop_enabled=True),
        observation=row_observation([(1.0, 0.0)]))
    assert result.accepted, result.reason


def test_shifted_forward_corridor_still_rejects_a_real_obstacle():
    # After the same +Y shift this obstacle sits exactly in the new forward
    # corridor, so the precheck must still reject the goal.
    result = check(
        make_goal(x=1.0, y=0.6), params=make_params(envelope_stop_enabled=True),
        observation=row_observation([(1.0, 0.6)]))
    assert result.reason == 'FRONT_CORRIDOR_BLOCKED'


def test_reverse_is_checked_after_the_lateral_shift():
    result = check(
        make_goal(x=-1.0, y=0.6), params=make_params(envelope_stop_enabled=True),
        observation=row_observation([(-1.0, 0.0)]))
    assert result.accepted, result.reason


def test_lateral_path_is_still_rejected_when_forward_would_be_clear():
    result = check(
        make_goal(x=1.0, y=0.6), params=make_params(envelope_stop_enabled=True),
        observation=row_observation([(0.0, 1.0)]))
    assert result.reason == 'LATERAL_SWEEP_BLOCKED'


def test_forward_corridor_uses_its_own_horizon():
    # The goal horizon must not be coupled to the perception ROI: a point
    # outside the goal horizon is ignored even when roi_x_max is large, and
    # a point inside the goal horizon is still rejected when roi_x_max is tiny.
    observation = row_observation([(3.0, 0.0)])

    short_horizon = make_params(
        goal_corridor_x_max=2.0, roi_x_max=10.0, envelope_stop_enabled=True)
    assert check(make_goal(x=5.0), params=short_horizon,
                 observation=observation).accepted

    long_horizon = make_params(
        goal_corridor_x_max=4.0, roi_x_max=1.0, envelope_stop_enabled=True)
    result = check(make_goal(x=5.0), params=long_horizon,
                   observation=observation)
    assert result.reason == 'FRONT_CORRIDOR_BLOCKED'
