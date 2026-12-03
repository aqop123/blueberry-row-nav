"""Unit tests for the full-envelope goal precheck."""

import math

from geometry_msgs.msg import PoseStamped, Quaternion

from blueberry_row_goal_check.goal_check import GoalCheck
from blueberry_row_nav_common.params import PARAM_SPECS as COMMON_SPECS
from blueberry_row_nav_common.params import values_from_specs
from blueberry_row_nav_common.testing import make_scan
from blueberry_row_goal_check.params import PARAM_SPECS as GOAL_SPECS
from blueberry_row_perception.params import PARAM_SPECS as PERCEPTION_SPECS
from blueberry_row_perception.perception import RowPerception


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


def test_lateral_sweep_rejects_midpath_obstacle():
    scan = make_scan([0.85, -0.65])
    scan.ranges[1080] = 0.6
    observation = RowPerception(make_params()).update(scan)
    result = check(make_goal(y=0.5), observation=observation)
    assert result.reason == 'LATERAL_SWEEP_BLOCKED'


def test_rotation_disc_rejects_near_wall():
    params = make_params()
    scan = make_scan([0.85, -0.65])
    scan.ranges[960] = 0.45
    observation = RowPerception(params).update(scan)
    result = check(make_goal(yaw=0.5), params=params, observation=observation)
    assert result.reason == 'ROTATION_DISC_BLOCKED'


def test_pure_lateral_skips_rotation_disc_check():
    params = make_params()
    observation = RowPerception(params).update(make_scan([0.85, -0.65]))
    observation.heading_error = 0.2
    observation.envelope.rot_min = 0.1  # force rotation disc blocked
    # Forward travel still needs alignment -> rotation disc applies.
    assert check(make_goal(x=1.0), params=params,
                 observation=observation).reason == 'ROTATION_DISC_BLOCKED'
    # A pure Y command performs no rotation -> rotation disc must not reject.
    assert check(make_goal(y=0.1), params=params,
                 observation=observation).accepted


def test_reverse_requires_rear_scan():
    params = make_params(has_rear_scan=False)
    observation = RowPerception(params).update(make_scan([0.85, -0.65]))
    result = check(make_goal(x=-1.0), params=params, observation=observation)
    assert result.reason == 'NO_REAR_SCAN'


def test_goal_limit_and_valid_translation():
    observation = RowPerception(make_params()).update(make_scan([0.85, -0.65]))
    assert check(make_goal(x=20.0), observation=observation).reason == \
        'GOAL_LIMIT_EXCEEDED'
    result = check(make_goal(x=1.0, y=0.1, yaw=0.3), observation=observation)
    assert result.accepted and abs(result.yaw - 0.3) < 1e-6
