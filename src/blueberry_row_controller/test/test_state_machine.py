"""Closed-loop tests of the single-axis state machine with a simulated chassis."""

from blueberry_row_controller.params import PARAM_SPECS as CONTROLLER_SPECS
from blueberry_row_controller.state_machine import (
    ALIGN_CENTERLINE, FINAL_YAW, MOVE_X, SHIFT_Y, NavigationStateMachine)
from blueberry_row_goal_check.goal_check import GoalCheckResult
from blueberry_row_goal_check.params import PARAM_SPECS as GOAL_SPECS
from blueberry_row_nav_common.params import PARAM_SPECS as COMMON_SPECS
from blueberry_row_nav_common.params import values_from_specs
from blueberry_row_nav_common.testing import make_scan
from blueberry_row_odom.odom import TempOdom
from blueberry_row_odom.params import PARAM_SPECS as ODOM_SPECS
from blueberry_row_perception.params import PARAM_SPECS as PERCEPTION_SPECS
from blueberry_row_perception.perception import RowPerception


def make_params(**overrides):
    return values_from_specs(
        COMMON_SPECS, PERCEPTION_SPECS, GOAL_SPECS, ODOM_SPECS,
        CONTROLLER_SPECS, **overrides)


def observation_with_heading(error):
    observation = RowPerception(make_params()).update(make_scan([0.85, -0.65]))
    observation.heading_error = error
    return observation


def accepted(x=0.0, y=0.0, yaw=0.0):
    return GoalCheckResult(accepted=True, x=x, y=y, yaw=yaw)


def simulate(goal, heading_error=0.0, limit=2000, dt=0.05):
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(heading_error)
    initial_heading = heading_error
    state_machine.accept_goal(goal, observation, 0.0)
    states = []
    velocity = (0.0, 0.0, 0.0)
    for step in range(limit):
        now = (step + 1) * dt
        output = state_machine.tick(now, dt, observation, velocity, True, True)
        states.append(output.state)
        assert sum(abs(v) > 1e-12 for v in
                   (output.vx, output.vy, output.wz)) <= 1
        observation.heading_error = initial_heading - odom.psi
        velocity = (output.vx, output.vy, output.wz)
        if output.state == 'IDLE' and output.reason == 'GOAL_REACHED':
            return state_machine, odom, states
    raise AssertionError('goal not reached: %s' % states[-10:])


def test_pure_yaw_only_uses_z_axis():
    state_machine, odom, states = simulate(accepted(yaw=0.5))
    assert FINAL_YAW in states
    assert SHIFT_Y not in states and MOVE_X not in states
    assert abs(odom.body_errors().eyaw) <= 0.025


def test_pure_lateral_skips_centerline_alignment():
    # A pure Y command in base_link must not insert the Z-axis alignment
    # phase, even when the perceived row heading is badly misaligned.
    state_machine, odom, states = simulate(
        accepted(y=0.3), heading_error=0.15)
    assert ALIGN_CENTERLINE not in states
    assert SHIFT_Y in states
    assert MOVE_X not in states
    assert abs(odom.body_errors().ey) <= 0.02


def test_combined_translation_sequence_and_single_axis():
    state_machine, odom, states = simulate(
        accepted(x=1.0, y=0.2, yaw=0.3), heading_error=0.1)
    assert ALIGN_CENTERLINE in states
    assert SHIFT_Y in states
    assert MOVE_X in states
    assert states.index(ALIGN_CENTERLINE) < states.index(SHIFT_Y) \
        < states.index(MOVE_X)
    errors = odom.body_errors()
    assert abs(errors.ex) <= 0.03
    assert abs(errors.ey) <= 0.02
    assert abs(errors.eyaw) <= 0.025


def test_zero_goal_stays_still():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    output = state_machine.accept_goal(accepted(), None, 0.0)
    assert output.state == 'IDLE'
    assert (output.vx, output.vy, output.wz) == (0.0, 0.0, 0.0)
    output = state_machine.tick(0.05, 0.05, None, (0.0, 0.0, 0.0), True, True)
    assert (output.vx, output.vy, output.wz) == (0.0, 0.0, 0.0)


def test_axis_switch_timeout():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    state_machine.accept_goal(accepted(y=0.1), observation, 0.0)
    output = state_machine.tick(2.0, 0.05, observation, (0.0, 0.0, 0.0),
                                True, True)
    assert output.state == 'SAFETY_STOP'
    assert output.reason == 'AXIS_SWITCH_TIMEOUT'


def test_axis_switch_reports_events_and_telemetry():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)

    output = state_machine.accept_goal(accepted(y=0.1), observation, 0.0)
    assert 'AXIS_SWITCH_START' in output.event
    assert 'axis=Y' in output.event
    assert output.telemetry['pending_phase'] == SHIFT_Y
    assert output.telemetry['odom_active'] is True

    output = state_machine.tick(2.0, 0.05, observation, (0.0, 0.0, 0.0),
                                True, True)
    assert 'AXIS_SWITCH_TIMEOUT' in output.event
    assert 'axis=Y' in output.event
    assert 'actual=+0.000' in output.event
    assert output.telemetry['odom_active'] is False


def test_axis_switch_confirms_with_matching_feedback():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    state_machine.accept_goal(accepted(y=0.1), observation, 0.0)

    velocity = (0.0, params.vy_min, 0.0)
    state_machine.tick(0.05, 0.05, observation, velocity, True, True)
    output = state_machine.tick(0.10, 0.05, observation, velocity, True, True)
    assert output.state == SHIFT_Y
    assert 'AXIS_SWITCH_OK' in output.event
    assert output.telemetry['active_axis'] == 'Y'


def test_sensor_and_perception_watchdog():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    output = state_machine.tick(0.1, 0.05, observation, (0.0, 0.0, 0.0),
                                False, True)
    assert output.reason == 'SCAN_TIMEOUT'

    state_machine.accept_goal(accepted(y=0.2), observation, 0.1)
    state_machine.state = SHIFT_Y
    state_machine.active_axis = 'Y'
    observation.percep_ok = False
    output = state_machine.tick(0.2, 0.05, observation, (0.0, 0.0, 0.0),
                                True, True)
    assert output.state == 'SAFETY_STOP'
    assert output.reason == observation.percep_code


def test_stall_watchdog():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    state_machine.accept_goal(accepted(x=1.0), observation, 0.0)
    state_machine.state = MOVE_X
    state_machine.active_axis = 'X'
    state_machine.command['x'] = 0.2
    state_machine.stall_start = 0.0
    output = state_machine.tick(1.0, 0.05, observation, (0.0, 0.0, 0.0),
                                True, True)
    assert output.reason == 'STALL'


def test_side_clearance_stop():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    state_machine.accept_goal(accepted(y=0.2), observation, 0.0)
    observation.envelope.left_clear = 0.01
    state_machine.state = SHIFT_Y
    state_machine.active_axis = 'Y'
    odom.reset(0.0, 0.2, 0.0)
    output = state_machine.tick(0.2, 0.05, observation,
                                (0.0, 0.1, 0.0), True, True)
    assert output.state == 'SAFETY_STOP'
    assert output.reason == 'SIDE_CLEARANCE_LEFT'
