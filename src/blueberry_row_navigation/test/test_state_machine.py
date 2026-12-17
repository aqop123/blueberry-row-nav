"""Closed-loop tests of the single-axis state machine with a simulated chassis."""

from blueberry_row_navigation.controller.params import PARAM_SPECS as CONTROLLER_SPECS
from blueberry_row_navigation.controller.state_machine import (
    ALIGN_CENTERLINE, FINAL_YAW, MOVE_X, SETTLING, SHIFT_Y,
    PLANT_BOTH_SIDES_NEAR, PLANT_NORMAL, PLANT_SINGLE_SIDE_NEAR,
    NavigationStateMachine)
from blueberry_row_navigation.goal_check.goal_check import GoalCheckResult
from blueberry_row_navigation.goal_check.params import PARAM_SPECS as GOAL_SPECS
from blueberry_row_navigation.common.params import PARAM_SPECS as COMMON_SPECS
from blueberry_row_navigation.common.params import values_from_specs
from blueberry_row_navigation.common.geometry import scan_to_base
from blueberry_row_navigation.common.testing import make_scan
from blueberry_row_navigation.odom.odom import TempOdom
from blueberry_row_navigation.odom.params import PARAM_SPECS as ODOM_SPECS
from blueberry_row_navigation.perception.params import PARAM_SPECS as PERCEPTION_SPECS
from blueberry_row_navigation.perception.perception import RowPerception


def make_params(**overrides):
    return values_from_specs(
        COMMON_SPECS, PERCEPTION_SPECS, GOAL_SPECS, ODOM_SPECS,
        CONTROLLER_SPECS, **overrides)


def observation_with_heading(error):
    params = make_params()
    observation = RowPerception(params).update(
        scan_to_base(make_scan([0.85, -0.65]), params))
    observation.heading_error = error
    return observation


def fused_observation(d_C, heading_error=0.0, confidence=0.9):
    """Observation that passes the full SHIFT_Y fusion gate."""
    observation = observation_with_heading(heading_error)
    observation.d_C = d_C
    observation.percep_ok = True
    observation.centerline_valid = True
    observation.left_valid = True
    observation.right_valid = True
    observation.confidence = confidence
    observation.speed_scale = 1.0
    return observation


def make_shift_y(goal_y, d_C0, **overrides):
    """State machine parked in SHIFT_Y with d_C0 latched from the goal."""
    params = make_params(**overrides)
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = fused_observation(d_C0)
    state_machine.accept_goal(accepted(y=goal_y), observation, 0.0)
    state_machine.state = SHIFT_Y
    state_machine.active_axis = 'Y'
    state_machine.reset_command()
    return params, odom, state_machine, observation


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


def test_settling_waits_for_stop_then_completes():
    params = make_params(settle_frames=2)
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    state_machine.accept_goal(accepted(x=1.0), observation, 0.0)
    odom.reset(1.0, 0.0, 0.0)
    odom.x = 1.0
    state_machine.state = SETTLING
    state_machine.settle_start = 0.0
    state_machine.settle_stable = 0
    output = state_machine.tick(
        0.05, 0.05, observation, (0.3, 0.0, 0.0), True, True)
    assert output.state == SETTLING
    assert (output.vx, output.vy, output.wz) == (0.0, 0.0, 0.0)
    output = state_machine.tick(
        0.10, 0.05, observation, (0.0, 0.0, 0.0), True, True)
    assert output.state == SETTLING
    output = state_machine.tick(
        0.15, 0.05, observation, (0.0, 0.0, 0.0), True, True)
    assert output.state == 'IDLE'
    assert output.reason == 'GOAL_REACHED'


def test_settling_corrects_residual_error():
    params = make_params(settle_frames=1)
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    state_machine.accept_goal(accepted(x=1.0), observation, 0.0)
    odom.reset(1.0, 0.0, 0.0)
    odom.x = 0.7
    state_machine.state = SETTLING
    state_machine.settle_start = 0.0
    state_machine.settle_stable = 0
    output = state_machine.tick(
        0.05, 0.05, observation, (0.0, 0.0, 0.0), True, True)
    assert output.state == 'AXIS_SWITCH'
    assert state_machine.settle_corrections == 1


def test_vel_samples_integrate_with_sample_dt_not_tick_dt():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    state_machine.accept_goal(accepted(x=1.0), observation, 0.0)
    odom.reset(1.0, 0.0, 0.0)
    state_machine.state = MOVE_X
    state_machine.active_axis = 'X'
    state_machine.paused = False
    state_machine.tick(
        0.1, 0.1, observation, (0.0, 0.0, 0.0), True, True, True,
        [((0.2, 0.0, 0.0), 0.05)])
    assert abs(odom.x - 0.005) < 1e-9


def test_move_x_braking_profile_allows_speed_below_min():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    odom.reset(1.0, 0.0, 0.0)
    odom.x = 0.95  # remaining ex = 0.05 m, inside the braking region
    state_machine.state = MOVE_X
    state_machine.active_axis = 'X'
    state_machine.command['x'] = params.vx_min

    output = state_machine.control_active_phase(
        0.05, 0.05, observation, (0.0, 0.0, 0.0))

    assert 0.0 < output.vx < params.vx_min


def test_move_x_command_respects_rate_limit():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    odom.reset(1.0, 0.0, 0.0)
    state_machine.state = MOVE_X
    state_machine.active_axis = 'X'
    state_machine.command['x'] = 0.0

    first = state_machine.control_active_phase(
        0.05, 0.05, observation, (0.0, 0.0, 0.0))
    second = state_machine.control_active_phase(
        0.10, 0.05, observation, (0.0, 0.0, 0.0))

    step = params.acc_limit * 0.05
    assert 0.0 < first.vx <= step + 1e-12
    assert 0.0 < second.vx - first.vx <= step + 1e-12


def test_advance_to_settling_keeps_command_for_rate_limited_ramp():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    odom.reset(1.0, 0.0, 0.0)
    state_machine.state = MOVE_X
    state_machine.active_axis = 'X'
    state_machine.command['x'] = params.vx_min
    state_machine.phase_queue = []

    state_machine.advance(0.1)

    assert state_machine.state == SETTLING
    assert state_machine.stop_command_pending is True
    assert state_machine.command['x'] == params.vx_min
    assert state_machine.stop_pose is None


def test_settling_ramps_to_zero_and_latches_pose_at_zero_command():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    odom.reset(1.0, 0.0, 0.0)
    odom.x = 1.0
    state_machine.state = SETTLING
    state_machine.stop_command_pending = True
    state_machine.command['x'] = params.vx_min

    previous = params.vx_min
    for step in range(1, 20):
        output = state_machine.tick(
            step * 0.05, 0.05, observation, (0.0, 0.0, 0.0), True, True)
        assert abs(output.vx - previous) <= params.acc_limit * 0.05 + 1e-12
        previous = output.vx
        if output.vx == 0.0:
            break
    else:
        raise AssertionError('terminal command never reached zero')

    assert state_machine.stop_command_pending is False
    assert state_machine.stop_pose == (1.0, 0.0)
    assert state_machine.stop_errors is not None


def test_settling_records_stop_travel():
    params = make_params(settle_frames=1)
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    odom.reset(1.0, 0.0, 0.0)
    odom.x = 1.0
    state_machine.state = SETTLING
    state_machine.stop_pose = (0.97, 0.0)
    state_machine.stop_errors = odom.body_errors()
    state_machine.settle_start = 0.0
    state_machine.settle_stable = 0

    output = state_machine.tick(
        0.05, 0.05, observation, (0.0, 0.0, 0.0), True, True)

    assert output.state == 'IDLE'
    assert abs(output.telemetry['stop_travel'] - 0.03) < 1e-9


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
    params = make_params(envelope_stop_enabled=True)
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


def test_move_x_corridor_pause_blocks_odometry_before_integration():
    params = make_params(envelope_stop_enabled=True)
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    state_machine.accept_goal(accepted(x=1.0), observation, 0.0)
    state_machine.state = MOVE_X
    state_machine.active_axis = 'X'
    state_machine.command['x'] = 0.2
    state_machine.paused = False
    observation.envelope.front = 0.0
    before = (odom.x, odom.y, odom.psi)

    output = state_machine.tick(
        0.05, 0.05, observation, (0.2, 0.0, 0.0), True, True)

    assert output.state == MOVE_X
    assert output.vx == 0.0
    assert (odom.x, odom.y, odom.psi) == before


def test_forward_corridor_scale_slows_by_default_without_stopping():
    params = make_params()
    state_machine = NavigationStateMachine(params, TempOdom(params))
    observation = observation_with_heading(0.0)
    state_machine.state = MOVE_X
    state_machine.odom.reset(1.0, 0.0, 0.0)

    observation.envelope.front = 0.0
    assert state_machine.forward_corridor_scale(1.0, observation) == \
        params.front_min_speed_ratio
    assert state_machine.move_x_blocked(observation) is False

    observation.envelope.front = (
        params.front_stop_dist + params.front_slow_dist) / 2.0
    expected = params.front_min_speed_ratio + (
        1.0 - params.front_min_speed_ratio) * 0.5
    assert abs(
        state_machine.forward_corridor_scale(1.0, observation) - expected
    ) < 1e-9

    observation.envelope.front = params.front_slow_dist * 2.0
    assert state_machine.forward_corridor_scale(1.0, observation) == 1.0


def test_forward_slow_can_be_disabled():
    params = make_params(front_slow_enabled=False)
    state_machine = NavigationStateMachine(params, TempOdom(params))
    observation = observation_with_heading(0.0)
    observation.envelope.front = 0.0
    assert state_machine.forward_corridor_scale(1.0, observation) == 1.0


def test_move_x_default_front_obstacle_reduces_vx_without_pause():
    params = make_params()
    odom = TempOdom(params)
    odom.reset(2.0, 0.0, 0.0)
    state_machine = NavigationStateMachine(params, odom)
    state_machine.state = MOVE_X
    state_machine.active_axis = 'X'
    observation = observation_with_heading(0.0)

    observation.envelope.front = float('inf')
    clear_vx = state_machine.control_active_phase(
        0.05, 100.0, observation, (0.0, 0.0, 0.0)).vx

    observation.envelope.front = 0.0
    slow_vx = state_machine.control_active_phase(
        0.05, 100.0, observation, (0.0, 0.0, 0.0)).vx

    assert clear_vx > 0.0
    assert 0.0 < slow_vx < clear_vx
    assert slow_vx <= params.vx_max * params.front_min_speed_ratio + 1e-9


def test_stale_observation_stops_moving_state():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    state_machine.accept_goal(accepted(y=0.2), observation, 0.0)

    output = state_machine.tick(
        0.05, 0.05, observation, (0.0, 0.0, 0.0), True, True,
        observation_ok=False)

    assert output.state == 'SAFETY_STOP'
    assert output.reason == 'PERCEPTION_UNAVAILABLE'


def test_advance_without_observation_stops_safely():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.1)
    state_machine.accept_goal(accepted(x=1.0), observation, 0.0)
    state_machine.latest_observation = None
    state_machine.phase_queue = [ALIGN_CENTERLINE]

    state_machine.advance(0.1)

    assert state_machine.state == 'SAFETY_STOP'
    assert state_machine.reason == 'PERCEPTION_UNAVAILABLE'


def test_accept_goal_latches_centerline_offset():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    state_machine.accept_goal(accepted(y=0.1), fused_observation(0.12), 0.0)
    assert state_machine.d_C0 == 0.12

    state_machine = NavigationStateMachine(make_params(), TempOdom(params))
    observation = fused_observation(0.12)
    observation.centerline_valid = False
    state_machine.accept_goal(accepted(y=0.1), observation, 0.0)
    assert state_machine.d_C0 is None


def test_shift_y_lidar_feedback_pushes_vy_toward_centerline():
    # Odometry believes the shift is done but the LiDAR still sees the
    # centreline 0.1 m to the left: fusion must drive +vy (left).
    params, odom, state_machine, observation = make_shift_y(
        goal_y=0.1, d_C0=0.1, y_lidar_weight=1.0)
    odom.y = 0.1

    output = state_machine.tick(
        0.05, 0.05, observation, (0.0, 0.0, 0.0), True, True)

    fuse = output.telemetry['y_fusion']
    assert fuse['fusion_active'] is True
    assert fuse['e_lidar'] == 0.1
    assert fuse['correction'] > 0.0
    assert output.vy > 0.0


def test_shift_y_lidar_feedback_pulls_back_after_overshoot():
    # Odometry is done but the LiDAR shows the robot 0.1 m past the target
    # (d_C = -0.3 while d_C* = -0.2): fusion must drive -vy (right).
    params, odom, state_machine, observation = make_shift_y(
        goal_y=0.2, d_C0=0.0, y_lidar_weight=1.0)
    odom.y = 0.2
    observation.d_C = -0.3

    output = state_machine.tick(
        0.05, 0.05, observation, (0.0, 0.0, 0.0), True, True)

    assert output.telemetry['y_fusion']['correction'] < 0.0
    assert output.vy < 0.0


def test_shift_y_full_lidar_weight_does_not_stop_halfway():
    # Regression: adding d_C directly to ey double-counts the displacement
    # and stops at half the goal (0.1 m for goal 0.2 m).  With the plan-A
    # relative term, the shift only ends once ~0.2 m has really been made.
    params, odom, state_machine, observation = make_shift_y(
        goal_y=0.2, d_C0=0.0, y_lidar_weight=1.0)
    velocity = (0.0, 0.0, 0.0)
    now = 0.0
    for _ in range(2000):
        now += 0.05
        output = state_machine.tick(now, 0.05, observation, velocity,
                                    True, True)
        velocity = (0.0, output.vy, 0.0)
        # Perfect tracking: a leftward shift of odom.y moves the centreline
        # offset from 0 to -odom.y.
        observation.d_C = -odom.y
        if state_machine.state != SHIFT_Y:
            break
    else:
        raise AssertionError('SHIFT_Y never completed')
    assert odom.y > 0.15
    assert abs(odom.body_errors().ey) <= params.y_tol + 1e-9


def test_shift_y_fusion_falls_back_when_gate_fails():
    params, odom, state_machine, observation = make_shift_y(
        goal_y=0.2, d_C0=0.0, y_lidar_weight=1.0)
    odom.y = 0.1
    observation.left_valid = False

    output = state_machine.tick(
        0.05, 0.05, observation, (0.0, 0.0, 0.0), True, True)

    fuse = output.telemetry['y_fusion']
    assert fuse['fusion_active'] is False
    assert fuse['K_eff'] == 0.0
    assert fuse['e_fused'] == fuse['ey_odom']
    assert output.vy > 0.0


def test_shift_y_fusion_requires_confidence_and_yaw_alignment():
    params, odom, state_machine, observation = make_shift_y(
        goal_y=0.2, d_C0=0.0, y_lidar_weight=1.0)
    odom.y = 0.1
    observation.confidence = params.conf_slow_thresh - 0.01

    output = state_machine.tick(
        0.05, 0.05, observation, (0.0, 0.0, 0.0), True, True)
    assert output.telemetry['y_fusion']['fusion_active'] is False

    observation.confidence = 0.9
    observation.heading_error = params.yaw_tol + 0.1
    output = state_machine.tick(
        0.10, 0.05, observation, (0.0, 0.0, 0.0), True, True)
    assert output.telemetry['y_fusion']['fusion_active'] is False


def test_shift_y_fusion_falls_back_on_divergence():
    # e_lidar = -0.4 vs e_odom = 0.1: a single bad scan must not yank the
    # robot towards the tree row.
    params, odom, state_machine, observation = make_shift_y(
        goal_y=0.2, d_C0=0.0, y_lidar_weight=1.0)
    odom.y = 0.1
    observation.d_C = -0.6

    output = state_machine.tick(
        0.05, 0.05, observation, (0.0, 0.0, 0.0), True, True)

    fuse = output.telemetry['y_fusion']
    assert fuse['fusion_active'] is False
    assert fuse['divergence'] > params.y_lidar_divergence_limit
    assert fuse['e_fused'] == fuse['ey_odom']


def test_shift_y_correction_is_limited():
    # e_lidar - e_odom = -0.25 stays inside the divergence limit but the raw
    # correction must still be clamped to +-L_C.
    params, odom, state_machine, observation = make_shift_y(
        goal_y=0.2, d_C0=0.0, y_lidar_weight=1.0)
    odom.y = 0.1
    observation.d_C = -0.35

    output = state_machine.tick(
        0.05, 0.05, observation, (0.0, 0.0, 0.0), True, True)

    fuse = output.telemetry['y_fusion']
    assert fuse['fusion_active'] is True
    assert fuse['correction'] == -params.y_lidar_correction_limit
    assert fuse['e_fused'] == \
        fuse['ey_odom'] - params.y_lidar_correction_limit


def test_shift_y_without_fusion_ignores_lidar_offset():
    params, odom, state_machine, observation = make_shift_y(
        goal_y=0.2, d_C0=0.0, y_lidar_weight=0.0)
    odom.y = 0.1
    observation.d_C = -0.35

    output = state_machine.tick(
        0.05, 0.05, observation, (0.0, 0.0, 0.0), True, True)

    fuse = output.telemetry['y_fusion']
    assert fuse['fusion_active'] is False
    assert fuse['K_eff'] == 0.0
    assert fuse['e_fused'] == fuse['ey_odom']


def plant_observation(left_clear=0.5, right_clear=0.5):
    """Observation with a controlled bilateral clearance envelope."""
    observation = observation_with_heading(0.0)
    observation.envelope.left_clear = left_clear
    observation.envelope.right_clear = right_clear
    return observation


def test_plant_proximity_state_classification():
    params = make_params(plant_slow_enabled=True)
    state_machine = NavigationStateMachine(params, TempOdom(params))

    observation = plant_observation(left_clear=0.5, right_clear=0.5)
    assert state_machine.plant_proximity_state(observation) == PLANT_NORMAL

    observation.envelope.left_clear = 0.1
    assert state_machine.plant_proximity_state(observation) == \
        PLANT_SINGLE_SIDE_NEAR

    observation.envelope.right_clear = 0.1
    assert state_machine.plant_proximity_state(observation) == \
        PLANT_BOTH_SIDES_NEAR

    observation.envelope.left_clear = 0.5
    assert state_machine.plant_proximity_state(observation) == \
        PLANT_SINGLE_SIDE_NEAR


def test_plant_invalid_side_is_not_near():
    params = make_params(plant_slow_enabled=True)
    state_machine = NavigationStateMachine(params, TempOdom(params))
    observation = plant_observation(
        left_clear=float('inf'), right_clear=float('inf'))
    assert state_machine.plant_proximity_state(observation) == PLANT_NORMAL


def test_plant_speed_limit_gated_by_plant_slow_enabled():
    disabled = make_params(plant_slow_enabled=False)
    state_machine = NavigationStateMachine(disabled, TempOdom(disabled))
    state_machine.plant_state = PLANT_BOTH_SIDES_NEAR
    assert state_machine.apply_plant_speed_limit(0.5) == 0.5

    enabled = make_params(plant_slow_enabled=True)
    state_machine = NavigationStateMachine(enabled, TempOdom(enabled))
    state_machine.plant_state = PLANT_BOTH_SIDES_NEAR
    assert state_machine.apply_plant_speed_limit(0.5) == \
        enabled.plant_both_speed


def test_plant_speed_limit_preserves_direction():
    params = make_params(plant_slow_enabled=True)
    state_machine = NavigationStateMachine(params, TempOdom(params))
    state_machine.plant_state = PLANT_SINGLE_SIDE_NEAR
    assert state_machine.apply_plant_speed_limit(-0.5) == \
        -params.plant_single_speed
    state_machine.plant_state = PLANT_NORMAL
    assert state_machine.apply_plant_speed_limit(-0.1) == -0.1


def test_plant_enter_hysteresis_requires_consecutive_frames():
    params = make_params(plant_slow_enabled=True, plant_enter_frames=3)
    state_machine = NavigationStateMachine(params, TempOdom(params))
    near = plant_observation(left_clear=0.1)

    for _ in range(params.plant_enter_frames - 1):
        state_machine.update_plant_state(near)
        assert state_machine.plant_state == PLANT_NORMAL
    state_machine.update_plant_state(near)
    assert state_machine.plant_state == PLANT_SINGLE_SIDE_NEAR


def test_plant_exit_hysteresis_requires_consecutive_frames():
    params = make_params(plant_slow_enabled=True, plant_exit_frames=4)
    state_machine = NavigationStateMachine(params, TempOdom(params))
    near = plant_observation(left_clear=0.1)
    for _ in range(params.plant_enter_frames):
        state_machine.update_plant_state(near)
    assert state_machine.plant_state == PLANT_SINGLE_SIDE_NEAR

    far = plant_observation(left_clear=0.5)
    for _ in range(params.plant_exit_frames - 1):
        state_machine.update_plant_state(far)
        assert state_machine.plant_state == PLANT_SINGLE_SIDE_NEAR
    state_machine.update_plant_state(far)
    assert state_machine.plant_state == PLANT_NORMAL


def test_plant_limiting_active_by_default():
    params = make_params()
    assert params.plant_slow_enabled is True
    state_machine = NavigationStateMachine(params, TempOdom(params))
    near = plant_observation(left_clear=0.1, right_clear=0.1)
    for _ in range(params.plant_enter_frames):
        state_machine.update_plant_state(near)
    assert state_machine.plant_state == PLANT_BOTH_SIDES_NEAR
    assert state_machine.apply_plant_speed_limit(0.5) == \
        params.plant_both_speed


def test_move_x_applies_plant_speed_limit_by_default():
    params = make_params()
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    odom.reset(2.0, 0.0, 0.0)
    state_machine.state = MOVE_X
    state_machine.active_axis = 'X'
    state_machine.command['x'] = 0.0
    state_machine.plant_state = PLANT_BOTH_SIDES_NEAR

    output = state_machine.control_active_phase(
        0.05, 100.0, observation, (0.0, 0.0, 0.0))

    assert output.vx == params.plant_both_speed
    assert output.telemetry['plant_state'] == PLANT_BOTH_SIDES_NEAR


def test_tick_updates_plant_state_from_observation():
    params = make_params(plant_slow_enabled=True, plant_enter_frames=1)
    odom = TempOdom(params)
    state_machine = NavigationStateMachine(params, odom)
    observation = observation_with_heading(0.0)
    state_machine.accept_goal(accepted(x=2.0), observation, 0.0)
    state_machine.state = MOVE_X
    state_machine.active_axis = 'X'
    observation.envelope.left_clear = 0.1
    observation.envelope.right_clear = 0.1

    output = state_machine.tick(
        0.05, 0.05, observation, (params.vx_max, 0.0, 0.0), True, True)

    assert output.telemetry['plant_state'] == PLANT_BOTH_SIDES_NEAR
