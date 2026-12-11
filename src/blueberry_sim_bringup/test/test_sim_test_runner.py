"""Tests for the simulation acceptance runner helpers."""

import json
import math

from geometry_msgs.msg import Twist
from std_msgs.msg import String

from blueberry_sim_bringup.sim_test_runner import (
    SimTestRunner,
    STOP_TRAVEL_LIMIT,
    command_axes,
    normalize_angle,
    yaw_error,
)


def twist(x=0.0, y=0.0, z=0.0):
    msg = Twist()
    msg.linear.x = x
    msg.linear.y = y
    msg.angular.z = z
    return msg


def test_command_axes_single_axis():
    assert command_axes(twist(y=0.2)) == ('y',)
    assert command_axes(twist(z=-0.3)) == ('z',)


def test_command_axes_detects_multi_axis_violation():
    assert command_axes(twist(x=0.1, y=0.2)) == ('x', 'y')
    assert command_axes(twist(x=0.1, y=0.2, z=0.3)) == ('x', 'y', 'z')


def test_command_axes_ignores_deadband():
    assert command_axes(twist(x=1e-9)) == ()


def test_normalize_angle_wraps():
    assert abs(normalize_angle(math.pi + 0.1) - (-math.pi + 0.1)) < 1e-12
    assert abs(normalize_angle(-math.pi - 0.1) - (math.pi - 0.1)) < 1e-12


def test_yaw_error_relative_to_start_heading():
    start = (0.0, 0.0, math.pi / 2)
    final = (0.0, 0.0, math.pi / 2 + 0.4)
    assert abs(yaw_error(start, final, 0.4)) < 1e-12
    assert abs(yaw_error(start, final, 0.0) - 0.4) < 1e-12


def test_on_command_tracks_axis_violations():
    runner = object.__new__(SimTestRunner)
    runner.max_command = 0.0
    runner.command_axes_seen = set()
    runner.axis_violations = 0
    runner.on_command(twist(y=0.2))
    runner.on_command(twist(x=0.1, z=0.2))
    assert runner.command_axes_seen == {'x', 'y', 'z'}
    assert runner.axis_violations == 1
    assert abs(runner.max_command - 0.2) < 1e-12


def state_message(**payload):
    return String(data=json.dumps(payload))


def stop_tracking_runner():
    runner = object.__new__(SimTestRunner)
    runner.state = {}
    runner.truth = (1.0, 0.0, 0.0)
    runner.stop_truth = None
    runner.stop_state_seen = False
    runner.stop_travel_telemetry = None
    runner.stop_error_telemetry = None
    return runner


def test_stop_truth_is_latched_when_zero_command_is_issued():
    runner = stop_tracking_runner()
    runner.on_state(state_message(
        state='SETTLING', stop_command_pending=True, cmd={'vx': 0.02}))
    assert runner.stop_truth is None

    runner.truth = (1.03, 0.0, 0.0)
    runner.on_state(state_message(
        state='SETTLING', stop_command_pending=False,
        cmd={'vx': 0.0, 'vy': 0.0, 'wz': 0.0}))
    assert runner.stop_state_seen is True
    assert runner.stop_truth == (1.03, 0.0, 0.0)


def test_stop_truth_refreshes_on_later_zero_command_after_correction():
    runner = stop_tracking_runner()
    runner.on_state(state_message(
        state='SETTLING', stop_command_pending=False,
        cmd={'vx': 0.0, 'vy': 0.0, 'wz': 0.0}))
    assert runner.stop_truth == (1.0, 0.0, 0.0)

    # A SETTLING correction moved the robot; the final zero command is the
    # only one that should define the coast-distance reference.
    runner.truth = (1.25, 0.0, 0.0)
    runner.on_state(state_message(
        state='SETTLING', stop_command_pending=False,
        cmd={'vx': 0.0, 'vy': 0.0, 'wz': 0.0}))
    assert runner.stop_truth == (1.25, 0.0, 0.0)


def test_stop_report_uses_truth_and_telemetry():
    runner = stop_tracking_runner()
    runner.stop_state_seen = True
    runner.stop_truth = (1.03, 0.0, 0.0)
    runner.truth = (1.09, 0.02, 0.0)
    runner.stop_travel_telemetry = 0.063
    runner.stop_error_telemetry = {'ex': 0.01, 'ey': 0.0}

    truth_travel, tel_travel, stop_error = runner.stop_report()

    assert abs(truth_travel - math.hypot(0.06, 0.02)) < 1e-12
    assert tel_travel == 0.063
    assert stop_error == {'ex': 0.01, 'ey': 0.0}
    assert truth_travel > STOP_TRAVEL_LIMIT


def test_goal_reached_captures_stop_telemetry():
    runner = stop_tracking_runner()
    runner.on_state(state_message(
        state='IDLE', reason='GOAL_REACHED', stop_travel=0.021,
        stop_error={'ex': 0.01}))
    assert runner.stop_travel_telemetry == 0.021
    assert runner.stop_error_telemetry == {'ex': 0.01}
