"""Tests for the simulation acceptance runner helpers."""

import math

from geometry_msgs.msg import Twist

from blueberry_sim_bringup.sim_test_runner import (
    SimTestRunner,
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
