"""Tests for the ground-truth twist derivation."""

import math

from blueberry_sim_bringup.feedback_vel_bridge import body_twist


def test_translation_in_previous_body_frame():
    vx, vy, wz = body_twist((0.0, 0.0, 0.0), (1.0, 0.5, 0.0), 1.0)
    assert abs(vx - 1.0) < 1e-12
    assert abs(vy - 0.5) < 1e-12
    assert abs(wz) < 1e-12


def test_translation_respects_heading():
    # Facing +Y in the world (yaw=90 deg): a world +Y move is body +X.
    vx, vy, wz = body_twist(
        (0.0, -7.0, math.pi / 2), (0.0, -6.0, math.pi / 2), 1.0)
    assert abs(vx - 1.0) < 1e-9
    assert abs(vy) < 1e-9
    assert abs(wz) < 1e-9


def test_yaw_rate_is_correct_near_ninety_degrees():
    dt = 0.02
    yaw = math.pi / 2
    vx, vy, wz = body_twist(
        (0.0, 0.0, yaw), (0.0, 0.0, yaw + 0.08 * dt), dt)
    assert abs(vx) < 1e-9
    assert abs(vy) < 1e-9
    assert abs(wz - 0.08) < 1e-9


def test_yaw_wraps_across_pi():
    dt = 0.02
    _, _, wz = body_twist(
        (0.0, 0.0, math.pi - 0.01), (0.0, 0.0, -math.pi + 0.01), dt)
    assert abs(wz - 1.0) < 1e-6
