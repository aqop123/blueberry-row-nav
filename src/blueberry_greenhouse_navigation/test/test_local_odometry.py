import math

import pytest

from blueberry_greenhouse_navigation.localization.local_odometry import LocalOdometry


def test_straight_forward_integration():
    odom = LocalOdometry()
    for _ in range(10):
        odom.integrate(0.10, 0.0, 0.0, 0.1)
    # Trapezoidal integration: the first sample has a zero previous value.
    assert odom.x == pytest.approx(0.095, abs=1e-6)
    assert odom.y == pytest.approx(0.0, abs=1e-9)
    assert odom.psi == pytest.approx(0.0, abs=1e-9)


def test_rotation_then_forward_uses_rotated_axis():
    odom = LocalOdometry()
    for _ in range(10):
        odom.integrate(0.0, 0.0, math.pi / 2.0, 0.1)
    assert odom.psi == pytest.approx(1.4922565, abs=1e-6)
    for _ in range(10):
        odom.integrate(0.1, 0.0, 0.0, 0.1)
    assert odom.x == pytest.approx(0.0, abs=0.01)
    assert odom.y == pytest.approx(0.095, abs=0.01)


def test_deadband_and_slip():
    odom = LocalOdometry(deadband=0.02, slip_x=2.0)
    odom.integrate(0.01, 0.0, 0.0, 0.1)
    assert odom.x == pytest.approx(0.0)
    odom.integrate(0.10, 0.0, 0.0, 0.1)
    assert odom.x == pytest.approx(0.01, abs=1e-6)


def test_effective_velocity_matches_integration():
    odom = LocalOdometry(deadband=0.02, slip_x=2.0, slip_y=0.5,
                         slip_yaw=3.0)
    assert odom.effective_velocity(0.01, 0.01, 0.01) == (0.0, 0.0, 0.0)
    assert odom.effective_velocity(0.10, 0.10, 0.10) == \
        pytest.approx((0.20, 0.05, 0.30))


def test_non_finite_or_non_positive_integration_ignored():
    odom = LocalOdometry()
    odom.integrate(0.2, 0.0, 0.0, 0.1)
    pose = odom.pose()
    odom.integrate(float('nan'), 0.0, 0.0, 0.1)
    odom.integrate(0.2, 0.0, 0.0, float('inf'))
    odom.integrate(0.2, 0.0, 0.0, 0.0)
    odom.integrate(0.2, 0.0, 0.0, -0.1)
    assert odom.pose() == pose


def test_reset_clears_pose_and_previous_velocity():
    odom = LocalOdometry()
    odom.integrate(0.2, 0.0, 0.0, 0.1)
    odom.reset()
    assert odom.pose() == (0.0, 0.0, 0.0)
    assert odom.prev_vx == 0.0
