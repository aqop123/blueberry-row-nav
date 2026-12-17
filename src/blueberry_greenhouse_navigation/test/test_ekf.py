import math

import pytest

from blueberry_greenhouse_navigation.localization.ekf import Ekf3, wrap_to_pi


def test_predict_straight():
    ekf = Ekf3()
    ekf.predict(1.0, 0.0, 0.0, 1.0, 0.0, 0.0)
    assert ekf.x == pytest.approx(1.0)
    assert ekf.y == pytest.approx(0.0)
    assert ekf.psi == pytest.approx(0.0)


def test_position_update_pulls_toward_measurement():
    ekf = Ekf3(pos_var=1.0)
    ekf.update_position(1.0, 0.0, 0.01, 0.01)
    assert 0.0 < ekf.x < 1.0
    assert ekf.position_covariance() < 2.0


def test_heading_update_wraps_across_pi():
    ekf = Ekf3()
    ekf.set_heading(3.0, 0.01)
    ekf.update_heading(-3.0, 0.0001)
    # -3.0 and +3.0 are 0.283 rad apart across the +-pi branch.
    assert abs(wrap_to_pi(ekf.psi + 3.0)) < 0.02
    assert abs(abs(ekf.psi) - math.pi) < 0.15


def test_set_heading_removes_cross_covariance():
    ekf = Ekf3()
    ekf.predict(0.1, 0.0, 0.2, 0.1, 0.01, 0.01)
    ekf.set_heading(0.5, 0.002)
    assert ekf.P[2, 0] == 0.0
    assert ekf.P[0, 2] == 0.0
    assert ekf.yaw_covariance() == pytest.approx(0.002)


def test_covariance_stays_positive():
    ekf = Ekf3()
    for _ in range(100):
        ekf.predict(0.0, 0.0, 0.0, 0.1, 0.0, 0.0)
        ekf.update_position(0.0, 0.0, 0.0001, 0.0001)
    assert ekf.P[0, 0] > 0.0
    assert ekf.P[1, 1] > 0.0
    assert ekf.P[2, 2] > 0.0
