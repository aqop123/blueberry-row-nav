"""Unit tests for temp_odom integration and target locking."""

import math

from blueberry_row_navigation.common.params import PARAM_SPECS as COMMON_SPECS
from blueberry_row_navigation.common.params import values_from_specs
from blueberry_row_navigation.odom.odom import TempOdom
from blueberry_row_navigation.odom.params import PARAM_SPECS as ODOM_SPECS


def make_params(**overrides):
    return values_from_specs(COMMON_SPECS, ODOM_SPECS, **overrides)


def test_temp_odom_locks_goal_and_projects_after_rotation():
    odom = TempOdom(make_params())
    odom.reset(2.0, 0.2, 1.57)
    assert (odom.x, odom.y, odom.psi) == (0.0, 0.0, 0.0)

    for _ in range(100):
        odom.integrate((0.0, 0.0, 1.0), 0.01)
    assert abs(odom.psi - 0.995) < 1e-6
    assert (odom.goal_x, odom.goal_y, odom.goal_yaw) == (2.0, 0.2, 1.57)

    psi = odom.psi
    errors = odom.body_errors()
    assert abs(errors.ex - (2.0 * math.cos(psi) + 0.2 * math.sin(psi))) < 1e-6
    assert abs(errors.ey - (-2.0 * math.sin(psi) + 0.2 * math.cos(psi))) < 1e-6
    assert abs(errors.eyaw - (1.57 - psi)) < 1e-6


def test_integration_gate_freezes_pose():
    odom = TempOdom(make_params())
    odom.reset(1.0, 0.0, 0.0)
    odom.integrate((0.5, 0.0, 0.0), 0.1, gating_ok=False)
    assert odom.x == 0.0
    odom.integrate((0.5, 0.0, 0.0), 0.1, gating_ok=True)
    assert abs(odom.x - 0.025) < 1e-6
