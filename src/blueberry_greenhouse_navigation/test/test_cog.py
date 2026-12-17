import math

import pytest

from blueberry_greenhouse_navigation.localization.cog import CourseOverGround


def test_estimate_uses_a_long_enough_baseline():
    cog = CourseOverGround(min_baseline=0.30, max_yaw_change=0.1)
    cog.add(0.0, 0.0, 0.0, 0.0)
    cog.add(1.0, 0.2, 0.0, 0.0)
    assert cog.estimate(1.0) is None
    cog.add(2.0, 0.4, 0.0, 0.0)
    estimate = cog.estimate(2.0)
    assert estimate is not None
    assert estimate.heading == pytest.approx(0.0)
    assert estimate.baseline == pytest.approx(0.4)


def test_estimate_rejects_turning_window():
    cog = CourseOverGround(min_baseline=0.30, max_yaw_change=0.05)
    cog.add(0.0, 0.0, 0.0, 0.0)
    cog.add(1.0, 0.4, 0.0, 0.2)
    assert cog.estimate(1.0) is None


def test_estimate_follows_positive_y():
    cog = CourseOverGround(min_baseline=0.30)
    cog.add(0.0, 0.0, 0.0, 0.0)
    cog.add(1.0, 0.0, 0.5, 0.0)
    estimate = cog.estimate(1.0)
    assert estimate.heading == pytest.approx(math.pi / 2.0)


def test_old_samples_are_dropped():
    cog = CourseOverGround(min_baseline=0.30, max_age=1.0)
    cog.add(0.0, 0.0, 0.0, 0.0)
    cog.add(2.0, 1.0, 0.0, 0.0)
    assert cog.estimate(2.0) is None
