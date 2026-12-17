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


def test_estimate_prefers_longest_usable_baseline():
    cog = CourseOverGround(min_baseline=0.30, max_yaw_change=0.1)
    cog.add(0.0, 0.0, 0.0, 0.0)
    cog.add(1.0, 0.5, 0.0, 0.0)
    cog.add(2.0, 1.0, 0.2, 0.0)
    estimate = cog.estimate(2.0)
    assert estimate is not None
    assert estimate.baseline == pytest.approx(math.hypot(1.0, 0.2))
    # Least-squares fit over all samples in the window.
    sxx = (0.5 ** 2 + 0.0 + 0.5 ** 2)
    syy = ((-0.0666667) ** 2 + (-0.0666667) ** 2 + (0.1333333) ** 2)
    sxy = (0.0333333 + 0.0 + 0.0666667)
    expected = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    assert estimate.heading == pytest.approx(expected, abs=1e-4)


def test_estimate_skips_samples_with_excessive_yaw_change():
    cog = CourseOverGround(min_baseline=0.30, max_yaw_change=0.05)
    cog.add(0.0, 0.0, 0.0, 0.0)
    cog.add(1.0, 0.4, 0.0, 0.20)
    cog.add(2.0, 0.0, 0.8, 0.20)
    estimate = cog.estimate(2.0)
    assert estimate is not None
    assert estimate.baseline == pytest.approx(math.hypot(0.4, 0.8))
    assert estimate.local_yaw_change == pytest.approx(0.0)


def test_old_samples_are_dropped():
    cog = CourseOverGround(min_baseline=0.30, max_age=1.0)
    cog.add(0.0, 0.0, 0.0, 0.0)
    cog.add(2.0, 1.0, 0.0, 0.0)
    assert cog.estimate(2.0) is None
