import pytest

from blueberry_greenhouse_navigation.map.projection import (
    EnuProjector,
    enu_to_lla,
    lla_to_enu,
)

ORIGIN = (30.123456, 120.123456, 10.0)


def test_origin_projects_to_zero():
    east, north, up = lla_to_enu(ORIGIN, ORIGIN)
    assert east == pytest.approx(0.0, abs=1e-6)
    assert north == pytest.approx(0.0, abs=1e-6)
    assert up == pytest.approx(0.0, abs=1e-6)


def test_round_trip_metre_accuracy():
    lla = (30.123900, 120.124100, 12.5)
    enu = lla_to_enu(lla, ORIGIN)
    recovered = enu_to_lla(enu, ORIGIN)
    assert recovered[0] == pytest.approx(lla[0], abs=1e-9)
    assert recovered[1] == pytest.approx(lla[1], abs=1e-9)
    assert recovered[2] == pytest.approx(lla[2], abs=1e-3)


def test_east_is_positive_x_and_north_is_positive_y():
    origin = (0.0, 0.0, 0.0)
    # One arc-second of longitude at the equator is ~30.9 m east.
    east, north, _ = lla_to_enu((0.0, 1.0 / 3600.0, 0.0), origin)
    assert east == pytest.approx(30.9, abs=0.2)
    assert north == pytest.approx(0.0, abs=0.01)

    east, north, _ = lla_to_enu((1.0 / 3600.0, 0.0, 0.0), origin)
    assert east == pytest.approx(0.0, abs=0.01)
    assert north == pytest.approx(30.9, abs=0.2)


def test_reusable_projector_matches_function_helpers():
    projector = EnuProjector(ORIGIN)
    lla = (30.123900, 120.124100, 12.5)
    enu = projector.to_enu(lla)
    assert enu == pytest.approx(lla_to_enu(lla, ORIGIN))
    assert projector.to_lla(enu) == pytest.approx(
        enu_to_lla(enu, ORIGIN))
    assert projector.to_enu(ORIGIN) == pytest.approx((0.0, 0.0, 0.0))


def test_altitude_is_up():
    enu = lla_to_enu((30.123456, 120.123456, 15.0), ORIGIN)
    assert enu[2] == pytest.approx(5.0, abs=1e-3)


def test_invalid_input_rejected():
    with pytest.raises(ValueError):
        lla_to_enu((100.0, 0.0, 0.0), ORIGIN)
    with pytest.raises(ValueError):
        lla_to_enu((float('nan'), 0.0, 0.0), ORIGIN)
    with pytest.raises(ValueError):
        enu_to_lla((float('inf'), 0.0, 0.0), ORIGIN)
