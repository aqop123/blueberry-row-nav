"""Round-trip tests for the observation JSON schema."""

import json
import math

from blueberry_row_navigation.common.geometry import scan_to_base
from blueberry_row_navigation.common.params import PARAM_SPECS as COMMON_SPECS
from blueberry_row_navigation.common.params import values_from_specs
from blueberry_row_navigation.common.serialization import (
    observation_from_dict, observation_to_dict)
from blueberry_row_navigation.common.testing import make_scan
from blueberry_row_navigation.common.types import RowObservation
from blueberry_row_navigation.perception.params import PARAM_SPECS as PERCEPTION_SPECS
from blueberry_row_navigation.perception.perception import RowPerception


def make_params():
    return values_from_specs(COMMON_SPECS, PERCEPTION_SPECS)


def test_observation_round_trip():
    params = make_params()
    observation = RowPerception(params).update(
        scan_to_base(make_scan([0.85, -0.65]), params))
    payload = json.loads(json.dumps(observation_to_dict(observation, params)))
    restored = observation_from_dict(payload)

    assert restored.percep_ok == observation.percep_ok
    assert restored.percep_code == observation.percep_code
    assert abs(restored.d_C - observation.d_C) < 1e-9
    assert abs(restored.heading_error - observation.heading_error) < 1e-9
    assert restored.speed_scale == observation.speed_scale
    assert restored.envelope is not None
    assert math.isclose(restored.envelope.rot_radius,
                        observation.envelope.rot_radius)
    assert restored.envelope.front == observation.envelope.front
    assert restored.envelope.rear == observation.envelope.rear


def test_lost_observation_round_trip_keeps_infinities():
    params = make_params()
    observation = RowPerception(params).update(
        scan_to_base(make_scan([]), params))
    payload = json.loads(json.dumps(observation_to_dict(observation, params)))
    restored = observation_from_dict(payload)

    assert restored.percep_code == observation.percep_code
    assert not restored.percep_ok
    assert restored.left_rmse == float('inf')
    assert restored.right_rmse == float('inf')


def test_none_measurements_restore_as_nan_and_disable_control():
    observation = RowObservation(
        percep_ok=True, centerline_valid=True, d_C=float('nan'))
    payload = json.loads(json.dumps(observation_to_dict(observation)))
    restored = observation_from_dict(payload)

    assert math.isnan(restored.d_C)
    assert not restored.percep_ok
    assert not restored.centerline_valid
    assert restored.speed_scale == 0.0


def test_zero_center_ny_survives_round_trip():
    # 0.0 is a legal centre-normal component for a vertical row and must not
    # be replaced by the 1.0 default.
    observation = RowObservation(center_ny=0.0)
    payload = json.loads(json.dumps(observation_to_dict(observation)))
    restored = observation_from_dict(payload)

    assert restored.center_ny == 0.0


def test_explicit_none_center_ny_restores_as_nan():
    observation = RowObservation(center_ny=float('inf'))
    payload = json.loads(json.dumps(observation_to_dict(observation)))
    assert payload['center_ny'] is None
    restored = observation_from_dict(payload)

    assert math.isnan(restored.center_ny)
