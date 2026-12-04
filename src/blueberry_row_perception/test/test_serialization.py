"""Round-trip tests for the observation JSON schema."""

import json
import math

from blueberry_row_nav_common.params import PARAM_SPECS as COMMON_SPECS
from blueberry_row_nav_common.params import values_from_specs
from blueberry_row_nav_common.serialization import (
    observation_from_dict, observation_to_dict)
from blueberry_row_nav_common.testing import make_scan
from blueberry_row_perception.params import PARAM_SPECS as PERCEPTION_SPECS
from blueberry_row_perception.perception import RowPerception


def make_params():
    return values_from_specs(COMMON_SPECS, PERCEPTION_SPECS)


def test_observation_round_trip():
    params = make_params()
    observation = RowPerception(params).update(make_scan([0.85, -0.65]))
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
    observation = RowPerception(params).update(make_scan([]))
    payload = json.loads(json.dumps(observation_to_dict(observation, params)))
    restored = observation_from_dict(payload)

    assert restored.percep_code == observation.percep_code
    assert not restored.percep_ok
    assert restored.left_rmse == float('inf')
    assert restored.right_rmse == float('inf')
