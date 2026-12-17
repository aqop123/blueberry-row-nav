from dataclasses import dataclass
import math
from types import SimpleNamespace

import pytest

from blueberry_greenhouse_navigation.common import constants
from blueberry_greenhouse_navigation.common.geometry import (
    clamp,
    wrap_to_pi,
    yaw_from_quaternion,
    yaw_to_quaternion,
    yaw_to_quaternion_z_w,
)
from blueberry_greenhouse_navigation.common.parameters import (
    declare_dataclass_parameters,
    declare_parameters,
    load_dataclass_parameters,
)
from blueberry_greenhouse_navigation.common.status_message import (
    NavigationStatusMessage,
    decode_json_object,
    parse_navigation_status,
)


def test_shared_status_and_navigation_constants():
    assert constants.VALID == 0
    assert constants.INVALID == 3
    assert constants.IDLE_SOURCE == 255
    assert constants.NAV_IDLE == 'IDLE'
    assert constants.NAV_SAFETY_STOP == 'SAFETY_STOP'
    assert constants.REASON_GOAL_REACHED == 'GOAL_REACHED'


def test_shared_geometry_helpers():
    assert wrap_to_pi(3.0 * math.pi) == pytest.approx(math.pi)
    assert wrap_to_pi(-3.0 * math.pi) == pytest.approx(-math.pi)
    assert clamp(5.0, 0.0, 1.0) == 1.0
    assert clamp(-1.0, 0.0, 1.0) == 0.0
    for yaw in (-2.0, 0.0, 0.7, math.pi - 0.01):
        x, y, z, w = yaw_to_quaternion(yaw)
        assert (x, y) == (0.0, 0.0)
        assert yaw_to_quaternion_z_w(yaw) == (z, w)
        quaternion = SimpleNamespace(x=x, y=y, z=z, w=w)
        assert wrap_to_pi(yaw_from_quaternion(quaternion) - yaw) \
            == pytest.approx(0.0, abs=1e-9)


class FakeNode:
    def __init__(self, overrides=None):
        self.declared = {}
        self.values = dict(overrides or {})

    def declare_parameter(self, name, default):
        self.declared[name] = default

    def get_parameter(self, name):
        value = self.values.get(name, self.declared[name])
        return SimpleNamespace(value=value)


@dataclass
class FakeParams:
    gain: float = 1.5
    retries: int = 3
    label: str = 'default'
    enabled: bool = True


def test_declare_parameters_accepts_plain_and_tuple_defaults():
    node = FakeNode()
    declare_parameters(node, {
        'map_file': '',
        'legacy_float': (0.25, float),
    })
    assert node.declared == {'map_file': '', 'legacy_float': 0.25}


def test_dataclass_parameter_helpers_use_fields():
    node = FakeNode({
        'gain': '2.5',
        'retries': '4',
        'enabled': False,
    })
    declare_dataclass_parameters(node, FakeParams)
    assert node.declared == {
        'gain': 1.5,
        'retries': 3,
        'label': 'default',
        'enabled': True,
    }
    params = load_dataclass_parameters(node, FakeParams)
    assert params == FakeParams(
        gain=2.5, retries=4, label='default', enabled=False)


def test_decode_json_object_rejects_non_objects_and_bad_json():
    assert decode_json_object('{"state": "IDLE"}') == {'state': 'IDLE'}
    assert decode_json_object('not json') is None
    assert decode_json_object('[1, 2, 3]') is None
    assert decode_json_object(None) is None


def test_parse_navigation_status_preserves_sequence_on_bad_input():
    status = parse_navigation_status(
        '{"state": "IDLE", "reason": "GOAL_REACHED", "goal_seq": "7"}',
        fallback_seq=3)
    assert status == NavigationStatusMessage(
        state='IDLE', reason='GOAL_REACHED', goal_seq=7)

    status = parse_navigation_status(
        '{"state": "MOVE_X", "reason": "STALL", "goal_seq": "bad"}',
        fallback_seq=9)
    assert status == NavigationStatusMessage(
        state='MOVE_X', reason='STALL', goal_seq=9)

    assert parse_navigation_status('not json', fallback_seq=9) is None
    assert parse_navigation_status('[]', fallback_seq=9) is None
