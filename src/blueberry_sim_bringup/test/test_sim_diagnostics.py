"""Tests for the compact simulation diagnostics."""

from blueberry_sim_bringup.sim_diagnostics import (
    PERIODIC_STATES, TopicThrottle, format_observation, format_state,
    parse_payload, short_raw)

STATE = {
    'state': 'SAFETY_STOP',
    'reason': 'SIDE_CLEARANCE_LEFT',
    'goal_seq': 5,
    'active_axis': 'Y',
    'pending_phase': 'SHIFT_Y',
    'goal': {'x': 9.0, 'y': 0.43, 'yaw': 0.0},
    'cmd': {'vx': 0.0, 'vy': 0.0, 'wz': 0.0},
    'feedback': {'vx': 0.001, 'vy': -0.002, 'wz': 0.003},
    'errors': None,
    'perception': {'d_C': -0.4621, 'heading_error': 0.0001,
                   'percep_code': 'OK'},
}

OBSERVATION = {
    'left_valid': True,
    'right_valid': True,
    'centerline_valid': True,
    'percep_code': 'OK',
    'd_C': -0.0312,
    'heading_error': 0.0182,
    'left_inliers': 57,
    'right_inliers': 27,
    'corridor_width': 1.7001,
    'confidence': 0.942,
    'envelope': {
        'front': 1.5979,
        'rear': 0.2035,
        'left_clear': 0.5425,
        'right_clear': 0.5961,
        'rot_min': 0.5539,
        'rot_radius': 0.5160,
    },
}


def test_format_state_keeps_only_important_fields():
    text = format_state(STATE)

    assert 'state=SAFETY_STOP' in text
    assert 'reason=SIDE_CLEARANCE_LEFT' in text
    assert 'seq=5' in text
    assert 'axis=Y' in text
    assert 'phase=SHIFT_Y' in text
    assert 'goal=(9.00, 0.43, 0.00)' in text
    assert 'cmd=(0.000, 0.000, 0.000)' in text
    assert 'fb=(0.001, -0.002, 0.003)' in text
    assert 'd_C=-0.462' in text
    assert 'heading=0.000' in text
    assert 'left_k' not in text
    assert 'center_b' not in text


def test_format_observation_keeps_envelope_summary():
    text = format_observation(OBSERVATION)

    assert 'code=OK' in text
    assert 'valid=LYRYCY' in text
    assert 'd_C=-0.031' in text
    assert 'heading=0.018' in text
    assert 'width=1.70' in text
    assert 'conf=0.94' in text
    assert 'inliers=57/27' in text
    assert 'clear(F/R/L/S)=1.60/0.20/0.54/0.60' in text
    assert 'rot=0.55/0.52' in text
    assert 'left_nx' not in text


def test_topic_throttle_uses_three_second_default_period():
    throttle = TopicThrottle(3.0)

    assert throttle.allow('state', 0) is True
    assert throttle.allow('state', 1_000_000_000) is False
    assert throttle.allow('state', 2_999_999_999) is False
    assert throttle.allow('state', 3_000_000_000) is True
    assert throttle.allow('observation', 3_000_000_000) is True

    throttle.reset('state')
    assert throttle.allow('state', 3_000_000_000) is True


def test_parse_payload_rejects_malformed_json():
    assert parse_payload('{"state": "IDLE"}') == {'state': 'IDLE'}
    assert parse_payload('not json') is None
    assert parse_payload('[1, 2]') is None


def test_terminal_states_do_not_repeat_periodically():
    assert 'MOVE_X' in PERIODIC_STATES
    assert 'SAFETY_STOP' not in PERIODIC_STATES
    assert 'IDLE' not in PERIODIC_STATES


def test_short_raw_is_bounded_and_single_line():
    text = short_raw('a\n' + 'b' * 500, limit=20)
    assert '\n' not in text
    assert len(text) == 20
