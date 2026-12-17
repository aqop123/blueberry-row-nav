import pytest

from blueberry_greenhouse_navigation.arbitration.arbiter import (
    GLOBAL_AISLE,
    IDLE,
    MANUAL,
    ROW_NAV,
    MotionArbiter,
)


@pytest.fixture
def arbiter():
    return MotionArbiter(command_timeout=0.25, switch_zero_cycles=2)


ZERO = (0.0, 0.0, 0.0)


def activate(arbiter, source, now=0.0):
    accepted, _ = arbiter.select_source(source, now)
    assert accepted
    for cycle in range(2):
        command, _ = arbiter.tick(now + 0.01 * cycle, ZERO)
        assert command == ZERO
    assert arbiter.active_source == source


def test_starts_idle(arbiter):
    command, _ = arbiter.tick(0.0, ZERO)
    assert command == ZERO
    assert arbiter.active_source == IDLE


def test_accepts_single_axis_command(arbiter):
    activate(arbiter, GLOBAL_AISLE)
    accepted, _ = arbiter.submit(GLOBAL_AISLE, (0.2, 0.0, 0.0), 1.0)
    assert accepted
    command, _ = arbiter.tick(1.1, (0.2, 0.0, 0.0))
    assert command == (0.2, 0.0, 0.0)


@pytest.mark.parametrize('twist', [
    (0.1, 0.1, 0.0),
    (0.1, 0.0, 0.1),
    (0.0, 0.1, 0.1),
    (0.1, 0.1, 0.1),
])
def test_rejects_multi_axis_command(arbiter, twist):
    activate(arbiter, GLOBAL_AISLE)
    accepted, _ = arbiter.submit(GLOBAL_AISLE, twist, 1.0)
    assert not accepted
    command, _ = arbiter.tick(1.1, twist)
    assert command == ZERO
    assert arbiter.rejected_commands == 1


def test_accepts_axis_below_epsilon(arbiter):
    activate(arbiter, GLOBAL_AISLE)
    accepted, _ = arbiter.submit(GLOBAL_AISLE, (0.2, 1e-9, 0.0), 1.0)
    assert accepted


def test_ignores_inactive_source(arbiter):
    activate(arbiter, ROW_NAV)
    accepted, _ = arbiter.submit(GLOBAL_AISLE, (0.2, 0.0, 0.0), 1.0)
    assert not accepted
    command, _ = arbiter.tick(1.1, ZERO)
    assert command == ZERO


def test_command_timeout_stops(arbiter):
    activate(arbiter, GLOBAL_AISLE)
    arbiter.submit(GLOBAL_AISLE, (0.2, 0.0, 0.0), 1.0)
    command, _ = arbiter.tick(1.2, (0.2, 0.0, 0.0))
    assert command == (0.2, 0.0, 0.0)
    command, reason = arbiter.tick(1.3, (0.2, 0.0, 0.0))
    assert command == ZERO
    assert 'timeout' in reason


def test_switch_waits_for_zero_feedback(arbiter):
    activate(arbiter, ROW_NAV)
    arbiter.submit(ROW_NAV, (0.3, 0.0, 0.0), 1.0)
    arbiter.select_source(GLOBAL_AISLE, 1.1)

    command, _ = arbiter.tick(1.2, (0.3, 0.0, 0.0))
    assert command == ZERO
    assert arbiter.active_source == ROW_NAV
    assert arbiter.pending_source == GLOBAL_AISLE

    command, _ = arbiter.tick(1.3, (0.001, 0.0, 0.0))
    assert command == ZERO
    command, _ = arbiter.tick(1.4, ZERO)
    assert command == ZERO
    assert arbiter.active_source == GLOBAL_AISLE
    assert arbiter.pending_source is None


def test_switch_requires_consecutive_zero_cycles(arbiter):
    activate(arbiter, ROW_NAV)
    arbiter.select_source(GLOBAL_AISLE, 1.1)
    arbiter.tick(1.2, ZERO)
    arbiter.tick(1.3, (0.2, 0.0, 0.0))
    arbiter.tick(1.4, ZERO)
    assert arbiter.active_source == ROW_NAV
    arbiter.tick(1.5, ZERO)
    assert arbiter.active_source == GLOBAL_AISLE


def test_switch_to_idle_is_immediate(arbiter):
    activate(arbiter, MANUAL)
    arbiter.select_source(IDLE, 1.0)
    assert arbiter.active_source == IDLE


def test_safety_latches_and_clear(arbiter):
    activate(arbiter, GLOBAL_AISLE)
    arbiter.submit(GLOBAL_AISLE, (0.2, 0.0, 0.0), 1.0)
    arbiter.latch_safety('rtk overshoot')
    command, reason = arbiter.tick(1.1, (0.2, 0.0, 0.0))
    assert command == ZERO
    assert 'safety stop' in reason

    accepted, _ = arbiter.submit(GLOBAL_AISLE, (0.2, 0.0, 0.0), 1.2)
    assert not accepted

    success, _ = arbiter.clear_safety()
    assert success
    assert arbiter.active_source == IDLE
    command, _ = arbiter.tick(1.3, ZERO)
    assert command == ZERO


def test_select_source_rejected_while_safety_latched(arbiter):
    arbiter.latch_safety('test')
    accepted, message = arbiter.select_source(GLOBAL_AISLE, 0.0)
    assert not accepted
    assert 'safety' in message


def test_select_invalid_source(arbiter):
    accepted, message = arbiter.select_source(42, 0.0)
    assert not accepted
    assert 'invalid' in message


def test_safety_source_submission_latches(arbiter):
    activate(arbiter, MANUAL)
    accepted, _ = arbiter.submit(0, (0.0, 0.0, 0.0), 1.0)
    assert not accepted
    assert arbiter.safety_latched


def test_selecting_same_source_is_idempotent(arbiter):
    activate(arbiter, ROW_NAV)
    accepted, _ = arbiter.select_source(ROW_NAV, 1.0)
    assert accepted
    assert arbiter.active_source == ROW_NAV


@pytest.mark.parametrize('twist', [
    (float('nan'), 0.0, 0.0),
    (0.0, float('inf'), 0.0),
    (0.0, 0.0, float('-inf')),
])
def test_rejects_non_finite_command(arbiter, twist):
    activate(arbiter, GLOBAL_AISLE)
    arbiter.submit(GLOBAL_AISLE, (0.2, 0.0, 0.0), 1.0)
    accepted, reason = arbiter.submit(GLOBAL_AISLE, twist, 1.1)
    assert not accepted
    assert 'non-finite' in reason
    assert arbiter.rejected_commands == 1
    command, _ = arbiter.tick(1.2, (0.2, 0.0, 0.0))
    assert command == ZERO


def test_same_source_axis_switch_requires_zero_feedback(arbiter):
    activate(arbiter, GLOBAL_AISLE)
    accepted, _ = arbiter.submit(GLOBAL_AISLE, (0.2, 0.0, 0.0), 1.0)
    assert accepted
    assert arbiter.active_axis == 0

    accepted, reason = arbiter.submit(GLOBAL_AISLE, (0.0, 0.2, 0.0), 1.1)
    assert not accepted
    assert 'axis switch' in reason
    assert arbiter.pending_axis == 1

    command, _ = arbiter.tick(1.2, (0.2, 0.0, 0.0))
    assert command == ZERO
    assert arbiter.pending_axis == 1
    arbiter.tick(1.3, ZERO)
    command, _ = arbiter.tick(1.4, ZERO)
    assert command == ZERO
    assert arbiter.pending_axis is None
    assert arbiter.active_axis == 1

    accepted, _ = arbiter.submit(GLOBAL_AISLE, (0.0, 0.2, 0.0), 1.5)
    assert accepted
    command, _ = arbiter.tick(1.6, (0.0, 0.2, 0.0))
    assert command == (0.0, 0.2, 0.0)


def test_axis_switch_timeout_latches_safety_stop():
    arbiter = MotionArbiter(command_timeout=0.25, switch_zero_cycles=2,
                            switch_timeout=1.0)
    activate(arbiter, GLOBAL_AISLE)
    arbiter.submit(GLOBAL_AISLE, (0.2, 0.0, 0.0), 1.0)
    arbiter.submit(GLOBAL_AISLE, (0.0, 0.2, 0.0), 1.1)
    command, reason = arbiter.tick(2.2, (0.2, 0.0, 0.0))
    assert command == ZERO
    assert arbiter.safety_latched
    assert 'axis switch timeout' in reason
    assert arbiter.pending_axis is None


def test_source_switch_timeout_latches_safety_stop():
    arbiter = MotionArbiter(command_timeout=0.25, switch_zero_cycles=2,
                            switch_timeout=1.0)
    activate(arbiter, ROW_NAV)
    arbiter.select_source(GLOBAL_AISLE, 1.1)
    command, reason = arbiter.tick(2.2, (0.2, 0.0, 0.0))
    assert command == ZERO
    assert arbiter.safety_latched
    assert 'source switch timeout' in reason
    accepted, _ = arbiter.submit(GLOBAL_AISLE, (0.2, 0.0, 0.0), 2.3)
    assert not accepted


@pytest.mark.parametrize('timeout', [0.0, -1.0, float('nan'),
                                     float('inf')])
def test_invalid_switch_timeout_rejected(timeout):
    with pytest.raises(ValueError):
        MotionArbiter(switch_timeout=timeout)


def test_manual_preempts_autonomous_with_zero_handshake(arbiter):
    activate(arbiter, GLOBAL_AISLE)
    accepted, _ = arbiter.submit(GLOBAL_AISLE, (0.3, 0.0, 0.0), 1.0)
    assert accepted
    accepted, reason = arbiter.submit(MANUAL, (0.0, 0.2, 0.0), 1.1)
    assert not accepted
    assert 'manual' in reason
    assert arbiter.pending_source == MANUAL
    command, _ = arbiter.tick(1.2, (0.3, 0.0, 0.0))
    assert command == ZERO
    assert arbiter.active_source == GLOBAL_AISLE
    arbiter.tick(1.3, ZERO)
    command, _ = arbiter.tick(1.4, ZERO)
    assert command == ZERO
    assert arbiter.active_source == MANUAL
    accepted, _ = arbiter.submit(MANUAL, (0.0, 0.2, 0.0), 1.5)
    assert accepted
    command, _ = arbiter.tick(1.6, (0.0, 0.2, 0.0))
    assert command == (0.0, 0.2, 0.0)
