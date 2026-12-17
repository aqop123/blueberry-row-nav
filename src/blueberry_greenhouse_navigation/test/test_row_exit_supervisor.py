import pytest

from blueberry_greenhouse_navigation.row_adapter.row_exit_supervisor import (
    DEGRADED,
    FAILED,
    INVALID,
    NAV_FAILURE_REASONS,
    NAV_NORMAL_REASONS,
    RUNNING,
    STOPPING,
    SUCCEEDED,
    VALID,
    RowExitParams,
    RowExitSpec,
    RowExitSupervisor,
    effective_exit_margin,
    entry_validation_error,
)
from blueberry_row_navigation.common.status import Reason


def test_failure_reasons_derived_from_shared_reason_enum():
    expected = {reason.value for reason in Reason} - {
        'GOAL_REACHED', 'ZERO_GOAL', 'WAITING_SENSORS'}
    assert NAV_FAILURE_REASONS == expected
    assert NAV_NORMAL_REASONS == {
        'GOAL_REACHED', 'ZERO_GOAL', 'WAITING_SENSORS'}
    for normal in NAV_NORMAL_REASONS:
        assert normal not in NAV_FAILURE_REASONS


@pytest.mark.parametrize('kwargs', [
    {'exit_arrival_tol': 0.0},
    {'max_row_lateral': -1.0},
    {'stop_timeout': float('nan')},
    {'row_exit_margin': float('inf')},
    {'stop_confirm_frames': 0},
])
def test_row_exit_params_validation(kwargs):
    with pytest.raises(ValueError):
        RowExitParams(**kwargs).validate()


def test_supervisor_validates_params():
    spec = RowExitSpec(
        entry_point=(0.0, 0.0), exit_point=(20.0, 0.0),
        row_length=20.0, travel_heading=0.0, aisle_normal=(-1.0, 0.0))
    with pytest.raises(ValueError):
        RowExitSupervisor(spec, RowExitParams(stop_timeout=-1.0))


def test_effective_exit_margin_respects_aisle_geometry():
    # 1.8 m aisle: half width 0.9 - half length 0.35 - clearance 0.05 = 0.5.
    assert effective_exit_margin(0.6, 1.8, 0.35, 0.05) == pytest.approx(0.5)
    assert effective_exit_margin(0.6, 2.0, 0.35, 0.05) == pytest.approx(0.6)
    assert effective_exit_margin(0.6, 0.60, 0.35, 0.05) == pytest.approx(0.0)


def test_entry_validation_accepts_aligned_pose():
    assert entry_validation_error(
        (0.02, -0.03, 0.01), (0.0, 0.0), 0.0, 0.15, 0.1) == ''


def test_entry_validation_rejects_position_and_heading():
    message = entry_validation_error(
        (0.30, 0.0, 0.0), (0.0, 0.0), 0.0, 0.15, 0.1)
    assert 'm from the row entry' in message
    message = entry_validation_error(
        (0.0, 0.0, 0.50), (0.0, 0.0), 0.0, 0.15, 0.1)
    assert 'heading error' in message


ZERO = (0.0, 0.0, 0.0)


def make_supervisor(params=None):
    spec = RowExitSpec(
        entry_point=(0.0, 0.0),
        exit_point=(20.0, 0.0),
        row_length=20.0,
        travel_heading=0.0,
        aisle_normal=(-1.0, 0.0),
    )
    return RowExitSupervisor(spec, params or RowExitParams())


def test_rtk_capture_requests_zero_goal_once():
    supervisor = make_supervisor()
    output = supervisor.update(0.1, (19.96, 0.0, 0.0), VALID,
                               'MOVE_X', '', (0.2, 0.0, 0.0))
    assert output.request_zero_goal
    assert output.state == STOPPING
    assert output.remaining == pytest.approx(0.04)

    output = supervisor.update(0.1, (19.96, 0.0, 0.0), VALID,
                               'MOVE_X', '', (0.2, 0.0, 0.0))
    assert not output.request_zero_goal
    assert not output.finished

    supervisor.update(0.1, (19.96, 0.0, 0.0), VALID, 'MOVE_X', '', ZERO)
    output = supervisor.update(0.1, (19.96, 0.0, 0.0), VALID,
                               'MOVE_X', '', ZERO)
    assert output.finished and output.success
    assert output.state == SUCCEEDED


def test_capture_allowed_with_degraded_localization():
    supervisor = make_supervisor()
    output = supervisor.update(0.1, (19.97, 0.03, 0.0), DEGRADED,
                               'MOVE_X', '', (0.2, 0.0, 0.0))
    assert output.request_zero_goal
    assert output.state == STOPPING


def test_capture_not_triggered_with_recovering_localization():
    supervisor = make_supervisor()
    output = supervisor.update(0.1, (19.97, 0.0, 0.0), 2,
                               'MOVE_X', '', (0.2, 0.0, 0.0))
    assert not output.request_zero_goal
    assert output.state == RUNNING


def test_overshoot_red_line_emergency():
    supervisor = make_supervisor()
    output = supervisor.update(0.1, (20.45, 0.0, 0.0), VALID,
                               'MOVE_X', '', (0.2, 0.0, 0.0))
    assert output.emergency
    assert output.request_zero_goal
    assert output.finished and not output.success
    assert output.state == FAILED
    assert 'overshoot' in output.message


def test_overshoot_ignored_without_rtk():
    supervisor = make_supervisor()
    output = supervisor.update(0.1, (20.45, 0.0, 0.0), INVALID,
                               'MOVE_X', '', (0.2, 0.0, 0.0))
    assert not output.emergency
    assert output.state == RUNNING


def test_row_navigation_goal_reached_without_rtk_is_success():
    supervisor = make_supervisor()
    output = supervisor.update(0.1, (19.0, 0.0, 0.0), INVALID,
                               'IDLE', 'GOAL_REACHED', ZERO)
    assert output.finished and output.success


def test_premature_goal_reached_fails_with_valid_rtk():
    supervisor = make_supervisor()
    output = supervisor.update(0.1, (18.0, 0.0, 0.0), VALID,
                               'IDLE', 'GOAL_REACHED', ZERO)
    assert output.finished and not output.success
    assert output.request_zero_goal
    assert 'before the mapped exit' in output.message


def test_goal_reached_at_exit_succeeds_with_valid_rtk():
    supervisor = make_supervisor()
    output = supervisor.update(0.1, (19.98, 0.0, 0.0), VALID,
                               'IDLE', 'GOAL_REACHED', ZERO)
    assert not output.finished and output.state == STOPPING
    output = supervisor.update(0.1, (19.98, 0.0, 0.0), VALID,
                               'IDLE', 'GOAL_REACHED', ZERO)
    assert output.finished and output.success


def test_row_navigation_safety_stop_fails():
    supervisor = make_supervisor()
    output = supervisor.update(0.1, (10.0, 0.0, 0.0), VALID,
                               'SAFETY_STOP', 'STALL', ZERO)
    assert output.finished and not output.success
    assert output.request_zero_goal


@pytest.mark.parametrize('reason', [
    'PERCEPTION_UNAVAILABLE',
    'GOAL_LIMIT_EXCEEDED',
    'SCAN_TIMEOUT',
    'STALL',
])
def test_row_navigation_failure_reasons(reason):
    supervisor = make_supervisor()
    output = supervisor.update(0.1, (10.0, 0.0, 0.0), VALID,
                               'IDLE', reason, ZERO)
    assert output.finished and not output.success
    assert reason in output.message


def test_row_lateral_error_fails():
    supervisor = make_supervisor()
    output = supervisor.update(0.1, (10.0, 0.5, 0.0), VALID,
                               'MOVE_X', '', (0.2, 0.0, 0.0))
    assert output.finished and not output.success
    assert 'lateral' in output.message


def test_stop_timeout_fails():
    supervisor = make_supervisor()
    supervisor.update(0.1, (19.96, 0.0, 0.0), VALID,
                      'MOVE_X', '', (0.2, 0.0, 0.0))
    output = None
    for _ in range(40):
        output = supervisor.update(0.1, (19.96, 0.0, 0.0), VALID,
                                   'MOVE_X', '', (0.2, 0.0, 0.0))
    assert output.finished and not output.success
    assert 'timeout' in output.message


def test_progress_reports_travel():
    supervisor = make_supervisor()
    output = supervisor.update(0.1, (10.0, 0.0, 0.0), VALID,
                               'MOVE_X', '', (0.2, 0.0, 0.0))
    assert output.progress == pytest.approx(0.5)
    assert output.remaining == pytest.approx(10.0)
