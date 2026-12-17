from blueberry_greenhouse_navigation.localization import health


def make_health(**overrides):
    params = dict(
        max_pose_age=0.3,
        max_feedback_age=0.3,
        max_position_covariance=0.05,
        max_yaw_covariance=0.01,
        transient_hold_duration=1.5,
        recovery_stable_duration=3.0,
        require_rtk_fixed=True,
    )
    params.update(overrides)
    return health.LocalizationHealth(**params)


def test_heading_not_initialized_is_invalid():
    state, message = make_health().update(
        0.0, 0.0, 0.0, health.FIXED, False, 0.001, 0.001)
    assert state == health.INVALID
    assert message == 'HEADING_NOT_INITIALIZED'


def test_feedback_timeout_is_invalid():
    state, message = make_health().update(
        0.0, 0.0, 1.0, health.FIXED, True, 0.001, 0.001)
    assert state == health.INVALID
    assert message == 'FEEDBACK_TIMEOUT'


def test_healthy_fix_goes_through_recovering_then_valid():
    h = make_health()
    state, _ = h.update(0.0, 0.0, 0.0, health.FIXED, True, 0.001, 0.001)
    assert state == health.RECOVERING
    state, _ = h.update(1.0, 0.0, 0.0, health.FIXED, True, 0.001, 0.001)
    assert state == health.RECOVERING
    state, _ = h.update(3.1, 0.0, 0.0, health.FIXED, True, 0.001, 0.001)
    assert state == health.VALID


def test_transient_loss_degrades_then_invalidates():
    h = make_health()
    h.state = health.VALID
    state, message = h.update(
        0.0, 0.1, 0.0, health.FIXED, True, 0.001, 0.001)
    assert state == health.VALID
    state, message = h.update(
        1.0, 1.0, 0.0, health.FIXED, True, 0.001, 0.001)
    assert state == health.DEGRADED
    assert message.startswith('TRANSIENT_HOLD')
    state, message = h.update(
        2.7, 1.0, 0.0, health.FIXED, True, 0.001, 0.001)
    assert state == health.INVALID
    assert message == 'RTK_TIMEOUT'


def test_float_is_rejected_when_fixed_required():
    h = make_health()
    h.state = health.VALID
    state, message = h.update(
        0.0, 0.0, 0.0, health.FLOAT, True, 0.001, 0.001)
    assert state == health.DEGRADED
    assert message.endswith('RTK_FIX_TYPE')


def test_float_allowed_when_not_required():
    h = make_health(require_rtk_fixed=False)
    state, _ = h.update(0.0, 0.0, 0.0, health.FLOAT, True, 0.001, 0.001)
    assert state == health.RECOVERING


def test_fix_type_ok_classification():
    fixed_required = make_health(require_rtk_fixed=True)
    assert fixed_required.fix_type_ok(health.FIXED)
    assert not fixed_required.fix_type_ok(health.FLOAT)
    assert not fixed_required.fix_type_ok(health.SINGLE)
    float_allowed = make_health(require_rtk_fixed=False)
    assert float_allowed.fix_type_ok(health.FIXED)
    assert float_allowed.fix_type_ok(health.FLOAT)
    assert not float_allowed.fix_type_ok(health.SINGLE)


def test_covariance_and_jump_are_degraded():
    h = make_health()
    h.state = health.VALID
    state, message = h.update(
        0.0, 0.0, 0.0, health.FIXED, True, 1.0, 0.001)
    assert state == health.DEGRADED
    assert message.endswith('POSITION_COVARIANCE')

    h = make_health()
    h.state = health.VALID
    state, message = h.update(
        0.0, 0.0, 0.0, health.FIXED, True, 0.001, 0.001, jump_recent=True)
    assert state == health.DEGRADED
    assert message.endswith('RTK_JUMP')
