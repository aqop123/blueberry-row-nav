"""Multi-dimensional single-antenna RTK health state machine."""

import math
from typing import Optional, Tuple

VALID = 0
DEGRADED = 1
RECOVERING = 2
INVALID = 3

NO_FIX = 0
SINGLE = 1
FLOAT = 2
FIXED = 3

STATE_NAMES = {
    VALID: 'VALID',
    DEGRADED: 'DEGRADED',
    RECOVERING: 'RECOVERING',
    INVALID: 'INVALID',
}


class LocalizationHealth:
    def __init__(self, max_pose_age: float = 0.30,
                 max_feedback_age: float = 0.30,
                 max_position_covariance: float = 0.05,
                 max_yaw_covariance: float = 0.01,
                 transient_hold_duration: float = 1.5,
                 recovery_stable_duration: float = 3.0,
                 require_rtk_fixed: bool = True):
        self.max_pose_age = float(max_pose_age)
        self.max_feedback_age = float(max_feedback_age)
        self.max_position_covariance = float(max_position_covariance)
        self.max_yaw_covariance = float(max_yaw_covariance)
        self.transient_hold_duration = float(transient_hold_duration)
        self.recovery_stable_duration = float(recovery_stable_duration)
        self.require_rtk_fixed = bool(require_rtk_fixed)
        self.state = INVALID
        self.message = 'WAITING_FOR_RTK'
        self.anomaly_start: Optional[float] = None
        self.recovery_start: Optional[float] = None

    def reset(self):
        self.state = INVALID
        self.message = 'WAITING_FOR_RTK'
        self.anomaly_start = None
        self.recovery_start = None

    def fix_type_ok(self, fix_type: int) -> bool:
        if self.require_rtk_fixed:
            return fix_type == FIXED
        return fix_type in (FIXED, FLOAT)

    def _fix_ok(self, fix_type: int) -> bool:
        return self.fix_type_ok(fix_type)

    def _anomaly_reason(self, now: float, rtk_age: float, fix_type: int,
                        pos_cov: float, yaw_cov: float,
                        jump_recent: bool) -> Optional[str]:
        if not self._fix_ok(fix_type):
            return 'RTK_FIX_TYPE'
        if not math.isfinite(rtk_age) or rtk_age > self.max_pose_age:
            return 'RTK_TIMEOUT'
        if jump_recent:
            return 'RTK_JUMP'
        if not math.isfinite(pos_cov) or pos_cov > self.max_position_covariance:
            return 'POSITION_COVARIANCE'
        if not math.isfinite(yaw_cov) or yaw_cov > self.max_yaw_covariance:
            return 'YAW_COVARIANCE'
        return None

    def update(self, now: float, rtk_age: float, feedback_age: float,
               fix_type: int, heading_initialized: bool, pos_cov: float,
               yaw_cov: float, jump_recent: bool = False
               ) -> Tuple[int, str]:
        if not math.isfinite(feedback_age) \
                or feedback_age > self.max_feedback_age:
            self.state = INVALID
            self.message = 'FEEDBACK_TIMEOUT'
            self.anomaly_start = None
            self.recovery_start = None
            return self.state, self.message

        if not heading_initialized:
            self.state = INVALID
            self.message = 'HEADING_NOT_INITIALIZED'
            self.anomaly_start = None
            self.recovery_start = None
            return self.state, self.message

        reason = self._anomaly_reason(
            now, rtk_age, fix_type, pos_cov, yaw_cov, jump_recent)
        if reason is None:
            self.anomaly_start = None
            if self.state == INVALID:
                self.state = RECOVERING
                self.recovery_start = now
                self.message = 'RECOVERING'
            elif self.state == RECOVERING:
                if (self.recovery_start is not None
                        and now - self.recovery_start
                        >= self.recovery_stable_duration):
                    self.state = VALID
                    self.message = 'OK'
            else:
                self.state = VALID
                self.message = 'OK'
            return self.state, self.message

        self.recovery_start = None
        if self.state == INVALID:
            self.state = INVALID
            self.message = reason
            return self.state, self.message
        if self.state == RECOVERING:
            self.state = INVALID
            self.message = 'RTK_LOST_DURING_RECOVERY'
            return self.state, self.message

        if self.anomaly_start is None:
            self.anomaly_start = now
        elapsed = max(0.0, now - self.anomaly_start)
        if elapsed <= self.transient_hold_duration:
            self.state = DEGRADED
            self.message = 'TRANSIENT_HOLD:' + reason
        else:
            self.state = INVALID
            self.message = reason
        return self.state, self.message
