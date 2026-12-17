"""RTK row-exit supervision for the legacy row_navigation stack.

The supervisor implements the two-layer termination strategy of design
document section 9.3:

* ``row_navigation`` receives ``L_map + row_exit_margin`` so odometry drift
  cannot stop the robot inside the row.
* RTK detects the crossing of the target aisle centreline and preempts with a
  zero goal.
* A hard overshoot red line trips the motion arbiter safety stop.

All times are monotonic seconds; the class is ROS free for unit testing.
"""

import math
from dataclasses import dataclass

from blueberry_row_navigation.common.status import Reason

from blueberry_greenhouse_navigation.common.constants import (
    DEGRADED,
    INVALID,
    NAV_IDLE,
    NAV_SAFETY_STOP,
    REASON_GOAL_REACHED,
    RECOVERING,
    VALID,
)
from blueberry_greenhouse_navigation.common.geometry import wrap_to_pi

RUNNING = 'RUNNING'
STOPPING = 'STOPPING'
SUCCEEDED = 'SUCCEEDED'
FAILED = 'FAILED'

NAV_NORMAL_REASONS = {
    Reason.GOAL_REACHED.value,
    Reason.ZERO_GOAL.value,
    Reason.WAITING_SENSORS.value,
}
NAV_FAILURE_REASONS = {
    reason.value for reason in Reason
} - NAV_NORMAL_REASONS


def effective_exit_margin(configured_margin: float, aisle_width: float,
                          robot_half_length: float,
                          wall_clearance: float) -> float:
    """Clamp row_exit_margin so the nose cannot cross the aisle edge."""
    geometric_limit = max(
        0.0,
        float(aisle_width) / 2.0 - float(robot_half_length)
        - float(wall_clearance))
    return min(max(0.0, float(configured_margin)), geometric_limit)


def entry_validation_error(pose, entry_point, target_heading,
                           position_tolerance, heading_tolerance) -> str:
    """Check that the robot is at a row entry and facing the row."""
    distance = math.hypot(pose[0] - entry_point[0],
                          pose[1] - entry_point[1])
    if distance > float(position_tolerance):
        return (
            f'robot is {distance:.2f} m from the row entry '
            f'(tol={float(position_tolerance):.2f} m)')
    delta = wrap_to_pi(float(target_heading) - float(pose[2]))
    if abs(delta) > float(heading_tolerance):
        return (
            f'heading error {delta:.3f} rad at row entry exceeds '
            f'{float(heading_tolerance):.3f} rad')
    return ''


@dataclass
class RowExitParams:
    row_exit_margin: float = 0.60
    exit_arrival_tol: float = 0.05
    aisle_capture_tol: float = 0.15
    max_exit_overshoot: float = 0.40
    max_row_lateral: float = 0.45
    stop_velocity_threshold: float = 0.01
    stop_confirm_frames: int = 2
    stop_timeout: float = 3.0

    def validate(self):
        positive = (
            'exit_arrival_tol', 'aisle_capture_tol', 'max_row_lateral',
            'stop_timeout',
        )
        nonnegative = (
            'row_exit_margin', 'max_exit_overshoot',
            'stop_velocity_threshold',
        )
        for name in positive:
            value = float(getattr(self, name))
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(
                    f'RowExitParams.{name} must be finite and > 0 '
                    f'(got {value!r})')
        for name in nonnegative:
            value = float(getattr(self, name))
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(
                    f'RowExitParams.{name} must be finite and >= 0 '
                    f'(got {value!r})')
        if int(self.stop_confirm_frames) < 1:
            raise ValueError(
                'RowExitParams.stop_confirm_frames must be >= 1')
        return self


@dataclass
class RowExitSpec:
    entry_point: tuple
    exit_point: tuple
    row_length: float
    travel_heading: float
    aisle_normal: tuple


@dataclass
class SupervisorOutput:
    state: str
    remaining: float
    progress: float
    request_zero_goal: bool = False
    finished: bool = False
    success: bool = False
    emergency: bool = False
    message: str = ''


class RowExitSupervisor:
    def __init__(self, spec: RowExitSpec, params: RowExitParams = None):
        self.spec = spec
        self.params = (params or RowExitParams()).validate()
        self.phase = RUNNING
        self.time = 0.0
        self.remaining = spec.row_length
        self.progress = 0.0
        self.message = ''
        self._stop_frames = 0
        self._zero_pending = False
        self._stop_success = True
        self._stop_start = None
        self._emergency = False

    # --------------------------------------------------------------- geometry
    def _compute(self, pose):
        x, y = pose[0], pose[1]
        ux = math.cos(self.spec.travel_heading)
        uy = math.sin(self.spec.travel_heading)
        s = (x - self.spec.entry_point[0]) * ux \
            + (y - self.spec.entry_point[1]) * uy
        self.remaining = self.spec.row_length - s
        self.progress = max(0.0, min(1.0, s / self.spec.row_length)) \
            if self.spec.row_length > 1e-9 else 1.0
        lateral_row = -(x - self.spec.entry_point[0]) * uy \
            + (y - self.spec.entry_point[1]) * ux
        aisle_lateral = (
            (x - self.spec.exit_point[0]) * self.spec.aisle_normal[0]
            + (y - self.spec.exit_point[1]) * self.spec.aisle_normal[1])
        overshoot = (x - self.spec.exit_point[0]) * ux \
            + (y - self.spec.exit_point[1]) * uy
        return lateral_row, aisle_lateral, overshoot

    # ----------------------------------------------------------------- update
    def update(self, dt: float, pose, loc_state: int, nav_state: str,
               nav_reason: str, feedback) -> SupervisorOutput:
        if self.phase in (SUCCEEDED, FAILED):
            return self._output()
        self.time += dt
        lateral_row, aisle_lateral, overshoot = self._compute(pose)
        rtk_ok = int(loc_state) <= DEGRADED
        nav_state = (nav_state or '').upper()
        nav_reason = (nav_reason or '').upper()

        if self.phase == RUNNING:
            self._check_running(pose, loc_state, rtk_ok, lateral_row,
                                aisle_lateral, overshoot, nav_state,
                                nav_reason)
        if self.phase == STOPPING:
            self._check_stopping(feedback)
        return self._output()

    def _check_running(self, pose, loc_state, rtk_ok, lateral_row,
                       aisle_lateral, overshoot, nav_state, nav_reason):
        p = self.params

        if rtk_ok and overshoot > p.max_exit_overshoot:
            self._emergency = True
            self._request_zero(success=False)
            self.phase = FAILED
            self.message = (
                f'overshoot {overshoot:.2f} m > {p.max_exit_overshoot:.2f} m')
            return

        if rtk_ok and abs(lateral_row) > p.max_row_lateral \
                and self.remaining > p.exit_arrival_tol:
            self._request_zero(success=False)
            self.phase = FAILED
            self.message = (
                f'row lateral {lateral_row:.2f} m > '
                f'{p.max_row_lateral:.2f} m')
            return

        if nav_state == NAV_SAFETY_STOP:
            self._request_zero(success=False)
            self.phase = FAILED
            self.message = f'row_navigation stopped: {nav_reason or "-"}'
            return

        if (self.remaining <= p.exit_arrival_tol
                and abs(aisle_lateral) <= p.aisle_capture_tol
                and rtk_ok):
            self._request_zero(success=True)
            self.phase = STOPPING
            self.message = (
                f'RTK captured exit: remaining={self.remaining:+.3f} m '
                f'aisle_lateral={aisle_lateral:+.3f} m')
            return

        if nav_state == NAV_IDLE and nav_reason in NAV_FAILURE_REASONS:
            self._request_zero(success=False)
            self.phase = FAILED
            self.message = f'row_navigation failure: {nav_reason}'
            return

        if nav_state == NAV_IDLE and nav_reason == REASON_GOAL_REACHED:
            if rtk_ok and self.remaining > p.exit_arrival_tol:
                self._request_zero(success=False)
                self.phase = FAILED
                self.message = (
                    f'row_navigation stopped {self.remaining:.2f} m before '
                    'the mapped exit')
            else:
                self.phase = SUCCEEDED
                self.message = 'row_navigation distance goal reached'

    def _check_stopping(self, feedback):
        p = self.params
        if all(abs(float(value)) <= p.stop_velocity_threshold
               for value in feedback):
            self._stop_frames += 1
        else:
            self._stop_frames = 0
        if self._stop_frames >= p.stop_confirm_frames:
            self.phase = SUCCEEDED if self._stop_success else FAILED
            return
        if self._stop_start is not None \
                and self.time - self._stop_start > p.stop_timeout:
            self.phase = FAILED
            self.message = 'timeout waiting for zero velocity after exit'

    def _request_zero(self, success):
        if self._stop_start is None:
            self._stop_start = self.time
            self._zero_pending = True
        self._stop_success = success

    # ---------------------------------------------------------------- cancel
    def cancel(self):
        self._request_zero(success=False)
        self.phase = STOPPING
        self.message = 'canceled'

    # ----------------------------------------------------------------- output
    def _output(self):
        pending = self._zero_pending
        self._zero_pending = False
        return SupervisorOutput(
            state=self.phase, remaining=self.remaining,
            progress=self.progress, request_zero_goal=pending,
            finished=self.phase in (SUCCEEDED, FAILED),
            success=self.phase == SUCCEEDED, emergency=self._emergency,
            message=self.message)
