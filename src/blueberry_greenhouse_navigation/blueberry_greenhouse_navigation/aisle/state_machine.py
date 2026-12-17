"""Single-axis aisle segment follower state machine.

The state machine is deliberately free of ROS types so it can be unit tested
without a running graph.  The node feeds it the latest global pose, measured
base velocity and localization health, and publishes the returned twist.
"""

import math
from dataclasses import dataclass

from blueberry_greenhouse_navigation.common.constants import (
    DEGRADED,
    INVALID,
    RECOVERING,
    VALID,
)
from blueberry_greenhouse_navigation.common.geometry import clamp, wrap_to_pi

IDLE = 'IDLE'
CHECK_LOCALIZATION = 'CHECK_LOCALIZATION'
AXIS_SWITCH_Z = 'AXIS_SWITCH_Z'
ALIGN = 'ALIGN'
AXIS_SWITCH_X = 'AXIS_SWITCH_X'
MOVE_X = 'MOVE_X'
AXIS_SWITCH_Y = 'AXIS_SWITCH_Y'
CORRECT_Y = 'CORRECT_Y'
SETTLING = 'SETTLING'
GOAL_CHECK = 'GOAL_CHECK'
SUCCEEDED = 'SUCCEEDED'
FAILED = 'FAILED'

MODE_IDLE = 0
MODE_ALIGN = 1
MODE_MOVE = 2
MODE_CORRECT = 3
MODE_SETTLE = 4
MODE_SAFETY_STOP = 5


@dataclass
class AisleParams:
    vx_max: float = 0.35
    vy_max: float = 0.20
    wz_max: float = 0.40
    vx_min: float = 0.06
    vy_min: float = 0.04
    wz_min: float = 0.03
    acc_limit: float = 0.5
    decel_x: float = 0.30
    kp_yaw: float = 1.5
    kd_yaw: float = 0.25
    kp_x: float = 1.0
    kp_y: float = 1.2
    position_tolerance: float = 0.05
    lateral_tolerance: float = 0.10
    yaw_tolerance: float = 0.02
    realign_yaw_thresh: float = 0.08
    axis_switch_move_thresh: float = 0.02
    axis_switch_confirm_frames: int = 2
    axis_switch_timeout: float = 5.0
    align_confirm_frames: int = 3
    stop_velocity_threshold: float = 0.01
    stop_confirm_frames: int = 2
    stop_timeout: float = 3.0
    max_lateral_corrections: int = 3
    max_goal_retries: int = 5
    max_overshoot_tolerance: float = 0.30
    degraded_speed_scale: float = 0.50

    def validate(self):
        positive = (
            'vx_max', 'vy_max', 'wz_max', 'acc_limit', 'decel_x',
            'position_tolerance', 'lateral_tolerance', 'yaw_tolerance',
            'realign_yaw_thresh', 'axis_switch_timeout',
            'stop_timeout', 'degraded_speed_scale',
        )
        nonnegative = (
            'vx_min', 'vy_min', 'wz_min', 'kp_yaw', 'kd_yaw', 'kp_x',
            'kp_y', 'axis_switch_move_thresh', 'stop_velocity_threshold',
            'max_overshoot_tolerance',
        )
        positive_int = (
            'axis_switch_confirm_frames', 'align_confirm_frames',
            'stop_confirm_frames',
        )
        nonnegative_int = ('max_lateral_corrections', 'max_goal_retries')
        for name in positive:
            value = float(getattr(self, name))
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(
                    f'AisleParams.{name} must be finite and > 0 '
                    f'(got {value!r})')
        for name in nonnegative:
            value = float(getattr(self, name))
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(
                    f'AisleParams.{name} must be finite and >= 0 '
                    f'(got {value!r})')
        for name in positive_int:
            if int(getattr(self, name)) < 1:
                raise ValueError(
                    f'AisleParams.{name} must be >= 1 '
                    f'(got {getattr(self, name)!r})')
        for name in nonnegative_int:
            if int(getattr(self, name)) < 0:
                raise ValueError(
                    f'AisleParams.{name} must be >= 0 '
                    f'(got {getattr(self, name)!r})')
        if self.vx_min > self.vx_max:
            raise ValueError('AisleParams.vx_min must be <= vx_max')
        if self.vy_min > self.vy_max:
            raise ValueError('AisleParams.vy_min must be <= vy_max')
        if self.wz_min > self.wz_max:
            raise ValueError('AisleParams.wz_min must be <= wz_max')
        if self.degraded_speed_scale > 1.0:
            raise ValueError(
                'AisleParams.degraded_speed_scale must be in (0, 1]')
        return self


@dataclass
class SegmentSpec:
    segment_id: str
    start_x: float
    start_y: float
    goal_x: float
    goal_y: float
    target_heading: float
    expected_length: float


@dataclass
class ControlOutput:
    vx: float
    vy: float
    wz: float
    mode: int
    state: str
    message: str = ''
    finished: bool = False
    success: bool = False
    progress: float = 0.0
    e_rem: float = 0.0
    e_y: float = 0.0
    e_psi: float = 0.0


class AisleStateMachine:
    """Implements the state chart of design document section 8.2."""

    def __init__(self, params: AisleParams = None):
        self.params = (params or AisleParams()).validate()
        self.state = IDLE
        self.segment = None
        self.align_only = False
        self.message = ''
        self.command = (0.0, 0.0, 0.0)
        self._theta_path = 0.0
        self._length = 0.0
        self._handlers = {
            CHECK_LOCALIZATION: self._check_localization,
            AXIS_SWITCH_Z: self._axis_switch,
            AXIS_SWITCH_X: self._axis_switch,
            AXIS_SWITCH_Y: self._axis_switch,
            ALIGN: self._align,
            MOVE_X: self._move_x,
            CORRECT_Y: self._correct_y,
            SETTLING: self._stopping,
            GOAL_CHECK: self._goal_check,
        }
        self._reset_task()

    # ------------------------------------------------------------------ setup
    def start(self, segment: SegmentSpec, align_only: bool = False):
        self.segment = segment
        self.align_only = bool(align_only)
        if align_only:
            theta = float(segment.target_heading)
        else:
            theta = math.atan2(segment.goal_y - segment.start_y,
                               segment.goal_x - segment.start_x)
            if not math.isfinite(theta):
                theta = float(segment.target_heading)
        self._theta_path = theta
        self._length = math.hypot(segment.goal_x - segment.start_x,
                                  segment.goal_y - segment.start_y)
        self._reset_task()
        self.state = CHECK_LOCALIZATION
        self.message = 'checking localization'
        return self.output(0.0, 0.0, 0.0)

    def _reset_task(self):
        self.command = (0.0, 0.0, 0.0)
        self._state_time = 0.0
        self._align_frames = 0
        self._confirm_frames = 0
        self._stop_frames = 0
        self._stop_then = 'goal_check'
        self._align_then = 'move_x'
        self._switch_axis = None
        self._switch_target = None
        self._switch_sign = 1.0
        self._corrections = 0
        self._goal_retries = 0
        self.progress = 0.0
        self.e_rem = self._length
        self.e_y = 0.0
        self.e_psi = 0.0
        self.finished = False
        self.success = False

    # ------------------------------------------------------------------ cycle
    def update(self, dt: float, pose, feedback, loc_state: int,
               heading_initialized: bool):
        if self.state in (IDLE, SUCCEEDED, FAILED):
            return self.output(0.0, 0.0, 0.0)

        self._state_time += dt
        self._compute_errors(pose)

        if self.state != CHECK_LOCALIZATION:
            if int(loc_state) >= RECOVERING or not heading_initialized:
                return self.fail(
                    'localization unavailable during aisle navigation')

        return self._handlers[self.state](
            dt, pose, feedback, loc_state, heading_initialized)

    def _compute_errors(self, pose):
        x, y, psi = pose
        dx = x - self.segment.start_x
        dy = y - self.segment.start_y
        cos_t = math.cos(self._theta_path)
        sin_t = math.sin(self._theta_path)
        s = dx * cos_t + dy * sin_t
        self.progress = clamp(s / self._length, 0.0, 1.0) \
            if self._length > 1e-9 else 1.0
        self.e_rem = self._length - s
        self.e_y = -dx * sin_t + dy * cos_t
        self.e_psi = wrap_to_pi(self._theta_path - psi)

    # ---------------------------------------------------------------- states
    def _check_localization(self, dt, pose, feedback, loc_state, heading):
        if int(loc_state) >= RECOVERING:
            return self.fail('localization is not VALID/DEGRADED')
        if not heading:
            return self.fail('single-antenna heading is not initialized')
        self.message = 'aligning heading'
        return self._begin_axis_switch('Z', 'ALIGN', self._sign(self.e_psi))

    def _axis_switch(self, dt, pose, feedback, loc_state, heading):
        p = self.params
        if self._state_time > p.axis_switch_timeout:
            return self.fail(
                f'axis switch {self._switch_axis} timed out')
        command = [0.0, 0.0, 0.0]
        index = {'X': 0, 'Y': 1, 'Z': 2}[self._switch_axis]
        min_speed = {'X': p.vx_min, 'Y': p.vy_min,
                     'Z': p.wz_min}[self._switch_axis]
        command[index] = self._switch_sign * max(0.0, min_speed)
        measured = float(feedback[index])
        if (self._switch_sign * measured > p.axis_switch_move_thresh):
            self._confirm_frames += 1
        else:
            self._confirm_frames = 0
        if self._confirm_frames >= p.axis_switch_confirm_frames:
            return self._enter_target_state()
        self.command = tuple(command)
        return self.output(command[0], command[1], command[2])

    def _enter_target_state(self):
        self._confirm_frames = 0
        self._state_time = 0.0
        self.state = self._switch_target
        if self.state == ALIGN:
            self._align_frames = 0
            self.message = 'rotating in place'
        elif self.state == CORRECT_Y:
            self._corrections += 1
            self.message = 'correcting lateral error'
        elif self.state == MOVE_X:
            self.message = 'driving along aisle'
        return self.output(0.0, 0.0, 0.0)

    def _begin_axis_switch(self, axis, target, sign):
        self.state = f'AXIS_SWITCH_{axis}'
        self._switch_axis = axis
        self._switch_target = target
        self._switch_sign = 1.0 if sign >= 0.0 else -1.0
        self._confirm_frames = 0
        self._state_time = 0.0
        return self.output(0.0, 0.0, 0.0)

    def _speed_scale(self, loc_state):
        if int(loc_state) == DEGRADED:
            return clamp(self.params.degraded_speed_scale, 0.05, 1.0)
        return 1.0

    def _align(self, dt, pose, feedback, loc_state, heading):
        p = self.params
        if abs(self.e_psi) <= p.yaw_tolerance:
            self.command = (0.0, 0.0, 0.0)
            if all(abs(float(value)) <= p.stop_velocity_threshold
                   for value in feedback):
                self._align_frames += 1
            else:
                self._align_frames = 0
            if self._align_frames >= p.align_confirm_frames:
                self._align_frames = 0
                if self.align_only:
                    return self._begin_stopping(
                        'goal_check', dt, pose, feedback, loc_state, heading)
                if self._align_then == 'finish':
                    return self._begin_stopping(
                        'goal_check', dt, pose, feedback, loc_state, heading)
                return self._begin_axis_switch('X', 'MOVE_X', 1.0)
            return self.output(0.0, 0.0, 0.0)

        self._align_frames = 0
        scale = self._speed_scale(loc_state)
        wz = p.kp_yaw * self.e_psi - p.kd_yaw * float(feedback[2])
        wz = clamp(wz, -p.wz_max * scale, p.wz_max * scale)
        min_wz = p.wz_min * scale
        if abs(wz) < min_wz:
            wz = self._sign(self.e_psi) * min_wz
        self.command = (0.0, 0.0, wz)
        return self.output(0.0, 0.0, wz)

    def _move_x(self, dt, pose, feedback, loc_state, heading):
        p = self.params
        remaining = self.e_rem
        if remaining <= p.position_tolerance:
            return self._begin_stopping(
                'goal_check', dt, pose, feedback, loc_state, heading)
        if abs(self.e_y) > p.lateral_tolerance:
            if self._corrections >= p.max_lateral_corrections:
                return self.fail('too many lateral corrections')
            self.message = 'lateral error exceeded; stopping to correct'
            return self._begin_stopping(
                'correct_y', dt, pose, feedback, loc_state, heading)
        if abs(self.e_psi) > p.realign_yaw_thresh:
            self.message = 'heading error exceeded; stopping to realign'
            self._align_then = 'move_x'
            return self._begin_stopping(
                'align', dt, pose, feedback, loc_state, heading)

        scale = self._speed_scale(loc_state)
        vx_max = p.vx_max * scale
        vx_min = p.vx_min * scale
        target = min(vx_max, p.kp_x * max(remaining, 0.0),
                     math.sqrt(2.0 * p.decel_x
                               * max(remaining - p.position_tolerance, 0.0)))
        brake_distance = (vx_max ** 2) / (2.0 * p.decel_x)
        if remaining > brake_distance:
            target = max(target, vx_min)
        target = max(target, 0.0)
        target = self._limit_change(self.command[0], target, dt)
        self.command = (target, 0.0, 0.0)
        self.message = 'driving along aisle'
        return self.output(target, 0.0, 0.0)

    def _correct_y(self, dt, pose, feedback, loc_state, heading):
        p = self.params
        if abs(self.e_y) <= p.lateral_tolerance * 0.5:
            self.message = 'lateral error corrected; realigning heading'
            self._align_then = 'move_x'
            return self._begin_stopping(
                'align', dt, pose, feedback, loc_state, heading)
        scale = self._speed_scale(loc_state)
        vy = clamp(-p.kp_y * self.e_y, -p.vy_max * scale,
                   p.vy_max * scale)
        min_vy = p.vy_min * scale
        if abs(vy) < min_vy:
            vy = -self._sign(self.e_y) * min_vy
        vy = self._limit_change(self.command[1], vy, dt)
        self.command = (0.0, vy, 0.0)
        return self.output(0.0, vy, 0.0)

    def _begin_stopping(self, then_state, dt, pose=None, feedback=None,
                        loc_state=VALID, heading=True):
        self.state = SETTLING
        self._stop_then = then_state
        self._stop_frames = 0
        self._state_time = 0.0
        if feedback is None:
            feedback = (0.0, 0.0, 0.0)
        return self._stopping(dt, pose, feedback, loc_state, heading)

    def _stopping(self, dt, pose, feedback, loc_state, heading):
        p = self.params
        if self._state_time > p.stop_timeout:
            return self.fail('stop timeout')
        vx, vy, wz = self.command
        delta = p.acc_limit * max(dt, 1e-3)
        vx = _approach_zero(vx, delta)
        vy = _approach_zero(vy, delta)
        wz = _approach_zero(wz, delta)
        self.command = (vx, vy, wz)
        command_zero = all(
            abs(value) <= p.stop_velocity_threshold
            for value in self.command)
        feedback_zero = all(
            abs(float(value)) <= p.stop_velocity_threshold
            for value in feedback)
        if command_zero and feedback_zero:
            self._stop_frames += 1
        else:
            self._stop_frames = 0
        if self._stop_frames >= p.stop_confirm_frames:
            return self._finish_stopping()
        return self.output(vx, vy, wz)

    def _finish_stopping(self):
        self._stop_frames = 0
        self._state_time = 0.0
        target = self._stop_then
        if target == 'goal_check':
            self.state = GOAL_CHECK
            return self.output(0.0, 0.0, 0.0)
        if target == 'correct_y':
            return self._begin_axis_switch('Y', 'CORRECT_Y',
                                           -self._sign(self.e_y))
        if target == 'align':
            return self._begin_axis_switch('Z', 'ALIGN',
                                           self._sign(self.e_psi))
        if target == 'move_x':
            return self._begin_axis_switch('X', 'MOVE_X', 1.0)
        return self.fail(f'unknown stop target {target!r}')

    def _goal_check(self, dt, pose, feedback, loc_state, heading):
        p = self.params
        if self.align_only:
            if abs(self.e_psi) <= p.yaw_tolerance:
                return self._succeed('heading aligned')
            self._goal_retries += 1
            if self._goal_retries > p.max_goal_retries:
                return self.fail('failed to align heading in place')
            self._align_then = 'finish'
            return self._begin_axis_switch('Z', 'ALIGN',
                                           self._sign(self.e_psi))

        if self.e_rem < -p.max_overshoot_tolerance:
            return self.fail(
                f'overshot segment goal by {-self.e_rem:.2f} m')
        # Reverse travel is forbidden, so a small overshoot is accepted as
        # arrival instead of trying to drive backwards.
        within = (self.e_rem <= p.position_tolerance * 1.5
                  and abs(self.e_y) <= p.lateral_tolerance * 1.5
                  and abs(self.e_psi) <= p.yaw_tolerance * 1.5)
        if within:
            return self._succeed('segment completed')

        self._goal_retries += 1
        if self._goal_retries > p.max_goal_retries:
            return self.fail('goal check failed after repeated retries')
        if abs(self.e_y) > p.lateral_tolerance:
            if self._corrections >= p.max_lateral_corrections:
                return self.fail('too many lateral corrections')
            return self._begin_axis_switch(
                'Y', 'CORRECT_Y', -self._sign(self.e_y))
        if abs(self.e_psi) > p.yaw_tolerance:
            self._align_then = 'move_x'
            return self._begin_axis_switch('Z', 'ALIGN',
                                           self._sign(self.e_psi))
        return self._begin_axis_switch('X', 'MOVE_X', 1.0)

    # ---------------------------------------------------------------- helpers
    def _limit_change(self, previous: float, target: float, dt: float):
        step = self.params.acc_limit * max(dt, 1e-3)
        if target > previous:
            return min(target, previous + step)
        return max(target, previous - step)

    def _sign(self, value: float) -> float:
        return 1.0 if value >= 0.0 else -1.0

    def fail(self, message):
        self.state = FAILED
        self.message = message
        self.command = (0.0, 0.0, 0.0)
        self.finished = True
        self.success = False
        return ControlOutput(0.0, 0.0, 0.0, MODE_SAFETY_STOP, FAILED,
                             message=message, finished=True, success=False,
                             progress=self.progress, e_rem=self.e_rem,
                             e_y=self.e_y, e_psi=self.e_psi)

    def _succeed(self, message):
        self.state = SUCCEEDED
        self.message = message
        self.command = (0.0, 0.0, 0.0)
        self.finished = True
        self.success = True
        return ControlOutput(0.0, 0.0, 0.0, MODE_SETTLE, SUCCEEDED,
                             message=message, finished=True, success=True,
                             progress=self.progress, e_rem=self.e_rem,
                             e_y=self.e_y, e_psi=self.e_psi)

    def mode(self) -> int:
        if self.state in (AXIS_SWITCH_Z, ALIGN):
            return MODE_ALIGN
        if self.state in (AXIS_SWITCH_X, MOVE_X):
            return MODE_MOVE
        if self.state in (AXIS_SWITCH_Y, CORRECT_Y):
            return MODE_CORRECT
        if self.state in (SETTLING, GOAL_CHECK):
            return MODE_SETTLE
        if self.state == FAILED:
            return MODE_SAFETY_STOP
        return MODE_IDLE

    def output(self, vx, vy, wz):
        return ControlOutput(
            vx=float(vx), vy=float(vy), wz=float(wz), mode=self.mode(),
            state=self.state, message=self.message,
            finished=self.finished, success=self.success,
            progress=self.progress, e_rem=self.e_rem, e_y=self.e_y,
            e_psi=self.e_psi)


def _approach_zero(value: float, step: float) -> float:
    if value > 0.0:
        return max(0.0, value - step)
    if value < 0.0:
        return min(0.0, value + step)
    return 0.0
