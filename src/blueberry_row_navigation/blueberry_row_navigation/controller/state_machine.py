"""Single-axis time-divisible navigation state machine and watchdogs."""

import math
from typing import List, Optional, Tuple

from blueberry_row_navigation.common.geometry import clamp
from blueberry_row_navigation.common.status import NavState, Reason
from blueberry_row_navigation.common.types import (
    ControlOutput, GoalCheckResult, RowObservation)
from blueberry_row_navigation.odom.odom import TempOdom

IDLE = NavState.IDLE
GOAL_CHECK = NavState.GOAL_CHECK
AXIS_SWITCH = NavState.AXIS_SWITCH
ALIGN_CENTERLINE = NavState.ALIGN_CENTERLINE
SHIFT_Y = NavState.SHIFT_Y
MOVE_X = NavState.MOVE_X
FINAL_YAW = NavState.FINAL_YAW
SETTLING = NavState.SETTLING
SAFETY_STOP = NavState.SAFETY_STOP

MOVING_STATES = (ALIGN_CENTERLINE, SHIFT_Y, MOVE_X, FINAL_YAW)
PERCEPTION_STATES = (ALIGN_CENTERLINE, SHIFT_Y, MOVE_X)

AXIS_LIMITS = {
    'X': ('vx_min', 'vx_max'),
    'Y': ('vy_min', 'vy_max'),
    'Z': ('wz_min', 'wz_max'),
}
PHASE_AXIS = {
    ALIGN_CENTERLINE: 'Z',
    SHIFT_Y: 'Y',
    MOVE_X: 'X',
    FINAL_YAW: 'Z',
}
CMD_KEY = {'X': 'x', 'Y': 'y', 'Z': 'z'}

PLANT_NORMAL = 'NORMAL'
PLANT_SINGLE_SIDE_NEAR = 'SINGLE_SIDE_NEAR'
PLANT_BOTH_SIDES_NEAR = 'BOTH_SIDES_NEAR'


class NavigationStateMachine:
    def __init__(self, params, odom: TempOdom):
        self.params = params
        self.odom = odom
        self.state = IDLE
        self.reason = ''
        self.phase_queue: List[str] = []
        self.pending_phase: Optional[str] = None
        self.active_axis: Optional[str] = None
        self.switch_axis: Optional[str] = None
        self.switch_direction = 1.0
        self.switch_start = 0.0
        self.switch_confirm = 0
        self.switch_trusted = False
        self.paused = False
        self.stall_start: Optional[float] = None
        self.settle_start = 0.0
        self.settle_stable = 0
        self.settle_corrections = 0
        self.command = {'x': 0.0, 'y': 0.0, 'z': 0.0}
        self.latest_observation: Optional[RowObservation] = None
        self.last_now = 0.0
        self.event = ''
        # Stop-command bookkeeping: pose at the moment the final zero command
        # is issued, used to report how far the robot actually coasts/slides
        # after that command.
        self.stop_pose: Optional[Tuple[float, float]] = None
        self.stop_errors = None
        self.stop_travel: Optional[float] = None
        self.stop_command_pending = False
        # LiDAR lateral feedback (SHIFT_Y): centreline offset latched at goal
        # acceptance and the latest fusion breakdown for telemetry.
        self.d_C0: Optional[float] = None
        self.y_fusion: Optional[dict] = None
        self.shift_y_fuse_entered = False
        # Bilateral frond proximity state with enter/exit hysteresis.
        self.plant_state = PLANT_NORMAL
        self.plant_pending_state = PLANT_NORMAL
        self.plant_pending_frames = 0

    def accept_goal(self, goal: GoalCheckResult, observation: Optional[RowObservation],
                    now: float) -> ControlOutput:
        params = self.params
        self.latest_observation = observation
        self.last_now = now
        self.event = ''
        self.reset_command()
        self.stall_start = None
        self.paused = False
        self.switch_confirm = 0
        self.settle_corrections = 0
        self.stop_pose = None
        self.stop_errors = None
        self.stop_travel = None
        self.stop_command_pending = False
        self.d_C0 = None
        self.y_fusion = None
        self.shift_y_fuse_entered = False
        if (observation is not None and observation.centerline_valid
                and math.isfinite(observation.d_C)):
            self.d_C0 = observation.d_C
        if (goal.zero_motion
                or (abs(goal.x) <= params.x_tol
                    and abs(goal.y) <= params.y_tol
                    and abs(goal.yaw) <= params.yaw_tol)):
            self.odom.deactivate()
            self.state = IDLE
            self.reason = Reason.ZERO_GOAL
            return self.output()

        self.odom.reset(goal.x, goal.y, goal.yaw)
        self.state = GOAL_CHECK
        self.reason = ''
        self.phase_queue = []
        translating = (abs(goal.x) > params.x_tol
                       or abs(goal.y) > params.y_tol)
        if translating:
            # A pure lateral command (|x| <= x_tol) has no travel along the
            # row, so centerline alignment (a Z-axis rotation) would only
            # rotate the chassis in place without contributing to the
            # requested motion.  Skip it so a pure strafe stays a pure
            # strafe; alignment is still required whenever there is a
            # forward/backward component that must follow the row.
            has_forward = abs(goal.x) > params.x_tol
            if (has_forward and observation is not None
                    and abs(observation.heading_error) > params.yaw_tol):
                self.phase_queue.append(ALIGN_CENTERLINE)
            self.phase_queue.append(SHIFT_Y)
            self.phase_queue.append(MOVE_X)
        if abs(self.odom.body_errors().eyaw) > params.yaw_tol:
            self.phase_queue.append(FINAL_YAW)
        self.active_axis = None
        self.advance(now)
        return self.output()

    def tick(self, now: float, dt: float, observation: Optional[RowObservation],
             velocity: Tuple[float, float, float], scan_ok: bool,
             vel_ok: bool, observation_ok: bool = True,
             vel_samples=None) -> ControlOutput:
        params = self.params
        self.latest_observation = observation
        self.last_now = now
        self.event = ''
        if not scan_ok:
            return self.stop(Reason.SCAN_TIMEOUT)
        if not vel_ok:
            return self.stop(Reason.VEL_TIMEOUT)
        if self.state in PERCEPTION_STATES and observation is not None \
                and not observation.percep_ok:
            return self.stop(observation.percep_code)

        if self.state in PERCEPTION_STATES and observation is None:
            return self.stop(Reason.PERCEPTION_UNAVAILABLE)

        # A perception message that exists but has stopped updating is just
        # as dangerous as a missing one: do not keep driving on stale errors.
        if not observation_ok and (
                self.state in MOVING_STATES or self.state == AXIS_SWITCH):
            return self.stop(Reason.PERCEPTION_UNAVAILABLE)

        self.update_plant_state(observation)

        # MOVE_X may pause because the forward corridor is blocked.  Decide
        # that before integrating, otherwise the previous tick's velocity is
        # still integrated for one extra cycle while a zero command is issued.
        if self.state == MOVE_X:
            self.paused = self.move_x_blocked(observation)

        if self.state == AXIS_SWITCH:
            self.switch_trusted = self.check_axis_switch(
                velocity, self.switch_axis, self.switch_direction)
            gate = self.switch_trusted
        elif self.state in MOVING_STATES or self.state == SETTLING:
            gate = not self.paused
        else:
            gate = False
        if vel_samples is None:
            self.odom.integrate(velocity, dt, gating_ok=gate)
        else:
            for sample_velocity, sample_dt in vel_samples:
                self.odom.integrate(
                    sample_velocity, sample_dt, gating_ok=gate)

        if self.state == SETTLING:
            return self.update_settling(now, velocity, dt)

        if self.state == IDLE or self.state == GOAL_CHECK:
            self.reset_command()
            return self.output()
        if self.state == SAFETY_STOP:
            self.reset_command()
            return self.output()

        if self.state == AXIS_SWITCH:
            actual = self.axis_velocity(velocity, self.switch_axis)
            if self.switch_trusted:
                self.switch_confirm += 1
                if self.switch_confirm >= params.axis_switch_confirm_frames:
                    self.event = (
                        f'AXIS_SWITCH_OK axis={self.switch_axis} '
                        f'next={self.pending_phase} '
                        f'elapsed={now - self.switch_start:.2f}s '
                        f'actual={actual:+.3f}')
                    if self.axis_target_reached(self.pending_phase, observation):
                        self.advance(now)
                        return self.output()
                    self.active_axis = self.switch_axis
                    self.state = self.pending_phase
                    self.paused = False
                else:
                    self.command_minimum(self.switch_axis, self.switch_direction)
                    return self.output()
            else:
                self.command_minimum(self.switch_axis, self.switch_direction)
                if now - self.switch_start > params.axis_switch_timeout:
                    self.event = (
                        f'AXIS_SWITCH_TIMEOUT axis={self.switch_axis} '
                        f'next={self.pending_phase} '
                        f'elapsed={now - self.switch_start:.2f}s '
                        f'actual={actual:+.3f} '
                        f'thresh={params.axis_switch_move_thresh:.3f}')
                    return self.stop(Reason.AXIS_SWITCH_TIMEOUT)
                return self.output()

        if self.check_stall(now, velocity):
            return self.stop(Reason.STALL)

        return self.control_active_phase(now, dt, observation, velocity)

    def control_active_phase(self, now: float, dt: float,
                             observation: Optional[RowObservation],
                             velocity: Tuple[float, float, float]) -> ControlOutput:
        params = self.params
        errors = self.odom.body_errors()
        speed_scale = observation.speed_scale if observation is not None else 1.0
        raw = 0.0
        allow_below_min = False
        axis = self.active_axis
        self.paused = False

        if self.state == ALIGN_CENTERLINE:
            error = observation.heading_error
            if abs(error) <= params.yaw_tol:
                self.advance(now)
                return self.output()
            raw = params.kp_yaw * error - params.kd_yaw * velocity[2]
            raw *= speed_scale
        elif self.state == SHIFT_Y:
            e_y, fusion_active, fusion_tele = self.shift_y_fused_error(
                errors, observation)
            self.y_fusion = fusion_tele
            if not self.shift_y_fuse_entered:
                self.shift_y_fuse_entered = True
                self.event = self.event or (
                    f'SHIFT_Y_FUSE enter d_C0='
                    f'{self._fmt_or_none(self.d_C0)} '
                    f'd_C={self._fmt_or_none(fusion_tele["d_C"])} '
                    f'e_lidar={self._fmt_or_none(fusion_tele["e_lidar"])} '
                    f'K_eff={fusion_tele["K_eff"]:.2f} '
                    f'active={fusion_active}')
            if abs(e_y) <= params.y_tol:
                self.event = self.event or (
                    f'SHIFT_Y_FUSE exit d_C='
                    f'{self._fmt_or_none(fusion_tele["d_C"])} '
                    f'e_odom={fusion_tele["ey_odom"]:+.4f} '
                    f'e_fused={fusion_tele["e_fused"]:+.4f} '
                    f'K_eff={fusion_tele["K_eff"]:.2f} '
                    f'active={fusion_active}')
                self.advance(now)
                return self.output()
            self.check_side_clearance(e_y, observation)
            if self.state == SAFETY_STOP:
                return self.output()
            raw = params.kp_y * e_y * speed_scale
        elif self.state == MOVE_X:
            if abs(errors.ex) <= params.x_tol:
                self.advance(now)
                return self.output()
            if (abs(observation.heading_error) > params.realign_yaw_thresh
                    and abs(errors.ex) > params.realign_min_remaining):
                self.phase_queue.insert(0, MOVE_X)
                self.phase_queue.insert(0, ALIGN_CENTERLINE)
                self.active_axis = None
                self.advance(now)
                return self.output()
            corridor_scale = self.forward_corridor_scale(errors.ex, observation)
            if corridor_scale <= 0.0:
                self.paused = True
                self.reset_command()
                return self.output()
            raw, allow_below_min = self.move_x_profile(
                errors.ex, speed_scale * corridor_scale)
            raw = self.apply_plant_speed_limit(raw)
        elif self.state == FINAL_YAW:
            if abs(errors.eyaw) <= params.yaw_tol:
                self.advance(now)
                return self.output()
            envelope = observation.envelope if observation is not None else None
            if envelope is not None and envelope.rot_min < envelope.rot_radius:
                return self.stop(Reason.ROTATION_DISC_BLOCKED)
            raw = params.kp_yaw * errors.eyaw - params.kd_yaw * velocity[2]

        self.set_axis_command(axis, raw, dt, allow_below_min=allow_below_min)
        return self.output()

    @staticmethod
    def _fmt_or_none(value):
        return 'none' if value is None else f'{value:+.4f}'

    def move_x_profile(self, error: float, scale: float):
        """
        X-axis command with a terminal braking envelope.

        ``v_brake`` is the fastest speed from which the robot can still come
        to rest at the edge of the ``x_tol`` band under a constant
        ``decel_x``.  The profile is the minimum of the cruise cap, the
        proportional term and this braking curve, so it falls continuously to
        zero near the target instead of stepping down from ``vx_min``.

        ``allow_below_min`` is reported when the profile is already below
        ``vx_min``: only then may the command drop under the minimum startup
        speed, which keeps the cruise region on the ``vx_min`` floor while
        letting the terminal phase approach zero smoothly.
        """
        params = self.params
        magnitude = abs(error)
        brake = math.sqrt(max(
            0.0, 2.0 * params.decel_x * (magnitude - params.x_tol)))
        profile = min(params.vx_max, params.kp_x * magnitude, brake)
        profile *= clamp(scale, 0.0, 1.0)
        return math.copysign(profile, error), profile < params.vx_min

    def shift_y_fused_error(self, errors, observation):
        """
        SHIFT_Y lateral error with optional LiDAR feedback (plan A).

        The goal contract stays relative to goal acceptance, so the LiDAR
        term must express the same relative quantity to avoid double counting
        the same displacement:

            d_C*    = d_C(t0) - goal_y
            e_lidar = d_C - d_C* = d_C - d_C(t0) + goal_y
            e_odom  = errors.ey
            e_fused = e_odom + clamp(K_C * (e_lidar - e_odom), -L_C, +L_C)

        The fusion is gated on bilateral, high-confidence, yaw-aligned
        perception; any gate failure or an excessive odom/LiDAR divergence
        falls back to the pure odometry error with K_eff = 0.

        Returns ``(e_fused, fusion_active, telemetry_dict)``.
        """
        params = self.params
        e_odom = errors.ey
        telemetry = {
            'd_C': None, 'd_C0': self.d_C0, 'ey_odom': e_odom,
            'e_lidar': None, 'e_fused': e_odom, 'K_eff': 0.0,
            'fusion_active': False, 'correction': 0.0}
        if (params.y_lidar_weight <= 0.0 or self.d_C0 is None
                or observation is None):
            return e_odom, False, telemetry
        d_C = observation.d_C
        telemetry['d_C'] = d_C
        gate = (
            observation.percep_ok
            and observation.centerline_valid
            and observation.left_valid
            and observation.right_valid
            and observation.confidence >= params.conf_slow_thresh
            and abs(observation.heading_error) <= params.yaw_tol
            and math.isfinite(d_C))
        if not gate:
            return e_odom, False, telemetry
        e_lidar = d_C - self.d_C0 + self.odom.goal_y
        telemetry['e_lidar'] = e_lidar
        divergence = abs(e_lidar - e_odom)
        if divergence > params.y_lidar_divergence_limit:
            telemetry['divergence'] = divergence
            return e_odom, False, telemetry
        k_eff = clamp(params.y_lidar_weight, 0.0, 1.0)
        correction = clamp(
            k_eff * (e_lidar - e_odom),
            -params.y_lidar_correction_limit,
            params.y_lidar_correction_limit)
        telemetry['K_eff'] = k_eff
        telemetry['correction'] = correction
        telemetry['fusion_active'] = True
        telemetry['e_fused'] = e_odom + correction
        return e_odom + correction, True, telemetry

    def update_settling(self, now: float,
                        velocity: Tuple[float, float, float],
                        dt: float) -> ControlOutput:
        """Wait for a real stop, then recheck the final pose before closing."""
        params = self.params
        if self.stop_command_pending:
            # Ramp the last active command to zero under the same rate limit
            # as every other command.  Stepping straight to zero when the
            # phase queue empties would be exactly the terminal speed jump
            # the braking envelope is meant to avoid.  The stop pose is
            # latched only once the zero command has actually been issued.
            step = params.acc_limit * dt
            for key in ('x', 'y', 'z'):
                value = self.command[key]
                if abs(value) > 1e-12:
                    self.command[key] = math.copysign(
                        max(abs(value) - step, 0.0), value)
            if any(abs(self.command[key]) > 1e-12
                   for key in ('x', 'y', 'z')):
                return self.output()
            self.stop_command_pending = False
            self.stop_pose = (self.odom.x, self.odom.y)
            self.stop_errors = self.odom.body_errors()
            self.stop_travel = None
            self.settle_start = now
            self.settle_stable = 0
            self.paused = False
            return self.output()
        self.reset_command()
        speed = max(abs(value) for value in velocity)
        if speed < params.settle_vel_thresh:
            self.settle_stable += 1
        else:
            self.settle_stable = 0
        elapsed = now - self.settle_start
        if (self.settle_stable < params.settle_frames
                and elapsed < params.settle_timeout):
            return self.output()

        errors = self.odom.body_errors()
        e_y, _, fusion_tele = self.shift_y_fused_error(
            errors, self.latest_observation)
        self.y_fusion = fusion_tele
        within = (abs(errors.ex) <= params.x_tol
                  and abs(e_y) <= params.y_tol
                  and abs(errors.eyaw) <= params.yaw_tol)
        if within or self.settle_corrections >= params.settle_max_corrections:
            # Distance actually travelled (from integrated feedback) between
            # the stop command and the confirmed rest.  This is the real
            # parking error to watch when tuning decel_x / acc_limit.
            if self.stop_pose is not None:
                self.stop_travel = math.hypot(
                    self.odom.x - self.stop_pose[0],
                    self.odom.y - self.stop_pose[1])
            else:
                self.stop_travel = 0.0
            final_errors = self.odom.body_errors()
            self.odom.deactivate()
            self.state = IDLE
            self.reason = Reason.GOAL_REACHED
            self.active_axis = None
            self.event = (
                f'GOAL_REACHED after settle elapsed={elapsed:.2f}s '
                f'corrections={self.settle_corrections} '
                f'stop_travel={self.stop_travel:.4f}m '
                f'ex={final_errors.ex:+.4f}')
            return self.output()

        candidates = (
            (abs(errors.ex) / params.x_tol, MOVE_X, errors.ex),
            (abs(e_y) / params.y_tol, SHIFT_Y, e_y),
            (abs(errors.eyaw) / params.yaw_tol, FINAL_YAW, errors.eyaw),
        )
        _, phase, error = max(candidates, key=lambda item: item[0])
        self.settle_corrections += 1
        self.phase_queue = []
        self.active_axis = None
        self.settle_stable = 0
        self.settle_start = now
        self.event = (f'SETTLE_CORRECT phase={phase} error={error:+.4f} '
                      f'count={self.settle_corrections}')
        self.begin_axis_switch(
            PHASE_AXIS[phase], math.copysign(1.0, error) or 1.0, phase, now)
        return self.output()

    def check_axis_switch(self, velocity: Tuple[float, float, float],
                          axis: Optional[str], direction: float) -> bool:
        if axis is None:
            return False
        actual = {'X': velocity[0], 'Y': velocity[1], 'Z': velocity[2]}[axis]
        return (actual * direction >= self.params.axis_switch_move_thresh)

    def axis_target_reached(self, phase: Optional[str],
                            observation: Optional[RowObservation]) -> bool:
        params = self.params
        errors = self.odom.body_errors()
        if phase == ALIGN_CENTERLINE:
            return (observation is not None
                    and abs(observation.heading_error) <= params.yaw_tol)
        if phase == SHIFT_Y:
            if self.latest_observation is not None:
                e_y, _, _ = self.shift_y_fused_error(
                    errors, self.latest_observation)
                return abs(e_y) <= params.y_tol
            return abs(errors.ey) <= params.y_tol
        if phase == MOVE_X:
            return abs(errors.ex) <= params.x_tol
        if phase == FINAL_YAW:
            return abs(errors.eyaw) <= params.yaw_tol
        return False

    def begin_axis_switch(self, axis: str, direction: float,
                          next_phase: str, now: float):
        self.state = AXIS_SWITCH
        self.pending_phase = next_phase
        self.switch_axis = axis
        self.switch_direction = direction
        self.switch_start = now
        self.switch_confirm = 0
        self.switch_trusted = False
        self.stall_start = None
        self.paused = False
        self.event = (f'AXIS_SWITCH_START axis={axis} '
                      f'dir={direction:+.0f} next={next_phase}')
        self.command_minimum(axis, direction)

    def advance(self, now: float):
        while self.phase_queue:
            phase = self.phase_queue.pop(0)
            if self.axis_target_reached(phase, self.latest_observation):
                continue
            axis = PHASE_AXIS[phase]
            errors = self.odom.body_errors()
            if phase == ALIGN_CENTERLINE:
                if self.latest_observation is None:
                    self.stop(Reason.PERCEPTION_UNAVAILABLE)
                    return
                direction = math.copysign(
                    1.0, self.latest_observation.heading_error)
            elif phase == SHIFT_Y:
                e_y = errors.ey
                if self.latest_observation is not None:
                    e_y, _, _ = self.shift_y_fused_error(
                        errors, self.latest_observation)
                direction = math.copysign(1.0, e_y)
            elif phase == MOVE_X:
                direction = math.copysign(1.0, errors.ex)
            else:
                direction = math.copysign(1.0, errors.eyaw)
            if direction == 0.0:
                direction = 1.0
            if axis != self.active_axis:
                self.begin_axis_switch(axis, direction, phase, now)
            else:
                self.state = phase
                self.pending_phase = phase
                self.paused = False
            return
        # Keep the last command: SETTLING ramps it down at acc_limit before
        # latching the stop pose, so the final approach stays rate-limited.
        self.state = SETTLING
        self.reason = ''
        self.settle_start = now
        self.settle_stable = 0
        self.active_axis = None
        self.paused = False
        self.stop_command_pending = True
        self.stop_pose = None
        self.stop_errors = None
        self.stop_travel = None

    def move_x_blocked(self, observation: Optional[RowObservation]) -> bool:
        """Return whether MOVE_X must pause because the forward corridor is closed."""
        if self.state != MOVE_X or observation is None:
            return False
        errors = self.odom.body_errors()
        if abs(errors.ex) <= self.params.x_tol:
            return False
        return self.forward_corridor_scale(errors.ex, observation) <= 0.0

    def check_side_clearance(self, error: float,
                             observation: Optional[RowObservation]):
        if not self.params.envelope_stop_enabled:
            return
        if observation is None or observation.envelope is None:
            return
        envelope = observation.envelope
        if error > 0.0 and envelope.left_clear < self.params.side_stop_dist:
            self.stop(Reason.SIDE_CLEARANCE_LEFT)
        if error < 0.0 and envelope.right_clear < self.params.side_stop_dist:
            self.stop(Reason.SIDE_CLEARANCE_RIGHT)

    def forward_corridor_scale(self, error: float,
                               observation: Optional[RowObservation]) -> float:
        params = self.params
        if observation is None or observation.envelope is None:
            return 1.0
        envelope = observation.envelope
        if error > 0.0:
            if not getattr(params, 'front_slow_enabled', True):
                return 1.0
            distance, stop, slow = (envelope.front, params.front_stop_dist,
                                    params.front_slow_dist)
            min_scale = (
                0.0 if params.envelope_stop_enabled
                else clamp(getattr(params, 'front_min_speed_ratio', 0.25),
                           0.0, 1.0))
        else:
            # Reverse slowdown remains part of the legacy envelope safety
            # behaviour; the default-on feature is forward-only.
            if not params.envelope_stop_enabled:
                return 1.0
            distance, stop, slow = (envelope.rear, params.rear_stop_dist,
                                    params.rear_slow_dist)
            min_scale = 0.0
        if distance <= stop:
            return min_scale
        if distance >= slow or slow <= stop:
            return 1.0
        return min_scale + (1.0 - min_scale) * (
            (distance - stop) / (slow - stop))

    def plant_proximity_state(self, observation: Optional[RowObservation]) -> str:
        """Raw (unfiltered) frond proximity classification for one frame."""
        params = self.params
        if observation is None or observation.envelope is None:
            return PLANT_NORMAL
        envelope = observation.envelope
        left_near = (math.isfinite(envelope.left_clear)
                     and envelope.left_clear < params.plant_left_near_thresh)
        right_near = (math.isfinite(envelope.right_clear)
                      and envelope.right_clear < params.plant_right_near_thresh)
        if left_near and right_near:
            return PLANT_BOTH_SIDES_NEAR
        if left_near or right_near:
            return PLANT_SINGLE_SIDE_NEAR
        return PLANT_NORMAL

    def update_plant_state(self, observation: Optional[RowObservation]):
        """Advance the frond state with enter/exit hysteresis."""
        params = self.params
        if not getattr(params, 'plant_slow_enabled', True):
            self.plant_state = PLANT_NORMAL
            self.plant_pending_state = PLANT_NORMAL
            self.plant_pending_frames = 0
            return
        raw = self.plant_proximity_state(observation)
        if raw == self.plant_state:
            self.plant_pending_frames = 0
            return
        threshold = (params.plant_exit_frames if raw == PLANT_NORMAL
                     else params.plant_enter_frames)
        if raw == self.plant_pending_state:
            self.plant_pending_frames += 1
        else:
            self.plant_pending_state = raw
            self.plant_pending_frames = 1
        if self.plant_pending_frames >= threshold:
            self.plant_state = raw
            self.plant_pending_frames = 0

    def apply_plant_speed_limit(self, vx_nom: float) -> float:
        """Cap the longitudinal command to the current frond-state speed."""
        params = self.params
        if not getattr(params, 'plant_slow_enabled', True):
            return vx_nom
        limit = {
            PLANT_NORMAL: params.plant_normal_speed,
            PLANT_SINGLE_SIDE_NEAR: params.plant_single_speed,
            PLANT_BOTH_SIDES_NEAR: params.plant_both_speed,
        }[self.plant_state]
        return math.copysign(min(abs(vx_nom), limit), vx_nom)

    def check_stall(self, now: float,
                    velocity: Tuple[float, float, float]) -> bool:
        params = self.params
        axis = self.active_axis
        if axis is None or self.paused:
            self.stall_start = None
            return False
        key = CMD_KEY[axis]
        actual = {'X': velocity[0], 'Y': velocity[1], 'Z': velocity[2]}[axis]
        if (abs(self.command[key]) >= params.stall_cmd_thresh
                and abs(actual) < params.stall_vel_thresh):
            if self.stall_start is None:
                self.stall_start = now
            return now - self.stall_start > params.stall_timeout
        self.stall_start = None
        return False

    def command_minimum(self, axis: str, direction: float):
        self.reset_command()
        key = CMD_KEY[axis]
        self.command[key] = direction * getattr(
            self.params, AXIS_LIMITS[axis][0])

    def set_axis_command(self, axis: str, raw: float, dt: float,
                         allow_below_min: bool = False):
        params = self.params
        minimum_name, maximum_name = AXIS_LIMITS[axis]
        minimum = getattr(params, minimum_name)
        maximum = getattr(params, maximum_name)
        target = clamp(raw, -maximum, maximum)
        if (not allow_below_min and abs(target) > 0.0
                and abs(target) < minimum):
            target = math.copysign(minimum, target)
        key = CMD_KEY[axis]
        previous = self.command[key]
        step = params.acc_limit * dt
        limited = clamp(target, previous - step, previous + step)
        # Apply the rate limit last: never force a minimum-speed jump that
        # would violate |dv| <= acc_limit * dt.  The minimum-speed floor is a
        # floor on the *target*, not on the instantaneous command.
        self.reset_command()
        self.command[key] = limited

    def reset_command(self):
        self.command['x'] = 0.0
        self.command['y'] = 0.0
        self.command['z'] = 0.0

    def stop(self, reason: str) -> ControlOutput:
        self.reset_command()
        self.odom.deactivate()
        self.state = SAFETY_STOP
        self.reason = reason
        self.stall_start = None
        self.stop_command_pending = False
        self.event = self.event or f'SAFETY_STOP reason={reason}'
        return self.output()

    @staticmethod
    def axis_velocity(velocity: Tuple[float, float, float],
                      axis: Optional[str]) -> float:
        if axis is None:
            return 0.0
        return {'X': velocity[0], 'Y': velocity[1], 'Z': velocity[2]}[axis]

    def telemetry(self) -> dict:
        telemetry = {
            'active_axis': self.active_axis,
            'pending_phase': self.pending_phase,
            'axis_switch_elapsed': (
                round(self.last_now - self.switch_start, 3)
                if self.state == AXIS_SWITCH else None),
            'axis_switch_confirm': self.switch_confirm,
            'axis_switch_trusted': self.switch_trusted,
            'settle_corrections': self.settle_corrections,
            'stop_command_pending': self.stop_command_pending,
            'stop_travel': self.stop_travel,
            'odom_active': self.odom.active,
            'plant_state': self.plant_state,
            'goal': {'x': self.odom.goal_x, 'y': self.odom.goal_y,
                     'yaw': self.odom.goal_yaw},
        }
        if self.y_fusion is not None:
            telemetry['y_fusion'] = self.y_fusion
        if self.stop_errors is not None:
            telemetry['stop_error'] = {
                'ex': self.stop_errors.ex,
                'ey': self.stop_errors.ey,
                'eyaw': self.stop_errors.eyaw,
            }
        if self.odom.active:
            errors = self.odom.body_errors()
            telemetry['errors'] = {'ex': errors.ex, 'ey': errors.ey,
                                   'eyaw': errors.eyaw}
        else:
            telemetry['errors'] = None
        return telemetry

    def output(self) -> ControlOutput:
        return ControlOutput(
            vx=self.command['x'], vy=self.command['y'], wz=self.command['z'],
            state=self.state, reason=self.reason, event=self.event,
            telemetry=self.telemetry())
