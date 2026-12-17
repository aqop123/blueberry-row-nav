"""Eight-item full-envelope precheck applied before any motor is driven."""

import math
from typing import Optional

from geometry_msgs.msg import PoseStamped

from blueberry_row_navigation.common.geometry import compute_envelope
from blueberry_row_navigation.common.status import Reason
from blueberry_row_navigation.common.types import GoalCheckResult, RowObservation

from .envelope import forward_corridor_blocked, lateral_sweep_blocked


def quaternion_to_yaw(orientation) -> float:
    x, y, z, w = (orientation.x, orientation.y, orientation.z, orientation.w)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        raise ValueError('zero-norm quaternion')
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return math.atan2(2.0 * (w * z + x * y),
                      1.0 - 2.0 * (y * y + z * z))


class GoalCheck:
    def __init__(self, params):
        self.params = params

    def check(self, goal: PoseStamped, observation: Optional[RowObservation],
              now: float, scan_time: Optional[float],
              vel_time: Optional[float]) -> GoalCheckResult:
        params = self.params
        result = GoalCheckResult()

        # 1. frame_id and numeric validity
        if goal.header.frame_id.strip('/') != 'base_link':
            result.reason = Reason.INVALID_FRAME
            return result
        try:
            dx = goal.pose.position.x
            dy = goal.pose.position.y
            dpsi = quaternion_to_yaw(goal.pose.orientation)
        except (TypeError, ValueError):
            result.reason = Reason.INVALID_NUMBER
            return result
        if not all(math.isfinite(value) for value in (dx, dy, dpsi)):
            result.reason = Reason.INVALID_NUMBER
            return result

        # 2. zero-motion request: stay still, no automatic realignment
        translating = (abs(dx) > params.x_tol or abs(dy) > params.y_tol)
        rotating = abs(dpsi) > params.yaw_tol
        if not translating and not rotating:
            result.accepted = True
            result.zero_motion = True
            return result

        # 3. sensor freshness and perception availability
        if scan_time is None or vel_time is None:
            result.reason = Reason.SENSOR_MISSING
            return result
        if (now - scan_time > params.goal_scan_timeout
                or now - vel_time > params.goal_vel_timeout):
            result.reason = Reason.SENSOR_TIMEOUT
            return result
        if translating and (observation is None or not observation.percep_ok
                            or not observation.centerline_valid):
            result.reason = Reason.PERCEPTION_UNAVAILABLE
            return result

        # 4. single-trip limits
        if abs(dx) > params.max_goal_x or abs(dy) > params.max_goal_y:
            result.reason = Reason.GOAL_LIMIT_EXCEEDED
            return result

        # Points are projected on demand by the navigation node and are
        # fresher than the envelope serialized by the perception node.  Only
        # fall back to the serialized envelope when no points are available
        # (e.g. a directly reconstructed observation).
        points = observation.points if observation is not None else []
        if points:
            envelope = compute_envelope(points, params)
        else:
            envelope = observation.envelope if observation is not None else None

        # The controller always executes the pure-Y shift before the pure-X
        # travel.  The longitudinal legs must therefore be judged from the
        # pose reached after that shift: an obstacle straight ahead now may be
        # beside the robot once the lateral move has put it in the row.
        lateral = abs(dy) > params.y_tol
        longitudinal = abs(dx) > params.x_tol
        travel_offset = dy if lateral and longitudinal else 0.0
        if points and travel_offset != 0.0:
            travel_envelope = compute_envelope(
                points, params, y_offset=travel_offset)
        else:
            travel_envelope = envelope

        # 5. forward corridor, evaluated after the Y shift
        if params.envelope_stop_enabled and dx > params.x_tol:
            if (travel_envelope is not None
                    and travel_envelope.front <= params.goal_front_stop_dist):
                result.reason = Reason.FRONT_BLOCKED
                return result
            if forward_corridor_blocked(
                    points, params, dx, y_offset=travel_offset):
                result.reason = Reason.FRONT_CORRIDOR_BLOCKED
                return result

        # 6. reverse capability guard and corridor, evaluated after the Y shift
        if dx < -params.x_tol:
            if not params.has_rear_scan:
                result.reason = Reason.NO_REAR_SCAN
                return result
            if (params.envelope_stop_enabled and travel_envelope is not None
                    and travel_envelope.rear <= params.goal_rear_stop_dist):
                result.reason = Reason.REAR_BLOCKED
                return result

        # 7. full lateral swept rectangle at the current pose
        if (params.envelope_stop_enabled and lateral
                and lateral_sweep_blocked(points, params, dy)):
            result.reason = Reason.LATERAL_SWEEP_BLOCKED
            return result

        # 8. rotation swept disc and wall clearance
        # A pure lateral goal (no forward component) does not run the
        # centerline-alignment phase, so no in-place rotation is performed
        # and the rotation-disc check does not apply.
        has_forward = abs(dx) > params.x_tol
        needs_rotation = rotating or (
            has_forward and observation is not None
            and abs(observation.heading_error) > params.yaw_tol)
        if params.envelope_stop_enabled and needs_rotation:
            if envelope is not None and envelope.rot_min <= envelope.rot_radius:
                result.reason = Reason.ROTATION_DISC_BLOCKED
                return result
            if (observation is not None and observation.centerline_valid
                    and envelope is not None):
                if observation.left_valid and abs(observation.d_L) <= envelope.rot_radius:
                    result.reason = Reason.ROTATION_LEFT_WALL_BLOCKED
                    return result
                if observation.right_valid and abs(observation.d_R) <= envelope.rot_radius:
                    result.reason = Reason.ROTATION_RIGHT_WALL_BLOCKED
                    return result

        result.accepted = True
        result.x = dx
        result.y = dy
        result.yaw = dpsi
        return result
