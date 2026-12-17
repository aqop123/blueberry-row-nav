"""Row perception: bilateral RANSAC, centerline diagnostics and safety envelopes."""

import math
import random
from typing import Optional


from blueberry_row_navigation.common.geometry import (
    LineFit, clamp, compute_envelope, fit_line_ransac, mean_line_angle,
    normalize_angle, normalize_line_angle)
from blueberry_row_navigation.common.types import RowObservation

PERCEP_OK = 'OK'
PERCEP_LEFT_LOST = 'LEFT_LOST'
PERCEP_RIGHT_LOST = 'RIGHT_LOST'
PERCEP_BOTH_LOST = 'BOTH_LOST'
PERCEP_WIDTH_ABNORMAL = 'WIDTH_ABNORMAL'
PERCEP_CONF_SLOW = 'CONF_SLOW'
PERCEP_CONF_STOP = 'CONF_STOP'


class RowPerception:
    def __init__(self, params):
        self.params = params
        self.rng = random.Random(params.ransac_seed)
        self.ema_ready = False
        self.ema_d = 0.0
        self.ema_heading = 0.0
        self.last = RowObservation()

    def reset(self):
        self.ema_ready = False
        self.ema_d = 0.0
        self.ema_heading = 0.0

    @staticmethod
    def _line_angle_diff(a: float, b: float) -> float:
        """Angle difference for undirected lines (period pi)."""
        return abs(normalize_angle(2.0 * (a - b))) / 2.0

    def _fit_pair_from_all(self, points):
        """
        Fallback: find two parallel rows without an axis-aligned ROI.

        Used when the robot is far from aligned with the rows (e.g. 90 deg),
        where the fixed ROI/side split no longer describes the two row edges.
        """
        params = self.params
        if len(points) < 2 * params.ransac_min_inliers:
            return None
        first = fit_line_ransac(points, params, self.rng)
        if not first.valid or not first.inlier_points:
            return None
        inlier_set = set(first.inlier_points)
        remaining = [p for p in points if p not in inlier_set]
        second = fit_line_ransac(remaining, params, self.rng)
        if not second.valid or not second.inlier_points:
            return None
        if self._line_angle_diff(first.angle, second.angle) > math.radians(
                params.parallel_angle_tol_deg):
            return None
        width = abs(first.rho - second.rho)
        if not params.width_min <= width <= params.width_max:
            return None
        # The two corridor boundaries must lie on opposite sides of the robot
        # centre.  Two parallel lines on the same side (rho same sign) are not
        # the left/right row edges, even when their spacing looks plausible.
        if first.rho * second.rho >= 0.0:
            return None
        # With a common left normal, the larger rho is the left boundary.
        left, right = (first, second) if first.rho >= second.rho else (second, first)
        return left, right

    def _update_ema(self, raw_d: float, raw_heading: float):
        """Filter distance/heading, treating heading as an undirected line."""
        if not self.ema_ready:
            self.ema_d = raw_d
            self.ema_heading = normalize_line_angle(raw_heading)
            self.ema_ready = True
            return
        alpha = self.params.ema_alpha
        self.ema_d = alpha * raw_d + (1.0 - alpha) * self.ema_d
        # Line directions have period pi, so average with 2*angle before
        # wrapping; a plain [-pi, pi] difference would fling the EMA out of
        # range when the heading crosses the +-pi/2 seam.
        delta = normalize_angle(2.0 * (raw_heading - self.ema_heading)) / 2.0
        self.ema_heading = normalize_line_angle(
            self.ema_heading + alpha * delta)

    def _write_centerline(self, observation, angle, distance):
        observation.center_nx = -math.sin(angle)
        observation.center_ny = math.cos(angle)
        observation.center_rho = distance
        # Keep the legacy slope/intercept fields finite when possible.
        if abs(observation.center_ny) > 1e-9:
            observation.center_k = -observation.center_nx / observation.center_ny
            observation.center_b = distance / observation.center_ny
        else:
            observation.center_k = math.inf
            observation.center_b = math.inf

    def update(self, points) -> RowObservation:
        params = self.params
        # Reuse a list input directly: perception stores the same points in
        # the observation and the envelope/goal check consume them, so a full
        # defensive copy per update only doubles memory traffic.
        all_points = points if isinstance(points, list) else list(points)
        half_width = params.row_width / 2.0 + params.roi_y_margin
        roi_x_min = params.roi_x_min
        roi_x_max = params.roi_x_max
        deadzone = params.lr_split_deadzone
        # One pass builds both row sides; the intermediate ROI list is gone.
        left_points = []
        right_points = []
        for point in all_points:
            x, y = point[0], point[1]
            if not (roi_x_min <= x <= roi_x_max
                    and -half_width <= y <= half_width):
                continue
            if y > deadzone:
                left_points.append(point)
            elif y < -deadzone:
                right_points.append(point)

        left_line = fit_line_ransac(left_points, params, self.rng)
        right_line = fit_line_ransac(right_points, params, self.rng)

        parallel_tol = math.radians(params.parallel_angle_tol_deg)
        primary_dual = (left_line.valid and right_line.valid
                        and self._line_angle_diff(
                            left_line.angle, right_line.angle) <= parallel_tol)
        primary_width_ok = (
            primary_dual
            and params.width_min <= abs(left_line.rho - right_line.rho)
            <= params.width_max)
        if not primary_width_ok:
            pair = self._fit_pair_from_all(all_points)
            if pair is not None:
                left_line, right_line = pair

        observation = RowObservation()
        observation.left_valid = left_line.valid
        observation.right_valid = right_line.valid
        observation.left_inliers = left_line.inliers
        observation.right_inliers = right_line.inliers
        observation.left_rmse = left_line.rmse
        observation.right_rmse = right_line.rmse
        observation.left_line = left_line
        observation.right_line = right_line
        observation.points = all_points
        observation.envelope = compute_envelope(all_points, params)

        observation.lr_angle_diff = self._line_angle_diff(
            left_line.angle, right_line.angle)
        dual = (left_line.valid and right_line.valid
                and observation.lr_angle_diff <= parallel_tol)

        raw_d = self.ema_d
        raw_heading = self.ema_heading

        if dual:
            raw_heading = mean_line_angle(left_line.angle, right_line.angle)
            raw_d = (left_line.rho + right_line.rho) / 2.0
            observation.d_L = left_line.rho
            observation.d_R = right_line.rho
            observation.corridor_width = observation.d_L - observation.d_R
            self._write_centerline(observation, raw_heading, raw_d)
            observation.centerline_valid = True
            observation.percep_code = PERCEP_OK
            observation.percep_ok = True
            observation.confidence = self._dual_confidence(
                left_line, right_line, observation.lr_angle_diff, parallel_tol)
        else:
            side = self._dominant_side(left_line, right_line)
            if side is None:
                observation.percep_code = PERCEP_BOTH_LOST
                observation.percep_ok = False
                observation.confidence = 0.0
            else:
                line = left_line if side == 'left' else right_line
                raw_heading = line.angle
                if side == 'left':
                    raw_d = line.normal_distance - params.row_width / 2.0
                    observation.percep_code = PERCEP_RIGHT_LOST
                else:
                    raw_d = line.normal_distance + params.row_width / 2.0
                    observation.percep_code = PERCEP_LEFT_LOST
                observation.d_L = left_line.rho if left_line.valid else 0.0
                observation.d_R = right_line.rho if right_line.valid else 0.0
                self._write_centerline(observation, raw_heading, raw_d)
                observation.centerline_valid = True
                observation.percep_ok = True
                observation.confidence = (
                    self._single_confidence(line) * params.single_side_conf_penalty)

        if not observation.percep_ok:
            observation.speed_scale = 0.0
        elif observation.confidence < params.conf_stop_thresh:
            observation.percep_code = PERCEP_CONF_STOP
            observation.percep_ok = False
            observation.speed_scale = 0.0
            observation.centerline_valid = False
        elif observation.confidence < params.conf_slow_thresh:
            observation.percep_code = PERCEP_CONF_SLOW
            observation.speed_scale = params.degraded_speed_scale
        elif observation.percep_code in (PERCEP_LEFT_LOST, PERCEP_RIGHT_LOST):
            observation.speed_scale = params.degraded_speed_scale
        else:
            observation.speed_scale = 1.0

        if not (params.width_min <= observation.corridor_width <= params.width_max) \
                and dual:
            observation.percep_code = PERCEP_WIDTH_ABNORMAL
            observation.percep_ok = False
            observation.centerline_valid = False
            observation.speed_scale = 0.0

        if observation.percep_ok:
            self._update_ema(raw_d, raw_heading)
        observation.d_C = self.ema_d
        observation.heading_error = normalize_line_angle(self.ema_heading)
        self.last = observation
        return observation

    def _dominant_side(self, left: LineFit, right: LineFit) -> Optional[str]:
        if left.valid and not right.valid:
            return 'left'
        if right.valid and not left.valid:
            return 'right'
        if not left.valid and not right.valid:
            return None
        if left.inliers != right.inliers:
            return 'left' if left.inliers > right.inliers else 'right'
        return 'left' if left.rmse <= right.rmse else 'right'

    def _quality(self, line: LineFit) -> float:
        params = self.params
        inlier_quality = clamp(
            line.inliers / (2.0 * params.ransac_min_inliers), 0.0, 1.0)
        rmse_quality = clamp(1.0 - line.rmse / params.max_fit_rmse, 0.0, 1.0)
        return 0.5 * inlier_quality + 0.5 * rmse_quality

    def _dual_confidence(self, left: LineFit, right: LineFit,
                         angle_diff: float, parallel_tol: float) -> float:
        parallel_quality = clamp(1.0 - angle_diff / parallel_tol, 0.0, 1.0)
        return (0.7 * (self._quality(left) + self._quality(right)) / 2.0
                + 0.3 * parallel_quality)

    def _single_confidence(self, line: LineFit) -> float:
        return self._quality(line)
