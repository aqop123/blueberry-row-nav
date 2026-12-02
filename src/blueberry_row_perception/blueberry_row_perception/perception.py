"""Row perception: bilateral RANSAC, centerline diagnostics and safety envelopes."""

import math
import random
from dataclasses import dataclass
from typing import List, Optional

from sensor_msgs.msg import LaserScan

from blueberry_row_nav_common.geometry import (
    LineFit, Point, clamp, compute_envelope, fit_line_ransac, normalize_angle,
    scan_to_base)

PERCEP_OK = 'OK'
PERCEP_LEFT_LOST = 'LEFT_LOST'
PERCEP_RIGHT_LOST = 'RIGHT_LOST'
PERCEP_BOTH_LOST = 'BOTH_LOST'
PERCEP_WIDTH_ABNORMAL = 'WIDTH_ABNORMAL'
PERCEP_CONF_SLOW = 'CONF_SLOW'
PERCEP_CONF_STOP = 'CONF_STOP'


@dataclass
class RowObservation:
    left_valid: bool = False
    right_valid: bool = False
    centerline_valid: bool = False
    percep_code: str = PERCEP_BOTH_LOST
    percep_ok: bool = False
    d_C: float = 0.0
    heading_error: float = 0.0
    left_inliers: int = 0
    right_inliers: int = 0
    left_rmse: float = float('inf')
    right_rmse: float = float('inf')
    lr_angle_diff: float = 0.0
    corridor_width: float = 0.0
    confidence: float = 0.0
    speed_scale: float = 0.0
    d_L: float = 0.0
    d_R: float = 0.0
    center_k: float = 0.0
    center_b: float = 0.0
    left_line: Optional[LineFit] = None
    right_line: Optional[LineFit] = None
    points: List[Point] = None
    envelope = None


class RowPerception:
    def __init__(self, params):
        self.params = params
        self.rng = random.Random()
        self.ema_ready = False
        self.ema_d = 0.0
        self.ema_heading = 0.0
        self.last = RowObservation()

    def reset(self):
        self.ema_ready = False
        self.ema_d = 0.0
        self.ema_heading = 0.0

    def update(self, scan: LaserScan) -> RowObservation:
        params = self.params
        all_points = scan_to_base(scan, params)
        roi_points = [
            point for point in all_points
            if params.roi_x_min <= point[0] <= params.roi_x_max
            and abs(point[1]) <= params.row_width / 2.0 + params.roi_y_margin
        ]
        left_points = [p for p in roi_points if p[1] > params.lr_split_deadzone]
        right_points = [p for p in roi_points if p[1] < -params.lr_split_deadzone]

        left_line = fit_line_ransac(left_points, params, self.rng)
        right_line = fit_line_ransac(right_points, params, self.rng)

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

        observation.lr_angle_diff = abs(
            normalize_angle(left_line.angle - right_line.angle))
        parallel_tol = math.radians(params.parallel_angle_tol_deg)
        dual = (left_line.valid and right_line.valid
                and observation.lr_angle_diff <= parallel_tol)

        raw_d = self.ema_d
        raw_heading = self.ema_heading

        if dual:
            raw_heading = (left_line.angle + right_line.angle) / 2.0
            k_c = math.tan(raw_heading)
            b_c = (left_line.b + right_line.b) / 2.0
            raw_d = b_c / math.sqrt(1.0 + k_c * k_c)
            observation.d_L = left_line.normal_distance
            observation.d_R = right_line.normal_distance
            observation.corridor_width = observation.d_L - observation.d_R
            observation.center_k = k_c
            observation.center_b = b_c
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
                observation.d_L = left_line.normal_distance if left_line.valid else 0.0
                observation.d_R = right_line.normal_distance if right_line.valid else 0.0
                observation.center_k = line.k
                observation.center_b = (
                    line.b - (params.row_width / 2.0) * math.sqrt(1.0 + line.k ** 2)
                    if side == 'left' else
                    line.b + (params.row_width / 2.0) * math.sqrt(1.0 + line.k ** 2)
                )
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
            if not self.ema_ready:
                self.ema_d = raw_d
                self.ema_heading = raw_heading
                self.ema_ready = True
            else:
                alpha = params.ema_alpha
                self.ema_d = alpha * raw_d + (1.0 - alpha) * self.ema_d
                self.ema_heading += alpha * normalize_angle(
                    raw_heading - self.ema_heading)
        observation.d_C = self.ema_d
        observation.heading_error = normalize_angle(self.ema_heading)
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
