"""Pure geometry helpers: laser projection, RANSAC line fitting, proximity envelopes."""

import math
import random
from dataclasses import dataclass
from typing import List, Tuple

from sensor_msgs.msg import LaserScan

Point = Tuple[float, float]


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def scan_to_base(scan: LaserScan, params) -> List[Point]:
    """Project every valid laser return into the base_link frame."""
    points = []
    cy = math.cos(params.laser_yaw_offset)
    sy = math.sin(params.laser_yaw_offset)
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance):
            continue
        if distance < scan.range_min or distance > scan.range_max:
            continue
        angle = scan.angle_min + index * scan.angle_increment
        lx = distance * math.cos(angle)
        ly = distance * math.sin(angle)
        points.append((
            params.laser_x_offset + lx * cy - ly * sy,
            params.laser_y_offset + lx * sy + ly * cy,
        ))
    return points


@dataclass
class LineFit:
    k: float = 0.0
    b: float = 0.0
    angle: float = 0.0
    inliers: int = 0
    rmse: float = float('inf')
    valid: bool = False
    inlier_points: List[Point] = None

    @property
    def normal_distance(self) -> float:
        return self.b / math.sqrt(1.0 + self.k * self.k)


def fit_line_ransac(points: List[Point], params,
                    rng: random.Random) -> LineFit:
    """RANSAC y=kx+b fit with an angle gate and least-squares refinement."""
    result = LineFit()
    if len(points) < params.ransac_min_inliers:
        return result

    angle_limit = math.radians(params.max_line_angle_deg)
    distance_threshold = params.ransac_dist_thresh
    best_count = 0
    best_k = 0.0
    best_b = 0.0

    for _ in range(params.ransac_iters):
        i, j = rng.sample(range(len(points)), 2)
        x1, y1 = points[i]
        x2, y2 = points[j]
        dx = x2 - x1
        if abs(dx) < 1e-9:
            continue
        k = (y2 - y1) / dx
        if abs(math.atan(k)) > angle_limit:
            continue
        b = y1 - k * x1
        count = 0
        for x, y in points:
            if abs(y - k * x - b) / math.sqrt(1.0 + k * k) <= distance_threshold:
                count += 1
        if count > best_count:
            best_count, best_k, best_b = count, k, b

    if best_count == 0:
        return result

    inliers = [
        (x, y) for x, y in points
        if abs(y - best_k * x - best_b) / math.sqrt(1.0 + best_k * best_k)
        <= distance_threshold
    ]
    if len(inliers) < 2:
        return result

    mean_x = sum(x for x, _ in inliers) / len(inliers)
    mean_y = sum(y for _, y in inliers) / len(inliers)
    denominator = sum((x - mean_x) ** 2 for x, _ in inliers)
    if denominator < 1e-12:
        return result
    k = sum((x - mean_x) * (y - mean_y) for x, y in inliers) / denominator
    b = mean_y - k * mean_x
    rmse = math.sqrt(
        sum((y - k * x - b) ** 2 / (1.0 + k * k) for x, y in inliers)
        / len(inliers)
    )
    result = LineFit(
        k=k, b=b, angle=math.atan(k), inliers=len(inliers), rmse=rmse,
        valid=(len(inliers) >= params.ransac_min_inliers
               and abs(math.atan(k)) <= angle_limit
               and rmse <= params.max_fit_rmse),
        inlier_points=inliers,
    )
    return result


@dataclass
class Envelope:
    front: float = float('inf')
    rear: float = float('inf')
    left_clear: float = float('inf')
    right_clear: float = float('inf')
    rot_min: float = float('inf')
    rot_radius: float = 0.0


def compute_envelope(points: List[Point], params) -> Envelope:
    """Front/rear/side clearances and rotation swept-disc clearance."""
    envelope = Envelope()
    envelope.rot_radius = (
        math.hypot(params.robot_half_length, params.robot_half_width)
        + params.rotation_safety_margin
    )
    half_l = params.robot_half_length
    half_w = params.robot_half_width
    corridor = half_w + params.corridor_y_margin
    sweep_x = half_l + params.sweep_x_margin

    for x, y in points:
        if abs(x) <= half_l and abs(y) <= half_w:
            continue
        distance = math.hypot(x, y)
        if distance < envelope.rot_min:
            envelope.rot_min = distance
        if x > half_l and abs(y) < corridor:
            envelope.front = min(envelope.front, x - half_l)
        if x < -half_l and abs(y) < corridor:
            envelope.rear = min(envelope.rear, -x - half_l)
        if -sweep_x <= x <= sweep_x:
            if y >= half_w:
                envelope.left_clear = min(envelope.left_clear, y - half_w)
            if y <= -half_w:
                envelope.right_clear = min(envelope.right_clear, -y - half_w)
    return envelope


def forward_corridor_blocked(points: List[Point], params,
                             delta_x: float) -> bool:
    half_l = params.robot_half_length
    corridor = params.robot_half_width + params.corridor_y_margin
    reach = half_l + min(delta_x, params.roi_x_max) + params.front_stop_dist
    return any(
        half_l <= x <= reach and abs(y) < corridor for x, y in points
    )


def lateral_sweep_blocked(points: List[Point], params,
                          delta_y: float) -> bool:
    half_l = params.robot_half_length
    half_w = params.robot_half_width
    sweep_x = half_l + params.sweep_x_margin
    if delta_y > 0.0:
        low, high = half_w, half_w + delta_y + params.side_stop_dist
    else:
        low, high = -half_w - abs(delta_y) - params.side_stop_dist, -half_w
    return any(low <= y <= high and -sweep_x <= x <= sweep_x
               for x, y in points)
