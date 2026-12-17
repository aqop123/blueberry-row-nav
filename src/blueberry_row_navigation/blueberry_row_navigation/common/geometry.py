"""Pure geometry helpers: laser projection, RANSAC line fitting, proximity envelopes."""

import math
import random
from dataclasses import dataclass
from typing import List, Tuple

import numpy as np
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2

Point = Tuple[float, float]


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def scan_to_base(scan: LaserScan, params) -> List[Point]:
    """Project every valid laser return into the base_link frame."""
    ranges = np.asarray(scan.ranges, dtype=float)
    if ranges.size == 0:
        return []
    angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
    valid = (np.isfinite(ranges)
             & (ranges >= scan.range_min) & (ranges <= scan.range_max))
    if not valid.any():
        return []
    distance = ranges[valid]
    angle = angles[valid]
    lx = distance * np.cos(angle)
    ly = distance * np.sin(angle)
    cy = math.cos(params.laser_yaw_offset)
    sy = math.sin(params.laser_yaw_offset)
    x = params.laser_x_offset + lx * cy - ly * sy
    y = params.laser_y_offset + lx * sy + ly * cy
    return list(zip(x.tolist(), y.tolist()))


def cloud_to_base(cloud: PointCloud2) -> List[Point]:
    """Extract finite XY points from a point cloud already in base_link."""
    try:
        names = {field.name for field in cloud.fields}
        if 'x' not in names or 'y' not in names:
            return []
        # ``read_points`` only returns a view over the requested fields, so
        # the per-point Python loop and its tuple churn are avoided.
        data = point_cloud2.read_points(
            cloud, field_names=['x', 'y'], skip_nans=False)
    except (ValueError, TypeError, IndexError, AssertionError):
        return []
    if data.size == 0 or data.dtype.names is None:
        return []
    x = np.asarray(data['x'], dtype=float)
    y = np.asarray(data['y'], dtype=float)
    valid = np.isfinite(x) & np.isfinite(y)
    if not valid.any():
        return []
    return list(zip(x[valid].tolist(), y[valid].tolist()))


@dataclass
class LineFit:
    """
    Line in normal form: ``nx*x + ny*y = rho`` with unit (nx, ny).

    ``angle`` is the undirected line direction in [-pi/2, pi/2].  ``k`` and
    ``b`` are kept as compatibility properties for near-horizontal lines;
    vertical lines report ``inf`` there and must use nx/ny/rho instead.
    """

    nx: float = 0.0
    ny: float = 1.0
    rho: float = 0.0
    angle: float = 0.0
    inliers: int = 0
    rmse: float = float('inf')
    valid: bool = False
    inlier_points: List[Point] = None

    @property
    def normal_distance(self) -> float:
        return self.rho

    @property
    def k(self) -> float:
        if abs(self.ny) < 1e-9:
            return math.inf
        return -self.nx / self.ny

    @property
    def b(self) -> float:
        if abs(self.ny) < 1e-9:
            return math.inf
        return self.rho / self.ny


def normalize_line_angle(angle: float) -> float:
    """Map an undirected line direction into [-pi/2, pi/2]."""
    if angle < -math.pi / 2.0:
        angle += math.pi
    elif angle > math.pi / 2.0:
        angle -= math.pi
    return angle


def mean_line_angle(a: float, b: float) -> float:
    """Average two undirected line directions without a +-pi wrap bug."""
    return 0.5 * math.atan2(
        math.sin(2.0 * a) + math.sin(2.0 * b),
        math.cos(2.0 * a) + math.cos(2.0 * b))


def line_axis_deviation(angle: float) -> float:
    """Deviation from the nearest horizontal/vertical row axis."""
    return min(abs(angle), abs(abs(angle) - math.pi / 2.0))


def fit_line_ransac(points: List[Point], params,
                    rng: random.Random) -> LineFit:
    """
    RANSAC fit in normal form, valid for horizontal and vertical lines.

    ``max_line_angle_deg`` now limits the deviation from the nearest row
    axis, so a vertical row is accepted while cross-branches near 45 degrees
    are still filtered out.
    """
    result = LineFit()
    if len(points) < params.ransac_min_inliers:
        return result

    # Convert once per fit: the RANSAC hypothesis loop is O(iters * points)
    # and dominates perception CPU, so evaluate residuals with NumPy instead
    # of a Python inner loop.
    array = np.asarray(points, dtype=float)
    if array.ndim != 2 or array.shape[1] != 2:
        return result
    xs = array[:, 0]
    ys = array[:, 1]
    point_count = array.shape[0]

    angle_limit = math.radians(params.max_line_angle_deg)
    distance_threshold = params.ransac_dist_thresh
    best_count = 0
    best_nx = 0.0
    best_ny = 1.0
    best_rho = 0.0

    for _ in range(params.ransac_iters):
        i, j = rng.sample(range(point_count), 2)
        x1, y1 = xs[i], ys[i]
        x2, y2 = xs[j], ys[j]
        dx = x2 - x1
        dy = y2 - y1
        if math.hypot(dx, dy) < 1e-9:
            continue
        angle = normalize_line_angle(math.atan2(dy, dx))
        if line_axis_deviation(angle) > angle_limit:
            continue
        nx = -math.sin(angle)
        ny = math.cos(angle)
        rho = nx * x1 + ny * y1
        count = int(np.count_nonzero(
            np.abs(nx * xs + ny * ys - rho) <= distance_threshold))
        if count > best_count:
            best_count, best_nx, best_ny, best_rho = count, nx, ny, rho

    if best_count == 0:
        return result

    def least_squares_line(mask):
        """Fit a normal-form line to ``mask``; None if degenerate."""
        count = int(np.count_nonzero(mask))
        if count < 2:
            return None
        sub_x = xs[mask]
        sub_y = ys[mask]
        mean_x = float(sub_x.mean())
        mean_y = float(sub_y.mean())
        dxs = sub_x - mean_x
        dys = sub_y - mean_y
        sxx = float(np.dot(dxs, dxs))
        syy = float(np.dot(dys, dys))
        sxy = float(np.dot(dxs, dys))
        # A zero/vanishing covariance has no well-defined direction; picking
        # atan2(0, 0) would fabricate a line through a single point.
        if sxx + syy < 1e-12:
            return None
        angle = normalize_line_angle(
            0.5 * math.atan2(2.0 * sxy, sxx - syy))
        nx = -math.sin(angle)
        ny = math.cos(angle)
        rho = nx * mean_x + ny * mean_y
        # Canonicalize near-vertical normals so both boundaries share one
        # normal direction; otherwise opposite normals give the same signed
        # distance and the pair width collapses to zero.
        if abs(nx) > abs(ny) and nx > 0.0:
            nx, ny, rho = -nx, -ny, -rho
            angle = normalize_line_angle(angle + math.pi)
        return nx, ny, rho, angle

    inlier_mask = (
        np.abs(best_nx * xs + best_ny * ys - best_rho) <= distance_threshold)

    # Rebuild the inlier set from the refined line, then fit one final line to
    # that set.  Otherwise the reported inliers/rmse would describe the coarse
    # two-point RANSAC hypothesis rather than the published line.
    for _ in range(2):
        refined = least_squares_line(inlier_mask)
        if refined is None:
            return result
        nx, ny, rho, _ = refined
        inlier_mask = np.abs(nx * xs + ny * ys - rho) <= distance_threshold
        if np.count_nonzero(inlier_mask) < 2:
            return result

    refined = least_squares_line(inlier_mask)
    if refined is None:
        return result
    nx, ny, rho, angle = refined
    # Freeze the published inlier set against the published line, so callers
    # never see an inlier that is outside the distance threshold.
    inlier_mask = np.abs(nx * xs + ny * ys - rho) <= distance_threshold
    inlier_count = int(np.count_nonzero(inlier_mask))
    if inlier_count < 2:
        return result
    residuals = nx * xs[inlier_mask] + ny * ys[inlier_mask] - rho
    rmse = math.sqrt(float(np.dot(residuals, residuals)) / inlier_count)
    inliers = list(zip(xs[inlier_mask].tolist(), ys[inlier_mask].tolist()))
    result = LineFit(
        nx=nx, ny=ny, rho=rho, angle=angle, inliers=inlier_count, rmse=rmse,
        valid=(inlier_count >= params.ransac_min_inliers
               and line_axis_deviation(angle) <= angle_limit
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


def compute_envelope(points: List[Point], params,
                     y_offset: float = 0.0) -> Envelope:
    """
    Front/rear/side clearances and rotation swept-disc clearance.

    ``y_offset`` evaluates the points from a pose shifted sideways by that
    amount, which is how the precheck tests the forward/rear corridor after
    the pure-Y phase has moved the robot.
    """
    envelope = Envelope()
    envelope.rot_radius = (
        math.hypot(params.robot_half_length, params.robot_half_width)
        + params.rotation_safety_margin
    )
    if len(points) == 0:
        return envelope
    array = np.asarray(points, dtype=float)
    if array.ndim != 2 or array.shape[1] != 2:
        return envelope
    xs = array[:, 0]
    ys = array[:, 1] - y_offset
    half_l = params.robot_half_length
    half_w = params.robot_half_width
    corridor = half_w + params.corridor_y_margin
    sweep_x = half_l + params.sweep_x_margin

    # Robot-body points never constrain the swept envelope.
    outside = ~((np.abs(xs) <= half_l) & (np.abs(ys) <= half_w))
    if not outside.any():
        return envelope
    xs = xs[outside]
    ys = ys[outside]

    rot_min = np.hypot(xs, ys).min()
    if math.isfinite(rot_min):
        envelope.rot_min = float(rot_min)

    front = (xs > half_l) & (np.abs(ys) < corridor)
    if front.any():
        envelope.front = float((xs[front] - half_l).min())
    rear = (xs < -half_l) & (np.abs(ys) < corridor)
    if rear.any():
        envelope.rear = float((-xs[rear] - half_l).min())

    sweep = (xs >= -sweep_x) & (xs <= sweep_x)
    left = sweep & (ys >= half_w)
    if left.any():
        envelope.left_clear = float((ys[left] - half_w).min())
    right = sweep & (ys <= -half_w)
    if right.any():
        envelope.right_clear = float((-ys[right] - half_w).min())
    return envelope
