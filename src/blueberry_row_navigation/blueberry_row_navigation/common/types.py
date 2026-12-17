"""
Shared value types exchanged between the navigation subsystems.

Keeping these dataclasses in the common package lets the leaf packages
(perception, goal check, odometry, controller) depend only on ``common``
instead of importing each other's implementation modules.
"""

from dataclasses import dataclass, field
from typing import List, Optional

from .geometry import Envelope, LineFit, Point


@dataclass
class RowObservation:
    """One perception update expressed in the robot base frame."""

    left_valid: bool = False
    right_valid: bool = False
    centerline_valid: bool = False
    percep_code: str = 'BOTH_LOST'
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
    center_nx: float = 0.0
    center_ny: float = 1.0
    center_rho: float = 0.0
    left_line: Optional[LineFit] = None
    right_line: Optional[LineFit] = None
    points: List[Point] = None
    envelope: Optional[Envelope] = None


@dataclass
class GoalCheckResult:
    """Outcome of the pre-drive goal envelope check."""

    accepted: bool = False
    reason: str = ''
    zero_motion: bool = False
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


@dataclass
class BodyErrors:
    """Remaining goal error projected into the current body frame."""

    ex: float
    ey: float
    eyaw: float


@dataclass
class ControlOutput:
    """Single-axis command, state and diagnostic snapshot from the controller."""

    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    state: str = 'IDLE'
    reason: str = ''
    event: str = ''
    telemetry: dict = field(default_factory=dict)
