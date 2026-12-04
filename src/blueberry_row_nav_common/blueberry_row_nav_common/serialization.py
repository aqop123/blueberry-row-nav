"""
JSON (de)serialization of ``RowObservation`` shared across nodes.

The perception node publishes observations as JSON strings and the
navigation node reconstructs the dataclass from them, so both sides use the
same schema.
"""

import math

from .geometry import Envelope
from .types import RowObservation


def _json_value(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def _finite_or_inf(value):
    if value is None:
        return float('inf')
    return float(value)


def observation_to_dict(observation: RowObservation, params=None) -> dict:
    """Convert an observation into a JSON-safe dict."""
    left = observation.left_line
    right = observation.right_line
    payload = {
        'left_valid': observation.left_valid,
        'right_valid': observation.right_valid,
        'centerline_valid': observation.centerline_valid,
        'percep_code': observation.percep_code,
        'percep_ok': observation.percep_ok,
        'd_C': _json_value(observation.d_C),
        'heading_error': _json_value(observation.heading_error),
        'left_inliers': observation.left_inliers,
        'right_inliers': observation.right_inliers,
        'left_rmse': _json_value(observation.left_rmse),
        'right_rmse': _json_value(observation.right_rmse),
        'lr_angle_diff': _json_value(observation.lr_angle_diff),
        'corridor_width': _json_value(observation.corridor_width),
        'confidence': _json_value(observation.confidence),
        'speed_scale': _json_value(observation.speed_scale),
        'd_L': _json_value(observation.d_L),
        'd_R': _json_value(observation.d_R),
        'center_k': _json_value(observation.center_k),
        'center_b': _json_value(observation.center_b),
        'left_k': _json_value(left.k) if left else 0.0,
        'left_b': _json_value(left.b) if left else 0.0,
        'right_k': _json_value(right.k) if right else 0.0,
        'right_b': _json_value(right.b) if right else 0.0,
        'envelope': None,
    }
    if params is not None:
        payload['roi_x_min'] = params.roi_x_min
        payload['roi_x_max'] = params.roi_x_max
    envelope = observation.envelope
    if envelope is not None:
        payload['envelope'] = {
            'front': _json_value(envelope.front),
            'rear': _json_value(envelope.rear),
            'left_clear': _json_value(envelope.left_clear),
            'right_clear': _json_value(envelope.right_clear),
            'rot_min': _json_value(envelope.rot_min),
            'rot_radius': envelope.rot_radius,
        }
    return payload


def observation_from_dict(data: dict) -> RowObservation:
    """Rebuild a ``RowObservation`` from a payload produced above."""
    observation = RowObservation(
        left_valid=bool(data.get('left_valid', False)),
        right_valid=bool(data.get('right_valid', False)),
        centerline_valid=bool(data.get('centerline_valid', False)),
        percep_code=str(data.get('percep_code', 'BOTH_LOST')),
        percep_ok=bool(data.get('percep_ok', False)),
        d_C=float(data.get('d_C') or 0.0),
        heading_error=float(data.get('heading_error') or 0.0),
        left_inliers=int(data.get('left_inliers', 0)),
        right_inliers=int(data.get('right_inliers', 0)),
        left_rmse=_finite_or_inf(data.get('left_rmse')),
        right_rmse=_finite_or_inf(data.get('right_rmse')),
        lr_angle_diff=float(data.get('lr_angle_diff') or 0.0),
        corridor_width=float(data.get('corridor_width') or 0.0),
        confidence=float(data.get('confidence') or 0.0),
        speed_scale=float(data.get('speed_scale') or 0.0),
        d_L=float(data.get('d_L') or 0.0),
        d_R=float(data.get('d_R') or 0.0),
        center_k=float(data.get('center_k') or 0.0),
        center_b=float(data.get('center_b') or 0.0),
    )
    envelope = data.get('envelope')
    if envelope is not None:
        observation.envelope = Envelope(
            front=_finite_or_inf(envelope.get('front')),
            rear=_finite_or_inf(envelope.get('rear')),
            left_clear=_finite_or_inf(envelope.get('left_clear')),
            right_clear=_finite_or_inf(envelope.get('right_clear')),
            rot_min=_finite_or_inf(envelope.get('rot_min')),
            rot_radius=float(envelope.get('rot_radius', 0.0)),
        )
    return observation
