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


def _measurement(data, key, default=0.0):
    """Restore a physical measurement, keeping ``None`` unsafe as NaN."""
    if key not in data:
        return float(default)
    value = data[key]
    if value is None:
        return float('nan')
    return float(value)


def _control_measurements_finite(observation):
    """Fields a controller may consume must be finite before driving."""
    return all(math.isfinite(value) for value in (
        observation.d_C,
        observation.heading_error,
        observation.lr_angle_diff,
        observation.corridor_width,
        observation.confidence,
        observation.speed_scale,
        observation.d_L,
        observation.d_R,
        observation.center_nx,
        observation.center_ny,
        observation.center_rho,
    ))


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
        'center_nx': _json_value(observation.center_nx),
        'center_ny': _json_value(observation.center_ny),
        'center_rho': _json_value(observation.center_rho),
        'left_k': _json_value(left.k) if left else 0.0,
        'left_b': _json_value(left.b) if left else 0.0,
        'right_k': _json_value(right.k) if right else 0.0,
        'right_b': _json_value(right.b) if right else 0.0,
        'left_nx': _json_value(left.nx) if left else 0.0,
        'left_ny': _json_value(left.ny) if left else 1.0,
        'left_rho': _json_value(left.rho) if left else 0.0,
        'right_nx': _json_value(right.nx) if right else 0.0,
        'right_ny': _json_value(right.ny) if right else 1.0,
        'right_rho': _json_value(right.rho) if right else 0.0,
        'envelope': None,
    }
    if params is not None:
        payload['roi_x_min'] = params.roi_x_min
        payload['roi_x_max'] = params.roi_x_max
        roi_y = params.row_width / 2.0 + params.roi_y_margin
        payload['roi_y_min'] = -roi_y
        payload['roi_y_max'] = roi_y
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
        d_C=_measurement(data, 'd_C'),
        heading_error=_measurement(data, 'heading_error'),
        left_inliers=int(data.get('left_inliers', 0)),
        right_inliers=int(data.get('right_inliers', 0)),
        left_rmse=_finite_or_inf(data.get('left_rmse')),
        right_rmse=_finite_or_inf(data.get('right_rmse')),
        lr_angle_diff=_measurement(data, 'lr_angle_diff'),
        corridor_width=_measurement(data, 'corridor_width'),
        confidence=_measurement(data, 'confidence'),
        speed_scale=_measurement(data, 'speed_scale'),
        d_L=_measurement(data, 'd_L'),
        d_R=_measurement(data, 'd_R'),
        center_k=_finite_or_inf(data.get('center_k')),
        center_b=_finite_or_inf(data.get('center_b')),
        center_nx=_measurement(data, 'center_nx'),
        # 0.0 is a legal centre normal for a vertical row, so only an
        # explicit None may fall back (to NaN), never ``or 1.0``.
        center_ny=_measurement(data, 'center_ny', 1.0),
        center_rho=_measurement(data, 'center_rho'),
    )
    # A non-finite measurement (usually a serialized window of missing data)
    # must never be interpreted as a valid zero-error observation.
    if not _control_measurements_finite(observation):
        observation.percep_ok = False
        observation.centerline_valid = False
        observation.speed_scale = 0.0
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
