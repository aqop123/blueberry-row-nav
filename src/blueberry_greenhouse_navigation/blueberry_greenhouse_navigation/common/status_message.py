"""Decoding helpers for JSON status messages shared across nodes."""

import json
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class NavigationStatusMessage:
    state: str
    reason: str
    goal_seq: int


def decode_json_object(text) -> Optional[dict]:
    """Parse ``text`` as a JSON object, returning ``None`` on bad input."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return None
    if not isinstance(data, dict):
        return None
    return data


def parse_navigation_status(text, fallback_seq: int = 0
                            ) -> Optional[NavigationStatusMessage]:
    """Parse ``/navigation/state`` JSON, preserving the previous sequence."""
    data = decode_json_object(text)
    if data is None:
        return None
    try:
        goal_seq = int(data.get('goal_seq', fallback_seq))
    except (TypeError, ValueError):
        goal_seq = int(fallback_seq)
    return NavigationStatusMessage(
        state=str(data.get('state', '')),
        reason=str(data.get('reason', '')),
        goal_seq=goal_seq)
