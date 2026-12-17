"""Small ROS-free helpers for the global task manager."""

import math

from blueberry_navigation_interfaces.msg import PathSegment

ARRIVE_AT_ENTRY = 0
TRAVERSE_ROW = 1
ROW_LOCAL = 2


def row_local_goal_valid(goal) -> bool:
    """Check that a ROW_LOCAL goal contains only finite numbers."""
    try:
        values = (float(goal.x), float(goal.y), float(goal.theta))
    except (TypeError, ValueError):
        return False
    return all(math.isfinite(value) for value in values)


def yaw_to_quaternion_z_w(yaw: float):
    """Return the (z, w) quaternion components for a planar yaw."""
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class TaskTracker:
    """Tracks segment index and child action progress for feedback."""

    def __init__(self, segments):
        self.segments = list(segments)
        self.index = 0
        self.child_progress = 0.0

    def begin_segment(self) -> bool:
        if self.index >= len(self.segments):
            return False
        self.child_progress = 0.0
        return True

    def current(self):
        if self.index >= len(self.segments):
            return None
        return self.segments[self.index]

    def update_child(self, progress: float):
        self.child_progress = max(0.0, min(1.0, float(progress)))

    def complete_segment(self):
        self.index += 1
        self.child_progress = 0.0

    @property
    def total(self) -> int:
        return len(self.segments)

    @property
    def finished(self) -> bool:
        return self.index >= len(self.segments)

    @property
    def overall_progress(self) -> float:
        if not self.segments:
            return 1.0
        completed = min(self.index, len(self.segments))
        value = (completed + self.child_progress) / len(self.segments)
        return max(0.0, min(1.0, value))


def derive_entry_side(segment: PathSegment) -> str:
    node = str(segment.start_node).strip().upper()
    if node and node[0] in ('A', 'B'):
        return node[0]
    return ''


def derive_final_node(segments, target_row_id: str, entry_side: str,
                      task_mode: int, greenhouse_map) -> str:
    if task_mode == TRAVERSE_ROW:
        for segment in reversed(segments):
            if segment.segment_type == PathSegment.ROW_SEGMENT:
                return str(segment.goal_node)
        return greenhouse_map.node_id(
            target_row_id, greenhouse_map.opposite_side(entry_side))
    if segments:
        return str(segments[-1].goal_node)
    return greenhouse_map.node_id(target_row_id, entry_side)
