import math
import os

import pytest

from blueberry_greenhouse_navigation.map.map_model import load_map
from geometry_msgs.msg import Pose2D
from blueberry_navigation_interfaces.msg import PathSegment
from blueberry_greenhouse_navigation.manager.manager_core import (
    ARRIVE_AT_ENTRY,
    ROW_LOCAL,
    TRAVERSE_ROW,
    TaskTracker,
    derive_entry_side,
    derive_final_node,
    row_local_goal_valid,
    yaw_to_quaternion_z_w,
)

MAP_FILE = os.path.join(
    os.path.dirname(__file__), '..', '..', 'blueberry_greenhouse_navigation',
    'config', 'greenhouse_map.yaml')


def make_segment(segment_id, start_node, goal_node, kind):
    segment = PathSegment()
    segment.segment_id = segment_id
    segment.start_node = start_node
    segment.goal_node = goal_node
    segment.segment_type = kind
    return segment


@pytest.fixture
def greenhouse():
    return load_map(os.path.abspath(MAP_FILE))


def test_tracker_progress_and_index():
    segments = [object(), object(), object()]
    tracker = TaskTracker(segments)
    assert tracker.total == 3
    assert not tracker.finished
    assert tracker.overall_progress == 0.0
    assert tracker.begin_segment()
    tracker.update_child(0.5)
    assert tracker.overall_progress == pytest.approx(0.5 / 3.0)
    tracker.complete_segment()
    assert tracker.index == 1
    tracker.begin_segment()
    tracker.update_child(1.0)
    assert tracker.overall_progress == pytest.approx(2.0 / 3.0)
    tracker.complete_segment()
    tracker.complete_segment()
    assert tracker.finished


def test_tracker_clamps_child_progress():
    tracker = TaskTracker([object()])
    tracker.update_child(5.0)
    assert tracker.overall_progress == 1.0
    tracker.update_child(-1.0)
    assert tracker.overall_progress == 0.0


def test_empty_tracker_is_complete():
    tracker = TaskTracker([])
    assert tracker.finished
    assert not tracker.begin_segment()
    assert tracker.overall_progress == 1.0


def test_row_local_goal_validation():
    assert ROW_LOCAL == 2
    assert row_local_goal_valid(Pose2D(x=1.0, y=0.2, theta=0.5))
    assert not row_local_goal_valid(Pose2D(x=float('nan'), y=0.0, theta=0.0))
    assert not row_local_goal_valid(Pose2D(x=0.0, y=float('inf'), theta=0.0))


def test_yaw_to_quaternion_z_w():
    z, w = yaw_to_quaternion_z_w(math.pi / 2.0)
    assert z == pytest.approx(math.sqrt(0.5))
    assert w == pytest.approx(math.sqrt(0.5))


def test_derive_entry_side():
    assert derive_entry_side(make_segment(
        'A1_to_A2', 'A1', 'A2', PathSegment.AISLE_SEGMENT)) == 'A'
    assert derive_entry_side(make_segment(
        'B2_to_B3', 'B2', 'B3', PathSegment.AISLE_SEGMENT)) == 'B'
    assert derive_entry_side(make_segment(
        'x', '', 'A1', PathSegment.AISLE_SEGMENT)) == ''


def test_final_node_arrive_uses_last_segment(greenhouse):
    segments = [make_segment('A1_to_A2', 'A1', 'A2',
                             PathSegment.AISLE_SEGMENT)]
    node = derive_final_node(
        segments, 'row_03', 'A', ARRIVE_AT_ENTRY, greenhouse)
    assert node == 'A2'


def test_final_node_arrive_without_segments(greenhouse):
    node = derive_final_node([], 'row_03', 'A', ARRIVE_AT_ENTRY, greenhouse)
    assert node == 'A3'


def test_final_node_traverse_uses_row_goal(greenhouse):
    segments = [
        make_segment('A2_to_A3', 'A2', 'A3', PathSegment.AISLE_SEGMENT),
        make_segment('A3_to_B3', 'A3', 'B3', PathSegment.ROW_SEGMENT),
    ]
    node = derive_final_node(
        segments, 'row_03', 'A', TRAVERSE_ROW, greenhouse)
    assert node == 'B3'


def test_final_node_traverse_without_row_segment(greenhouse):
    node = derive_final_node(
        [], 'row_03', 'A', TRAVERSE_ROW, greenhouse)
    assert node == 'B3'
