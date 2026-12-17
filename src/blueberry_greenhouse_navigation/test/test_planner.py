import os
from types import SimpleNamespace

import pytest

from blueberry_greenhouse_navigation.map.map_model import load_map
from blueberry_greenhouse_navigation.planner.planner import (
    AISLE_SEGMENT,
    ARRIVE_AT_ENTRY,
    CURRENT_POSE,
    PlannedSegment,
    PlanningError,
    ROW_SEGMENT,
    TRAVERSE_ROW,
    TopologyPlanner,
)
from blueberry_greenhouse_navigation.planner.planner_node import (
    to_path_segment,
)
from blueberry_navigation_interfaces.msg import PathSegment

MAP_FILE = os.path.join(
    os.path.dirname(__file__), '..', '..', 'blueberry_greenhouse_navigation',
    'config', 'greenhouse_map.yaml')


@pytest.fixture
def greenhouse():
    return load_map(os.path.abspath(MAP_FILE))


@pytest.fixture
def planner(greenhouse):
    return TopologyPlanner(greenhouse)


@pytest.mark.parametrize('kwargs', [
    {'robot_half_width': 0.0},
    {'robot_half_length': -0.1},
    {'aisle_start_clearance': -0.01},
    {'robot_half_width': float('nan')},
    {'aisle_start_clearance': float('inf')},
])
def test_planner_rejects_invalid_geometry_parameters(greenhouse, kwargs):
    with pytest.raises(ValueError):
        TopologyPlanner(greenhouse, **kwargs)


def test_arrive_at_entry_uses_aisle_segments(planner):
    segments = planner.plan((0.0, 2.0), 'row_03', 'A', ARRIVE_AT_ENTRY)
    assert [segment.segment_type for segment in segments] == [
        AISLE_SEGMENT, AISLE_SEGMENT]
    assert [segment.segment_id for segment in segments] == [
        'A1_to_A2', 'A2_to_A3']
    assert segments[0].corridor_id == 'aisle_A'
    assert segments[0].target_heading == pytest.approx(1.5707963)
    assert segments[1].goal_node == 'A3'
    assert segments[1].expected_length == pytest.approx(3.0)


def test_arrive_at_entry_never_enters_target_row(planner):
    segments = planner.plan((20.0, 2.0), 'row_03', 'A', ARRIVE_AT_ENTRY)
    assert all(segment.corridor_id != 'row_03' for segment in segments)
    assert segments[-1].goal_node == 'A3'


def test_traverse_row_appends_row_segment(planner):
    segments = planner.plan((0.0, 2.0), 'row_03', 'A', TRAVERSE_ROW)
    assert segments[-1].segment_type == ROW_SEGMENT
    assert segments[-1].corridor_id == 'row_03'
    assert segments[-1].start_node == 'A3'
    assert segments[-1].goal_node == 'B3'
    assert segments[-1].target_heading == pytest.approx(0.0)
    assert segments[-1].expected_length == pytest.approx(20.0)


def test_dynamic_start_on_aisle(planner):
    segments = planner.plan((0.0, 3.5), 'row_03', 'A', ARRIVE_AT_ENTRY)
    assert segments[0].start_node == CURRENT_POSE
    assert segments[0].goal_node == 'A2'
    assert segments[0].expected_length == pytest.approx(1.5)
    assert segments[0].start_position[0] == pytest.approx(0.0)
    assert segments[0].start_position[1] == pytest.approx(3.5)
    assert segments[-1].goal_node == 'A3'


def test_dynamic_start_projects_onto_reference_line(planner):
    # Aligned with aisle_A (+Y), body width 0.26 and clearance 0.05 leave
    # 0.59 m of usable lateral offset in a 1.8 m aisle.
    start = SimpleNamespace(x=0.50, y=3.5, theta=3.1415926 / 2.0)
    segments = planner.plan(start, 'row_03', 'A', ARRIVE_AT_ENTRY)
    assert segments[0].start_node == CURRENT_POSE
    assert segments[0].start_position[0] == pytest.approx(0.0)
    assert segments[0].start_position[1] == pytest.approx(3.5)
    assert segments[0].expected_length == pytest.approx(1.5)


def test_dynamic_start_rejects_offset_that_hits_plants(planner):
    # Perpendicular to aisle_A: half length 0.35 + clearance 0.05 leave
    # only 0.50 m of centre offset; 0.60 m would put the nose in plants.
    start = SimpleNamespace(x=0.60, y=3.5, theta=0.0)
    with pytest.raises(PlanningError):
        planner.plan(start, 'row_03', 'A', ARRIVE_AT_ENTRY)


def test_dynamic_start_can_begin_mid_edge(planner):
    segments = planner.plan((20.0, 10.0), 'row_02', 'A', ARRIVE_AT_ENTRY)
    assert segments[0].start_node == CURRENT_POSE
    assert segments[0].goal_node == 'B3'
    assert segments[0].expected_length == pytest.approx(2.0)
    assert all(segment.corridor_id != 'row_02' for segment in segments)
    assert segments[-1].goal_node == 'A2'


def test_dynamic_start_rejects_off_map_pose(planner):
    with pytest.raises(PlanningError):
        planner.plan((5.0, 5.0), 'row_03', 'A', ARRIVE_AT_ENTRY)


def test_unknown_row(planner):
    with pytest.raises(PlanningError):
        planner.plan((0.0, 2.0), 'row_99', 'A', ARRIVE_AT_ENTRY)


def test_bad_entry_side(planner):
    with pytest.raises(PlanningError):
        planner.plan((0.0, 2.0), 'row_03', 'C', ARRIVE_AT_ENTRY)


def test_goal_node_must_match_row_and_side(planner):
    with pytest.raises(PlanningError):
        planner.plan((0.0, 2.0), 'row_03', 'A', ARRIVE_AT_ENTRY, 'B3')
    with pytest.raises(PlanningError):
        planner.plan((0.0, 2.0), 'row_03', 'A', ARRIVE_AT_ENTRY, 'A2')


def test_explicit_goal_node(planner):
    segments = planner.plan((0.0, 2.0), 'row_03', 'A', ARRIVE_AT_ENTRY, 'A3')
    assert segments[-1].goal_node == 'A3'


def test_transit_row_is_used_to_change_sides(planner):
    segments = planner.plan((20.0, 2.0), 'row_03', 'A', ARRIVE_AT_ENTRY)
    assert any(segment.segment_type == ROW_SEGMENT for segment in segments)
    assert segments[-1].goal_node == 'A3'


def test_non_traversable_row_cannot_be_transit(greenhouse, planner):
    greenhouse.rows['row_02'].traversable = False
    segments = planner.plan((20.0, 2.0), 'row_03', 'A', ARRIVE_AT_ENTRY)
    assert all(segment.corridor_id != 'row_02' for segment in segments)
    assert segments[-1].goal_node == 'A3'


def test_non_traversable_target_row(planner):
    planner.map.rows['row_03'].traversable = False
    with pytest.raises(PlanningError):
        planner.plan((0.0, 2.0), 'row_03', 'A', TRAVERSE_ROW)
    segments = planner.plan((0.0, 2.0), 'row_03', 'A', ARRIVE_AT_ENTRY)
    assert segments[-1].goal_node == 'A3'


def test_unreachable_when_no_row_is_traversable(planner):
    for row in planner.map.rows.values():
        row.traversable = False
    with pytest.raises(PlanningError):
        planner.plan((20.0, 2.0), 'row_03', 'A', ARRIVE_AT_ENTRY)


def test_start_already_at_goal_yields_empty_path(planner):
    segments = planner.plan((0.0, 8.0), 'row_03', 'A', ARRIVE_AT_ENTRY)
    assert segments == []


def test_planner_returns_pure_dataclass_segments(planner):
    segments = planner.plan((0.0, 2.0), 'row_03', 'A', TRAVERSE_ROW)
    assert all(isinstance(segment, PlannedSegment) for segment in segments)
    assert not isinstance(segments[0], PathSegment)
    assert isinstance(segments[0].start_position, tuple)
    assert isinstance(segments[0].goal_position, tuple)


def test_to_path_segment_converts_planned_segment_to_ros_message(planner):
    planned = planner.plan((0.0, 2.0), 'row_03', 'A', TRAVERSE_ROW)[0]
    message = to_path_segment(planned)
    assert isinstance(message, PathSegment)
    assert message.segment_id == planned.segment_id
    assert message.start_node == planned.start_node
    assert message.goal_node == planned.goal_node
    assert message.start_position.x == pytest.approx(
        planned.start_position[0])
    assert message.start_position.y == pytest.approx(
        planned.start_position[1])
    assert message.start_position.z == 0.0
    assert message.goal_position.x == pytest.approx(planned.goal_position[0])
    assert message.goal_position.y == pytest.approx(planned.goal_position[1])
    assert message.target_heading == pytest.approx(planned.target_heading)
    assert message.expected_length == pytest.approx(planned.expected_length)


def test_planner_reuses_static_adjacency_cache(planner, greenhouse):
    first = planner._static_adjacency(None)
    second = planner._static_adjacency(None)
    assert first is second
    greenhouse.rows['row_02'].traversable = False
    third = planner._static_adjacency(None)
    assert third is not first
    assert any(edge.corridor_id != 'row_02'
               for edges in third.values() for edge in edges)
