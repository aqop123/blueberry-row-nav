import math

import pytest

from blueberry_greenhouse_navigation.map.map_model import (
    MapValidationError,
    parse_map,
    wrap_to_pi,
)


def base_map():
    return {
        'greenhouse': {
            'frame_id': 'map',
            'origin_lla': [30.0, 120.0, 0.0],
            'aisles': [
                {'id': 'aisle_A', 'start': [0.0, 0.0], 'end': [0.0, 15.0],
                 'width': 1.8, 'reference_yaw': math.pi / 2.0,
                 'entry_tolerance': 0.15},
                {'id': 'aisle_B', 'start': [20.0, 0.0], 'end': [20.0, 15.0],
                 'width': 1.8, 'reference_yaw': math.pi / 2.0,
                 'entry_tolerance': 0.15},
            ],
            'rows': [
                {'id': 'row_01', 'entry_A': [0.0, 2.0],
                 'entry_B': [20.0, 2.0], 'heading_A_to_B': 0.0,
                 'heading_B_to_A': math.pi, 'row_width': 1.5,
                 'traversable': True},
                {'id': 'row_02', 'entry_A': [0.0, 5.0],
                 'entry_B': [20.0, 5.0], 'heading_A_to_B': 0.0,
                 'heading_B_to_A': math.pi, 'row_width': 1.5,
                 'traversable': False},
            ],
        }
    }


def test_parse_valid_map_and_node_ids():
    greenhouse = parse_map(base_map())
    assert greenhouse.frame_id == 'map'
    assert greenhouse.row_order() == ['row_01', 'row_02']
    assert greenhouse.node_id('row_01', 'A') == 'A1'
    assert greenhouse.node_id('row_02', 'B') == 'B2'
    assert greenhouse.node_position('B2') == (20.0, 5.0)


def test_aisle_edges_follow_entry_order():
    greenhouse = parse_map(base_map())
    edges = greenhouse.aisle_edges()
    assert ('aisle_A', 'A1', 'A2', pytest.approx(3.0)) in edges
    assert ('aisle_B', 'B1', 'B2', pytest.approx(3.0)) in edges


def test_non_traversable_row_is_not_a_row_edge():
    greenhouse = parse_map(base_map())
    edges = greenhouse.row_edges()
    assert len(edges) == 1
    assert edges[0][0] == 'row_01'


def test_aisle_projection_signs():
    greenhouse = parse_map(base_map())
    aisle = greenhouse.aisles['aisle_A']
    s, lateral = aisle.project((1.0, 4.0))
    assert s == pytest.approx(4.0)
    assert lateral == pytest.approx(-1.0)  # right of +Y is negative


def test_entry_off_aisle_is_rejected():
    data = base_map()
    data['greenhouse']['rows'][0]['entry_A'] = [0.5, 2.0]
    with pytest.raises(MapValidationError, match='entry_A'):
        parse_map(data)


def test_heading_mismatch_is_rejected():
    data = base_map()
    data['greenhouse']['rows'][0]['heading_A_to_B'] = 0.5
    with pytest.raises(MapValidationError, match='heading_A_to_B'):
        parse_map(data)


def test_duplicate_ids_and_nan_are_rejected():
    data = base_map()
    data['greenhouse']['rows'][1]['id'] = 'row_01'
    with pytest.raises(MapValidationError, match='duplicate row id'):
        parse_map(data)

    data = base_map()
    data['greenhouse']['rows'][0]['entry_A'] = [float('nan'), 2.0]
    with pytest.raises(MapValidationError, match='NaN'):
        parse_map(data)


def test_only_two_aisles_allowed():
    data = base_map()
    data['greenhouse']['aisles'].pop()
    with pytest.raises(MapValidationError, match='two aisles'):
        parse_map(data)


def test_wrap_to_pi():
    assert wrap_to_pi(3.0 * math.pi) == pytest.approx(math.pi)
    assert wrap_to_pi(-3.0 * math.pi) == pytest.approx(-math.pi)
