"""Topology based global planning over the greenhouse map."""

import heapq
import math
from dataclasses import dataclass
from typing import Tuple

from blueberry_greenhouse_navigation.common.geometry import wrap_to_pi
from blueberry_greenhouse_navigation.map.map_model import GreenhouseMap

CURRENT_POSE = 'CURRENT_POSE'

AISLE_SEGMENT = 0
ROW_SEGMENT = 1

ARRIVE_AT_ENTRY = 0
TRAVERSE_ROW = 1


class PlanningError(ValueError):
    """Raised when a plan cannot be produced."""


@dataclass(frozen=True)
class PlannedSegment:
    """ROS-free path segment returned by :class:`TopologyPlanner`."""

    segment_id: str
    segment_type: int
    corridor_id: str
    start_node: str
    goal_node: str
    start_position: Tuple[float, float]
    goal_position: Tuple[float, float]
    target_heading: float
    expected_length: float


class _Edge:
    __slots__ = ('goal_node', 'length', 'segment_type', 'corridor_id',
                 'start_node', 'start_position', 'goal_position', 'heading')

    def __init__(self, goal_node, length, segment_type, corridor_id,
                 start_node, start_position, goal_position, heading):
        self.goal_node = goal_node
        self.length = length
        self.segment_type = segment_type
        self.corridor_id = corridor_id
        self.start_node = start_node
        self.start_position = start_position
        self.goal_position = goal_position
        self.heading = wrap_to_pi(heading)


def _distance(first, second):
    return math.hypot(second[0] - first[0], second[1] - first[1])


class TopologyPlanner:
    """Dijkstra planner supporting a footprint-aware dynamic aisle start."""

    def __init__(self, greenhouse_map: GreenhouseMap,
                 robot_half_width: float = 0.26,
                 robot_half_length: float = 0.35,
                 aisle_start_clearance: float = 0.05):
        self.map = greenhouse_map
        self.robot_half_width = float(robot_half_width)
        self.robot_half_length = float(robot_half_length)
        self.aisle_start_clearance = float(aisle_start_clearance)
        for name, value, allow_zero in (
                ('robot_half_width', self.robot_half_width, False),
                ('robot_half_length', self.robot_half_length, False),
                ('aisle_start_clearance', self.aisle_start_clearance, True)):
            if not math.isfinite(value) or value < 0.0 \
                    or (not allow_zero and value == 0.0):
                raise ValueError(
                    f'TopologyPlanner.{name} must be finite and '
                    f'{" >= 0" if allow_zero else "> 0"} (got {value!r})')
        self._adjacency_cache = {}

    # ------------------------------------------------------------- footprint
    def _footprint_extents(self, aisle, yaw):
        """Return (normal, along-line) half-extents of the rotated footprint."""
        body_radius = math.hypot(self.robot_half_length,
                                 self.robot_half_width)
        if not math.isfinite(yaw):
            return body_radius, body_radius
        delta = yaw - aisle.direction
        normal = (self.robot_half_length * abs(math.sin(delta))
                  + self.robot_half_width * abs(math.cos(delta)))
        along = (self.robot_half_length * abs(math.cos(delta))
                 + self.robot_half_width * abs(math.sin(delta)))
        return normal, along

    # ------------------------------------------------------------- public API
    def plan(self, start, target_row_id: str, entry_side: str,
             task_mode: int, goal_node: str = ''):
        """Return the ordered PlannedSegment list for one navigation task."""
        if target_row_id not in self.map.rows:
            raise PlanningError(f'unknown target row: {target_row_id}')
        side = entry_side.strip().upper()
        if side not in ('A', 'B'):
            raise PlanningError(f'unknown entry side: {entry_side!r}')
        if task_mode not in (ARRIVE_AT_ENTRY, TRAVERSE_ROW):
            raise PlanningError(f'unknown task mode: {task_mode}')
        row = self.map.rows[target_row_id]
        if task_mode == TRAVERSE_ROW and not row.traversable:
            raise PlanningError(
                f'row {target_row_id} is not traversable')

        if goal_node:
            goal = goal_node.strip().upper()
            try:
                goal_row, goal_side = self.map.node_row_side(goal)
            except (KeyError, ValueError) as exc:
                raise PlanningError(str(exc)) from exc
            if goal_row != target_row_id:
                raise PlanningError(
                    f'goal node {goal} does not belong to {target_row_id}')
            if goal_side != side:
                raise PlanningError(
                    f'goal node {goal} is on side {goal_side}, '
                    f'expected {side}')
        else:
            goal = self.map.node_id(target_row_id, side)

        if start is None:
            raise PlanningError('start pose is required')
        if hasattr(start, 'x') and hasattr(start, 'y'):
            start_xy = (float(start.x), float(start.y))
            start_yaw = float(getattr(start, 'theta', float('nan')))
        else:
            start_xy = (float(start[0]), float(start[1]))
            start_yaw = float(start[2]) if len(start) > 2 else float('nan')
        if not (math.isfinite(start_xy[0]) and math.isfinite(start_xy[1])):
            raise PlanningError('start pose contains NaN/Inf')

        start_node, dynamic_edges = self._resolve_start(start_xy, start_yaw)
        adjacency = self._build_adjacency(
            exclude_row=target_row_id, dynamic_edges=dynamic_edges,
            start_node=start_node)

        node_path = self._dijkstra(adjacency, start_node, goal)
        segments = self._edges_to_segments(node_path)

        if task_mode == TRAVERSE_ROW:
            segments.append(self._row_segment(target_row_id, side))
        return segments

    # ------------------------------------------------------------------ start
    def _resolve_start(self, point, yaw=float('nan')):
        """Return (node_id, dynamic_edges) for the requested start pose."""
        nodes = self.map.nodes()
        best_node = None
        best_distance = None
        for node_id, position in nodes.items():
            distance = _distance(point, position)
            if best_distance is None or distance < best_distance:
                best_node = node_id
                best_distance = distance

        candidates = []
        for aisle in self.map.aisles.values():
            s, lateral = aisle.project(point)
            normal_extent, along_extent = self._footprint_extents(aisle, yaw)
            lateral_limit = max(
                0.0,
                aisle.width / 2.0 - normal_extent
                - self.aisle_start_clearance)
            along_min = along_extent + self.aisle_start_clearance
            along_max = aisle.length - along_min
            if (abs(lateral) <= lateral_limit
                    and along_min <= s <= along_max):
                if (best_node is not None
                        and best_distance <= aisle.entry_tolerance):
                    return best_node, []
                candidates.append((abs(lateral), aisle, s))
        if not candidates:
            raise PlanningError(
                'start pose is outside every public aisle')

        candidates.sort(key=lambda item: (item[0], item[1].id))
        _, aisle, s = candidates[0]
        # The temporary start lives on the aisle reference line; the
        # controller starts from the centreline rather than a diagonal.
        reference_point = aisle.projected_point(point)
        return CURRENT_POSE, self._dynamic_edges(
            aisle, reference_point, s)

    def _dynamic_edges(self, aisle, point, s):
        """Split the aisle edge containing ``point`` around a temp node."""
        entries = []
        for node_id, position in self.map.nodes().items():
            entry_s, _ = aisle.project(position)
            if aisle.contains(position):
                entries.append((entry_s, node_id, position))
        entries.sort(key=lambda item: (item[0], item[1]))
        if not entries:
            raise PlanningError(
                f'{aisle.id} has no entry nodes to attach to')

        left = None
        right = None
        for entry_s, node_id, position in entries:
            if entry_s <= s:
                left = (entry_s, node_id, position)
            elif right is None:
                right = (entry_s, node_id, position)

        edges = []
        for entry in (left, right):
            if entry is None:
                continue
            _, node_id, position = entry
            edges.append((node_id, _Edge(
                goal_node=node_id,
                length=_distance(point, position),
                segment_type=AISLE_SEGMENT,
                corridor_id=aisle.id,
                start_node=CURRENT_POSE,
                start_position=point,
                goal_position=position,
                heading=math.atan2(position[1] - point[1],
                                   position[0] - point[0]))))
        if not edges:
            raise PlanningError(
                f'cannot attach dynamic start to {aisle.id}')
        return edges

    # -------------------------------------------------------------- topology
    def _add_bidirectional(self, adjacency, node_a, node_b, length,
                           segment_type, corridor_id,
                           heading_ab, heading_ba=None):
        pos_a = self.map.node_position(node_a)
        pos_b = self.map.node_position(node_b)
        if heading_ba is None:
            heading_ba = wrap_to_pi(heading_ab + math.pi)
        adjacency.setdefault(node_a, []).append(_Edge(
            goal_node=node_b, length=length,
            segment_type=segment_type, corridor_id=corridor_id,
            start_node=node_a, start_position=pos_a,
            goal_position=pos_b, heading=heading_ab))
        adjacency.setdefault(node_b, []).append(_Edge(
            goal_node=node_a, length=length,
            segment_type=segment_type, corridor_id=corridor_id,
            start_node=node_b, start_position=pos_b,
            goal_position=pos_a, heading=heading_ba))

    def _static_adjacency(self, exclude_row):
        signature = tuple(sorted(
            (row_id, bool(row.traversable))
            for row_id, row in self.map.rows.items()))
        key = (exclude_row, signature)
        cached = self._adjacency_cache.get(key)
        if cached is not None:
            return cached

        adjacency = {}
        for aisle_id, node_a, node_b, length in self.map.aisle_edges():
            pos_a = self.map.node_position(node_a)
            pos_b = self.map.node_position(node_b)
            heading = math.atan2(pos_b[1] - pos_a[1],
                                 pos_b[0] - pos_a[0])
            self._add_bidirectional(
                adjacency, node_a, node_b, length,
                AISLE_SEGMENT, aisle_id, heading)

        for row_id, node_a, node_b, length in self.map.row_edges():
            if row_id == exclude_row:
                continue
            row = self.map.rows[row_id]
            side_a = self.map.node_row_side(node_a)[1]
            side_b = self.map.node_row_side(node_b)[1]
            self._add_bidirectional(
                adjacency, node_a, node_b, length, ROW_SEGMENT, row_id,
                row.heading(side_a), row.heading(side_b))

        self._adjacency_cache[key] = adjacency
        return adjacency

    def _build_adjacency(self, exclude_row, dynamic_edges, start_node):
        static = self._static_adjacency(exclude_row)
        adjacency = {
            node: list(edges) for node, edges in static.items()
        }
        for goal_node, edge in dynamic_edges:
            adjacency.setdefault(start_node, []).append(edge)
        return adjacency

    def _dijkstra(self, adjacency, start_node, goal_node):
        if start_node == goal_node:
            return []
        distances = {start_node: 0.0}
        previous = {}
        queue = [(0.0, start_node)]
        while queue:
            cost, node = heapq.heappop(queue)
            if node == goal_node:
                break
            if cost > distances.get(node, math.inf):
                continue
            for edge in adjacency.get(node, []):
                new_cost = cost + edge.length
                if new_cost + 1e-9 < distances.get(edge.goal_node, math.inf):
                    distances[edge.goal_node] = new_cost
                    previous[edge.goal_node] = (node, edge)
                    heapq.heappush(queue, (new_cost, edge.goal_node))
        if goal_node not in distances:
            raise PlanningError(
                f'no topological path from {start_node} to {goal_node}')

        path = []
        node = goal_node
        while node != start_node:
            source, edge = previous[node]
            path.append(edge)
            node = source
        path.reverse()
        return path

    # -------------------------------------------------------------- segments
    def _edges_to_segments(self, edges):
        return [
            PlannedSegment(
                segment_id=f'{edge.start_node}_to_{edge.goal_node}',
                segment_type=edge.segment_type,
                corridor_id=edge.corridor_id,
                start_node=edge.start_node,
                goal_node=edge.goal_node,
                start_position=(float(edge.start_position[0]),
                                float(edge.start_position[1])),
                goal_position=(float(edge.goal_position[0]),
                               float(edge.goal_position[1])),
                target_heading=float(edge.heading),
                expected_length=float(edge.length))
            for edge in edges
        ]

    def _row_segment(self, row_id, from_side):
        row = self.map.rows[row_id]
        start = row.entry(from_side)
        goal_side = GreenhouseMap.opposite_side(from_side)
        goal = row.entry(goal_side)
        return PlannedSegment(
            segment_id=f'{self.map.node_id(row_id, from_side)}'
                       f'_to_{self.map.node_id(row_id, goal_side)}',
            segment_type=ROW_SEGMENT,
            corridor_id=row_id,
            start_node=self.map.node_id(row_id, from_side),
            goal_node=self.map.node_id(row_id, goal_side),
            start_position=(float(start[0]), float(start[1])),
            goal_position=(float(goal[0]), float(goal[1])),
            target_heading=wrap_to_pi(row.heading(from_side)),
            expected_length=float(row.length))
