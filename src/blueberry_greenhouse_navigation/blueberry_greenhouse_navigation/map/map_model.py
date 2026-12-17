"""Greenhouse topology and geometry model with strict validation."""

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import yaml

Point = Tuple[float, float]


class MapValidationError(ValueError):
    """Raised when the greenhouse YAML is structurally or geometrically bad."""


def wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _finite(value) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def _number(value, name: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise MapValidationError(
            f'{name} must be a finite number (no NaN/Inf)') from exc
    if not math.isfinite(number):
        raise MapValidationError(f'{name} contains NaN/Inf')
    return number


def _point(value, name: str) -> Point:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise MapValidationError(f'{name} must be [x, y]')
    x = _number(value[0], name)
    y = _number(value[1], name)
    return x, y


def _positive(value, name: str) -> float:
    number = _number(value, name)
    if number <= 0.0:
        raise MapValidationError(f'{name} must be > 0')
    return number


@dataclass
class Aisle:
    id: str
    start: Point
    end: Point
    width: float
    reference_yaw: float
    entry_tolerance: float = 0.15

    @property
    def length(self) -> float:
        return math.hypot(self.end[0] - self.start[0],
                          self.end[1] - self.start[1])

    @property
    def direction(self) -> float:
        return math.atan2(self.end[1] - self.start[1],
                          self.end[0] - self.start[0])

    @property
    def unit(self) -> Point:
        length = self.length
        if length <= 1e-12:
            return 1.0, 0.0
        return ((self.end[0] - self.start[0]) / length,
                (self.end[1] - self.start[1]) / length)

    @property
    def normal(self) -> Point:
        """Left-hand normal of the reference direction."""
        ux, uy = self.unit
        return -uy, ux

    def project(self, point: Point) -> Tuple[float, float]:
        """Return (along-line distance s, signed lateral offset)."""
        ux, uy = self.unit
        nx, ny = self.normal
        dx = point[0] - self.start[0]
        dy = point[1] - self.start[1]
        return dx * ux + dy * uy, dx * nx + dy * ny

    def projected_point(self, point: Point) -> Point:
        s, _ = self.project(point)
        ux, uy = self.unit
        return self.start[0] + s * ux, self.start[1] + s * uy

    def lateral_distance(self, point: Point) -> float:
        return abs(self.project(point)[1])

    def contains(self, point: Point, margin: float = 0.0) -> bool:
        s, lateral = self.project(point)
        return (-margin <= s <= self.length + margin
                and abs(lateral) <= self.width / 2.0 + margin)

    def to_dict(self) -> dict:
        return {
            'id': self.id,
            'start': list(self.start),
            'end': list(self.end),
            'width': self.width,
            'reference_yaw': self.reference_yaw,
            'entry_tolerance': self.entry_tolerance,
        }


@dataclass
class Row:
    id: str
    entry_A: Point
    entry_B: Point
    heading_A_to_B: float
    heading_B_to_A: float
    row_width: float
    traversable: bool = True

    @property
    def length(self) -> float:
        return math.hypot(self.entry_B[0] - self.entry_A[0],
                          self.entry_B[1] - self.entry_A[1])

    @property
    def direction(self) -> float:
        return math.atan2(self.entry_B[1] - self.entry_A[1],
                          self.entry_B[0] - self.entry_A[0])

    @property
    def unit(self) -> Point:
        length = self.length
        if length <= 1e-12:
            return 1.0, 0.0
        return ((self.entry_B[0] - self.entry_A[0]) / length,
                (self.entry_B[1] - self.entry_A[1]) / length)

    def entry(self, side: str) -> Point:
        side = side.strip().upper()
        if side == 'A':
            return self.entry_A
        if side == 'B':
            return self.entry_B
        raise ValueError(f'unknown row side: {side!r}')

    def heading(self, from_side: str) -> float:
        side = from_side.strip().upper()
        if side == 'A':
            return self.heading_A_to_B
        if side == 'B':
            return self.heading_B_to_A
        raise ValueError(f'unknown row side: {side!r}')

    def to_dict(self) -> dict:
        return {
            'id': self.id,
            'entry_A': list(self.entry_A),
            'entry_B': list(self.entry_B),
            'heading_A_to_B': self.heading_A_to_B,
            'heading_B_to_A': self.heading_B_to_A,
            'row_width': self.row_width,
            'traversable': self.traversable,
        }


@dataclass
class GreenhouseMap:
    frame_id: str
    origin_lla: Tuple[float, float, float]
    aisles: Dict[str, Aisle]
    rows: Dict[str, Row]
    source: dict = field(default_factory=dict)

    # ---------------------------------------------------------------- lookup
    def aisle_for_side(self, side: str) -> Aisle:
        side = side.strip().upper()
        if side == 'A':
            return self.aisles['aisle_A']
        if side == 'B':
            return self.aisles['aisle_B']
        raise ValueError(f'unknown side: {side!r}')

    @staticmethod
    def opposite_side(side: str) -> str:
        side = side.strip().upper()
        if side == 'A':
            return 'B'
        if side == 'B':
            return 'A'
        raise ValueError(f'unknown side: {side!r}')

    def row_order(self) -> List[str]:
        """Row IDs ordered along aisle_A, which defines the A1..An node IDs."""
        aisle = self.aisles['aisle_A']
        return sorted(
            self.rows,
            key=lambda row_id: (
                aisle.project(self.rows[row_id].entry_A)[0], row_id))

    def node_id(self, row_id: str, side: str) -> str:
        side = side.strip().upper()
        if row_id not in self.rows:
            raise KeyError(f'unknown row: {row_id}')
        if side not in ('A', 'B'):
            raise ValueError(f'unknown side: {side!r}')
        index = self.row_order().index(row_id) + 1
        return f'{side}{index}'

    def node_position(self, node_id: str) -> Point:
        row_id, side = self.node_row_side(node_id)
        return self.rows[row_id].entry(side)

    def node_row_side(self, node_id: str) -> Tuple[str, str]:
        text = node_id.strip().upper()
        if len(text) < 2 or text[0] not in ('A', 'B'):
            raise KeyError(f'unknown node: {node_id}')
        try:
            index = int(text[1:])
        except ValueError as exc:
            raise KeyError(f'unknown node: {node_id}') from exc
        order = self.row_order()
        if index < 1 or index > len(order):
            raise KeyError(f'unknown node: {node_id}')
        return order[index - 1], text[0]

    def nodes(self) -> Dict[str, Point]:
        result = {}
        for row_id in self.rows:
            for side in ('A', 'B'):
                result[self.node_id(row_id, side)] = self.rows[row_id].entry(
                    side)
        return result

    def aisle_edges(self) -> List[Tuple[str, str, str, float]]:
        """Return (aisle_id, node_a, node_b, length) for adjacent entries."""
        result = []
        for aisle_id, aisle in self.aisles.items():
            side = 'A' if aisle_id == 'aisle_A' else 'B'
            entries = []
            for row_id, row in self.rows.items():
                point = row.entry(side)
                entries.append((aisle.project(point)[0],
                                self.node_id(row_id, side), point))
            entries.sort(key=lambda item: (item[0], item[1]))
            for first, second in zip(entries, entries[1:]):
                length = math.hypot(
                    second[2][0] - first[2][0], second[2][1] - first[2][1])
                result.append((aisle_id, first[1], second[1], length))
        return result

    def row_edges(self) -> List[Tuple[str, str, str, float]]:
        """Return (row_id, node_A, node_B, length) for traversable rows."""
        result = []
        for row_id, row in self.rows.items():
            if not row.traversable:
                continue
            result.append((row_id, self.node_id(row_id, 'A'),
                           self.node_id(row_id, 'B'), row.length))
        return result

    def nearest_entry(self, point: Point, side: str,
                      max_distance: Optional[float] = None
                      ) -> Optional[Tuple[str, float]]:
        best = None
        for row_id, row in self.rows.items():
            distance = math.hypot(point[0] - row.entry(side)[0],
                                  point[1] - row.entry(side)[1])
            if best is None or distance < best[1]:
                best = (row_id, distance)
        if best is None:
            return None
        if max_distance is not None and best[1] > max_distance:
            return None
        return best

    def closest_aisle(self, point: Point) -> Tuple[Aisle, float, float]:
        best = None
        for aisle in self.aisles.values():
            s, lateral = aisle.project(point)
            distance = abs(lateral)
            if best is None or distance < best[1]:
                best = (aisle, distance, s)
        if best is None:
            raise MapValidationError('map has no aisle')
        return best

    def aisle_contains(self, point: Point, aisle_id: str,
                       margin: float = 0.0) -> bool:
        return self.aisles[aisle_id].contains(point, margin)

    def row_remaining(self, point: Point, row_id: str,
                      from_side: str) -> float:
        row = self.rows[row_id]
        ux, uy = row.unit
        start = row.entry(from_side)
        s = (point[0] - start[0]) * ux + (point[1] - start[1]) * uy
        return row.length - s

    def to_dict(self) -> dict:
        return {
            'frame_id': self.frame_id,
            'origin_lla': list(self.origin_lla),
            'aisles': [aisle.to_dict()
                       for aisle in self.aisles.values()],
            'rows': [row.to_dict() for row in self.rows.values()],
            'nodes': {node: list(point)
                      for node, point in self.nodes().items()},
            'row_order': self.row_order(),
        }

    # -------------------------------------------------------------- validate
    def validate(self, heading_tolerance: float = 0.05) -> None:
        errors: List[str] = []
        if not self.frame_id:
            errors.append('frame_id must not be empty')
        if len(self.origin_lla) != 3 or not all(
                _finite(value) for value in self.origin_lla):
            errors.append('origin_lla must contain three finite values')
        elif not -90.0 <= self.origin_lla[0] <= 90.0:
            errors.append('origin_lla latitude out of range')
        elif not -180.0 <= self.origin_lla[1] <= 180.0:
            errors.append('origin_lla longitude out of range')

        if set(self.aisles) != {'aisle_A', 'aisle_B'}:
            errors.append(
                'exactly two aisles aisle_A and aisle_B are required')
        for aisle_id, aisle in self.aisles.items():
            if aisle.length <= 1e-6:
                errors.append(f'{aisle_id}: reference line length must be > 0')
            if not math.isfinite(aisle.width) or aisle.width <= 0.0:
                errors.append(f'{aisle_id}: width must be > 0')
            if not math.isfinite(aisle.entry_tolerance) \
                    or aisle.entry_tolerance < 0.0:
                errors.append(f'{aisle_id}: entry_tolerance must be >= 0')
            if not math.isfinite(aisle.reference_yaw):
                errors.append(f'{aisle_id}: reference_yaw must be finite')
            elif aisle.length > 1e-6:
                delta = abs(wrap_to_pi(
                    aisle.reference_yaw - aisle.direction))
                if delta > heading_tolerance:
                    errors.append(
                        f'{aisle_id}: reference_yaw does not match the '
                        f'reference line direction (delta={delta:.4f} rad)')

        if not self.rows:
            errors.append('at least one row is required')
        for row_id, row in self.rows.items():
            if row.length <= 1e-6:
                errors.append(f'{row_id}: entry_A and entry_B coincide')
            if not math.isfinite(row.row_width) or row.row_width <= 0.0:
                errors.append(f'{row_id}: row_width must be > 0')
            if not (math.isfinite(row.heading_A_to_B)
                    and math.isfinite(row.heading_B_to_A)):
                errors.append(f'{row_id}: row headings must be finite')
            delta_ab = abs(wrap_to_pi(row.heading_A_to_B - row.direction))
            if delta_ab > heading_tolerance:
                errors.append(
                    f'{row_id}: heading_A_to_B is not aligned with '
                    f'entry_A->entry_B (delta={delta_ab:.4f} rad)')
            delta_ba = abs(wrap_to_pi(
                row.heading_B_to_A - (row.direction + math.pi)))
            if delta_ba > heading_tolerance:
                errors.append(
                    f'{row_id}: heading_B_to_A is not aligned with '
                    f'entry_B->entry_A (delta={delta_ba:.4f} rad)')

            for side, aisle_id in (('A', 'aisle_A'), ('B', 'aisle_B')):
                if aisle_id not in self.aisles:
                    continue
                aisle = self.aisles[aisle_id]
                s, lateral = aisle.project(row.entry(side))
                tolerance = aisle.entry_tolerance
                if abs(lateral) > tolerance:
                    errors.append(
                        f'{row_id}: entry_{side} is {abs(lateral):.3f} m '
                        f'from {aisle_id} centreline (tol={tolerance:.3f})')
                if s < -tolerance or s > aisle.length + tolerance:
                    errors.append(
                        f'{row_id}: entry_{side} projects outside '
                        f'{aisle_id} (s={s:.3f}, L={aisle.length:.3f})')

        if errors:
            raise MapValidationError('; '.join(errors))


def parse_map(data: dict) -> GreenhouseMap:
    if not isinstance(data, dict):
        raise MapValidationError('map root must be a mapping')
    root = data.get('greenhouse', data)
    if not isinstance(root, dict):
        raise MapValidationError('greenhouse section must be a mapping')

    frame_id = str(root.get('frame_id', 'map'))
    origin = root.get('origin_lla')
    if not isinstance(origin, (list, tuple)) or len(origin) != 3:
        raise MapValidationError('origin_lla must be [lat, lon, alt]')
    origin_lla = tuple(_number(origin[index], f'origin_lla[{index}]')
                       for index in range(3))

    aisles: Dict[str, Aisle] = {}
    for entry in root.get('aisles', []) or []:
        if not isinstance(entry, dict):
            raise MapValidationError('each aisle must be a mapping')
        aisle_id = str(entry.get('id', '')).strip()
        if not aisle_id:
            raise MapValidationError('aisle id must not be empty')
        if aisle_id in aisles:
            raise MapValidationError(f'duplicate aisle id: {aisle_id}')
        aisles[aisle_id] = Aisle(
            id=aisle_id,
            start=_point(entry.get('start'), f'{aisle_id}.start'),
            end=_point(entry.get('end'), f'{aisle_id}.end'),
            width=_positive(entry.get('width'), f'{aisle_id}.width'),
            reference_yaw=_number(entry.get('reference_yaw', 0.0),
                                  f'{aisle_id}.reference_yaw'),
            entry_tolerance=_number(entry.get('entry_tolerance', 0.15),
                                    f'{aisle_id}.entry_tolerance'),
        )

    rows: Dict[str, Row] = {}
    for entry in root.get('rows', []) or []:
        if not isinstance(entry, dict):
            raise MapValidationError('each row must be a mapping')
        row_id = str(entry.get('id', '')).strip()
        if not row_id:
            raise MapValidationError('row id must not be empty')
        if row_id in rows:
            raise MapValidationError(f'duplicate row id: {row_id}')
        rows[row_id] = Row(
            id=row_id,
            entry_A=_point(entry.get('entry_A'), f'{row_id}.entry_A'),
            entry_B=_point(entry.get('entry_B'), f'{row_id}.entry_B'),
            heading_A_to_B=_number(entry.get('heading_A_to_B', 0.0),
                                   f'{row_id}.heading_A_to_B'),
            heading_B_to_A=_number(entry.get('heading_B_to_A', math.pi),
                                   f'{row_id}.heading_B_to_A'),
            row_width=_positive(entry.get('row_width'),
                                f'{row_id}.row_width'),
            traversable=bool(entry.get('traversable', True)),
        )

    greenhouse = GreenhouseMap(
        frame_id=frame_id,
        origin_lla=origin_lla,
        aisles=aisles,
        rows=rows,
        source=root,
    )
    greenhouse.validate()
    return greenhouse


def load_map(path: str) -> GreenhouseMap:
    with open(path, 'r', encoding='utf-8') as handle:
        data = yaml.safe_load(handle)
    return parse_map(data)
