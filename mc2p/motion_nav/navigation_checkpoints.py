"""Checkpoints on admitted ground routes and their observed passage."""
from __future__ import annotations

from dataclasses import dataclass, replace
import math

from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.actions.walk import is_ordinary_walk_segment
from mc2p.motion_nav.route_risk import complete_route_geometry
from mc2p.motion_nav.support_surfaces import query_standable_connection, query_support_surfaces
from mc2p.motion_nav.world_model import BlockGeometry, BlockPos, CellKnowledge, WorldQueryCache


CHECKPOINT_SPACING_BLOCKS = 8.
GATE_HALF_WIDTH_MAX = 1.5
_HEIGHT_TOLERANCE = .08
_EPSILON = 1.e-9

Position = tuple[float, float, float]
_Fact = tuple[BlockPos, CellKnowledge, BlockGeometry | None]


def _horizontal(a, b):
    return math.hypot(b[0] - a[0], b[2] - a[2])


def body_displaced(previous_position, position, previous_tick, tick):
    elapsed_ticks = 1 if previous_tick is None or tick is None else max(1, tick - previous_tick)
    return (previous_position is not None
            and _horizontal(previous_position, position) > elapsed_ticks)


def _fact_at(world, position):
    fact = world.cell(position)
    return position, fact.knowledge, fact.block


def gate_width(world, point, direction):
    dx, dz = direction

    def clear(offset):
        x, y, z = point[0] - dz * offset, point[1], point[2] + dx * offset
        feet = math.floor(y)
        for cx in range(math.floor(x - .3), math.ceil(x + .3 - _EPSILON)):
            for cz in range(math.floor(z - .3), math.ceil(z + .3 - _EPSILON)):
                if world.cell((cx, feet - 1, cz)).knowledge is CellKnowledge.AIR:
                    return False
                for cy in (feet, feet + 1):
                    fact = world.cell((cx, cy, cz))
                    if fact.block is not None and fact.block.collision_kind != "empty":
                        return False
        return True

    widths = [0., 0.]
    if clear(0.):
        for side, sign in enumerate((-1, 1)):
            for step in range(1, math.floor(GATE_HALF_WIDTH_MAX / .25) + 1):
                offset = sign * step * .25
                if not clear(offset):
                    break
                widths[side] = offset
    return tuple(widths)


@dataclass(frozen=True, slots=True)
class NavigationCheckpoint:
    gate_id: int
    point: Position
    direction: tuple[float, float]
    half_width: tuple[float, float]
    route_id: str
    dependencies: tuple[_Fact, ...] = ()

    def contains(self, position):
        return (abs(position[1] - self.point[1]) <= _HEIGHT_TOLERANCE
                and abs(position[0] - self.point[0]) <= .5
                and abs(position[2] - self.point[2]) <= .5)

    def crosses(self, start, end):
        return self.crossing_fraction(start, end) is not None

    def crossing_fraction(self, start, end):
        fraction = self._horizontal_crossing_fraction(start, end)
        if fraction is None:
            return None
        height = start[1] + fraction * (end[1] - start[1])
        return fraction if abs(height - self.point[1]) <= _HEIGHT_TOLERANCE else None

    def _horizontal_crossing_fraction(self, start, end):
        px, _, pz = self.point
        ax, az = start[0] - px, start[2] - pz
        bx, bz = end[0] - px, end[2] - pz
        if self.half_width == (0., 0.):
            length2 = ax * ax + az * az
            if length2 <= .09 + _EPSILON:
                return 0.
            dx, dz = bx - ax, bz - az
            squared = dx * dx + dz * dz
            if squared <= _EPSILON:
                return None
            dot = ax * dx + az * dz
            closest = max(0., min(1., -dot / squared))
            if math.hypot(ax + closest * dx, az + closest * dz) > .3 + _EPSILON:
                return None
            return max(0., min(1., (-dot - math.sqrt(max(0., dot * dot - squared * (length2 - .09)))) / squared))

        dx, dz = self.direction
        first, last = ax * dx + az * dz, bx * dx + bz * dz
        left, right = self.half_width
        first_offset, last_offset = -dz * ax + dx * az, -dz * bx + dx * bz
        if abs(first - last) <= _EPSILON:
            if abs(first) > _EPSILON or max(first_offset, last_offset) < left - _EPSILON:
                return None
            if min(first_offset, last_offset) > right + _EPSILON:
                return None
            if left <= first_offset <= right or abs(first_offset - last_offset) <= _EPSILON:
                return 0.
            edge = left if first_offset < left else right
            return max(0., min(1., (edge - first_offset) / (last_offset - first_offset)))
        fraction = first / (first - last)
        offset = first_offset + fraction * (last_offset - first_offset)
        if -_EPSILON <= fraction <= 1. + _EPSILON and left - _EPSILON <= offset <= right + _EPSILON:
            return max(0., min(1., fraction))
        return None


@dataclass(frozen=True, slots=True)
class NavigationCheckpointSnapshot:
    pending: tuple[NavigationCheckpoint, ...]
    events: tuple[dict, ...]


def _tick(frame):
    movement_tick = frame.body.movement_tick_id
    return frame.body.sequence_id if movement_tick is None else movement_tick


def _route_legs(route, start, proved_legs):
    if proved_legs is None:
        _, parts = complete_route_geometry(route, start)
        legs = ((first, end, is_ordinary_walk_segment(action))
                for action, part in zip(route.action_route.actions, parts)
                for first, end in zip(part, part[1:]))
    else:
        points = (start, *(point for _, point, _ in proved_legs))
        legs = ((first, end, True) for first, end in zip(points, points[1:]))
    along = 0.
    for first, end, ordinary in legs:
        length = math.dist(first, end)
        if length > _EPSILON:
            yield first, end, along, length, ordinary and abs(first[1] - end[1]) <= _EPSILON
            along += length


def _standing_facts(world, cache, point, ground_profile):
    x, y, z = point
    support = query_support_surfaces(world, math.floor(x), math.floor(z), y, y,
                                    query_cache=cache)
    for surface in support.surfaces:
        connected = query_standable_connection(world, surface, point, None,
                                                query_cache=cache, ground_profile=ground_profile)
        if connected.status is QueryStatus.FEASIBLE:
            return tuple(_fact_at(world, cell)
                         for cell in sorted(set(connected.dependencies) | set(surface.dependencies)))
    return None


class NavigationCheckpoints:
    """Record admitted ground checkpoints independently of goal and input handoff."""

    def __init__(self):
        self._pending = []
        self._events = []
        self._serial = 0
        self._last_issued = None
        self._previous_position = None
        self._previous_tick = None
        self._previous_grounded = False
        self._geometry_revision = None
        self._distance_since_passage = 0.

    @property
    def has_pending(self):
        return bool(self._pending)

    @property
    def snapshot(self):
        return NavigationCheckpointSnapshot(tuple(self._pending),
                                            tuple(dict(event) for event in self._events))

    def _record(self, kind, gate, frame, reason=None, *, previous=None):
        self._events.append(dict(
            tick=_tick(frame), type=kind, reason=reason, gate_id=gate.gate_id,
            point=gate.point, direction=gate.direction, half_width=gate.half_width,
            body_position=frame.body.position, route_id=gate.route_id,
            has_previous=previous is not None,
            previous_checkpoint_id=None if previous is None else previous.gate_id,
        ))

    def clear(self, frame, reason='destination_changed'):
        if self._pending and reason in ('body_displaced', 'route_deviation'):
            self._record('偏离', self._pending[0], frame, reason)
        for gate in self._pending:
            self._record('被取代', gate, frame, reason)
        self._pending.clear()
        self._last_issued = None
        self._distance_since_passage = 0.

    def observe(self, frame, *, displaced=None):
        position, tick = frame.body.position, frame.body.movement_tick_id
        previous, grounded = self._previous_position, self._previous_grounded
        if displaced is None:
            displaced = body_displaced(previous, position, self._previous_tick, tick)
        self._previous_position = position
        self._previous_tick = tick
        self._previous_grounded = frame.body.is_on_ground
        if displaced:
            self.clear(frame, 'body_displaced')
            return True
        self._validate(frame)
        if previous is not None and grounded and self._previous_grounded:
            self._distance_since_passage += math.dist(previous, position)
        if not self._previous_grounded:
            return False

        passed = []
        for index, gate in enumerate(self._pending):
            fraction = None
            if previous is not None and grounded:
                width = gate_width(frame.world, gate.point, gate.direction)
                fraction = replace(gate, half_width=width).crossing_fraction(previous, position)
            if fraction is not None:
                passed.append((fraction, index, '穿过'))
            elif gate.contains(position):
                passed.append((1., index, '到达'))
        if passed:
            recorded = set()
            for _, index, kind in sorted(passed):
                if index in recorded:
                    continue
                gate = self._pending[index]
                self._record(kind, gate, frame)
                for older_index in range(index):
                    if older_index not in recorded:
                        self._record('被取代', self._pending[older_index], frame, 'checkpoint_bypassed')
                recorded.update(range(index + 1))
                dx, dz = gate.direction
                self._distance_since_passage = (
                    (position[0] - gate.point[0]) * dx + (position[2] - gate.point[2]) * dz)
            self._pending = [gate for index, gate in enumerate(self._pending) if index not in recorded]
        return False

    def _validate(self, frame):
        revision = frame.world.geometry_revision
        if self._geometry_revision == revision:
            return
        self._geometry_revision = revision
        retained = []
        for gate in self._pending:
            if all(_fact_at(frame.world, fact[0]) == fact for fact in gate.dependencies):
                retained.append(gate)
            else:
                self._record('被取代', gate, frame, 'terrain_changed')
        self._pending = retained

    def accepted(self, route, frame, legs, *, destination=False, known_end=False,
                 ground_profile=None):
        self._validate(frame)
        segments = tuple(_route_legs(route, frame.body.position, legs))
        if not segments:
            return
        frontier = segments[-1][1]
        held = []
        for gate in self._pending:
            progress = None
            if not (destination and math.dist(gate.point, frontier) <= _EPSILON):
                for start, end, along, length, walk in segments:
                    if not walk:
                        continue
                    fraction = gate.crossing_fraction(start, end)
                    if fraction is not None:
                        progress = along + fraction * length
                        break
            if progress is None:
                self._record('被取代', gate, frame, 'route_replaced')
            else:
                held.append((progress, replace(gate, route_id=route.route_id)))
        held.sort(key=lambda entry: entry[0])
        self._pending = [gate for _, gate in held]

        if not held:
            next_at = max(.25, CHECKPOINT_SPACING_BLOCKS - self._distance_since_passage)
        else:
            next_at = held[-1][0] + CHECKPOINT_SPACING_BLOCKS
        cache = WorldQueryCache(frame.world)
        for start, end, along, length, walk in segments:
            segment_end = along + length
            if not walk:
                continue
            direction = ((end[0] - start[0]) / length, (end[2] - start[2]) / length)
            while next_at <= segment_end + _EPSILON:
                offset = max(0., min(length, next_at - along))
                point = end if offset == length else (
                    start[0] + offset * direction[0], start[1], start[2] + offset * direction[1])
                if not (destination and point == frontier):
                    self._place(frame, route.route_id, point, direction, cache, ground_profile)
                next_at = along + offset + CHECKPOINT_SPACING_BLOCKS
            if known_end and not destination and end == frontier:
                if not any(math.dist(gate.point, frontier) <= .5 for gate in self._pending):
                    self._place(frame, route.route_id, frontier, direction, cache, ground_profile)

    def _place(self, frame, route_id, point, direction, cache, ground_profile):
        dependencies = _standing_facts(frame.world, cache, point, ground_profile)
        if dependencies is None:
            return
        self._serial += 1
        gate = NavigationCheckpoint(self._serial, point, direction,
                                    gate_width(frame.world, point, direction), route_id, dependencies)
        self._pending.append(gate)
        self._record('放下', gate, frame, previous=self._last_issued)
        self._last_issued = gate
