"""Shared push directions and observation-based measurements for T194 fixtures.

These helpers only read observations. Callers must supply the world snapshot
from before the landing observation when classifying a landing cell.
"""
from __future__ import annotations

from collections import Counter
import math


def _unit(dx, dz):
    length = math.hypot(dx, dz)
    return None if length <= 1e-6 else (dx / length, dz / length)


def _displacement_direction(row):
    previous, current = row.get('pre_position'), row.get('position')
    if previous is None or current is None:
        return None
    return _unit(current[0] - previous[0], current[2] - previous[2])


def _route_direction(position, points):
    """Project onto the nearest segment, then use its forward endpoint."""
    if not points:
        return None
    if len(points) == 1:
        return _unit(points[0][0] - position[0], points[0][2] - position[2])
    projections = []
    for index, (a, b) in enumerate(zip(points, points[1:])):
        dx, dz = b[0] - a[0], b[2] - a[2]
        length_squared = dx * dx + dz * dz
        if length_squared <= 1e-12:
            continue
        along = max(0., min(1., ((position[0] - a[0]) * dx
                                + (position[2] - a[2]) * dz) / length_squared))
        distance = math.hypot(position[0] - a[0] - along * dx,
                              position[2] - a[2] - along * dz)
        # At a shared endpoint prefer the later segment, which points forward.
        projections.append((distance, -index, index, along))
    if not projections:
        return None
    _, _, index, along = min(projections)
    for point in points[index + 1:]:
        heading = _unit(point[0] - position[0], point[2] - position[2])
        if heading is not None:
            if along >= 1. - 1e-6 and point == points[index + 1]:
                continue
            return heading
    return None


def walking_direction(rows, position, route_points=()):
    """Return current walking (x,z), using route forward while stationary.

    A recent actual displacement takes priority over the route and camera yaw.
    Last valid displacement, then yaw, are fallbacks only without a route.
    """
    rows, points = list(rows), tuple(route_points)
    if rows:
        heading = _displacement_direction(rows[-1])
        if heading is not None:
            return heading
    heading = _route_direction(position, points)
    if heading is not None:
        return heading
    for row in reversed(rows):
        heading = _displacement_direction(row)
        if heading is not None:
            return heading
    yaw = rows[-1].get('yaw_radians', 0.) if rows else 0.
    return -math.sin(yaw), math.cos(yaw)


def relative_push_direction(direction, rows, position, route_points=()):
    """Use D142's four directions: left=(forward_z,-forward_x)."""
    fx, fz = walking_direction(rows, position, route_points)
    return {'fwd': (fx, fz), 'back': (-fx, -fz),
            'left': (fz, -fx), 'right': (-fz, fx)}[direction]


def classify_landing(position, world, *, wall_contact=False):
    """Classify support, feet and head using knowledge before landing."""
    x, y, z = (math.floor(value + 1e-7) for value in position)
    cells = ((x, y - 1, z), (x, y, z), (x, y + 1, z))
    knowledge = [world.cell(cell).knowledge.value for cell in cells]
    category = ('wall_contact' if wall_contact else
                'unknown' if 'unknown' in knowledge else 'known')
    return dict(category=category, cell=(x, y, z), cells=cells,
                knowledge=knowledge)


def _tick(row):
    return row['movement_tick']


def _pauses(rows):
    segments, active = [], []

    def finish():
        if len(active) >= 2:
            segments.append(dict(start_tick=_tick(active[0]),
                                 end_tick=_tick(active[-1]), ticks=len(active)))
        active.clear()

    previous = None
    for row in rows:
        tick = _tick(row)
        if previous is not None and tick != previous + 1:
            finish()
        if row.get('tick_delta', 1) == 1 and row['displacement'] < .03:
            active.append(row)
        else:
            finish()
        previous = tick
    finish()
    return dict(pause_count=len(segments),
                pause_ticks=sum(segment['ticks'] for segment in segments),
                pause_segments=segments)


def push_metrics(rows, pushes):
    """Measure observed displacement; overlapping push windows count once.

    The post-push window is (push tick, push tick+100]. A landing observation
    already moving >=0.108 blocks/tick has recovery_ticks=0. Missing movement
    ticks are reported, never interpolated into pauses or recovery evidence.
    """
    rows = [row for row in rows if row.get('phase', 'exploration') == 'exploration']
    pushes = list(pushes)
    per_push = []
    selected_ticks = set()
    for push in pushes:
        tick = push.get('tick', push.get('movement_tick'))
        window = [row for row in rows if tick < _tick(row) <= tick + 100]
        selected_ticks.update(_tick(row) for row in window)
        landing_tick = push.get('landing_tick')
        recovered = (None if landing_tick is None else next((
            _tick(row) for row in rows if _tick(row) >= landing_tick
            and row.get('tick_delta', 1) == 1 and row['displacement'] >= .108), None))
        per_push.append(dict(tick=tick, landing_tick=landing_tick,
                             recovery_ticks=(None if recovered is None else
                                             recovered - landing_tick),
                             **_pauses(window)))
    window_union = [row for row in rows if _tick(row) in selected_ticks]
    gaps = sum(max(0, row.get('tick_delta', 1) - 1) for row in rows)
    return dict(per_push=per_push, **_pauses(window_union),
                distance=sum(row['displacement'] for row in rows),
                collision_frames=sum(bool(row.get('horizontal_collision')) for row in rows),
                session_reasons=dict(Counter(str(row.get('session_reason')) for row in rows)),
                observation_gap_ticks=gaps)
