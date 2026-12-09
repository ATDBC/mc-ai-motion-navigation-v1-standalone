"""Short grounded player trail for route-relative follow stand points."""
from __future__ import annotations

from collections import deque
import math


TRAIL_BREAK_DISTANCE_BLOCKS = 1.0
TRAIL_BREAK_HEIGHT_BLOCKS = .6
TRAIL_MIN_STEP_BLOCKS = .05
TRAIL_KEEP_LENGTH_BLOCKS = 6.0
TRAIL_MIN_STRAIGHT_DISTANCE_BLOCKS = 1.5


class FollowTrail:
    def __init__(self) -> None:
        self._points: deque[tuple[int, float, float, float]] = deque()

    @property
    def points(self) -> tuple[tuple[int, float, float, float], ...]:
        return tuple(self._points)

    def observe(self, movement_tick: int, x: float, y: float, z: float,
                on_ground: bool) -> None:
        if self._points and movement_tick <= self._points[-1][0]:
            return
        if not on_ground:
            return
        point = (movement_tick, x, y, z)
        if self._points:
            last = self._points[-1]
            step = math.hypot(x - last[1], z - last[3])
            if (step > TRAIL_BREAK_DISTANCE_BLOCKS
                    or abs(y - last[2]) > TRAIL_BREAK_HEIGHT_BLOCKS):
                self._points.clear()
            elif step < TRAIL_MIN_STEP_BLOCKS:
                return
        self._points.append(point)
        length = sum(math.hypot(b[1] - a[1], b[3] - a[3])
                     for a, b in zip(self._points, tuple(self._points)[1:]))
        while len(self._points) > 1:
            first, second = self._points[0], self._points[1]
            first_step = math.hypot(second[1] - first[1], second[3] - first[3])
            if length - first_step < TRAIL_KEEP_LENGTH_BLOCKS:
                break
            self._points.popleft()
            length -= first_step

    def stand_point(self, target_x: float, target_z: float,
                    robot_x: float, robot_z: float,
                    distance: float) -> tuple[float, float, float] | None:
        if not self._points:
            return None
        last = self._points[-1]
        if math.hypot(target_x - last[1], target_z - last[3]) > TRAIL_BREAK_DISTANCE_BLOCKS:
            return None
        newer = (target_x, last[2], target_z)
        remaining = distance
        for _, x, y, z in reversed(self._points):
            step = math.hypot(x - newer[0], z - newer[2])
            if step > 0. and remaining <= step:
                fraction = remaining / step
                point_x = newer[0] + (x - newer[0]) * fraction
                point_z = newer[2] + (z - newer[2]) * fraction
                if math.hypot(point_x - target_x, point_z - target_z) < TRAIL_MIN_STRAIGHT_DISTANCE_BLOCKS:
                    return None
                if (math.hypot(point_x - robot_x, point_z - robot_z)
                        >= math.hypot(target_x - robot_x, target_z - robot_z)):
                    return None
                return point_x, newer[1], point_z
            remaining -= step
            newer = (x, y, z)
        return None

    def point_and_tangent(self, target_x: float, target_z: float,
                          distance: float,
                          ) -> tuple[tuple[float, float, float], tuple[float, float]] | None:
        """Locate a point and its forward tangent on the retained connected trail."""
        if not self._points:
            return None
        last = self._points[-1]
        if math.hypot(target_x - last[1], target_z - last[3]) > TRAIL_BREAK_DISTANCE_BLOCKS:
            return None
        newer = (target_x, last[2], target_z)
        remaining = distance
        for _, x, y, z in reversed(self._points):
            dx, dz = newer[0] - x, newer[2] - z
            step = math.hypot(dx, dz)
            if step > 0. and remaining <= step:
                fraction = remaining / step
                return ((newer[0] - dx * fraction, newer[1],
                         newer[2] - dz * fraction), (dx / step, dz / step))
            remaining -= step
            newer = (x, y, z)
        return None
