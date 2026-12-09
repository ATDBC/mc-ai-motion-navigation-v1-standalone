"""Display geometry of the current explored route."""
from __future__ import annotations

from bisect import bisect_right
from dataclasses import dataclass
import math

from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.motion_nav.world_model import BlockPos


@dataclass(frozen=True, slots=True)
class StrictAdviceLeg:
    leg_index: int
    kind: str
    profile_id: str
    start_node_id: SurfaceNodeId
    end_node_id: SurfaceNodeId
    read_cells: tuple[BlockPos, ...] = ()

    @property
    def identity(self):
        return self.kind, self.profile_id, self.start_node_id, self.end_node_id


def horizontal_distance(a, b):
    return math.hypot(b[0] - a[0], b[2] - a[2])


@dataclass(frozen=True, slots=True)
class SuggestedRoute:
    source: object
    prefix_faces: tuple
    known: tuple[tuple[float, float, float], ...]
    optimistic: tuple[tuple[float, float, float], ...]
    direct: bool = False
    questions: tuple = ()
    gate_won: bool = False
    search_failed: bool = False

    @property
    def points(self):
        return self.known + (self.optimistic[1:] if self.optimistic and self.known
                             and self.optimistic[0] == self.known[-1] else self.optimistic)

    @property
    def length(self):
        return sum(horizontal_distance(a, b) for a, b in zip(self.points, self.points[1:]))


class RouteProjection:
    """Project onto a polyline, searching near the previous cursor after the first frame."""

    def __init__(self, points=()):
        self.points = ()
        self.distances = (0.,)
        self._progress = None
        self.set_points(points)

    def set_points(self, points):
        distinct = tuple(point for index, point in enumerate(points)
                         if index == 0 or point != points[index - 1])
        if distinct == self.points:
            return
        self.points = distinct
        self._progress = None
        distances = [0.]
        for start, end in zip(distinct, distinct[1:]):
            distances.append(distances[-1] + math.dist(start, end))
        self.distances = tuple(distances)

    def project(self, body):
        points, distances = self.points, self.distances
        first, stop = 0, len(points) - 1
        if self._progress is not None:
            first = max(0, bisect_right(distances, self._progress) - 2)
            stop = min(stop, first + 9)
        best = None
        for index in range(first, stop):
            start, end = points[index:index + 2]
            delta = tuple(b - a for a, b in zip(start, end))
            length = math.dist(start, end)
            fraction = sum((v - a) * d for v, a, d in zip(body, start, delta)) / length**2
            fraction = max(0., min(1., fraction))
            projection = tuple(a + d * fraction for a, d in zip(start, delta))
            distance = math.dist(body, projection)
            if best is None or distance < best[0] - 1.e-9:
                best = distance, index, projection, distances[index] + fraction * length
        if best is not None:
            self._progress = best[-1]
        return best
