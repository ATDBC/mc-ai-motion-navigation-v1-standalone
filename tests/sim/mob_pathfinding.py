"""Independent TEST_ORACLE land navigation for the opt-in zombie fixture.

This module deliberately uses only Scene collision shapes and Python's standard
library. It must not share the actor's threat assessment or motion planner.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import heapq
import itertools
import math


EPS = 1e-9
WIDTH = .6
HEIGHT = 1.95
STEP_HEIGHT = .6
MAX_RISE = max(1.125, STEP_HEIGHT)
# Vanilla's permitted drop changes with circumstances; this fixture fixes it.
MAX_DROP = 3.
# floor(zombie FOLLOW_RANGE (35) * 16), not the production planner's budget.
MAX_EXPANDED = 560
REPATH_TICKS = 10
Node = tuple[int, float, int]
_UNSUPPORTED = frozenset({"minecraft:water", "minecraft:bubble_column", "minecraft:ladder"})


def center(node: Node) -> tuple[float, float, float]:
    return node[0] + .5, node[1], node[2] + .5


@dataclass(frozen=True, slots=True)
class PathResult:
    nodes: tuple[Node, ...]
    complete: bool
    expanded: int
    cost: float


def _overlap(a, b):
    return all(a[i] < b[i + 3] - EPS and a[i + 3] > b[i] + EPS for i in range(3))


def _body(point):
    x, y, z = point
    return x - WIDTH / 2, y, z - WIDTH / 2, x + WIDTH / 2, y + HEIGHT, z + WIDTH / 2


def _segment_hits_body_obstacle(start, end, obstacle):
    """Sweep the feet point through a box enlarged by the zombie body."""
    padding = (WIDTH / 2, HEIGHT, WIDTH / 2)
    after = (WIDTH / 2, 0., WIDTH / 2)
    near, far = 0., 1.
    for axis in range(3):
        low = obstacle[axis] - padding[axis] + EPS
        high = obstacle[axis + 3] + after[axis] - EPS
        movement = end[axis] - start[axis]
        if abs(movement) < EPS:
            if not low <= start[axis] <= high:
                return False
        else:
            first, last = sorted(((low - start[axis]) / movement,
                                  (high - start[axis]) / movement))
            near, far = max(near, first), min(far, last)
            if near > far:
                return False
    return near <= far


class NavigationWorld:
    """Collision columns and standable surfaces cached for one unchanged Scene.

    A backend shares this object between all its mobs. Call invalidate() after
    fixture world edits; there is no cache of paths or graph edges.
    """

    def __init__(self, scene):
        self.scene = scene
        self._columns = {}
        self._standing = {}

    def invalidate(self):
        self._columns.clear()
        self._standing.clear()

    def _column(self, x, z):
        key = (x, z)
        if key not in self._columns:
            boxes, supports = [], []
            (y0, y1) = self.scene.volume[1]
            for y in range(y0 - 2, y1 + 1):
                block = self.scene.solids.get((x, y, z))
                if block is None:
                    continue
                geometry = tuple(box.as_tuple() for box in
                                 self.scene.geometry(block).world_boxes((x, y, z)))
                boxes.extend(geometry)
                # Water/ladder traversal is intentionally absent. Vanilla mobs
                # can use both: this simplification biases towards unreachable.
                if block.partition("[")[0] not in _UNSUPPORTED:
                    supports.extend(geometry)
            self._columns[key] = (tuple(boxes), tuple(supports))
        return self._columns[key]

    def standable(self, x: int, z: int) -> tuple[Node, ...]:
        key = (x, z)
        if key not in self._standing:
            (x0, x1), (y0, y1), (z0, z1) = self.scene.volume
            if not (x0 <= x <= x1 and z0 <= z <= z1):
                self._standing[key] = ()
                return ()
            boxes, supports = self._column(x, z)
            result = []
            for feet in sorted({box[4] for box in supports}):
                if not y0 <= feet <= y1 + 1:
                    continue
                body = _body((x + .5, feet, z + .5))
                supported = any(abs(box[4] - feet) < EPS
                    and body[0] < box[3] - EPS and body[3] > box[0] + EPS
                    and body[2] < box[5] - EPS and body[5] > box[2] + EPS
                    for box in supports)
                if supported and not any(_overlap(body, box) for box in boxes):
                    result.append((x, feet, z))
            self._standing[key] = tuple(result)
        return self._standing[key]

    def _node_at(self, point, *, target=False):
        nodes = self.standable(math.floor(point[0]), math.floor(point[2]))
        if target:
            # A low tunnel must not redirect a player standing underneath it
            # to the roof's walkable surface. Complete means the actual feet
            # height is reachable, not merely some floor in the same column.
            return next((node for node in nodes if abs(node[1] - point[1]) < EPS), None)
        # An airborne zombie resumes from the surface beneath its current
        # column. It cannot be projected upwards through a ceiling or platform.
        below = tuple(node for node in nodes if node[1] <= point[1] + EPS)
        return max(below, key=lambda node: node[1]) if below else None

    def _clear(self, start, end):
        for x in range(math.floor(min(start[0], end[0]) - WIDTH / 2 + EPS),
                       math.floor(max(start[0], end[0]) + WIDTH / 2 - EPS) + 1):
            for z in range(math.floor(min(start[2], end[2]) - WIDTH / 2 + EPS),
                           math.floor(max(start[2], end[2]) + WIDTH / 2 - EPS) + 1):
                if any(_segment_hits_body_obstacle(start, end, box)
                       for box in self._column(x, z)[0]):
                    return False
        return True

    def _can_cross(self, source: Node, target: Node):
        rise = target[1] - source[1]
        if rise > MAX_RISE + EPS or rise < -MAX_DROP - EPS:
            return False
        start, end = center(source), center(target)
        height = max(start[1], end[1])
        above_start = start[0], height, start[2]
        above_end = end[0], height, end[2]
        # Both endpoints came from the cached standable-node checks. A zero
        # length segment would only repeat that same static body-clearance test.
        return ((start == above_start or self._clear(start, above_start)) and
                self._clear(above_start, above_end) and
                (above_end == end or self._clear(above_end, end)))

    def _neighbors(self, node: Node):
        x, _, z = node
        orthogonal = {}
        for dx, dz in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            candidates = tuple(candidate for candidate in self.standable(x + dx, z + dz)
                               if self._can_cross(node, candidate))
            orthogonal[(dx, dz)] = candidates
            yield from candidates
        for dx, dz in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            side_x, side_z = orthogonal[(dx, 0)], orthogonal[(0, dz)]
            if not side_x or not side_z:
                continue
            for candidate in self.standable(x + dx, z + dz):
                if self._can_cross(node, candidate):
                    yield candidate

    def find_path(self, start, target) -> PathResult:
        origin = self._node_at(start)
        goal = self._node_at(target, target=True)
        if origin is None:
            return PathResult((), False, 0, 0.)
        # If the target has no standable node, still return a useful partial path.
        destination = center(goal) if goal is not None else target
        heuristic = lambda node: math.dist(center(node), destination)
        serial = itertools.count()
        frontier = [(heuristic(origin), next(serial), 0., origin)]
        costs, parents, visited = {origin: 0.}, {}, set()
        best, best_distance = origin, heuristic(origin)
        while frontier and len(visited) < MAX_EXPANDED:
            _, _, cost, node = heapq.heappop(frontier)
            if node in visited or cost > costs[node] + EPS:
                continue
            visited.add(node)
            distance = heuristic(node)
            if distance < best_distance - EPS:
                best, best_distance = node, distance
            if goal is not None and node == goal:
                best = node
                break
            for neighbor in self._neighbors(node):
                if neighbor in visited:
                    continue
                candidate = cost + math.dist(center(node), center(neighbor))
                if candidate + EPS < costs.get(neighbor, math.inf):
                    costs[neighbor] = candidate
                    parents[neighbor] = node
                    heapq.heappush(frontier, (candidate + heuristic(neighbor),
                                             next(serial), candidate, neighbor))
        nodes = [best]
        while nodes[-1] != origin:
            nodes.append(parents[nodes[-1]])
        nodes.reverse()
        return PathResult(tuple(nodes), goal is not None and best == goal,
                          len(visited), costs[best])


@dataclass(slots=True)
class _Route:
    result: PathResult = field(default_factory=lambda: PathResult((), False, 0, 0.))
    index: int = 0
    target_cell: tuple[int, int, int] | None = None
    computed_tick: int = -REPATH_TICKS


class PathNavigation:
    """Per-mob route state; all collision and impulse handling stays in _move."""

    def __init__(self, scene):
        self.world = NavigationWorld(scene)
        self.routes = {}

    def invalidate(self):
        self.world.invalidate()
        self.routes.clear()

    def move(self, mob, target, tick, speed, obstacles, move, size):
        route = self.routes.setdefault(mob.track_id, _Route())
        target_cell = tuple(math.floor(value) for value in target)
        if target_cell != route.target_cell or tick - route.computed_tick >= REPATH_TICKS:
            route.result = self.world.find_path(mob.position, target)
            route.index = 1 if len(route.result.nodes) > 1 else 0
            route.target_cell, route.computed_tick = target_cell, tick
        nodes = route.result.nodes
        while route.index < len(nodes):
            waypoint = center(nodes[route.index])
            if math.hypot(waypoint[0] - mob.position[0], waypoint[2] - mob.position[2]) >= .5:
                break
            route.index += 1
        waypoint = (center(nodes[route.index]) if route.index < len(nodes)
                    else target if route.result.complete else None)
        dx, dz = ((waypoint[0] - mob.position[0], waypoint[2] - mob.position[2])
                  if waypoint is not None else (0., 0.))
        distance = math.hypot(dx, dz)
        chase = (dx / distance * speed, dz / distance * speed) if distance > EPS else (0., 0.)
        delta = (chase[0] + mob.impulse[0], mob.impulse[1] - .08, chase[1] + mob.impulse[2])
        position, actual = move(mob.position, size, delta, obstacles)
        blocked = abs(actual[0] - delta[0]) > EPS or abs(actual[2] - delta[2]) > EPS
        if blocked and waypoint is not None:
            rise = waypoint[1] - mob.position[1]
            _, downward = move(mob.position, size, (0., -.01, 0.), obstacles)
            grounded = abs(downward[1]) < .01 - EPS
            if grounded and EPS < rise <= STEP_HEIGHT + EPS:
                raised, lift = move(mob.position, size, (0., rise, 0.), obstacles)
                if abs(lift[1] - rise) < EPS:
                    stepped, horizontal = move(raised, size, (delta[0], 0., delta[2]), obstacles)
                    if math.hypot(horizontal[0], horizontal[2]) > math.hypot(actual[0], actual[2]) + EPS:
                        position, _ = move(stepped, size, (0., delta[1], 0.), obstacles)
                        actual = tuple(position[i] - mob.position[i] for i in range(3))
            elif grounded and STEP_HEIGHT < rise <= MAX_RISE + EPS:
                # Start the jump on the blocked tick; subsequent ticks use the
                # caller's unchanged gravity and .98 vertical impulse retention.
                delta = delta[0], .42, delta[2]
                position, actual = move(mob.position, size, delta, obstacles)
        return position, actual, delta
