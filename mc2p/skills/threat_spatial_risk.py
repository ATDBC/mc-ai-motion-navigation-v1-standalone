"""D146 flat full-cube risk field, independently rebuildable from threat facts.

Nonzero cost is a route preference, never a prohibition or a damage probability.
`computed` means this nominal spatial model finished, not a guarantee of safety.
Unknown paths may reconnect: uncertainty propagates through missing geometry.
No navigation-side classes, actor inputs or Minecraft AI paths are used here.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import heapq
import math
import time

from mc2p.motion_nav.world_model import CellKnowledge, WorldView
from mc2p.skills.threat_assessment import load_species
from mc2p.skills.threat_facts import (
    NOMINAL_GAME_TICK_NS, ThreatFactsSnapshot, ThreatPositionPrediction, predict_sample,
)

Cell = tuple[int, int, int]
Bounds = tuple[Cell, Cell]  # inclusive, feet block coordinates
COMPUTED = "computed"
UNKNOWN_GEOMETRY = "unknown_geometry"
UNSUPPORTED_MODEL = "unsupported_model"
OUTSIDE_COVERAGE = "outside_coverage"
_WALL = "wall"  # internal known obstacle, not an exported safe tile
# 待实验校准：名义时域和线性权重都不是速度上界或受伤概率。
REACTION_HORIZON_TICKS = 40
PLANNING_RISK_HORIZON_TICKS = 200
RISK_PEAK_COST = 1.0
RISK_LINEAR_DISTANCE_OFFSET_BLOCKS = 1.0
MODEL_VERSION = "flat-full-cube-v1-linear-nominal-uncalibrated"
DEFAULT_SLICE_NS = 2_000_000
DEFAULT_SLICE_NODES = 64
PLAYER_SIZE = (.6, 1.8, .6)


def _validate_bounds(bounds):
    if (type(bounds) is not tuple or len(bounds) != 2
            or any(type(c) is not tuple or len(c) != 3 or any(type(v) is not int for v in c)
                   for c in bounds)
            or bounds[0][1] != bounds[1][1]
            or any(a > b for a, b in zip(*bounds))):
        raise ValueError("coverage must be inclusive integer bounds on one feet layer")


def _inside(cell, bounds):
    return all(a <= v <= b for v, a, b in zip(cell, *bounds))


def _cell(point):
    return tuple(math.floor(v) for v in point)


def _segment_box(a, b, low, high):
    """Exact segment / open rectangle intersection; no sampled ray gaps."""
    entry, exit_ = 0., 1.
    for i in range(2):
        delta = b[i]-a[i]
        if abs(delta) < 1e-12:
            if not low[i]+1e-9 < a[i] < high[i]-1e-9:
                return False
        else:
            p, q = sorted(((low[i]+1e-9-a[i])/delta, (high[i]-1e-9-a[i])/delta))
            entry, exit_ = max(entry, p), min(exit_, q)
    return entry <= exit_


@dataclass(frozen=True, slots=True)
class BuildProgress:
    phase: str
    processed_nodes: int
    remaining_nodes: int
    elapsed_ns: int


class FlatGeometryCache:
    """Per-region cell classifications and eight-neighbor geometry skeleton.

    Only WorldView.cell is queried. Full support shadows lower shape owners;
    non-cube/fluid support and bodies report unsupported. A centered body up to
    one block wide fits a cell; diagonal edges require both orthogonal flanks.
    Width > 1 and height > 3 require a different tested movement model.

    `bind` reuses geometry if changes_since proves all dependencies unchanged;
    otherwise affected columns are invalidated (all, if history is missing).
    Bind a fresh view after world updates; never continue with an expired view.
    """

    def __init__(self, world: WorldView, bounds: Bounds, *,
                 body_size=(.6, 1.95, .6), priority_cells: tuple[Cell, ...] = ()):
        _validate_bounds(bounds)
        if (len(body_size) != 3 or any(not math.isfinite(v) or v <= 0 for v in body_size)
                or body_size[0] > 1 or body_size[2] > 1 or body_size[1] > 3):
            raise ValueError("flat geometry supports width/depth <= 1, height <= 3")
        self.bounds = bounds
        self.body_size = tuple(body_size)
        self.world = world
        self.geometry_version = world.geometry_revision
        self.version = 1
        self._height = math.ceil(max(body_size[1], PLAYER_SIZE[1]))
        lo, hi = bounds
        self._sections = tuple((sx, sy, sz)
            for sx in range(lo[0]//16, hi[0]//16+1)
            for sy in range((lo[1]-1)//16, (lo[1]+self._height-1)//16+1)
            for sz in range(lo[2]//16, hi[2]//16+1))
        self.cells = tuple((x, lo[1], z) for x in range(lo[0], hi[0]+1)
                           for z in range(lo[2], hi[2]+1))
        self._indices = {c: i for i, c in enumerate(self.cells)}
        self._states = [OUTSIDE_COVERAGE] * len(self.cells)
        # Separate body occlusion from support/model status for attack rays.
        self._occlusion = [OUTSIDE_COVERAGE] * len(self.cells)
        self._adjacency: dict[int, tuple] = {}
        self._attack_stencils: dict[tuple, tuple] = {}
        self._attack_targets: dict[tuple, tuple] = {}
        self._pending = []
        self._priorities = priority_cells or ((lo[0]+(hi[0]-lo[0])//2, lo[1], lo[2]+(hi[2]-lo[2])//2),)
        self._schedule(range(len(self.cells)))

    def _schedule(self, indices):
        for i in indices:
            x, _, z = self.cells[i]
            distance = min(max(abs(x-p[0]), abs(z-p[2])) for p in self._priorities)
            heapq.heappush(self._pending, (distance, i))

    @property
    def complete(self):
        return not self._pending

    def index(self, cell):
        return self._indices.get(cell)

    def state_at(self, cell):
        i = self.index(cell)
        return OUTSIDE_COVERAGE if i is None else self._states[i]

    def region_ready(self, bounds: Bounds) -> bool:
        _validate_bounds(bounds)
        lo, hi = bounds
        return all(self.state_at((x, lo[1], z)) != OUTSIDE_COVERAGE
                   for x in range(lo[0], hi[0]+1) for z in range(lo[2], hi[2]+1))

    def priority_radius_ready(self, radius: int) -> bool:
        """O(1): all cells within radius of any priority point are built."""
        return not self._pending or self._pending[0][0] > radius

    def bind(self, world: WorldView):
        if world.session != self.world.session:
            raise ValueError("geometry cache cannot cross world sessions")
        changes = world.changes_since(self.geometry_version)
        if changes is None:
            affected = set(range(len(self.cells)))
        else:
            affected = {self._indices[(x, self.bounds[0][1], z)]
                        for x, y, z in changes
                        if self.bounds[0][1]-1 <= y < self.bounds[0][1]+self._height
                        and (x, self.bounds[0][1], z) in self._indices}
        if affected:
            self._attack_targets.clear()
            pending = {i for _, i in self._pending}
            for i in affected:
                self._states[i] = self._occlusion[i] = OUTSIDE_COVERAGE
            self._schedule(affected-pending)
            self.version += 1
        self.world = world
        self.geometry_version = world.geometry_revision

    def _classify(self, i):
        x, y, z = self.cells[i]
        support = self.world.cell((x, y-1, z))
        body = tuple(self.world.cell((x, cy, z)) for cy in range(y, y+self._height))
        def kind(fact):
            if fact.knowledge is CellKnowledge.UNKNOWN:
                return UNKNOWN_GEOMETRY
            if fact.knowledge is CellKnowledge.AIR:
                return "empty"
            if fact.block.fluid or fact.block.collision_kind not in ("empty", "full_cube"):
                return UNSUPPORTED_MODEL
            return fact.block.collision_kind
        kinds = tuple(kind(f) for f in body)
        self._occlusion[i] = (_WALL if "full_cube" in kinds else
            UNSUPPORTED_MODEL if UNSUPPORTED_MODEL in kinds else
            UNKNOWN_GEOMETRY if UNKNOWN_GEOMETRY in kinds else COMPUTED)
        sk = kind(support)
        self._states[i] = (_WALL if _WALL == self._occlusion[i] else
            UNKNOWN_GEOMETRY if sk == UNKNOWN_GEOMETRY or UNKNOWN_GEOMETRY in kinds else
            UNSUPPORTED_MODEL if sk != "full_cube" or UNSUPPORTED_MODEL in kinds else COMPUTED)
        adjacent = []
        for dx in (-1, 0, 1):
            for dz in (-1, 0, 1):
                j = self.index((x+dx, y, z+dz))
                if j is not None and (dx or dz):
                    flanks = () if not (dx and dz) else (
                        self.index((x+dx, y, z)), self.index((x, y, z+dz)))
                    adjacent.append((j, math.hypot(dx, dz), flanks))
        self._adjacency[i] = tuple(adjacent)

    def step(self, *, max_nodes=DEFAULT_SLICE_NODES, max_ns=DEFAULT_SLICE_NS) -> BuildProgress:
        if max_nodes <= 0 or max_ns <= 0:
            raise ValueError("slice budgets must be positive")
        start, count = time.perf_counter_ns(), 0
        self.world.validate_sections(self._sections)
        while self._pending and count < max_nodes and time.perf_counter_ns()-start < max_ns:
            _, i = heapq.heappop(self._pending)
            self._classify(i)
            count += 1
        return BuildProgress("complete" if self.complete else "geometry_building",
                             count, len(self._pending), time.perf_counter_ns()-start)

    def ray_status(self, a, b, *, body_radius=(0., 0.)):
        """Horizontal swept rectangle; support can be required by caller."""
        rx, rz = body_radius
        status = COMPUTED
        for x in range(math.floor(min(a[0], b[0])-rx), math.floor(max(a[0], b[0])+rx)+1):
            for z in range(math.floor(min(a[1], b[1])-rz), math.floor(max(a[1], b[1])+rz)+1):
                if not _segment_box(a, b, (x-rx, z-rz), (x+1+rx, z+1+rz)):
                    continue
                i = self.index((x, self.bounds[0][1], z))
                value = OUTSIDE_COVERAGE if i is None else self._occlusion[i]
                if value == _WALL:
                    return _WALL
                status = _uncertain(status, value)
        return status

    def position_status(self, position):
        x, _, z = position
        rx, rz = self.body_size[0]/2, self.body_size[2]/2
        status = COMPUTED
        for cx in range(math.floor(x-rx+1e-9), math.floor(x+rx-1e-9)+1):
            for cz in range(math.floor(z-rz+1e-9), math.floor(z+rz-1e-9)+1):
                value = self.state_at((cx, self.bounds[0][1], cz))
                if value == _WALL:
                    return UNSUPPORTED_MODEL
                status = _uncertain(status, value)
        return status

    def attack_stencil(self, attack):
        """Exact relative ray cells, shared by all centered grid nodes."""
        if attack in self._attack_stencils:
            return self._attack_stencils[attack]
        stencil = []
        for dx in range(-math.ceil(attack[0]+1), math.ceil(attack[0]+1)+1):
            for dz in range(-math.ceil(attack[1]+1), math.ceil(attack[1]+1)+1):
                if abs(dx) > attack[0]+1 or abs(dz) > attack[1]+1:
                    continue
                target = (max(dx+1e-7, min(.5, dx+1-1e-7)),
                          max(dz+1e-7, min(.5, dz+1-1e-7)))
                ray = tuple((x, z)
                    for x in range(math.floor(min(.5, target[0])), math.floor(max(.5, target[0]))+1)
                    for z in range(math.floor(min(.5, target[1])), math.floor(max(.5, target[1]))+1)
                    if _segment_box((.5, .5), target, (x, z), (x+1, z+1)))
                stencil.append((dx, dz, ray))
        self._attack_stencils[attack] = tuple(stencil)
        return self._attack_stencils[attack]

    def centered_attack_targets(self, i, attack):
        key = i, attack
        if key in self._attack_targets:
            return self._attack_targets[key]
        x, y, z = self.cells[i]
        targets = []
        for dx, dz, ray in self.attack_stencil(attack):
            target = x+dx, y, z+dz
            if self.state_at(target) == _WALL:
                continue
            state = COMPUTED
            for ox, oz in ray:
                j = self.index((x+ox, y, z+oz))
                value = OUTSIDE_COVERAGE if j is None else self._occlusion[j]
                if value == _WALL:
                    break
                state = _uncertain(state, value)
            else:
                targets.append((target, state))
        self._attack_targets[key] = tuple(targets)
        return self._attack_targets[key]


def _uncertain(a, b):
    # Missing work > unsupported > unknown > known. Internal obstacles are
    # handled by callers; no obstacle is converted to an exported safe value.
    for value in (OUTSIDE_COVERAGE, UNSUPPORTED_MODEL, UNKNOWN_GEOMETRY):
        if value in (a, b):
            return value
    return COMPUTED


@dataclass(frozen=True, slots=True)
class SpatialRiskSnapshot:
    snapshot_id: str
    version: int
    movement_tick: int
    facts_version: int
    geometry_version: int
    coverage: Bounds
    costs: tuple[float, ...]
    states: tuple[str, ...]
    build_status: str
    horizon_ticks: int
    predictions: tuple[ThreatPositionPrediction, ...]
    geometry_basis: tuple
    facts_basis: tuple
    model_version: str = MODEL_VERSION

    def cost_at(self, cell: Cell) -> tuple[float, str]:
        if not _inside(cell, self.coverage):
            return 0., OUTSIDE_COVERAGE
        lo, hi = self.coverage
        index = (cell[0]-lo[0])*(hi[2]-lo[2]+1)+cell[2]-lo[2]
        return self.costs[index], self.states[index]


def export_route_cost_payload(snapshot: SpatialRiskSnapshot) -> tuple:
    """Pure immutable primitives, no WorldView or navigation-side import.

    tuple of (field-name, value) pairs; navigation can use dict(payload) locally.
    Dense arrays are x-major, z-minor, inclusive `coverage=(min_cell,max_cell)`.
    `states[i]` is one of the four agreed strings, including pending cells.
    A cost paired with a non-computed state is a partial value, never safe zero.
    """
    return tuple((name, getattr(snapshot, name)) for name in (
        "snapshot_id", "version", "movement_tick", "facts_version", "geometry_version",
        "coverage", "costs", "states", "build_status", "horizon_ticks",
        "geometry_basis", "facts_basis", "model_version"))


def arrow_cover_block(world_view: WorldView, eye, feet, body_height: float) -> Cell | None:
    """First known full cube on the eye-to-body ray."""
    target = (feet[0], feet[1] + body_height * .5, feet[2])
    start = tuple(math.floor(v) for v in eye)
    end = tuple(math.floor(v) for v in target)
    if start == end:
        return None
    cell = list(start)
    delta = tuple(b - a for a, b in zip(eye, target))
    direction = tuple(1 if d > 0 else -1 for d in delta)
    crossing = [(c + (d > 0) - a) / d if d else math.inf
                for c, a, d in zip(cell, eye, delta)]
    stride = tuple(abs(1 / d) if d else math.inf for d in delta)
    while True:
        t = min(crossing)
        if t >= 1:
            return None
        for axis in range(3):
            if crossing[axis] == t:
                cell[axis] += direction[axis]
                crossing[axis] += stride[axis]
        fact = world_view.cell(tuple(cell))
        if (fact.knowledge is CellKnowledge.BLOCK and fact.block is not None
                and fact.block.collision_kind == "full_cube"):
            return tuple(cell)


def arrow_exposure(world_view: WorldView, eye, feet, body_height: float,
                   damage_per_tick: float, ticks: float = 1.) -> float:
    """Price exposure unless a known full cube intersects the eye-to-body ray."""
    return damage_per_tick * ticks if arrow_cover_block(world_view, eye, feet, body_height) is None else 0.


class SpatialRiskBuilder:
    """Budgeted bounded spatial Dijkstra, then occluded attack-box expansion.

    Build after the required geometry region is ready. All pending risk cells
    are explicitly outside_coverage until all source contributions finish.
    Create a small priority output region first, then a separate wider build;
    priority_cells should include the observer and recent route feet cells.
    A geometry rebind invalidates an in-progress builder; rebuild risk from the
    new basis rather than mixing old and new geometry in one snapshot.
    """

    def __init__(self, geometry: FlatGeometryCache, facts: ThreatFactsSnapshot, *,
                 movement_tick: int, snapshot_id: str, version: int,
                 coverage: Bounds | None = None,
                 horizon_ticks: int = PLANNING_RISK_HORIZON_TICKS, species=None):
        if type(horizon_ticks) is not int or horizon_ticks < 0:
            raise ValueError("horizon must be nonnegative ticks")
        self.geometry = geometry
        self.facts = facts
        self.coverage = geometry.bounds if coverage is None else coverage
        _validate_bounds(self.coverage)
        self.movement_tick, self.snapshot_id, self.version = movement_tick, snapshot_id, version
        self.horizon_ticks = horizon_ticks
        self._geometry_basis = (geometry.world.session.value, geometry.geometry_version,
                                geometry.version, geometry.bounds, geometry.body_size)
        lo, hi = self.coverage
        self._cells = tuple((x, lo[1], z) for x in range(lo[0], hi[0]+1)
                            for z in range(lo[2], hi[2]+1))
        self._output_index = {c: i for i, c in enumerate(self._cells)}
        self._costs = [0.] * len(self._cells)
        self._states = [COMPUTED] * len(self._cells)
        self._predictions = []
        self._species = {s.entity_type: s for s in (load_species() if species is None else species)}
        self._work = self._build()
        self.complete = False

    def _mark_all(self, status):
        for i in range(len(self._states)):
            self._states[i] = _uncertain(self._states[i], status)
            yield

    def _external_uncertainty(self, source, remaining, attack, status):
        # Outside geometry may reconnect. Euclidean distance is only an
        # optimistic lower bound, used to mark uncertainty, never safety.
        for i, c in enumerate(self._cells):
            dx = max(0., abs(c[0]-source[0])-attack[0]-1.)
            dz = max(0., abs(c[2]-source[2])-attack[1]-1.)
            if math.hypot(dx, dz) <= remaining:
                self._states[i] = _uncertain(self._states[i], status)
            yield

    def _build(self):
        g = self.geometry
        for i, cell in enumerate(self._cells):
            state = g.state_at(cell)
            self._states[i] = UNSUPPORTED_MODEL if state == _WALL else state
            yield
        # Loss/expiry of the authoritative population cannot turn an empty
        # fact list into a zero-risk claim. Keep known contributions, but mark
        # the missing population evidence separately in every cell's state.
        if not any(source == "server_aggro" and state == "valid"
                   for source, state, _ in self.facts.source_status):
            yield from self._mark_all(UNKNOWN_GEOMETRY)
        for fact in self.facts.entries:
            samples = tuple(s for s in fact.sources if s.validity == "valid")
            if not samples:
                yield from self._mark_all(UNKNOWN_GEOMETRY)
                continue
            # Independent original samples stay in facts. The freshest sample
            # anchors this derived field; source changes never duplicate a mob.
            sample = min(samples, key=lambda s: (s.age_at(self.facts.decision_ns), s.source != "vision"))
            descriptor = self._species.get(sample.entity_type)
            size = sample.size
            y = g.bounds[0][1]
            if (descriptor is None or descriptor.ranged or descriptor.explodes
                    or any(abs(a-b) > 1e-8 for a, b in zip(size, g.body_size))
                    or abs(sample.position[1]-y) > 1e-6 or sample.velocity[1] > 1e-6
                    or (sample.source == "vision" and sample.on_ground is False)):
                yield from self._mark_all(UNSUPPORTED_MODEL)
                continue
            source_state = g.position_status(sample.position)
            if source_state != COMPUTED:
                yield from self._mark_all(UNSUPPORTED_MODEL if source_state == _WALL else source_state)
                continue
            # Support is known full cube, so a raw downward gravity velocity
            # does not imply falling even when the server contract lacks ground.
            supported = replace(sample, on_ground=True)
            prediction = predict_sample(fact.identity, supported, self.facts.decision_ns)
            start, end = sample.position, prediction.position
            a, b = (start[0], start[2]), (end[0], end[2])
            length = math.dist(a, b)
            steps = max(1, math.ceil(length/.25))
            position, prediction_status = start, COMPUTED
            # Bounded, yielding advance. Never extrapolate through a wall,
            # unsupported support, unknown space or outside geometry.
            for step in range(1, steps+1):
                p = (start[0]+(end[0]-start[0])*step/steps, float(y),
                     start[2]+(end[2]-start[2])*step/steps)
                state = g.position_status(p)
                ray = g.ray_status((position[0], position[2]), (p[0], p[2]),
                                   body_radius=(size[0]/2, size[2]/2))
                if state != COMPUTED or ray != COMPUTED:
                    prediction_status = UNSUPPORTED_MODEL if state == _WALL else _uncertain(state, ray)
                    if ray == _WALL:
                        prediction_status = "blocked_by_known_geometry"
                    break
                position = p
                yield
            prediction = replace(prediction, position=position, status=prediction_status)
            self._predictions.append(prediction)
            age_ticks = prediction.age_upper_ns/NOMINAL_GAME_TICK_NS
            # Preserve age uncertainty around the estimate, including the raw
            # sample. Nominal speed remains an uncalibrated model parameter.
            radius = descriptor.movement_speed_blocks_per_tick*self.horizon_ticks + age_ticks*max(
                descriptor.movement_speed_blocks_per_tick, math.hypot(*sample.velocity[::2]))
            attack = ((size[0]+PLAYER_SIZE[0])/2+descriptor.melee_box_expansion_blocks,
                      (size[2]+PLAYER_SIZE[2])/2+descriptor.melee_box_expansion_blocks)
            source = g.index(_cell(position))
            queue, distances, per_source = [(0., COMPUTED, source)], {(source, COMPUTED): 0.}, {}
            while queue:
                distance, taint, i = heapq.heappop(queue)
                if distance != distances.get((i, taint)):
                    continue
                x, _, z = g.cells[i]
                value = RISK_PEAK_COST*max(0., 1.-distance/(radius+RISK_LINEAR_DISTANCE_OFFSET_BLOCKS))
                anchored = i == source and distance == 0.
                ax, az = (position[0], position[2]) if anchored else (x+.5, z+.5)
                extent = 0. if anchored else .5
                if not anchored:
                    for cell, ray in g.centered_attack_targets(i, attack):
                        oi = self._output_index.get(cell)
                        if oi is None:
                            continue
                        self._states[oi] = _uncertain(self._states[oi], _uncertain(taint, ray))
                        old = per_source.get(oi, 0.)
                        if value > old:
                            self._costs[oi] += value-old
                            per_source[oi] = value
                    yield
                # A node represents potentially occupied positions within its
                # tile. Both tile extents are included in attack rasterization.
                for dx in (range(-math.ceil(attack[0]+1), math.ceil(attack[0]+1)+1) if anchored else ()):
                    for dz in range(-math.ceil(attack[1]+1), math.ceil(attack[1]+1)+1):
                        cell = x+dx, y, z+dz
                        if (max(cell[0]-ax, ax-cell[0]-1, 0.) > attack[0]+extent
                                or max(cell[2]-az, az-cell[2]-1, 0.) > attack[1]+extent):
                            continue
                        oi = self._output_index.get(cell)
                        if oi is None or g.state_at(cell) == _WALL:
                            continue
                        # Ray toward the nearest point in the target tile;
                        # full cubes occlude it. This is attack occlusion, not
                        # entity visibility or walk-support reachability.
                        target = (max(cell[0]+1e-7, min(ax, cell[0]+1-1e-7)),
                                  max(cell[2]+1e-7, min(az, cell[2]+1-1e-7)))
                        ray = g.ray_status((ax, az), target)
                        if ray == _WALL:
                            continue
                        status = _uncertain(taint, ray)
                        self._states[oi] = _uncertain(self._states[oi], status)
                        old = per_source.get(oi, 0.)
                        if value > old:
                            self._costs[oi] += value-old
                            per_source[oi] = value
                    yield
                for j, edge_length, flanks in g._adjacency.get(i, ()):
                    states = (g._states[j],) + tuple(g._states[f] for f in flanks)
                    if _WALL in states:
                        continue
                    # The first edge starts at the measured subcell position.
                    # Charging a full center-to-center edge could miss a tile
                    # crossed within a short horizon. Later nodes represent
                    # their whole occupied tile envelope, conservatively.
                    if anchored:
                        tx, _, tz = g.cells[j]
                        edge_length = math.hypot(
                            max(tx-ax, ax-tx-1., 0.), max(tz-az, az-tz-1., 0.))
                    nd = distance+edge_length
                    if nd > radius:
                        continue
                    nt = taint
                    for state in states:
                        nt = _uncertain(nt, state)
                    if nd < distances.get((j, nt), math.inf):
                        distances[(j, nt)] = nd
                        heapq.heappush(queue, (nd, nt, j))
                # A reached domain edge is unobserved beyond the domain. Do
                # not claim a finite wall is sealed by the chosen cache border.
                if distance+1 <= radius and (x in (g.bounds[0][0], g.bounds[1][0])
                        or z in (g.bounds[0][2], g.bounds[1][2])):
                    yield from self._external_uncertainty((x, y, z), radius-distance-1,
                                                          attack, UNKNOWN_GEOMETRY)
                yield

    def step(self, *, max_nodes=DEFAULT_SLICE_NODES, max_ns=DEFAULT_SLICE_NS) -> BuildProgress:
        if max_nodes <= 0 or max_ns <= 0:
            raise ValueError("slice budgets must be positive")
        start, count = time.perf_counter_ns(), 0
        g = self.geometry
        if (g.world.session.value, g.version, g.bounds, g.body_size) != (
                self._geometry_basis[0], *self._geometry_basis[2:]):
            raise ValueError("risk geometry basis changed; start a new builder")
        g.world.validate_sections(g._sections)
        if not g.complete:
            return BuildProgress("waiting_geometry", 0, len(g._pending), time.perf_counter_ns()-start)
        while not self.complete and count < max_nodes and time.perf_counter_ns()-start < max_ns:
            try:
                next(self._work)
                count += 1
            except StopIteration:
                self.complete = True
        return BuildProgress("complete" if self.complete else "risk_building", count,
                             0 if self.complete else 1, time.perf_counter_ns()-start)

    def snapshot(self) -> SpatialRiskSnapshot:
        return SpatialRiskSnapshot(self.snapshot_id, self.version, self.movement_tick,
            self.facts.version, self._geometry_basis[1], self.coverage,
            tuple(self._costs), tuple(self._states) if self.complete else
            (OUTSIDE_COVERAGE,)*len(self._cells), "complete" if self.complete else "building",
            self.horizon_ticks, tuple(self._predictions), self._geometry_basis,
            (self.facts.decision_ns, self.facts.source_status))
