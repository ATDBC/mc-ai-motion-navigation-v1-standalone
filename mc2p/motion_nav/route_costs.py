"""Frozen position costs, independent of their producer and of physical time.

Cells describe the block containing the player's feet (floor on all axes).
Travel cells hold preference points per block. Cover cells hold expected HP loss per tick.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Protocol, runtime_checkable

from mc2p.contracts.common import ContractViolation, require_identifier, require_nonnegative_int


COST_STATUSES = ("computed", "unknown_geometry", "unsupported_model", "outside_coverage")
# First-version preference, pending calibration. Unknown never implies zero risk.
UNCERTAIN_COST_PER_BLOCK = 20.0
# Search in nominal ticks, with a one-second premium per expected HP lost.
# The encounter selector compares the two original estimates.
EXPOSURE_TICKS_PER_HP = 20.0


@dataclass(frozen=True, slots=True)
class RouteCostBasis:
    """Original evidence, never restamped when a worker returns a table."""

    recipe_identity: tuple[str, int]
    world_session: str
    geometry_version: int
    facts_version: int
    sampled_at_ns: int
    coverage: tuple[int, int, int, int, int, int]
    source_basis: tuple = ()
    model_basis: tuple = ()


@runtime_checkable
class RouteCostRecipe(Protocol):
    """Immutable, pickleable preparation data. No actor or input ownership.

    geometry_coverage is an inclusive feet-cell prism. Copying it still leaves
    missing world facts unknown. build must preserve original sampling times.
    """

    @property
    def identity(self) -> tuple[str, int]: ...
    @property
    def geometry_coverage(self) -> tuple[int, int, int, int, int, int]: ...
    def build(self, world_view) -> RouteCostSnapshot: ...


@dataclass(frozen=True, slots=True)
class RouteCostTimings:
    preparation_started_ns: int
    submitted_ns: int
    build_started_ns: int
    build_finished_ns: int
    search_finished_ns: int


def cost_input_identity(snapshot, recipe=None):
    return ("recipe", recipe.identity) if recipe is not None else (
        "snapshot", cost_snapshot_identity(snapshot))


@dataclass(frozen=True, slots=True)
class RouteCostSnapshot:
    """Dense x/y/z grid; z varies fastest, then y, then x.

    All stored fields are immutable Python primitives. Coverage bounds are
    inclusive (min_x, max_x, min_y, max_y, min_z, max_z). Every covered cell
    must have an explicit value and status byte (index into COST_STATUSES).
    Unfinished cells use outside_coverage, even inside the bounding box.
    """

    snapshot_id: str
    version: int
    built_movement_tick: int
    facts_version: int
    geometry_version: int
    coverage: tuple[int, int, int, int, int, int]
    costs: tuple[float, ...]
    statuses: bytes
    basis: RouteCostBasis | None = None
    # Ranged cells contain expected HP loss per tick at the nominal standing point.
    exposure_rate: bool = False

    def __post_init__(self) -> None:
        require_identifier(self.snapshot_id, "route cost snapshot id")
        for name in ("version", "built_movement_tick", "facts_version", "geometry_version"):
            require_nonnegative_int(getattr(self, name), f"route cost {name}")
        bounds = self.coverage
        if (type(bounds) is not tuple or len(bounds) != 6
                or any(type(v) is not int for v in bounds)
                or any(bounds[i] > bounds[i + 1] for i in (0, 2, 4))):
            raise ContractViolation("route cost coverage must be integer inclusive bounds")
        count = math.prod(bounds[i + 1] - bounds[i] + 1 for i in (0, 2, 4))
        if (type(self.costs) is not tuple or len(self.costs) != count
                or any(type(v) not in (int, float) or not math.isfinite(v) or v < 0
                       for v in self.costs)
                or type(self.statuses) is not bytes or len(self.statuses) != count
                or any(v >= len(COST_STATUSES) for v in self.statuses)):
            raise ContractViolation("route cost cells require finite nonnegative costs and explicit statuses")

    @property
    def identity(self) -> tuple[str, int]:
        return self.snapshot_id, self.version

    def cell_at(self, position: tuple[float, float, float]) -> tuple[float, str]:
        x, y, z = (math.floor(value) for value in position)
        x0, x1, y0, y1, z0, z1 = self.coverage
        if not (x0 <= x <= x1 and y0 <= y <= y1 and z0 <= z <= z1):
            return UNCERTAIN_COST_PER_BLOCK, "outside_coverage"
        index = ((x - x0) * (y1 - y0 + 1) + y - y0) * (z1 - z0 + 1) + z - z0
        status = self.statuses[index]
        value = float(self.costs[index])
        return (value if status == 0 else max(value, UNCERTAIN_COST_PER_BLOCK), COST_STATUSES[status])

    def segment_cost(self, start, end, *, stationary_ticks: int = 1) -> float:
        """Integrate cell cost over length, splitting exactly at voxel planes.

        Splitting one line into more edges leaves its cost unchanged. A
        stationary action uses its independent nominal ticks as the weight.
        """
        length = math.dist(start, end)
        if length <= 1.0e-12:
            return self.cell_at(start)[0] * stationary_ticks
        cuts = {0.0, 1.0}
        for a, b in zip(start, end):
            if a != b:
                for plane in range(math.floor(min(a, b)) + 1, math.ceil(max(a, b))):
                    cuts.add((plane - a) / (b - a))
        ordered = sorted(cuts)
        return sum((right - left) * length * self.cell_at(tuple(
            a + (b - a) * ((left + right) / 2) for a, b in zip(start, end)
        ))[0] for left, right in zip(ordered, ordered[1:]))

    def exposure_loss(self, start, end, ticks: float) -> float:
        length = math.dist(start, end)
        rate = (self.cell_at(start)[0] if length <= 1.0e-12
                else self.segment_cost(start, end) / length)
        return rate * ticks

    def planning_cost(self, start, end, ticks: int = 1) -> float:
        if self.exposure_rate:
            return EXPOSURE_TICKS_PER_HP * self.exposure_loss(start, end, ticks)
        return self.segment_cost(start, end, stationary_ticks=ticks)

    def polyline_cost(self, points) -> float:
        return sum(self.segment_cost(a, b) for a, b in zip(points, points[1:]))


def cost_snapshot_identity(snapshot: RouteCostSnapshot | None) -> tuple[str, int] | None:
    return None if snapshot is None else snapshot.identity


def recipe_costs_match(table, recipe, *, world_session, geometry_version) -> bool:
    """A built table must agree with its recipe and copied world evidence."""
    if type(table) is not RouteCostSnapshot or table.basis is None:
        return False
    basis = table.basis
    return (basis.recipe_identity == recipe.identity
            and basis.world_session == world_session
            and basis.geometry_version == geometry_version == table.geometry_version
            and basis.facts_version == table.facts_version
            and basis.coverage == table.coverage)


def candidate_costs_match(candidate, request) -> bool:
    """Validate producer identity even for negative/dead-worker receipts."""
    recipe = request.cost_recipe
    if recipe is None:
        return (candidate.cost_recipe_identity is None
                and (candidate.cost_snapshot_id, candidate.cost_snapshot_version) == (
                    (None, None) if request.route_costs is None else request.route_costs.identity))
    if candidate.cost_recipe_identity != recipe.identity:
        return False
    table = candidate.route_costs
    if table is None:
        return ((candidate.cost_snapshot_id, candidate.cost_snapshot_version) == (None, None)
                and candidate.cost_build_status in ("build_failed", "worker_died", "deadline_exceeded"))
    return (candidate.cost_build_status == "complete"
            and recipe_costs_match(table, recipe, world_session=request.world_session,
                                   geometry_version=candidate.geometry_revision)
            and (candidate.cost_snapshot_id, candidate.cost_snapshot_version) == table.identity)
