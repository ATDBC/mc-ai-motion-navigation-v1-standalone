"""Finite standable surfaces derived from known collision geometry."""
from __future__ import annotations

from dataclasses import dataclass, replace
import math
import struct
from typing import TYPE_CHECKING

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.body_state import BODY_STATE_DECLARATIONS, BodyStateKind, classify_body_state
from mc2p.motion_nav.geometry import (
    QueryStatus, SupportResult, _axis_cells, occupied_cells_for_sweep, query_support,
    required_cells_for_sweep, shape_owner_is_fully_covered,
    support_owner_can_reach_height, sweep,
)
from mc2p.motion_nav.ground_route_execution import GroundCompletionRegion
from mc2p.motion_nav.standing_regions import CellKind, classify_cell
from mc2p.motion_nav.thin_snow import (
    ThinSnowFoundation, thin_snow_foundation, thin_snow_foundations_along, thin_snow_ground_view,
)
from mc2p.motion_nav.world_model import (
    Aabb, BlockPos, COLLISION_OWNER_BELOW_REACH_CELLS, CellKnowledge,
    MAX_BLOCK_COLLISION_Y, WorldKnowledge, WorldQueryCache, WorldView,
)

if TYPE_CHECKING:
    from mc2p.motion_nav.ground_motion import GroundMotionProfile
    from mc2p.motion_nav.runtime_adapter import BodyState


_EPSILON = 1.0e-9


@dataclass(frozen=True, order=True, slots=True)
class SurfaceNodeId:
    column_x: int
    column_z: int
    vertical_band: int
    surface_index: int

    def __post_init__(self) -> None:
        if any(type(value) is not int for value in (
                self.column_x, self.column_z, self.vertical_band,
                self.surface_index)):
            raise ContractViolation("surface node id must use integers")
        if self.surface_index < 0:
            raise ContractViolation("surface index must be nonnegative")


@dataclass(frozen=True, slots=True)
class HorizontalRegion:
    min_x: float
    min_z: float
    max_x: float
    max_z: float

    def __post_init__(self) -> None:
        values = (self.min_x, self.min_z, self.max_x, self.max_z)
        if any(type(value) not in (int, float) or not math.isfinite(float(value))
               for value in values):
            raise ContractViolation("surface region coordinates must be finite")
        if not self.min_x < self.max_x or not self.min_z < self.max_z:
            raise ContractViolation("surface region must have positive area")


@dataclass(frozen=True, slots=True)
class SupportSurface:
    node_id: SurfaceNodeId
    position: tuple[float, float, float]
    region: HorizontalRegion
    support_fraction: float
    materials: tuple[str, ...]
    dependencies: tuple[BlockPos, ...]
    thin_snow_foundations: tuple[ThinSnowFoundation, ...] = ()

    def __post_init__(self) -> None:
        if type(self.node_id) is not SurfaceNodeId:
            raise ContractViolation("support surface requires a typed node id")
        if (type(self.position) is not tuple or len(self.position) != 3
                or any(type(value) not in (int, float)
                       or not math.isfinite(float(value))
                       for value in self.position)):
            raise ContractViolation("support surface position must be finite")
        if type(self.region) is not HorizontalRegion:
            raise ContractViolation("support surface requires a horizontal region")
        if not 0.0 <= self.support_fraction <= 1.0:
            raise ContractViolation("support fraction must be within 0..1")
        if (type(self.materials) is not tuple or type(self.dependencies) is not tuple
                or type(self.thin_snow_foundations) is not tuple):
            raise ContractViolation("support surface facts must be immutable")


@dataclass(frozen=True, slots=True)
class SupportSurfaceResult:
    status: QueryStatus
    surfaces: tuple[SupportSurface, ...]
    dependencies: tuple[BlockPos, ...]
    missing_cells: tuple[BlockPos, ...] = ()


@dataclass(frozen=True, slots=True)
class StandablePointResult:
    status: QueryStatus
    position: tuple[float, float, float] | None = None
    dependencies: tuple[BlockPos, ...] = ()
    missing_cells: tuple[BlockPos, ...] = ()


@dataclass(slots=True)
class StandableRegionDiagnostics:
    """Optional bounded grid counters for performance evidence."""

    x_boundaries: int = 0
    z_boundaries: int = 0
    cell_count: int = 0
    valid_cell_count: int = 0


@dataclass(frozen=True, slots=True)
class StandableRegionResult:
    status: QueryStatus
    completion_region: GroundCompletionRegion | None = None
    dependencies: tuple[BlockPos, ...] = ()
    missing_cells: tuple[BlockPos, ...] = ()

    @property
    def position(self) -> tuple[float, float, float] | None:
        return None if self.completion_region is None else self.completion_region.reference_point


def _largest_valid_subrectangle(
    xs: tuple[float, ...],
    zs: tuple[float, ...],
    valid_cells: tuple[tuple[bool, ...], ...],
) -> tuple[float, float, float, float] | None:
    """Return the largest all-valid grid rectangle with a stable tie break."""
    nx, nz = len(xs) - 1, len(zs) - 1
    if (nx <= 0 or nz <= 0 or len(valid_cells) != nx
            or any(len(column) != nz for column in valid_cells)):
        return None
    prefix = [[0] * (nz + 1) for _ in range(nx + 1)]
    for x in range(nx):
        for z in range(nz):
            prefix[x + 1][z + 1] = (
                prefix[x][z + 1] + prefix[x + 1][z] - prefix[x][z]
                + int(valid_cells[x][z])
            )
    best: tuple[float, float, float, float, float] | None = None
    for x0 in range(nx):
        for x1 in range(x0 + 1, nx + 1):
            for z0 in range(nz):
                for z1 in range(z0 + 1, nz + 1):
                    count = (prefix[x1][z1] - prefix[x0][z1]
                             - prefix[x1][z0] + prefix[x0][z0])
                    if count != (x1 - x0) * (z1 - z0):
                        continue
                    rectangle = (xs[x0], zs[z0], xs[x1], zs[z1])
                    area = (rectangle[2] - rectangle[0]) * (rectangle[3] - rectangle[1])
                    key = (-area, *rectangle)
                    if best is None or key < best:
                        best = key
    return None if best is None else best[1:]


def _region_sweep(body: Aabb, delta: tuple[float, float, float], world: WorldView,
                  *, query_cache: WorldQueryCache):
    # Byte keys retain every floating-point bit, including the sign of zero.
    key = ('region_sweep', struct.pack('!9d', *body.as_tuple(), *delta))
    result = query_cache.point_result(key)
    if result is None:
        result = sweep(body, delta, world, query_cache=query_cache)
        query_cache._store_point_result(key, result)
    return result


def _region_support(body: Aabb, world: WorldView, *,
                    vertical_tolerance: float = .05,
                    query_cache: WorldQueryCache,
                    ground_profile: GroundMotionProfile | None = None):
    model = None if ground_profile is None else (
        ground_profile.support_materials, ground_profile.motion_catalog, ground_profile.ground_model_id)
    key = ('region_support', struct.pack('!7d', *body.as_tuple(), vertical_tolerance), model)
    result = query_cache.point_result(key)
    if result is None:
        result = query_support(body, world, vertical_tolerance=vertical_tolerance,
                               query_cache=query_cache,
                               allows_support=None if ground_profile is None else ground_profile.allows_support)
        query_cache._store_point_result(key, result)
    return result


def _region_clearance_owners(
    body: Aabb, world: WorldView, *, query_cache: WorldQueryCache,
) -> set[BlockPos]:
    still = (0., 0., 0.)
    direct = set(occupied_cells_for_sweep(body, still))
    return {
        owner for owner in required_cells_for_sweep(body, still)
        if owner in direct or not shape_owner_is_fully_covered(
            world, owner, query_cache=query_cache,
        )
    }


def _flat_region_supports_every_point(envelope, support, boxes, cache, allowed_materials,
                                      ground_profile, body_width, minimum_support_fraction):
    if support.status is not QueryStatus.FEASIBLE or support.missing_cells:
        return False
    # Support union drops strips at most epsilon wide at tile edges. Leave
    # room for those strips and rounding; marginal fractions use the grid.
    coordinate_ulp = math.ulp(max(abs(envelope.min_x), abs(envelope.max_x),
                                  abs(envelope.min_z), abs(envelope.max_z)))
    minimum_width = body_width - 2 * coordinate_ulp
    if minimum_width <= 0 or minimum_support_fraction > (
            1. - 8 * (_EPSILON + coordinate_ulp) / minimum_width):
        return False
    if minimum_width * minimum_width <= 2 * _EPSILON:
        return False

    supported = set()
    support_owners = set(support.dependencies)
    for box, owner in boxes:
        x, _, z = owner
        block = cache.cell(owner).block
        if (block is None or owner not in support_owners
                or (allowed_materials is not None and block.material_key not in allowed_materials)
                or (ground_profile is not None and not ground_profile.allows_support(block))
                or (box.min_x, box.max_x, box.min_z, box.max_z) != (x, x + 1, z, z + 1)):
            return False
        supported.add((x, z))
    return all((x, z) in supported for x in _axis_cells(envelope.min_x, envelope.max_x)
               for z in _axis_cells(envelope.min_z, envelope.max_z))


def standable_region_in_goal(world: WorldView, surface: SupportSurface, region: Aabb,
                             *, body_width: float = .6, body_height: float = 1.8,
                             minimum_support_fraction: float = .5,
                             connection_from: tuple[float, float, float] | None = None,
                             allowed_materials: frozenset[str] | None = None,
                             ground_profile: GroundMotionProfile | None = None,
                             query_cache: WorldQueryCache | None = None,
                             diagnostics: StandableRegionDiagnostics | None = None,
                             ) -> StandableRegionResult:
    """Select one exact positive-area region from a unified geometry grid."""
    if query_cache is not None and type(query_cache) is not WorldQueryCache:
        raise ContractViolation("surface query cache must use WorldQueryCache")
    if query_cache is not None:
        query_cache.validate_for(world)
    else:
        query_cache = WorldQueryCache(world)
    if diagnostics is not None and type(diagnostics) is not StandableRegionDiagnostics:
        raise ContractViolation("standable region diagnostics must use the typed counter")
    if diagnostics is not None:
        diagnostics.x_boundaries = 0
        diagnostics.z_boundaries = 0
        diagnostics.cell_count = 0
        diagnostics.valid_cell_count = 0
    if (not math.isfinite(body_width) or not math.isfinite(body_height)
            or body_width <= 0 or body_height <= 0
            or not 0 < minimum_support_fraction <= 1):
        raise ContractViolation("standable region body/support limits are invalid")
    # The historical overlap helper permits numerical contact. A completion
    # reference must belong to the original goal exactly, including height.
    if not region.min_y <= surface.position[1] <= region.max_y:
        return StandableRegionResult(QueryStatus.BLOCKED)
    overlap = _region_overlap(surface, region)
    if overlap is None:
        return StandableRegionResult(QueryStatus.BLOCKED)
    lx, hx, lz, hz = overlap
    if lx >= hx or lz >= hz:
        return StandableRegionResult(QueryStatus.BLOCKED)
    y, half = surface.position[1], body_width / 2
    if ground_profile is not None:
        allowed_materials = ground_profile.support_materials or None
    envelope = Aabb(lx-half, y, lz-half, hx+half, y+body_height, hz+half)
    occupied = set(occupied_cells_for_sweep(envelope, (0., 0., 0.)))
    selected = _region_clearance_owners(envelope, world, query_cache=query_cache)
    envelope_support = _region_support(envelope, world, query_cache=query_cache)
    selected.update(envelope_support.dependencies)
    selected = {owner for owner in selected
                if support_owner_can_reach_height(owner[1], y-.05)}
    missing: set[BlockPos] = set()
    unsupported = False
    support_boxes: list[tuple[Aabb, BlockPos]] = []
    blockers: list[tuple[float, float, float, float, BlockPos, QueryStatus]] = []
    for owner in sorted(selected):
        fact = world.cell(owner) if query_cache is None else query_cache.cell(owner)
        if fact.knowledge is CellKnowledge.UNKNOWN:
            missing.add(owner)
            boxes = (Aabb(owner[0], owner[1], owner[2],
                          owner[0]+1, owner[1]+MAX_BLOCK_COLLISION_Y, owner[2]+1),)
            blocker_status = QueryStatus.NEEDS_INFORMATION
        elif fact.knowledge is CellKnowledge.AIR:
            continue
        else:
            assert fact.block is not None
            if fact.block.fluid or fact.block.collision_kind == 'unsupported':
                if allowed_materials is not None:
                    return StandableRegionResult(
                        QueryStatus.UNSUPPORTED,
                        dependencies=tuple(sorted(set(surface.dependencies) | selected)),
                    )
                unsupported = True
                boxes = (Aabb(owner[0], owner[1], owner[2],
                              owner[0]+1, owner[1]+MAX_BLOCK_COLLISION_Y, owner[2]+1),)
                blocker_status = QueryStatus.UNSUPPORTED
            else:
                boxes = query_cache.collision_boxes(owner)
                blocker_status = QueryStatus.BLOCKED
                if (ground_profile is not None and owner in occupied
                        and not ground_profile.allows_occupancy(fact.block)):
                    x, _, z = owner
                    blockers.append((x-half, z-half, x+1+half, z+1+half,
                                     owner, QueryStatus.UNSUPPORTED))
        for box in boxes:
            if abs(box.max_y-y) <= .05:
                support_boxes.append((box, owner))
            if box.min_y >= y+body_height-_EPSILON or box.max_y <= y+_EPSILON:
                continue
            blocker = (box.min_x-half, box.min_z-half,
                       box.max_x+half, box.max_z+half, owner, blocker_status)
            if (blocker[0] < hx-_EPSILON and blocker[2] > lx+_EPSILON
                    and blocker[1] < hz-_EPSILON and blocker[3] > lz+_EPSILON):
                blockers.append(blocker)
    dependencies = set(surface.dependencies) | selected
    def rejected(status):
        return StandableRegionResult(status, dependencies=tuple(sorted(dependencies)),
                                     missing_cells=tuple(sorted(missing)))
    xs = {lx, hx}
    zs = {lz, hz}
    for min_x, min_z, max_x, max_z, _, _ in blockers:
        xs.update(value for value in (min_x, max_x) if lx < value < hx)
        zs.update(value for value in (min_z, max_z) if lz < value < hz)
    for box, _ in support_boxes:
        xs.update(value for edge in (box.min_x, box.max_x)
                  for value in (edge-half, edge+half) if lx < value < hx)
        zs.update(value for edge in (box.min_z, box.max_z)
                  for value in (edge-half, edge+half) if lz < value < hz)
    ordered_xs, ordered_zs = tuple(sorted(xs)), tuple(sorted(zs))
    if diagnostics is not None:
        diagnostics.x_boundaries = len(ordered_xs)
        diagnostics.z_boundaries = len(ordered_zs)
        diagnostics.cell_count = (len(ordered_xs)-1) * (len(ordered_zs)-1)

    if (diagnostics is None and world._is_current() and not blockers and not missing and not unsupported
            and _flat_region_supports_every_point(
                envelope, envelope_support, support_boxes, query_cache,
                allowed_materials, ground_profile, body_width, minimum_support_fraction,
            )):
        # The grid's full rectangle must beat every proper subrectangle even
        # after rounding the area. A boundary a few ulps inside can tie it.
        width, depth = hx - lx, hz - lz
        smaller_width = max(hx - ordered_xs[1], ordered_xs[-2] - lx)
        smaller_depth = max(hz - ordered_zs[1], ordered_zs[-2] - lz)
        if (width * depth > max(smaller_width * depth, width * smaller_depth)
                and _region_sweep(envelope, (0., 0., 0.), world,
                                  query_cache=query_cache).status is QueryStatus.FEASIBLE):
            # Still sweeps and support queries choose owners independently per
            # column, with the same vertical bounds at every sample. Every
            # sample's owners belong to the full envelope, whose owners the
            # grid also adds explicitly.
            exact_dependencies = set(required_cells_for_sweep(envelope, (0., 0., 0.)))
            exact_dependencies.update(envelope_support.dependencies)
            return _complete_standable_region(
                surface, region, connection_from, (lx, lz, hx, hz),
                dependencies, exact_dependencies,
            )

    threshold_cut = False
    clearance_at = {}
    support_at: dict[tuple[float, float], SupportResult] = {}
    valid_columns: list[tuple[bool, ...]] = []
    for x0, x1 in zip(ordered_xs, ordered_xs[1:]):
        column = []
        for z0, z1 in zip(ordered_zs, ordered_zs[1:]):
            center_x, center_z = (x0+x1)/2, (z0+z1)/2
            direct = tuple(item for item in blockers
                           if item[0]+_EPSILON < center_x < item[2]-_EPSILON
                           and item[1]+_EPSILON < center_z < item[3]-_EPSILON)
            direct_statuses = {item[5] for item in direct}
            if QueryStatus.NEEDS_INFORMATION in direct_statuses:
                missing.update(item[4] for item in direct
                               if item[5] is QueryStatus.NEEDS_INFORMATION)
            unsupported |= QueryStatus.UNSUPPORTED in direct_statuses
            center_body = Aabb(center_x-half, y, center_z-half,
                               center_x+half, y+body_height, center_z+half)
            clearance = _region_sweep(center_body, (0., 0., 0.), world, query_cache=query_cache)
            clearance_at[(center_x, center_z)] = clearance
            missing.update(clearance.missing_cells)
            unsupported |= clearance.status is QueryStatus.UNSUPPORTED
            fractions = []
            corner_statuses = []
            for x in (x0, x1):
                for z in (z0, z1):
                    point = (x, z)
                    support = support_at.get(point)
                    if support is None:
                        body = Aabb(x-half, y, z-half, x+half, y+body_height, z+half)
                        support = _region_support(
                            body, world, query_cache=query_cache, ground_profile=ground_profile)
                        support_at[point] = support
                    missing.update(support.missing_cells)
                    status = support.status
                    if (status is QueryStatus.FEASIBLE and allowed_materials is not None
                            and not set(support.support_materials) <= allowed_materials):
                        status = QueryStatus.UNSUPPORTED
                    unsupported |= status is QueryStatus.UNSUPPORTED
                    corner_statuses.append(status)
                    fractions.append(support.support_fraction)
            support_known = all(status is QueryStatus.FEASIBLE for status in corner_statuses)
            supported = (support_known
                         and min(fractions)+_EPSILON >= minimum_support_fraction)
            if (support_known and min(fractions)+_EPSILON < minimum_support_fraction
                    <= max(fractions)+_EPSILON):
                threshold_cut = True
            column.append(not direct and clearance.status is QueryStatus.FEASIBLE and supported)
        valid_columns.append(tuple(column))
    valid_cells = tuple(valid_columns)
    if diagnostics is not None:
        diagnostics.valid_cell_count = sum(sum(column) for column in valid_cells)
    selected_rectangle = _largest_valid_subrectangle(ordered_xs, ordered_zs, valid_cells)
    if selected_rectangle is None:
        return rejected(QueryStatus.NEEDS_INFORMATION if missing else
                        QueryStatus.UNSUPPORTED if unsupported or threshold_cut
                        else QueryStatus.BLOCKED)
    lx, lz, hx, hz = selected_rectangle

    # Re-run exact queries only over the bound rectangle.  This prevents facts
    # from rejected candidate areas leaking into the execution contract.
    # ``surface_key`` below carries the surface identity.  Do not copy the
    # surface discovery dependencies: they cover rejected points as well.
    exact_dependencies: set[BlockPos] = set()
    selected_xs = tuple(value for value in ordered_xs if lx-_EPSILON <= value <= hx+_EPSILON)
    selected_zs = tuple(value for value in ordered_zs if lz-_EPSILON <= value <= hz+_EPSILON)
    exact_points = {(x, z) for x in selected_xs for z in selected_zs}
    exact_points.update(((x0+x1)/2, (z0+z1)/2)
                        for x0, x1 in zip(selected_xs, selected_xs[1:])
                        for z0, z1 in zip(selected_zs, selected_zs[1:]))
    for x, z in sorted(exact_points):
        body = Aabb(x-half, y, z-half, x+half, y+body_height, z+half)
        clearance = clearance_at.get((x, z))
        if clearance is None:
            clearance = _region_sweep(
                body, (0., 0., 0.), world, query_cache=query_cache,
            )
        support = support_at.get((x, z))
        if support is None:
            support = _region_support(
                body, world, query_cache=query_cache, ground_profile=ground_profile)
        exact_dependencies.update((*clearance.dependencies, *support.dependencies))
        missing.update((*clearance.missing_cells, *support.missing_cells))
        material_ok = (allowed_materials is None
                       or set(support.support_materials) <= allowed_materials)
        if (clearance.status is not QueryStatus.FEASIBLE
                or support.status is not QueryStatus.FEASIBLE
                or support.support_fraction+_EPSILON < minimum_support_fraction
                or not material_ok):
            exact_unsupported = (not material_ok or QueryStatus.UNSUPPORTED in
                                 (clearance.status, support.status))
            return rejected(QueryStatus.NEEDS_INFORMATION if missing else
                            QueryStatus.UNSUPPORTED if exact_unsupported else QueryStatus.BLOCKED)
    # Full rectangle envelope records clearance and support owners between
    # vertices, including facts which select its exact shape boundaries.
    exact_envelope = Aabb(lx-half, y, lz-half, hx+half, y+body_height, hz+half)
    exact_dependencies.update(required_cells_for_sweep(exact_envelope, (0., 0., 0.)))
    # Keep only owners which define an accepted rectangle boundary.
    for min_x, min_z, max_x, max_z, owner, _ in blockers:
        touches_x = ((abs(lx-min_x) <= _EPSILON or abs(lx-max_x) <= _EPSILON
                      or abs(hx-min_x) <= _EPSILON or abs(hx-max_x) <= _EPSILON)
                     and min_z < hz-_EPSILON and max_z > lz+_EPSILON)
        touches_z = ((abs(lz-min_z) <= _EPSILON or abs(lz-max_z) <= _EPSILON
                      or abs(hz-min_z) <= _EPSILON or abs(hz-max_z) <= _EPSILON)
                     and min_x < hx-_EPSILON and max_x > lx+_EPSILON)
        if (touches_x or touches_z) and world.cell(owner).knowledge is CellKnowledge.BLOCK:
            exact_dependencies.add(owner)
    exact_dependencies.update(_region_support(exact_envelope, world, query_cache=query_cache).dependencies)
    return _complete_standable_region(
        surface, region, connection_from, (lx, lz, hx, hz), dependencies, exact_dependencies,
    )


def _complete_standable_region(surface, region, connection_from, rectangle,
                               dependencies, exact_dependencies):
    lx, lz, hx, hz = rectangle
    y = surface.position[1]
    # Retain the supporting surface identity, but not unused point-selection
    # facts outside the accepted body envelope (D059/D060).
    center = ((lx+hx)/2, (lz+hz)/2)
    x, z = center
    if connection_from is not None:
        # Project the incoming axis-aligned leg into the rectangle. Equal
        # line distance chooses the largest interior margin, then coordinate.
        target_x, target_z = (region.min_x+region.max_x)/2, (region.min_z+region.max_z)/2
        dx, dz = target_x-connection_from[0], target_z-connection_from[2]
        low, high = 0., math.inf
        for origin, delta, minimum, maximum in (
                (connection_from[0], dx, lx, hx), (connection_from[2], dz, lz, hz)):
            if abs(delta) <= _EPSILON:
                if not minimum <= origin <= maximum:
                    high = -1.
            else:
                a, b = sorted(((minimum-origin)/delta, (maximum-origin)/delta))
                low, high = max(low, a), min(high, b)
        if low < high and math.isfinite(high):
            # On the projected incoming ray, choose the point maximizing the
            # minimum rectangular boundary margin. Piecewise-linear extrema
            # occur at intersections of these four affine distances.
            margins = ((connection_from[0]-lx, dx), (hx-connection_from[0], -dx),
                       (connection_from[2]-lz, dz), (hz-connection_from[2], -dz))
            values = {low, high, (low+high)/2}
            for a, da in margins:
                for b, db in margins:
                    if abs(da-db) > _EPSILON:
                        value = (b-a)/(da-db)
                        if low <= value <= high:
                            values.add(value)
            t = min(values, key=lambda v: (-min(a+da*v for a, da in margins),
                                          connection_from[0]+dx*v, connection_from[2]+dz*v))
            x, z = connection_from[0]+dx*t, connection_from[2]+dz*t
    bounds = Aabb(lx, max(region.min_y, y-.05), lz,
                  hx, min(region.max_y, y+.05), hz)
    node = surface.node_id
    completion = GroundCompletionRegion(bounds, (x, y, z), y,
        (node.column_x, node.column_z, node.vertical_band, node.surface_index),
        tuple(sorted(exact_dependencies)))
    return StandableRegionResult(QueryStatus.FEASIBLE, completion, tuple(sorted(dependencies)))


def validate_standable_region(
    world: WorldView,
    surface: SupportSurface,
    goal_region: Aabb,
    expected: GroundCompletionRegion,
    *,
    body_width: float = .6,
    body_height: float = 1.8,
    minimum_support_fraction: float = .5,
    allowed_materials: frozenset[str] | None = None,
    ground_profile: GroundMotionProfile | None = None,
    query_cache: WorldQueryCache | None = None,
) -> StandableRegionResult:
    """Validate one bound completion region without selecting a replacement."""
    if (type(world) is not WorldView or type(surface) is not SupportSurface
            or type(goal_region) is not Aabb
            or type(expected) is not GroundCompletionRegion):
        raise ContractViolation("standable region validation requires typed inputs")
    if query_cache is not None:
        query_cache.validate_for(world)
    if (not math.isfinite(body_width) or not math.isfinite(body_height)
            or body_width <= 0 or body_height <= 0
            or not 0 < minimum_support_fraction <= 1):
        raise ContractViolation("standable region validation limits are invalid")
    if allowed_materials is not None and type(allowed_materials) is not frozenset:
        raise ContractViolation("standable region materials must be immutable")
    if ground_profile is not None:
        allowed_materials = ground_profile.support_materials or None

    bounds = expected.bounds
    node = surface.node_id
    identity = (node.column_x, node.column_z, node.vertical_band, node.surface_index)
    if (expected.surface_identity != identity
            or abs(expected.support_height - surface.position[1]) > _EPSILON
            or expected.reference_point[1] != expected.support_height):
        return StandableRegionResult(QueryStatus.BLOCKED)
    goal_values, bound_values = goal_region.as_tuple(), bounds.as_tuple()
    if (any(goal_values[index] > bound_values[index] + _EPSILON for index in range(3))
            or any(bound_values[index] > goal_values[index] + _EPSILON
                   for index in range(3, 6))
            or bounds.max_x <= bounds.min_x + _EPSILON
            or bounds.max_z <= bounds.min_z + _EPSILON
            or not expected.contains(expected.reference_point)):
        return StandableRegionResult(QueryStatus.BLOCKED)
    if (bounds.min_x < surface.region.min_x - _EPSILON
            or bounds.max_x > surface.region.max_x + _EPSILON
            or bounds.min_z < surface.region.min_z - _EPSILON
            or bounds.max_z > surface.region.max_z + _EPSILON):
        return StandableRegionResult(QueryStatus.BLOCKED)

    y, half = expected.support_height, body_width / 2.0
    envelope = Aabb(
        bounds.min_x-half, y, bounds.min_z-half,
        bounds.max_x+half, y+body_height, bounds.max_z+half,
    )
    clearance_owners = _region_clearance_owners(envelope, world, query_cache=query_cache)
    owners = {owner for owner in clearance_owners
              if support_owner_can_reach_height(owner[1], y-.05)}
    xs, zs = {bounds.min_x, bounds.max_x}, {bounds.min_z, bounds.max_z}
    for owner in sorted(owners):
        fact = world.cell(owner) if query_cache is None else query_cache.cell(owner)
        if fact.knowledge is CellKnowledge.UNKNOWN:
            boxes = (Aabb(owner[0], owner[1], owner[2],
                          owner[0]+1, owner[1]+MAX_BLOCK_COLLISION_Y, owner[2]+1),)
        elif fact.knowledge is CellKnowledge.AIR:
            continue
        else:
            assert fact.block is not None
            boxes = fact.block.world_boxes(owner)
        for box in boxes:
            if abs(box.max_y-y) <= .05:
                xs.update(value for edge in (box.min_x, box.max_x)
                          for value in (edge-half, edge+half)
                          if bounds.min_x < value < bounds.max_x)
                zs.update(value for edge in (box.min_z, box.max_z)
                          for value in (edge-half, edge+half)
                          if bounds.min_z < value < bounds.max_z)
            if box.min_y < y+body_height-_EPSILON and box.max_y > y+_EPSILON:
                xs.update(value for value in (box.min_x-half, box.max_x+half)
                          if bounds.min_x < value < bounds.max_x)
                zs.update(value for value in (box.min_z-half, box.max_z+half)
                          if bounds.min_z < value < bounds.max_z)

    ordered_xs, ordered_zs = tuple(sorted(xs)), tuple(sorted(zs))
    points = {
        (x, z) for x in ordered_xs for z in ordered_zs
    }
    points.update(
        ((x0+x1)/2.0, (z0+z1)/2.0)
        for x0, x1 in zip(ordered_xs, ordered_xs[1:])
        for z0, z1 in zip(ordered_zs, ordered_zs[1:])
    )
    dependencies: set[BlockPos] = set()
    missing: set[BlockPos] = set()
    blocked = False
    unsupported = (ground_profile is not None
                   and not ground_profile.allows_occupancy_cells(
                       world, occupied_cells_for_sweep(envelope, (0., 0., 0.)), query_cache))
    allows_support = None if ground_profile is None else ground_profile.allows_support
    for x, z in sorted(points):
        body = Aabb(x-half, y, z-half, x+half, y+body_height, z+half)
        clearance = sweep(body, (0., 0., 0.), world, query_cache=query_cache)
        support = query_support(body, world, query_cache=query_cache, allows_support=allows_support)
        dependencies.update((*clearance.dependencies, *support.dependencies))
        missing.update((*clearance.missing_cells, *support.missing_cells))
        material_ok = (
            allowed_materials is None
            or set(support.support_materials) <= allowed_materials
        )
        unsupported |= (
            not material_ok
            or clearance.status is QueryStatus.UNSUPPORTED
            or support.status is QueryStatus.UNSUPPORTED
        )
        blocked |= (
            clearance.status is QueryStatus.BLOCKED
            or support.status is QueryStatus.BLOCKED
            or (support.status is QueryStatus.FEASIBLE
                and support.support_fraction + _EPSILON < minimum_support_fraction)
        )
    dependencies.update(clearance_owners)
    dependencies_tuple = tuple(sorted(dependencies))
    if missing:
        return StandableRegionResult(
            QueryStatus.NEEDS_INFORMATION,
            dependencies=dependencies_tuple,
            missing_cells=tuple(sorted(missing)),
        )
    if unsupported:
        return StandableRegionResult(
            QueryStatus.UNSUPPORTED,
            dependencies=dependencies_tuple,
        )
    if blocked:
        return StandableRegionResult(
            QueryStatus.BLOCKED,
            dependencies=dependencies_tuple,
        )
    refreshed = GroundCompletionRegion(
        bounds,
        expected.reference_point,
        expected.support_height,
        expected.surface_identity,
        dependencies_tuple,
    )
    return StandableRegionResult(
        QueryStatus.FEASIBLE,
        refreshed,
        dependencies_tuple,
    )


def _region_overlap(surface: SupportSurface, region: Aabb):
    top_y = surface.position[1]
    if not region.min_y - _EPSILON <= top_y <= region.max_y + _EPSILON:
        return None
    low_x, high_x = max(region.min_x, surface.region.min_x), min(region.max_x, surface.region.max_x)
    low_z, high_z = max(region.min_z, surface.region.min_z), min(region.max_z, surface.region.max_z)
    if low_x > high_x + _EPSILON or low_z > high_z + _EPSILON:
        return None
    return low_x, high_x, low_z, high_z


def surface_overlaps_region(surface: SupportSurface, region: Aabb) -> bool:
    """Cheap necessary condition; final admission must verify a real body."""
    return _region_overlap(surface, region) is not None


def subblock_walk_sweeps(body: Aabb, delta: tuple[float, float, float]):
    dx, dy, dz = delta
    if dy > 0.:
        return (body, (0., dy, 0.)), (body.moved(0., dy, 0.), (dx, 0., dz))
    return (body, (dx, 0., dz)), (body.moved(dx, 0., dz), (0., dy, 0.))


def query_subblock_walk_connection(world: WorldView, start: Aabb,
                                  delta: tuple[float, float, float], *,
                                  minimum_support_fraction: float = .5,
                                  observed_start_minimum_support: float | None = None,
                                  query_cache: WorldQueryCache | None = None,
                                  ground_profile: GroundMotionProfile | None = None) -> StandablePointResult:
    """Prove one short automatic step and support across both tread heights."""
    dx, dy, dz = delta
    if (abs(dy) > .6 + _EPSILON
            or not _EPSILON < math.hypot(dx, dz) <= 1.5 + _EPSILON):
        return StandablePointResult(QueryStatus.BLOCKED)
    dependencies: set[BlockPos] = set()
    missing: set[BlockPos] = set()
    for body, movement in subblock_walk_sweeps(start, delta):
        clearance = sweep(body, movement, world, query_cache=query_cache)
        dependencies.update(clearance.dependencies)
        missing.update(clearance.missing_cells)
        if clearance.status in (QueryStatus.BLOCKED, QueryStatus.UNSUPPORTED):
            return StandablePointResult(clearance.status, dependencies=tuple(sorted(dependencies)))
        if ground_profile is not None and not ground_profile.allows_occupancy_cells(
                world, occupied_cells_for_sweep(body, movement), query_cache):
            return StandablePointResult(QueryStatus.UNSUPPORTED, dependencies=tuple(sorted(dependencies)))
    if missing:
        return StandablePointResult(QueryStatus.NEEDS_INFORMATION, dependencies=tuple(sorted(dependencies)),
                                    missing_cells=tuple(sorted(missing)))

    allows_support = None if ground_profile is None else ground_profile.allows_support
    previous_fraction = observed_start_minimum_support
    low_y, high_y = sorted((start.min_y, start.min_y + dy))
    for fraction in (0., .25, .5, .75, 1.):
        if fraction in (0., 1.):
            height, support_height_range = dy * fraction, None
        else:
            # Measure the union across both tread heights so split
            # footprints count once.
            height, support_height_range = high_y - start.min_y, (low_y - .05, high_y + .05)
        checked = query_support(start.moved(dx * fraction, height, dz * fraction), world,
                                query_cache=query_cache, allows_support=allows_support,
                                support_height_range=support_height_range)
        dependencies.update(checked.dependencies)
        minimum = (minimum_support_fraction if previous_fraction is None or fraction == 1.
                   else previous_fraction)
        if (checked.status is not QueryStatus.FEASIBLE
                or checked.support_fraction + _EPSILON < minimum):
            status = checked.status
            if status is QueryStatus.FEASIBLE:
                status = QueryStatus.NEEDS_INFORMATION if checked.missing_cells else QueryStatus.BLOCKED
            return StandablePointResult(status, dependencies=tuple(sorted(dependencies)),
                                        missing_cells=checked.missing_cells)
        if previous_fraction is not None:
            previous_fraction = (checked.support_fraction
                                 if checked.support_fraction + _EPSILON < minimum_support_fraction else None)
    return StandablePointResult(QueryStatus.FEASIBLE, dependencies=tuple(sorted(dependencies)))


def standable_point_in_region(world: WorldView, surface: SupportSurface, region: Aabb,
                              *, body_width: float = .6, body_height: float = 1.8,
                              minimum_support_fraction: float = .5,
                              connection_from: tuple[float, float, float] | None = None,
                              observed_start_minimum_support: float | None = None,
                              query_cache: WorldQueryCache | None = None,
                              ground_profile: GroundMotionProfile | None = None) -> StandablePointResult:
    """Select a concrete goal position with the existing clearance/support rules."""
    if observed_start_minimum_support is not None and (
            type(observed_start_minimum_support) not in (int, float)
            or not math.isfinite(observed_start_minimum_support)
            or not 0 < observed_start_minimum_support <= minimum_support_fraction):
        raise ContractViolation("observed start support minimum is invalid")
    if query_cache is not None and (
            type(query_cache) is not WorldQueryCache
            or query_cache.world is not world):
        raise ContractViolation("standable point query cache belongs to another world view")
    overlap = _region_overlap(surface, region)
    if overlap is None:
        return StandablePointResult(QueryStatus.BLOCKED)
    low_x, high_x, low_z, high_z = overlap
    center_x = (region.min_x + region.max_x) / 2
    center_z = (region.min_z + region.max_z) / 2
    primary = (min(max(center_x, low_x), high_x), min(max(center_z, low_z), high_z))
    candidates = dict.fromkeys((primary, ((low_x + high_x) / 2, (low_z + high_z) / 2),
                               *((x, z) for x in (low_x, high_x) for z in (low_z, high_z))))
    dependencies, missing = set(surface.dependencies), set()
    unsupported = False
    y, half = surface.position[1], body_width / 2
    allows_support = None if ground_profile is None else ground_profile.allows_support
    for x, z in candidates:
        body = Aabb(x - half, y, z - half, x + half, y + body_height, z + half)
        if connection_from is not None and abs(y - connection_from[1]) > _EPSILON:
            dx, dy, dz = x - connection_from[0], y - connection_from[1], z - connection_from[2]
            if ground_profile is not None and not ground_profile.allows_support_materials(surface.materials):
                unsupported = True
                continue
            connection = query_subblock_walk_connection(
                world, body.moved(-dx, -dy, -dz), (dx, dy, dz),
                minimum_support_fraction=minimum_support_fraction,
                observed_start_minimum_support=observed_start_minimum_support,
                query_cache=query_cache, ground_profile=ground_profile,
            )
            dependencies.update(connection.dependencies)
            missing.update(connection.missing_cells)
            unsupported |= connection.status is QueryStatus.UNSUPPORTED
            if connection.status is QueryStatus.FEASIBLE:
                return StandablePointResult(QueryStatus.FEASIBLE, (x, y, z), tuple(sorted(dependencies)))
            continue
        clearance = sweep(body, (0., 0., 0.), world, query_cache=query_cache)
        support = query_support(body, world, query_cache=query_cache, allows_support=allows_support)
        dependencies.update((*clearance.dependencies, *support.dependencies))
        missing.update((*clearance.missing_cells, *support.missing_cells))
        unsupported |= QueryStatus.UNSUPPORTED in (clearance.status, support.status)
        if (ground_profile is not None and not ground_profile.allows_occupancy_cells(
                world, occupied_cells_for_sweep(body, (0., 0., 0.)), query_cache)):
            unsupported = True
            continue
        if (clearance.status is QueryStatus.FEASIBLE and support.status is QueryStatus.FEASIBLE
                and support.support_fraction + _EPSILON >= minimum_support_fraction):
            if connection_from is not None:
                dx, dy, dz = x - connection_from[0], y - connection_from[1], z - connection_from[2]
                start = body.moved(-dx, -dy, -dz)
                connection = sweep(
                    start, (dx, dy, dz), world, query_cache=query_cache,
                )
                dependencies.update(connection.dependencies)
                missing.update(connection.missing_cells)
                unsupported |= connection.status is QueryStatus.UNSUPPORTED
                if connection.status is not QueryStatus.FEASIBLE:
                    continue
                if (ground_profile is not None
                        and not ground_profile.allows_occupancy_cells(
                            world, occupied_cells_for_sweep(start, (dx, dy, dz)), query_cache)):
                    unsupported = True
                    continue
                count = max(1, math.ceil(math.hypot(dx, dz) / .1))
                supported = True
                previous_fraction = None
                reached_margin = observed_start_minimum_support is None
                for index in range(count + 1):
                    checked = query_support(
                        start.moved(dx * index / count, 0., dz * index / count),
                        world,
                        query_cache=query_cache,
                        allows_support=allows_support,
                    )
                    dependencies.update(checked.dependencies)
                    missing.update(checked.missing_cells)
                    unsupported |= checked.status is QueryStatus.UNSUPPORTED
                    if checked.status is QueryStatus.UNSUPPORTED:
                        supported = False
                        break
                    fraction = checked.support_fraction
                    fraction_ok = fraction + _EPSILON >= minimum_support_fraction
                    if not reached_margin:
                        fraction_ok = (
                            fraction + _EPSILON >= observed_start_minimum_support
                            and (previous_fraction is None
                                 or fraction + _EPSILON >= previous_fraction)
                        )
                        reached_margin = fraction + _EPSILON >= minimum_support_fraction
                        previous_fraction = fraction
                    supported &= checked.status is QueryStatus.FEASIBLE and fraction_ok
                if not supported:
                    continue
            return StandablePointResult(QueryStatus.FEASIBLE, (x, y, z), tuple(sorted(dependencies)))
    return StandablePointResult(QueryStatus.NEEDS_INFORMATION if missing else
                               QueryStatus.UNSUPPORTED if unsupported else QueryStatus.BLOCKED,
                               dependencies=tuple(sorted(dependencies)), missing_cells=tuple(sorted(missing)))


def query_standable_connection(world: WorldView, surface: SupportSurface,
                              position: tuple[float, float, float], connection_from,
                              *, body_width=.6, body_height=1.8,
                              observed_start_minimum_support: float | None = None,
                              query_cache: WorldQueryCache | None = None,
                              standing_query=None, ground_profile=None,
                              ordinary_only=False, allow_thin_snow=False):
    """Check exactly this endpoint; never select a different point."""
    x, y, z = position
    tiny = 1.e-8
    region = Aabb(x-tiny, y-tiny, z-tiny, x+tiny, y+tiny, z+tiny)
    if query_cache is not None and (
            type(query_cache) is not WorldQueryCache or query_cache.world is not world):
        raise ContractViolation("standable point query cache belongs to another world view")
    if observed_start_minimum_support is not None and (
            type(observed_start_minimum_support) not in (int, float)
            or not 0 < observed_start_minimum_support <= .5):
        raise ContractViolation("observed start support minimum is invalid")
    if type(allow_thin_snow) is not bool:
        raise ContractViolation("thin snow ground selection must be boolean")
    if (connection_from is not None and body_width == .6 and body_height == 1.8
            and abs(surface.position[1] - y) <= _EPSILON and surface_overlaps_region(surface, region)):
        if standing_query is None:
            standing_query = (world.standing_query() if query_cache is None
                              else query_cache.standing_query())
        dependencies = standing_query.prove(
            connection_from, position, body_width / 2, 0., ground_profile,
            height=body_height, endpoints=surface.dependencies, query_cache=query_cache)
        if dependencies is not None:
            return StandablePointResult(QueryStatus.FEASIBLE, position, dependencies)
    if ordinary_only:
        return StandablePointResult(QueryStatus.BLOCKED)
    def check(view, cache):
        return standable_point_in_region(view, surface, region,
            body_width=body_width, body_height=body_height,
            connection_from=connection_from,
            observed_start_minimum_support=observed_start_minimum_support,
            query_cache=cache, ground_profile=ground_profile)

    result = check(world, query_cache)
    if (allow_thin_snow and body_width == .6 and body_height == 1.8
            and result.status is QueryStatus.NEEDS_INFORMATION):
        foundations = thin_snow_foundations_along(
            world, position if connection_from is None else connection_from, position)
        if foundations:
            projected = thin_snow_ground_view(world, foundations)
            result = check(projected, WorldQueryCache(projected))
            dependencies = set(result.dependencies)
            dependencies.update(foundation.snow_cell for foundation in foundations
                                if foundation.floor_cell in dependencies)
            result = replace(result, dependencies=tuple(sorted(dependencies)))
    return StandablePointResult(result.status,
        position if result.status is QueryStatus.FEASIBLE else None,
        result.dependencies, result.missing_cells)


def _candidate_owner_cells(
    world: WorldView, column_x: int, column_z: int, minimum_y: float,
    maximum_y: float, body_height: float, *, query_cache: WorldQueryCache | None,
) -> tuple[tuple[BlockPos, ...], set[BlockPos]]:
    low = math.floor(minimum_y) - COLLISION_OWNER_BELOW_REACH_CELLS
    high = math.ceil(maximum_y) - 1
    owners = []
    covers = set()
    for y in range(low, high + 1):
        if not support_owner_can_reach_height(y, minimum_y):
            continue
        position = (column_x, y, column_z)
        # Below the cover, standing on this owner would intersect it. Above
        # it, the owner's protrusion is contained in the cover.
        if (y + 1 < minimum_y + body_height - _EPSILON
                and shape_owner_is_fully_covered(
                    world, position, query_cache=query_cache,
                )):
            covers.add((column_x, y + 1, column_z))
        else:
            owners.append(position)
    return tuple(owners), covers


def _surface_components(
    rectangles: list[tuple[float, float, float, float, BlockPos]],
) -> tuple[tuple[float, float, float, float, frozenset[BlockPos]], ...]:
    remaining = list(rectangles)
    components = []
    while remaining:
        component = [remaining.pop(0)]
        changed = True
        while changed:
            changed = False
            for rectangle in tuple(remaining):
                joined = False
                for current in component:
                    x_overlap = min(rectangle[2], current[2]) - max(rectangle[0], current[0])
                    z_overlap = min(rectangle[3], current[3]) - max(rectangle[1], current[1])
                    if (x_overlap >= -_EPSILON and z_overlap >= -_EPSILON
                            and (x_overlap > _EPSILON or z_overlap > _EPSILON)):
                        joined = True
                        break
                if joined:
                    component.append(rectangle)
                    remaining.remove(rectangle)
                    changed = True
        components.append((
            min(item[0] for item in component),
            min(item[1] for item in component),
            max(item[2] for item in component),
            max(item[3] for item in component),
            frozenset(item[4] for item in component),
        ))
    return tuple(sorted(components, key=lambda item: (
        item[0], item[1], item[2], item[3], tuple(sorted(item[4])),
    )))


def _subtract_footprint(
    rectangle: tuple[float, float, float, float],
    blocker: Aabb,
) -> tuple[tuple[float, float, float, float], ...]:
    min_x, min_z, max_x, max_z = rectangle
    overlap_min_x = max(min_x, blocker.min_x)
    overlap_max_x = min(max_x, blocker.max_x)
    overlap_min_z = max(min_z, blocker.min_z)
    overlap_max_z = min(max_z, blocker.max_z)
    if (overlap_min_x >= overlap_max_x - _EPSILON
            or overlap_min_z >= overlap_max_z - _EPSILON):
        return (rectangle,)
    parts = (
        (min_x, min_z, overlap_min_x, max_z),
        (overlap_max_x, min_z, max_x, max_z),
        (overlap_min_x, min_z, overlap_max_x, overlap_min_z),
        (overlap_min_x, overlap_max_z, overlap_max_x, max_z),
    )
    return tuple(part for part in parts
                 if part[0] < part[2] - _EPSILON
                 and part[1] < part[3] - _EPSILON)


def _ordinary_full_cube(fact) -> bool:
    return classify_cell(fact) is CellKind.FULL


def _ordinary_support_surfaces(
    world: WorldView, column_x: int, column_z: int,
    minimum_y: float, maximum_y: float, *,
    query_cache: WorldQueryCache | None,
) -> SupportSurfaceResult | None:
    """A single full-cube face, with the native owner's complete read set."""
    get = world.cell if query_cache is None else query_cache.cell
    owners, covers = _candidate_owner_cells(
        world, column_x, column_z, minimum_y, maximum_y, 1.8,
        query_cache=query_cache,
    )
    facts = {position: get(position) for position in owners}
    missing = []
    for position, fact in facts.items():
        kind = classify_cell(fact)
        if kind is CellKind.UNKNOWN:
            missing.append(position)
        elif kind is not CellKind.AIR and kind is not CellKind.FULL:
            return None
    exposed = []
    for position, fact in facts.items():
        if not _ordinary_full_cube(fact):
            continue
        height = float(position[1] + 1)
        if height < minimum_y - _EPSILON or height > maximum_y + _EPSILON:
            continue
        above = facts.get((column_x, position[1] + 1, column_z))
        if above is not None and _ordinary_full_cube(above):
            continue
        exposed.append((position, height, fact))
    if len(exposed) != 1:
        return None
    floor, height, fact = exposed[0]
    foot, head = (column_x, int(height), column_z), (column_x, int(height) + 1, column_z)
    if classify_cell(get(foot)) is not CellKind.AIR or classify_cell(get(head)) is not CellKind.AIR:
        return None
    if any(support_owner_can_reach_height(p[1], height)
           and p[1] < height + 1.8 - _EPSILON for p in missing):
        return None
    dependencies = tuple(sorted((floor, foot, head)))
    surface = SupportSurface(
        SurfaceNodeId(column_x, column_z, math.floor(height + _EPSILON), 0),
        (column_x + .5, height, column_z + .5),
        HorizontalRegion(float(column_x), float(column_z), float(column_x + 1), float(column_z + 1)),
        1., (fact.block.material_key,), dependencies,
    )
    return SupportSurfaceResult(
        QueryStatus.NEEDS_INFORMATION if missing else QueryStatus.FEASIBLE,
        (surface,), tuple(sorted(set(owners) | covers | set(dependencies))),
        tuple(sorted(missing)),
    )


def query_support_surfaces(
    world: WorldView,
    column_x: int,
    column_z: int,
    minimum_feet_y: float,
    maximum_feet_y: float,
    *,
    body_width: float = 0.6,
    body_height: float = 1.8,
    minimum_support_fraction: float = 0.5,
    collect_complete_missing: bool = False,
    allow_partial_surfaces: bool = False,
    query_cache: WorldQueryCache | None = None,
    fast_path: bool = True,
    allow_thin_snow: bool = False,
) -> SupportSurfaceResult:
    """Return stable representatives, optionally retaining proved partial surfaces.

    Planning explicitly selects partial surfaces. Other callers keep the
    conservative whole-column information result. Ordinary standing ground
    callers can opt into the foundation inferred from an observed thin snow layer.
    """
    if type(world) is not WorldView or type(column_x) is not int or type(column_z) is not int:
        raise ContractViolation("surface query requires a world view and integer column")
    values = (minimum_feet_y, maximum_feet_y, body_width,
              body_height, minimum_support_fraction)
    if any(type(value) not in (int, float) or not math.isfinite(float(value))
           for value in values):
        raise ContractViolation("surface query values must be finite")
    if (minimum_feet_y > maximum_feet_y or body_width <= 0 or body_height <= 0
            or not 0 < minimum_support_fraction <= 1):
        raise ContractViolation("surface query range and body dimensions are invalid")
    if type(collect_complete_missing) is not bool:
        raise ContractViolation("complete missing selection must be boolean")
    if type(allow_partial_surfaces) is not bool:
        raise ContractViolation("partial surface selection must be boolean")
    if query_cache is not None and type(query_cache) is not WorldQueryCache:
        raise ContractViolation("surface query cache must use WorldQueryCache")
    if query_cache is not None:
        query_cache.validate_for(world)
    if type(fast_path) is not bool:
        raise ContractViolation("surface fast-path selection must be boolean")
    if type(allow_thin_snow) is not bool:
        raise ContractViolation("thin snow ground selection must be boolean")
    memo_cache = None
    if type(world._owner) is WorldKnowledge:
        memo_cache = query_cache or WorldQueryCache(world)
        key = ("support_column", column_x, column_z, *values,
               collect_complete_missing, allow_partial_surfaces, fast_path, allow_thin_snow)
        cached = memo_cache.point_result(key)
        if cached is not None:
            return cached
        # Preserve the column's complete reads, including shielding facts.
        query_cache = memo_cache if query_cache is None else WorldQueryCache(world)

    def remember(result, *, projected_reads=()):
        if memo_cache is not None:
            memo_cache._store_point_result(key, result,
                read_positions=(*query_cache.touched_cells, *projected_reads))
        return result

    if (fast_path and body_width == .6 and body_height == 1.8
            and minimum_support_fraction == .5 and allow_partial_surfaces):
        ordinary = _ordinary_support_surfaces(
            world, column_x, column_z, minimum_feet_y, maximum_feet_y,
            query_cache=query_cache,
        )
        if ordinary is not None:
            return remember(ordinary)

    if allow_thin_snow and body_width == .6 and body_height == 1.8:
        foundations = tuple(foundation
            for y in range(math.floor(minimum_feet_y), math.floor(maximum_feet_y) + 1)
            if (foundation := thin_snow_foundation(
                world, (column_x, y - 1, column_z), query_cache=query_cache)) is not None
            and minimum_feet_y - _EPSILON <= foundation.nominal_feet_y <= maximum_feet_y + _EPSILON)
        if foundations:
            projected = thin_snow_ground_view(world, foundations)
            result = query_support_surfaces(projected, column_x, column_z,
                minimum_feet_y, maximum_feet_y, body_width=body_width, body_height=body_height,
                minimum_support_fraction=minimum_support_fraction,
                collect_complete_missing=collect_complete_missing,
                allow_partial_surfaces=allow_partial_surfaces, fast_path=fast_path)
            surfaces = []
            for surface in result.surfaces:
                used = tuple(foundation for foundation in foundations if
                    foundation.floor_cell in surface.dependencies
                    or abs(foundation.nominal_feet_y - surface.position[1]) <= _EPSILON)
                dependencies = set(surface.dependencies)
                dependencies.update(cell for foundation in used for cell in foundation.dependencies)
                surfaces.append(replace(surface, dependencies=tuple(sorted(dependencies)),
                                        thin_snow_foundations=used))
            dependencies = set(result.dependencies)
            dependencies.update(cell for foundation in foundations for cell in foundation.dependencies)
            return remember(replace(result, surfaces=tuple(surfaces),
                                    dependencies=tuple(sorted(dependencies))),
                            projected_reads=dependencies)

    owner_cells, covers = _candidate_owner_cells(
        world, column_x, column_z, minimum_feet_y, maximum_feet_y, body_height,
        query_cache=query_cache,
    )
    missing = tuple(
        position for position in owner_cells
        if ((world.cell(position) if query_cache is None
             else query_cache.cell(position)).knowledge is CellKnowledge.UNKNOWN)
    )
    if missing and not collect_complete_missing and not allow_partial_surfaces:
        return remember(SupportSurfaceResult(
            QueryStatus.NEEDS_INFORMATION, (), tuple(sorted(set(owner_cells) | covers)),
            missing,
        ))

    unsupported = False
    top_rectangles: list[tuple[float, float, float, float, float, BlockPos]] = []
    collision_boxes: list[Aabb] = []
    column_min_x, column_max_x = float(column_x), float(column_x + 1)
    column_min_z, column_max_z = float(column_z), float(column_z + 1)
    for owner in owner_cells:
        fact = world.cell(owner) if query_cache is None else query_cache.cell(owner)
        if fact.knowledge is not CellKnowledge.BLOCK:
            continue
        assert fact.block is not None
        if fact.block.fluid or fact.block.collision_kind == "unsupported":
            unsupported = True
            continue
        for box in fact.block.world_boxes(owner):
            collision_boxes.append(box)
            top_y = box.max_y
            if top_y < minimum_feet_y - _EPSILON or top_y > maximum_feet_y + _EPSILON:
                continue
            min_x, max_x = max(column_min_x, box.min_x), min(column_max_x, box.max_x)
            min_z, max_z = max(column_min_z, box.min_z), min(column_max_z, box.max_z)
            if min_x < max_x - _EPSILON and min_z < max_z - _EPSILON:
                top_rectangles.append((top_y, min_x, min_z, max_x, max_z, owner))

    exposed_rectangles = []
    for top_y, min_x, min_z, max_x, max_z, owner in top_rectangles:
        parts = ((min_x, min_z, max_x, max_z),)
        for blocker in collision_boxes:
            if not (blocker.min_y <= top_y + _EPSILON
                    and blocker.max_y > top_y + _EPSILON):
                continue
            parts = tuple(
                reduced
                for part in parts
                for reduced in _subtract_footprint(part, blocker)
            )
            if not parts:
                break
        exposed_rectangles.extend(
            (top_y, part[0], part[1], part[2], part[3], owner)
            for part in parts
        )

    half = body_width / 2.0
    candidates: list[tuple[float, HorizontalRegion, frozenset[BlockPos]]] = []
    by_height: dict[float, list[tuple[float, float, float, float, BlockPos]]] = {}
    for top_y, min_x, min_z, max_x, max_z, owner in exposed_rectangles:
        by_height.setdefault(top_y, []).append((min_x, min_z, max_x, max_z, owner))
    for top_y, rectangles in sorted(by_height.items()):
        for min_x, min_z, max_x, max_z, owners in _surface_components(rectangles):
            center_x = (min_x + max_x) / 2.0
            center_z = (min_z + max_z) / 2.0
            region = HorizontalRegion(min_x, min_z, max_x, max_z)
            candidates.append((top_y, region, owners))

    provisional: list[tuple[tuple[float, float, float], HorizontalRegion,
                            float, tuple[str, ...], tuple[BlockPos, ...]]] = []
    query_missing: set[BlockPos] = set(missing)
    query_dependencies = set(owner_cells) | covers
    def axis_candidates(minimum: float, maximum: float) -> tuple[float, ...]:
        center = (minimum + maximum) / 2.0
        values = (center, minimum + half, maximum - half, minimum, maximum)
        ordered = []
        for value in values:
            value = min(max(value, minimum), maximum)
            if not any(abs(value - known) <= _EPSILON for known in ordered):
                ordered.append(value)
        return tuple(ordered)

    for top_y, region, owners in sorted(candidates, key=lambda item: (
            item[0], item[1].min_x, item[1].min_z,
            item[1].max_x, item[1].max_z, tuple(sorted(item[2])),
    )):
        if allow_partial_surfaces and any(
                support_owner_can_reach_height(owner[1], top_y)
                and owner[1] < top_y + body_height - _EPSILON
                for owner in missing):
            continue
        accepted = False
        for x in axis_candidates(region.min_x, region.max_x):
            if accepted:
                break
            for z in axis_candidates(region.min_z, region.max_z):
                position = (x, top_y, z)
                body = Aabb(x - half, top_y, z - half,
                            x + half, top_y + body_height, z + half)
                clearance = sweep(
                    body, (0.0, 0.0, 0.0), world,
                    query_cache=query_cache,
                )
                support = query_support(body, world, query_cache=query_cache)
                dependencies = tuple(sorted(
                    set(clearance.dependencies) | set(support.dependencies) | owners
                ))
                query_dependencies.update(dependencies)
                if allow_partial_surfaces and clearance.status is QueryStatus.BLOCKED:
                    continue
                query_missing.update(clearance.missing_cells)
                query_missing.update(support.missing_cells)
                if allow_partial_surfaces and (
                        clearance.missing_cells or support.missing_cells):
                    continue
                if (clearance.status is QueryStatus.UNSUPPORTED
                        or support.status is QueryStatus.UNSUPPORTED):
                    unsupported = True
                    continue
                if (clearance.status is QueryStatus.NEEDS_INFORMATION
                        or support.status is QueryStatus.NEEDS_INFORMATION):
                    continue
                if clearance.status is QueryStatus.BLOCKED:
                    continue
                if (support.status is QueryStatus.FEASIBLE
                        and support.support_fraction + _EPSILON
                        >= minimum_support_fraction):
                    provisional.append((
                        position, region, support.support_fraction,
                        support.support_materials, dependencies,
                    ))
                    accepted = True
                    break

    if query_missing and not allow_partial_surfaces:
        return remember(SupportSurfaceResult(
            QueryStatus.NEEDS_INFORMATION, (), tuple(sorted(query_dependencies)),
            tuple(sorted(query_missing)),
        ))

    ordered = sorted(provisional, key=lambda item: (
        item[0][1], item[0][0], item[0][2], item[4],
    ))
    band_counts: dict[int, int] = {}
    surfaces = []
    for position, region, fraction, materials, dependencies in ordered:
        band = math.floor(position[1] + _EPSILON)
        index = band_counts.get(band, 0)
        band_counts[band] = index + 1
        surfaces.append(SupportSurface(
            SurfaceNodeId(column_x, column_z, band, index),
            position, region, fraction, materials, dependencies,
        ))
    if surfaces:
        return remember(SupportSurfaceResult(
            QueryStatus.NEEDS_INFORMATION if query_missing else QueryStatus.FEASIBLE,
            tuple(surfaces),
            tuple(sorted(query_dependencies)),
            tuple(sorted(query_missing)),
        ))
    if query_missing:
        return remember(SupportSurfaceResult(
            QueryStatus.NEEDS_INFORMATION, (), tuple(sorted(query_dependencies)),
            tuple(sorted(query_missing)),
        ))
    if unsupported:
        return remember(SupportSurfaceResult(
            QueryStatus.UNSUPPORTED, (), tuple(sorted(query_dependencies)),
        ))
    return remember(SupportSurfaceResult(
        QueryStatus.BLOCKED, (), tuple(sorted(query_dependencies)),
    ))


def surface_for_body(
    world: WorldView,
    body: BodyState,
    *,
    allow_thin_snow: bool = False,
) -> tuple[SurfaceNodeId | None, tuple[BlockPos, ...]]:
    if type(allow_thin_snow) is not bool:
        raise ContractViolation("thin snow ground selection must be boolean")
    kind = classify_body_state(body)
    original = BODY_STATE_DECLARATIONS[kind].start_surface(world, body)
    if (not allow_thin_snow or kind is not BodyStateKind.GROUND or body.pose != "standing"
            or (original[0] is not None and not original[1])):
        return original

    box = body.body_box
    feet_y = box.min_y
    foundations = tuple(foundation for foundation in thin_snow_foundations_along(
        world, body.position, body.position, half_width=(box.max_x - box.min_x) / 2)
        if foundation.minimum_feet_y - _EPSILON <= feet_y <= foundation.nominal_feet_y + _EPSILON)
    if not foundations:
        return original
    lowered = frozenset(floor.floor_cell for floor in foundations
                        if feet_y < floor.nominal_feet_y - _EPSILON)
    projected = thin_snow_ground_view(world, foundations, lowered=lowered)
    support = query_support(box, projected, vertical_tolerance=.125 if lowered else _EPSILON)
    clearance = sweep(box, (0., 0., 0.), projected)
    if (support.status is not QueryStatus.FEASIBLE or support.missing_cells
            or support.support_fraction + _EPSILON < .5
            or clearance.status is not QueryStatus.FEASIBLE):
        return original

    supported = []
    for foundation in foundations:
        x, _, z = foundation.snow_cell
        band = math.floor(foundation.nominal_feet_y)
        query = query_support_surfaces(world, x, z, float(band), band + 1. - 1.e-7,
                                       allow_partial_surfaces=True, allow_thin_snow=True)
        supported.extend(surface for surface in query.surfaces
                         if foundation in surface.thin_snow_foundations)
    if not supported:
        return original
    nearest = min(supported, key=lambda surface: (
        abs(surface.position[1] - feet_y),
        math.hypot(surface.position[0] - body.position[0], surface.position[2] - body.position[2]),
        surface.node_id,
    ))
    return nearest.node_id, ()


def query_surface_by_id(world: WorldView, node_id: SurfaceNodeId, *,
                        allow_partial_surfaces=False, query_cache=None, allow_thin_snow=False):
    """Resolve a selected identity in its canonical height band."""
    band = node_id.vertical_band
    found = query_support_surfaces(world, node_id.column_x, node_id.column_z,
        float(band), band + 1. - 1.e-7, allow_partial_surfaces=allow_partial_surfaces,
        query_cache=query_cache, allow_thin_snow=allow_thin_snow)
    return next((s for s in found.surfaces if s.node_id == node_id), None), found


def _solid_surface_for_body(
    world: WorldView,
    position: tuple[float, float, float],
    body_box: Aabb,
) -> tuple[SurfaceNodeId | None, tuple[BlockPos, ...]]:
    """Choose the start surface by feet height, distance, then node id."""
    x, y, z = position
    body = body_box
    max_x = math.floor(math.nextafter(body.max_x, -math.inf))
    max_z = math.floor(math.nextafter(body.max_z, -math.inf))
    columns_x = range(math.floor(body.min_x), max_x + 1)
    columns_z = range(math.floor(body.min_z), max_z + 1)

    def overlaps(surface: SupportSurface) -> bool:
        region = surface.region
        return (
            min(body.max_x, region.max_x) > max(body.min_x, region.min_x) + 1.e-9
            and min(body.max_z, region.max_z) > max(body.min_z, region.min_z) + 1.e-9
        )

    candidates = []
    missing: set[BlockPos] = set()
    for column_x in columns_x:
        for column_z in columns_z:
            result = query_support_surfaces(
                world, column_x, column_z, y - 1.0, y + 1.0,
            )
            missing.update(result.missing_cells)
            candidates.extend(surface for surface in result.surfaces if overlaps(surface))

    if missing and not any(abs(surface.position[1] - body.min_y) <= _EPSILON
                           for surface in candidates):
        # The wider search can need facts about hypothetical lower starts
        # even when the actual feet and body are already fully accounted for.
        support = query_support(body, world, vertical_tolerance=_EPSILON)
        if (support.status is QueryStatus.FEASIBLE and not support.missing_cells
                and support.support_fraction > _EPSILON):
            clearance = sweep(body, (0., 0., 0.), world)
            if clearance.status is QueryStatus.FEASIBLE and not clearance.missing_cells:
                band = math.floor(body.min_y + _EPSILON)
                exact = []
                for column_x in columns_x:
                    for column_z in columns_z:
                        result = query_support_surfaces(
                            world, column_x, column_z, float(band), band + 1. - 1.e-7,
                            allow_partial_surfaces=True,
                        )
                        exact.extend(
                            surface for surface in result.surfaces
                            if abs(surface.position[1] - body.min_y) <= _EPSILON
                            and overlaps(surface)
                        )
                if exact:
                    candidates, missing = exact, set()
    if not candidates:
        return None, tuple(sorted(missing))
    return min(
        candidates,
        key=lambda surface: (
            abs(surface.position[1] - body.min_y),
            math.hypot(surface.position[0] - x, surface.position[2] - z),
            surface.node_id,
        ),
    ).node_id, tuple(sorted(missing))
