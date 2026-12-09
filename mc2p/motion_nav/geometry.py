"""Shared support and continuous swept-AABB queries over three-state knowledge."""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from enum import StrEnum
from functools import lru_cache
import math

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, BlockPos, COLLISION_OWNER_BELOW_REACH_CELLS, CellKnowledge,
    MAX_BLOCK_COLLISION_Y,
    WorldQueryCache, WorldView,
)


_EPSILON = 1.0e-9


class QueryStatus(StrEnum):
    FEASIBLE = "feasible"
    BLOCKED = "blocked"
    NEEDS_INFORMATION = "needs_information"
    UNSUPPORTED = "unsupported"


@dataclass(frozen=True, slots=True)
class SweepResult:
    status: QueryStatus
    dependencies: tuple[BlockPos, ...]
    missing_cells: tuple[BlockPos, ...] = ()
    first_collision_fraction: float | None = None


@dataclass(frozen=True, slots=True)
class SupportResult:
    status: QueryStatus
    dependencies: tuple[BlockPos, ...]
    support_area: float
    support_fraction: float
    missing_cells: tuple[BlockPos, ...] = ()
    support_materials: tuple[str, ...] = ()


def shape_owner_is_fully_covered(
        world: WorldView, position: BlockPos, *,
        query_cache: WorldQueryCache | None = None) -> bool:
    """Whether known collision above contains the owner's entire upper reach.

    Use for lower owners outside the directly queried cells. The covering cell
    is a dependency of the proof.
    """
    if type(world) is not WorldView:
        raise ContractViolation("shape-owner coverage requires a world view")
    if (type(position) is not tuple or len(position) != 3
            or any(type(value) is not int for value in position)):
        raise ContractViolation("shape-owner coverage requires an integer cell")
    if query_cache is not None and (
            type(query_cache) is not WorldQueryCache
            or query_cache.world is not world):
        raise ContractViolation("shape-owner query cache belongs to another world view")
    above = (position[0], position[1] + 1, position[2])
    cell = world.cell if query_cache is None else query_cache.cell
    return _cover_contains_owner_reach(cell(above))


def _cover_contains_owner_reach(cover) -> bool:
    if (cover.knowledge is not CellKnowledge.BLOCK
            or cover.block is None or cover.block.fluid
            or cover.block.collision_kind == "unsupported"):
        return False
    if cover.block.collision_kind == "full_cube":
        return True
    reach = MAX_BLOCK_COLLISION_Y - 1.0
    boxes = cover.block.boxes
    if any(
        box.min_x <= _EPSILON and box.max_x >= 1.0 - _EPSILON
        and box.min_z <= _EPSILON and box.max_z >= 1.0 - _EPSILON
        and box.min_y <= _EPSILON and box.max_y >= reach - _EPSILON
        for box in boxes
    ):
        return True
    if len(boxes) < 2:
        return False
    cuts = sorted({0.0, reach} | {
        face for box in boxes for face in (box.min_y, box.max_y)
        if 0.0 < face < reach
    })
    # The XZ coverage stays constant between successive horizontal faces.
    for bottom, top in zip(cuts, cuts[1:]):
        middle = (bottom + top) / 2.0
        rectangles = [
            (box.min_x, box.min_z, box.max_x, box.max_z)
            for box in boxes if box.min_y <= middle <= box.max_y
        ]
        if _rectangle_union_area(rectangles) < 1.0 - _EPSILON:
            return False
    return True


def _axis_cells(minimum: float, maximum: float) -> range:
    return range(math.floor(minimum + _EPSILON), math.floor(maximum - _EPSILON) + 1)


def _swept_axis_cells(low: float, high: float, delta: float) -> range:
    end_low, end_high = low + delta, high + delta
    if not (math.isfinite(end_low) and math.isfinite(end_high)):
        raise ContractViolation("AABB coordinate must be finite")
    if end_low >= end_high:
        raise ContractViolation("AABB must have positive volume")
    return _axis_cells(min(low, end_low), max(high, end_high))


def _possible_owner_cells(cells: tuple[BlockPos, ...]) -> tuple[BlockPos, ...]:
    """Include lower owners whose bounded shape may enter queried cells."""
    if len(cells) <= 32:
        return _small_owner_cells(cells)
    return _expand_owner_cells(cells)


def _expand_owner_cells(cells: tuple[BlockPos, ...]) -> tuple[BlockPos, ...]:
    reach = COLLISION_OWNER_BELOW_REACH_CELLS
    return tuple(sorted({
        (x, y - dy, z)
        for x, y, z in cells
        for dy in range(reach + 1)
    }))


_small_owner_cells = lru_cache(maxsize=256)(_expand_owner_cells)


def support_owner_can_reach_height(owner_y: int, minimum_height: float) -> bool:
    """Whether a bounded collision owner's top can reach a support height."""
    return owner_y + MAX_BLOCK_COLLISION_Y >= minimum_height - _EPSILON


def occupied_cells_for_sweep(body: Aabb, delta: tuple[float, float, float]) -> tuple[BlockPos, ...]:
    if type(body) is not Aabb or type(delta) is not tuple or len(delta) != 3:
        raise ContractViolation("sweep requires an AABB and a three-axis displacement")
    if any(type(value) not in (int, float) or not math.isfinite(float(value)) for value in delta):
        raise ContractViolation("sweep displacement must be finite")
    dx, dy, dz = delta
    if dx == dy == dz == 0.0:
        xs = _axis_cells(body.min_x, body.max_x)
        ys = _axis_cells(body.min_y, body.max_y)
        zs = _axis_cells(body.min_z, body.max_z)
    else:
        try:
            xs = _swept_axis_cells(body.min_x, body.max_x, dx)
            ys = _swept_axis_cells(body.min_y, body.max_y, dy)
            zs = _swept_axis_cells(body.min_z, body.max_z, dz)
        except (ContractViolation, OverflowError):
            # Preserve AABB validation order when multiple axes are invalid.
            body.moved(dx, dy, dz)
            raise
    return tuple((x, y, z) for x in xs for y in ys for z in zs)


def required_cells_for_sweep(body: Aabb, delta: tuple[float, float, float]) -> tuple[BlockPos, ...]:
    occupied = occupied_cells_for_sweep(body, delta)
    return _possible_owner_cells(occupied)


def _sweep_fraction(body: Aabb, delta: tuple[float, float, float], obstacle: Aabb) -> float | None:
    initially_overlapping = (
        body.max_x > obstacle.min_x + _EPSILON
        and body.min_x < obstacle.max_x - _EPSILON
        and body.max_y > obstacle.min_y + _EPSILON
        and body.min_y < obstacle.max_y - _EPSILON
        and body.max_z > obstacle.min_z + _EPSILON
        and body.min_z < obstacle.max_z - _EPSILON
    )
    entries, exits = [], []
    for body_min, body_max, obstacle_min, obstacle_max, movement in (
            (body.min_x, body.max_x, obstacle.min_x, obstacle.max_x, delta[0]),
            (body.min_y, body.max_y, obstacle.min_y, obstacle.max_y, delta[1]),
            (body.min_z, body.max_z, obstacle.min_z, obstacle.max_z, delta[2])):
        # Contact within the geometry tolerance is not penetration.  If the
        # requested movement goes farther away on any separating axis, the
        # boxes cannot collide during this sweep.  Checking this before time
        # division also keeps the result translation invariant at negative
        # integer coordinates, where the same contact can carry a few extra
        # floating-point bits.
        if (movement > _EPSILON and body_min >= obstacle_max - _EPSILON):
            return None
        if (movement < -_EPSILON and body_max <= obstacle_min + _EPSILON):
            return None
        if abs(movement) <= _EPSILON:
            if body_max <= obstacle_min + _EPSILON or body_min >= obstacle_max - _EPSILON:
                return None
            entries.append(float("-inf")); exits.append(float("inf"))
        elif movement > 0:
            entries.append((obstacle_min - body_max) / movement)
            exits.append((obstacle_max - body_min) / movement)
        else:
            entries.append((obstacle_max - body_min) / movement)
            exits.append((obstacle_min - body_max) / movement)
    entry, exit_ = max(entries), min(exits)
    if entry > exit_ + _EPSILON or exit_ < -_EPSILON or entry > 1 + _EPSILON:
        return None
    if not initially_overlapping and exit_ <= _EPSILON:
        return None
    if entry >= 1.0 - _EPSILON:
        return None
    return max(0.0, entry)


def sweep(
    body: Aabb,
    delta: tuple[float, float, float],
    world: WorldView,
    *,
    query_cache: WorldQueryCache | None = None,
) -> SweepResult:
    if type(world) is not WorldView:
        raise ContractViolation("sweep requires a world view")
    if query_cache is not None and (
            type(query_cache) is not WorldQueryCache
            or query_cache.world is not world):
        raise ContractViolation("sweep query cache belongs to another world view")
    occupied = occupied_cells_for_sweep(body, delta)
    direct_cells = set(occupied)
    cells = _possible_owner_cells(occupied)
    dependencies = set()
    missing = []
    unsupported = False
    first: float | None = None
    cell = world.cell if query_cache is None else query_cache.cell
    for position in cells:
        if position not in direct_cells:
            above = (position[0], position[1] + 1, position[2])
            if _cover_contains_owner_reach(cell(above)):
                dependencies.add(above)
                continue
        dependencies.add(position)
        fact = cell(position)
        if fact.knowledge is CellKnowledge.UNKNOWN:
            x, y, z = position
            envelope = Aabb(x, y, z, x + 1, y + MAX_BLOCK_COLLISION_Y, z + 1)
            if _sweep_fraction(body, delta, envelope) is not None:
                missing.append(position)
            continue
        if fact.knowledge is CellKnowledge.AIR:
            continue
        assert fact.block is not None
        if fact.block.fluid or fact.block.collision_kind == "unsupported":
            unsupported = True
            continue
        boxes = (fact.block.world_boxes(position) if query_cache is None
                 else query_cache.collision_boxes(position))
        for obstacle in boxes:
            fraction = _sweep_fraction(body, delta, obstacle)
            if fraction is not None and (first is None or fraction < first):
                first = fraction
    if unsupported:
        return SweepResult(QueryStatus.UNSUPPORTED, tuple(sorted(dependencies)), tuple(missing))
    if first is not None:
        return SweepResult(QueryStatus.BLOCKED, tuple(sorted(dependencies)), tuple(missing), first)
    if missing:
        return SweepResult(QueryStatus.NEEDS_INFORMATION, tuple(sorted(dependencies)), tuple(missing))
    return SweepResult(QueryStatus.FEASIBLE, tuple(sorted(dependencies)))


def _rectangle_union_area(rectangles: list[tuple[float, float, float, float]]) -> float:
    if not rectangles:
        return 0.0
    xs = sorted({value for rectangle in rectangles for value in (rectangle[0], rectangle[2])})
    area = 0.0
    for left, right in zip(xs, xs[1:]):
        if right - left <= _EPSILON:
            continue
        intervals = sorted((bottom, top) for x0, bottom, x1, top in rectangles
                           if x0 < right - _EPSILON and x1 > left + _EPSILON)
        covered = 0.0
        if intervals:
            start, end = intervals[0]
            for next_start, next_end in intervals[1:]:
                if next_start <= end + _EPSILON:
                    end = max(end, next_end)
                else:
                    covered += end - start
                    start, end = next_start, next_end
            covered += end - start
        area += (right - left) * covered
    return area


def _covers_support_band(position, lower, upper, cell, allows_support) -> bool:
    cover = cell(position)
    if (cover.knowledge is not CellKnowledge.BLOCK or cover.block.fluid
            or cover.block.collision_kind == "unsupported"
            or allows_support is not None and not allows_support(cover.block)):
        return False
    # A full-width tread through the lower owner's maximum reach both
    # hides that owner's shapes and supplies the same projected support.
    reach = MAX_BLOCK_COLLISION_Y - 1.0
    return any(box.min_x <= _EPSILON and box.min_z <= _EPSILON
               and box.max_x >= 1.0 - _EPSILON and box.max_z >= 1.0 - _EPSILON
               and box.min_y <= _EPSILON and box.max_y >= reach - _EPSILON
               and lower <= position[1] + box.max_y <= upper
               for box in cover.block.world_boxes((0, 0, 0)))


def query_support(
    body: Aabb,
    world: WorldView,
    *,
    vertical_tolerance: float = 0.05,
    query_cache: WorldQueryCache | None = None,
    allows_support: Callable[[BlockGeometry], bool] | None = None,
    support_height_range: tuple[float, float] | None = None,
) -> SupportResult:
    if type(body) is not Aabb or type(world) is not WorldView:
        raise ContractViolation("support query requires an AABB and world view")
    if (type(vertical_tolerance) not in (int, float) or not math.isfinite(float(vertical_tolerance))
            or vertical_tolerance < 0):
        raise ContractViolation("support tolerance must be finite and nonnegative")
    if query_cache is not None and (
            type(query_cache) is not WorldQueryCache
            or query_cache.world is not world):
        raise ContractViolation("support query cache belongs to another world view")
    if support_height_range is None:
        lower, upper = body.min_y - vertical_tolerance, body.min_y + vertical_tolerance
        feet_level = math.floor(body.min_y - _EPSILON)
        lower_level = math.floor(lower - _EPSILON)
        support_levels = (lower_level,) if lower_level == feet_level else (lower_level, feet_level)
    else:
        lower, upper = support_height_range
        if not (math.isfinite(lower) and math.isfinite(upper) and lower <= upper):
            raise ContractViolation("support height range must be finite and ordered")
        support_levels = range(math.floor(lower - _EPSILON), math.floor(upper - _EPSILON) + 1)
    zs = _axis_cells(body.min_z, body.max_z)
    contact_cells = tuple(
        (x, support_y, z)
        for x in _axis_cells(body.min_x, body.max_x)
        for support_y in support_levels
        for z in zs
    )
    cells = tuple(position for position in _possible_owner_cells(contact_cells)
                  if support_owner_can_reach_height(position[1], lower))
    direct_cells = set(contact_cells)
    dependencies = set()
    missing = []
    unsupported = False
    rectangles: list[tuple[float, float, float, float]] = []
    materials: set[str] = set()
    cell = world.cell if query_cache is None else query_cache.cell
    for position in cells:
        above = (position[0], position[1] + 1, position[2])
        if (position not in direct_cells
                and _cover_contains_owner_reach(cell(above))
                or support_height_range is not None and above in direct_cells
                and _covers_support_band(above, lower, upper, cell, allows_support)):
            dependencies.add(above)
            continue
        dependencies.add(position)
        fact = cell(position)
        if fact.knowledge is CellKnowledge.UNKNOWN:
            missing.append(position)
            continue
        if fact.knowledge is CellKnowledge.AIR:
            continue
        assert fact.block is not None
        if fact.block.fluid or fact.block.collision_kind == "unsupported":
            unsupported = True
            continue
        boxes = (fact.block.world_boxes(position) if query_cache is None
                 else query_cache.collision_boxes(position))
        for box in boxes:
            if (abs(box.max_y - body.min_y) > vertical_tolerance if support_height_range is None
                    else not lower <= box.max_y <= upper):
                continue
            left, right = max(body.min_x, box.min_x), min(body.max_x, box.max_x)
            bottom, top = max(body.min_z, box.min_z), min(body.max_z, box.max_z)
            if left < right - _EPSILON and bottom < top - _EPSILON:
                if allows_support is not None and not allows_support(fact.block):
                    unsupported = True
                    break
                rectangles.append((left, bottom, right, top))
                materials.add(fact.block.material_key)
    area = _rectangle_union_area(rectangles)
    footprint = (body.max_x - body.min_x) * (body.max_z - body.min_z)
    fraction = min(1.0, area / footprint)
    if unsupported:
        return SupportResult(QueryStatus.UNSUPPORTED, tuple(sorted(dependencies)), 0.0, 0.0, tuple(missing))
    if area > _EPSILON:
        return SupportResult(QueryStatus.FEASIBLE, tuple(sorted(dependencies)), area, fraction,
                             tuple(missing), tuple(sorted(materials)))
    if missing:
        return SupportResult(QueryStatus.NEEDS_INFORMATION, tuple(sorted(dependencies)), 0.0, 0.0, tuple(missing))
    return SupportResult(QueryStatus.BLOCKED, tuple(sorted(dependencies)), 0.0, 0.0)
