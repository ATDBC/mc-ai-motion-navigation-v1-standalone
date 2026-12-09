"""Convert lawfully observed V3 blocks into the navigation world model."""
from __future__ import annotations

from mc2p.contracts.common import ContractViolation
from mc2p.contracts.observation_v3 import AirQueryResultV3, ObservedBlockV3, VisibleAirCellsV3
from mc2p.motion_nav.world_model import (
    Aabb,
    BlockGeometry,
    CellKnowledge,
    MAX_BLOCK_COLLISION_Y,
    MIN_BLOCK_COLLISION_Y,
    ObservationStamp,
    VisualAirEvidence,
    WorldKnowledge,
)


_AIR_IDS = frozenset({"minecraft:air", "minecraft:cave_air", "minecraft:void_air"})
# The client synthesizes AIR_QUERY-only entries without reading block state.
_BLOCK_STATE_SOURCES = frozenset({"body_contact", "current_target", "surface_depth"})
_VISUALLY_HIDDEN_CONTACT_IDS = frozenset({
    "minecraft:barrier", "minecraft:light", "minecraft:structure_void",
})
_MAX_SHARED_GEOMETRIES = 4096
_EXTENT_EPSILON = 1.0e-9


def _geometry(block: ObservedBlockV3) -> BlockGeometry:
    collision = block.collision
    fluid = block.fluid_id is not None
    if collision.kind == "full_cube":
        return BlockGeometry.full_cube(block.block_id, fluid=fluid)
    if collision.kind == "empty":
        return BlockGeometry.empty(block.block_id, fluid=fluid)
    if collision.kind == "unsupported":
        return BlockGeometry.unsupported(block.block_id, fluid=fluid)
    boxes = tuple(
        Aabb(
            box.min_x, box.min_y, box.min_z,
            box.max_x, box.max_y, box.max_z,
        )
        for box in collision.boxes
    )
    # Vanilla shapes stay inside their owner column and below owner_y + 1.5.
    # A transient shape outside that extent (a block moved by a piston) is a
    # real obstacle the model cannot represent: avoid it, do not fail the frame.
    if any(
        box.min_x < -_EXTENT_EPSILON or box.max_x > 1.0 + _EXTENT_EPSILON
        or box.min_z < -_EXTENT_EPSILON or box.max_z > 1.0 + _EXTENT_EPSILON
        or box.min_y < MIN_BLOCK_COLLISION_Y - _EXTENT_EPSILON
        or box.max_y > MAX_BLOCK_COLLISION_Y + _EXTENT_EPSILON
        for box in boxes
    ):
        return BlockGeometry.unsupported(block.block_id, fluid=fluid)
    return BlockGeometry(block.block_id, "boxes", boxes, fluid)


def _geometry_key(block: ObservedBlockV3) -> tuple[object, ...]:
    return block.block_id, block.fluid_id is not None, block.collision


def apply_observed_blocks(
    world: WorldKnowledge,
    stamp: ObservationStamp,
    blocks: tuple[ObservedBlockV3, ...],
    shared_geometries: dict[tuple[object, ...], BlockGeometry] | None = None,
    air_query_results: tuple[AirQueryResultV3, ...] = (),
    visible_air_cells: VisibleAirCellsV3 | None = None,
) -> tuple[tuple[int, int, int], ...]:
    """Apply explicit block or air evidence; absence never means air."""
    if type(world) is not WorldKnowledge or type(stamp) is not ObservationStamp:
        raise ContractViolation("observed block adapter requires world knowledge and a stamp")
    if (
        type(blocks) is not tuple
        or any(type(block) is not ObservedBlockV3 for block in blocks)
    ):
        raise ContractViolation("observed block adapter requires exact V3 blocks")
    if (type(air_query_results) is not tuple
            or any(type(result) is not AirQueryResultV3
                   for result in air_query_results)):
        raise ContractViolation("observed block adapter requires typed air results")
    visual_evidence = {
        result.position: VisualAirEvidence(
            stamp,
            result.observer_distance_blocks,
            result.lower_region_visible,
        )
        for result in air_query_results
        if result.status == "visible_air"
    }
    requested_air = tuple(
        block.position for block in blocks if block.block_id in _AIR_IDS
    )
    if visible_air_cells is not None:
        if type(visible_air_cells) is not VisibleAirCellsV3:
            raise ContractViolation("observed block adapter requires typed compact air")
        strong_positions = {block.position for block in blocks}
        origin = visible_air_cells.origin
        compact_air = tuple(tuple(origin[axis] + offset[axis] for axis in range(3))
                            for offset in visible_air_cells.offsets)
        requested_air += tuple(position for position in compact_air if position not in strong_positions)
    changed = set()
    solids = {}
    state_air = set()
    for block in blocks:
        if block.block_id in _AIR_IDS:
            if not _BLOCK_STATE_SOURCES.isdisjoint(block.sources):
                state_air.add(block.position)
            continue
        key = _geometry_key(block)
        geometry = None if shared_geometries is None else shared_geometries.get(key)
        if geometry is None:
            geometry = _geometry(block)
            if (shared_geometries is not None
                    and len(shared_geometries) < _MAX_SHARED_GEOMETRIES):
                shared_geometries[key] = geometry
        solids[block.position] = geometry
    rejected = set()
    if solids:
        result, solid_changes = world.observe_blocks_with_changes(stamp, solids)
        rejected.update(result.rejected_positions)
        changed.update(solid_changes)
        changed.update(result.evicted_positions)
    if requested_air:
        before = world.view()
        air = tuple(
            position for position in requested_air
            if (
                position not in solids
                and (before.cell(position).knowledge is not CellKnowledge.BLOCK
                or (
                    before.cell(position).block is not None
                    and before.cell(position).block.material_key
                    not in _VISUALLY_HIDDEN_CONTACT_IDS
                    and (position in state_air
                         or before.cell(position).block.collision_kind == "full_cube")
                ))
            )
        )
        for position in air:
            if before.cell(position).knowledge is not CellKnowledge.AIR:
                changed.add(position)
        air_update = world.confirm_air(
            stamp, air,
            {position: visual_evidence[position]
             for position in air if position in visual_evidence},
        )
        rejected.update(air_update.rejected_positions)
        changed.update(air_update.evicted_positions)
    return tuple(sorted(changed - rejected))
