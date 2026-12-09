"""Read-only ordinary-ground projections under observed thin snow."""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
import math

from mc2p.motion_nav.block_motion_traits import ORDINARY_GROUND_MODEL_ID, default_block_motion_catalog
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, BlockPos, CellFact, CellKnowledge, WorldQueryCache, WorldView,
)


_EPSILON = 1.e-9
_MAXIMUM_STEP = .6
_NOMINAL_FLOOR = BlockGeometry.full_cube("minecraft:stone")
_PATH_FLOOR = BlockGeometry("minecraft:dirt_path", "boxes", (Aabb(0, 0, 0, 1, .9375, 1),))
# The catalog's ordinary full-width 7/8 shape is the lower geometry bound.
_LOWER_FLOOR = BlockGeometry("minecraft:snow", "boxes", (Aabb(0, 0, 0, 1, .875, 1),))
_THIN_SNOW_BOXES = {
    (Aabb(0, 0, 0, 1, (layers - 1) / 8, 1),): layers for layers in (2, 3, 4)
}


@dataclass(frozen=True, slots=True)
class ThinSnowFoundation:
    floor_cell: BlockPos
    snow_cell: BlockPos
    layers: int

    @property
    def nominal_floor_y(self) -> float:
        return float(self.snow_cell[1])

    @property
    def nominal_feet_y(self) -> float:
        return self.nominal_floor_y + (self.layers - 1) / 8

    @property
    def minimum_feet_y(self) -> float:
        return self.nominal_floor_y - .125 if self.layers == 1 else self.nominal_feet_y

    @property
    def dependencies(self) -> tuple[BlockPos, BlockPos]:
        return self.floor_cell, self.snow_cell


def matches_nominal_snow_floor(fact: CellFact) -> bool:
    if (fact.knowledge is not CellKnowledge.BLOCK or fact.block.collision_kind != "full_cube"
            or fact.block.fluid):
        return False
    catalog = default_block_motion_catalog()
    return (catalog.allows_support(fact.block, ORDINARY_GROUND_MODEL_ID)
            and catalog.material_parameters(fact.block) == catalog.air_parameters)


def thin_snow_foundation(
    world: WorldView, floor_cell: BlockPos, *, query_cache: WorldQueryCache | None = None,
) -> ThinSnowFoundation | None:
    """Recognize a single unknown floor from directly observed vanilla snow."""
    x, y, z = floor_cell
    snow_cell = (x, y + 1, z)
    get = world.cell if query_cache is None else query_cache.cell
    snow = get(snow_cell)
    if (snow.knowledge is not CellKnowledge.BLOCK or snow.block.material_key != "minecraft:snow"
            or snow.block.fluid):
        return None
    layers = 1 if snow.block.collision_kind == "empty" else _THIN_SNOW_BOXES.get(snow.block.boxes)
    if layers is None or get(floor_cell).knowledge is not CellKnowledge.UNKNOWN:
        return None
    return ThinSnowFoundation(floor_cell, snow_cell, layers)


def thin_snow_foundations_along(
    world: WorldView, start_xyz: tuple[float, float, float], end_xyz: tuple[float, float, float],
    *, half_width: float = .3,
) -> tuple[ThinSnowFoundation, ...]:
    """Find the observed thin-snow sources in a standing ground sweep's bounds."""
    min_x, max_x = sorted((start_xyz[0], end_xyz[0]))
    min_y, max_y = sorted((start_xyz[1], end_xyz[1]))
    min_z, max_z = sorted((start_xyz[2], end_xyz[2]))
    low_y, high_y = min_y - _MAXIMUM_STEP, max_y + _MAXIMUM_STEP
    result = []
    for x in range(math.floor(min_x - half_width + _EPSILON),
                   math.floor(max_x + half_width - _EPSILON) + 1):
        for y in range(math.ceil(low_y - .375 - _EPSILON), math.floor(high_y + .125 + _EPSILON) + 1):
            for z in range(math.floor(min_z - half_width + _EPSILON),
                           math.floor(max_z + half_width - _EPSILON) + 1):
                foundation = thin_snow_foundation(world, (x, y - 1, z))
                if (foundation is not None and foundation.minimum_feet_y <= high_y + _EPSILON
                        and foundation.nominal_feet_y >= low_y - _EPSILON):
                    result.append(foundation)
    return tuple(result)


class _GroundFacts(Mapping):
    def __init__(self, world, replacements):
        self.world = world
        self.replacements = replacements

    def get(self, position, default=None):
        fact = self.world.cell(position)
        if fact.knowledge is not CellKnowledge.UNKNOWN:
            return fact
        replacement = self.replacements.get(position)
        if replacement is None:
            return default
        snow_cell, assumed = replacement
        # Validate both sections within the lifetime of the real view.
        self.world.cell(snow_cell)
        return assumed

    def __getitem__(self, position):
        fact = self.get(position)
        if fact is None:
            raise KeyError(position)
        return fact

    def items(self):
        # Bulk consumers enumerate observed facts; only scoped queries see the projection.
        if self.world._snapshot_facts is not None:
            return self.world._snapshot_facts.items()
        sections = self.world._owner._sections
        self.world.validate_sections(sections)
        return (item for facts in sections.values() for item in facts.items())

    def __iter__(self):
        return (position for position, _ in self.items())

    def __len__(self):
        return sum(1 for _ in self.items())


def thin_snow_ground_view(
    world: WorldView, foundations: tuple[ThinSnowFoundation, ...],
    *, lowered: bool | frozenset[BlockPos] = False,
    midlevel: frozenset[BlockPos] = frozenset(),
) -> WorldView:
    """Temporarily supply only the explicitly selected unknown snow foundations."""
    source = {}
    for foundation in foundations:
        position = foundation.floor_cell
        if thin_snow_foundation(world, position) != foundation:
            continue
        use_lower_floor = lowered if type(lowered) is bool else position in lowered
        block = _LOWER_FLOOR if use_lower_floor else _PATH_FLOOR if position in midlevel else _NOMINAL_FLOOR
        snow = world.cell(foundation.snow_cell)
        source[position] = foundation.snow_cell, CellFact(CellKnowledge.BLOCK, snow.stamp, block)
    if not source:
        return world
    return WorldView(world.session, world.geometry_revision, world.evidence_revision,
                     None, _GroundFacts(world, source))
