"""Build complete B09-R simulation state from formal observations and known world facts."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.body_state import POSE_HEIGHTS
from mc2p.motion_nav.physics_types import (
    PhysicsEffect, PhysicsRuleset, PhysicsState, StateBuildResult, StateBuildStatus,
    WorldShapeQuery,
)
from mc2p.motion_nav.geometry import (
    _possible_owner_cells, occupied_cells_for_sweep, query_support,
    shape_owner_is_fully_covered,
)
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.world_model import (
    Aabb, BlockPos, CellKnowledge, WorldQueryCache, WorldSessionId, WorldView,
    block_section, _position,
)


_REQUIRED_ASSUMPTIONS = (
    "jumping_cooldown_ticks",
    "movement_speed_attribute",
    "step_height_blocks",
    "gravity_attribute",
    "jump_strength_attribute",
)


@dataclass(frozen=True, slots=True)
class PhysicsWorldBounds:
    min_x: int
    max_x: int
    min_y: int
    max_y: int
    min_z: int
    max_z: int

    def __post_init__(self) -> None:
        if any(type(value) is not int for value in (
                self.min_x, self.max_x, self.min_y, self.max_y,
                self.min_z, self.max_z)):
            raise ContractViolation("physics world bounds must use integer cells")
        if (self.min_x > self.max_x or self.min_y > self.max_y
                or self.min_z > self.max_z):
            raise ContractViolation("physics world bounds are inverted")


def build_physics_state(frame: NavigationFrame, ruleset: PhysicsRuleset,
                        explicit_assumptions: Mapping[str, object]) -> StateBuildResult:
    if type(frame) is not NavigationFrame or type(ruleset) is not PhysicsRuleset:
        raise ContractViolation("state construction requires a navigation frame and ruleset")
    if not isinstance(explicit_assumptions, Mapping):
        raise ContractViolation("explicit assumptions must be a mapping")
    assumptions = dict(explicit_assumptions)
    body = frame.body
    session_conflicts = []
    if body.session != frame.session:
        session_conflicts.append("body_session_mismatch")
    if body.stamp.session != frame.session:
        session_conflicts.append("body_stamp_session_mismatch")
    if frame.world.session != frame.session:
        session_conflicts.append("world_session_mismatch")
    if session_conflicts:
        return StateBuildResult(
            StateBuildStatus.INVALID_INPUT,
            conflicts=tuple(sorted(session_conflicts)),
        )
    observed = {
        "game_mode": body.game_mode,
        "pose": body.pose,
        "food_points": body.food_points,
        "saturation_points": body.saturation_points,
    }
    unknown = tuple(sorted(set(assumptions) - set(_REQUIRED_ASSUMPTIONS) - set(observed)))
    conflicts = tuple(sorted(
        key for key in assumptions if key in observed and assumptions[key] != observed[key]
    ))
    if unknown or conflicts:
        return StateBuildResult(StateBuildStatus.INVALID_INPUT,
                                conflicts=tuple(sorted(set(unknown + conflicts))))
    missing = tuple(sorted(key for key in _REQUIRED_ASSUMPTIONS if key not in assumptions))
    if missing:
        return StateBuildResult(StateBuildStatus.NEEDS_STATE, missing_fields=missing)
    effects = tuple(sorted(
        (PhysicsEffect(effect.effect_id, effect.amplifier, effect.duration_ticks)
         for effect in body.status_effects),
        key=lambda value: (value.effect_id, value.amplifier, value.duration_ticks),
    ))
    width = body.body_box.max_x - body.body_box.min_x
    height = POSE_HEIGHTS[body.pose]
    state = PhysicsState(
        ruleset_id=ruleset.ruleset_id, state_schema=ruleset.state_schema,
        session=frame.session, movement_tick_id=0, position=body.position,
        velocity_blocks_per_tick=tuple(
            value / 20.0 for value in body.velocity_blocks_per_second),
        yaw_radians=body.yaw_radians, pitch_radians=body.pitch_radians,
        pose=body.pose, body_width=width, body_height=height,
        on_ground=body.is_on_ground,
        horizontal_collision=body.horizontal_collision,
        vertical_collision=body.vertical_collision, sprinting=body.is_sprinting,
        sneaking=body.is_sneaking,
        jumping_cooldown_ticks=assumptions["jumping_cooldown_ticks"],
        fall_distance_blocks=body.fall_distance_blocks,
        movement_speed_attribute=assumptions["movement_speed_attribute"],
        step_height_blocks=assumptions["step_height_blocks"],
        gravity_attribute=assumptions["gravity_attribute"],
        jump_strength_attribute=assumptions["jump_strength_attribute"],
        food_points=body.food_points, saturation_points=body.saturation_points,
        game_mode=body.game_mode, status_effects=effects,
        swimming=body.is_swimming,
        submerged_in_water=body.is_submerged_in_water,
        climbing=body.is_climbing, fall_flying=body.is_fall_flying,
        flying=body.is_flying, allow_flying=body.allow_flying,
        is_using_item=body.is_using_item,
    )
    provenance = tuple(sorted(
        [(name, "formal_observation") for name in observed]
        + [(name, "explicit_assumption") for name in _REQUIRED_ASSUMPTIONS]
    ))
    return StateBuildResult(StateBuildStatus.READY, state=state, provenance=provenance)


class PhysicsWorldView:
    """Narrow, read-only shape access. It performs no observation or world mutation."""

    _MAX_SHAPE_CACHE_ENTRIES = 1024

    def __init__(self, world: WorldView, ruleset: PhysicsRuleset,
                 *, expected_session: WorldSessionId | None = None,
                 query_cache: WorldQueryCache | None = None) -> None:
        if type(world) is not WorldView or type(ruleset) is not PhysicsRuleset:
            raise ContractViolation("physics world requires a world view and ruleset")
        if expected_session is not None and world.session != expected_session:
            raise ContractViolation("physics world belongs to another session")
        if query_cache is not None:
            if type(query_cache) is not WorldQueryCache:
                raise ContractViolation("physics world query cache must be typed")
            query_cache.validate_for(world)
        self._world = world
        self.ruleset = ruleset
        # Reuse cells and world-space boxes within this exact view. For a live
        # view, owned cache hits still validate the queried dependency sections.
        self._owns_query_cache = query_cache is None
        self._query_cache = WorldQueryCache(world) if query_cache is None else query_cache
        self._shape_cache: dict[
            tuple[tuple[BlockPos, ...] | None, tuple[BlockPos, ...]], WorldShapeQuery,
        ] = {}
        self._shape_sections = {}

    def __setstate__(self, state):
        self.__init__(state["_world"], state["ruleset"])

    def __getstate__(self):
        """Explicit serialization exports facts, never a live world owner."""
        world = self._world
        if world._owner is not None:
            owner = world._owner
            with owner._snapshot_version_lock:
                # This exports the entire map, including sections since removed
                # from owner._sections. The complete source version must match.
                if (world.geometry_revision != owner._geometry_revision
                        or world.evidence_revision != owner._evidence_revision):
                    raise ContractViolation("world view expired after section changed")
                facts = {position: fact for section in owner._sections.values()
                         for position, fact in section.items()}
                world = WorldView.detached(world.session, world.geometry_revision,
                                           world.evidence_revision, facts)
        return {"_world": world, "ruleset": self.ruleset,
                "_query_cache": None, "_shape_cache": {}}

    @property
    def session(self) -> WorldSessionId:
        return self._world.session

    @property
    def geometry_revision(self) -> int:
        return self._world.geometry_revision

    @property
    def is_detached(self) -> bool:
        return getattr(self._world, "_owner", None) is None

    def snapshot(self, bounds: PhysicsWorldBounds) -> "PhysicsWorldView":
        if type(bounds) is not PhysicsWorldBounds:
            raise ContractViolation("physics snapshot requires typed bounds")
        facts = {}
        for x in range(bounds.min_x, bounds.max_x + 1):
            for y in range(bounds.min_y, bounds.max_y + 1):
                for z in range(bounds.min_z, bounds.max_z + 1):
                    position = (x, y, z)
                    fact = self.cell(position)
                    if fact.knowledge is not CellKnowledge.UNKNOWN:
                        facts[position] = fact
        detached = WorldView.detached(
            self._world.session, self._world.geometry_revision,
            self._world.evidence_revision, facts,
        )
        return PhysicsWorldView(detached, self.ruleset)

    def cell(self, position: BlockPos):
        if self._owns_query_cache and self._world._owner is None:
            _position(position)
        self._validate_owned_dependencies((position,))
        return self._query_cache.cell(position)

    def collision_boxes(self, position: BlockPos) -> tuple[Aabb, ...]:
        if self._owns_query_cache and self._world._owner is None:
            _position(position)
        self._validate_owned_dependencies((position,))
        return self._query_cache.collision_boxes(position)

    def _validate_owned_dependencies(self, positions):
        if self._owns_query_cache and self._world._owner is not None:
            self._world.validate_sections(block_section(position) for position in positions)

    def support(self, body: Aabb, *, vertical_tolerance: float = 0.05):
        """Public support query sharing this physics view's fact source."""
        result = query_support(
            body, self._world, vertical_tolerance=vertical_tolerance,
            query_cache=self._query_cache,
        )
        self._validate_owned_dependencies(result.dependencies)
        return result

    def shapes(self, positions: tuple[BlockPos, ...]) -> WorldShapeQuery:
        """Conservative query when the caller cannot identify direct cells."""
        if type(positions) is not tuple:
            raise ContractViolation("shape positions must be immutable")
        direct = tuple(sorted(set(positions)))
        return self._shapes(direct, direct)

    def lower_owner_is_covered(self, position: BlockPos) -> bool:
        return shape_owner_is_fully_covered(
            self._world, position, query_cache=self._query_cache,
        )

    def shapes_for_sweeps(
            self,
            sweeps: tuple[tuple[Aabb, tuple[float, float, float]], ...],
            ) -> WorldShapeQuery:
        """Query shapes while separating occupied cells from lower owners."""
        if type(sweeps) is not tuple or not sweeps:
            raise ContractViolation("shape sweep query requires immutable sweeps")
        if len(sweeps) == 1:
            body, delta = sweeps[0]
            return self._shapes(None, occupied_cells_for_sweep(body, delta))
        direct: set[BlockPos] = set()
        for body, delta in sweeps:
            direct.update(occupied_cells_for_sweep(body, delta))
        return self._shapes(None, tuple(sorted(direct)))

    def shapes_for_sweep(
            self, body: Aabb, delta: tuple[float, float, float],
            ) -> WorldShapeQuery:
        return self.shapes_for_sweeps(((body, delta),))

    def _shapes(
            self, positions: tuple[BlockPos, ...] | None,
            direct_positions: tuple[BlockPos, ...],
            ) -> WorldShapeQuery:
        cache_key = (positions, direct_positions)
        cached = self._shape_cache.get(cache_key)
        if cached is not None:
            # A live WorldView must still reject cached geometry after any
            # dependency section changes. Check section revisions in one
            # batch without rebuilding boxes or rereading cell facts.
            self._world.validate_sections(
                self._shape_sections[cache_key]
            )
            return cached
        boxes = []
        missing = []
        unsupported = []
        complete_dependencies: set[BlockPos] = set()
        broad = _possible_owner_cells(direct_positions) if positions is None else positions
        direct_set = set(direct_positions)
        for position in broad:
            if position not in direct_set and self.lower_owner_is_covered(position):
                complete_dependencies.add((position[0], position[1] + 1, position[2]))
                continue
            complete_dependencies.add(position)
            fact = self.cell(position)
            if fact.knowledge is CellKnowledge.UNKNOWN:
                missing.append(position)
            elif fact.knowledge is CellKnowledge.BLOCK:
                assert fact.block is not None
                if fact.block.fluid or fact.block.collision_kind == "unsupported":
                    unsupported.append(position)
                else:
                    boxes.extend(self.collision_boxes(position))
        result = WorldShapeQuery(
            tuple(boxes), tuple(sorted(complete_dependencies)),
            tuple(missing), tuple(unsupported),
        )
        self._validate_owned_dependencies(result.dependencies)
        if len(self._shape_cache) >= self._MAX_SHAPE_CACHE_ENTRIES:
            self._shape_cache.clear()
            self._shape_sections.clear()
        self._shape_cache[cache_key] = result
        self._shape_sections[cache_key] = (
            tuple(sorted({block_section(position) for position in result.dependencies}))
            if self._world._owner is not None else ())
        return result
