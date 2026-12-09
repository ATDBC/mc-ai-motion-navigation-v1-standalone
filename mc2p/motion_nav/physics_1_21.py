"""Deterministic one-tick rules for the supported Minecraft Java 1.21 subset."""
from __future__ import annotations

from array import array
from dataclasses import replace
import math
from struct import Struct

from mc2p.motion_nav.block_motion_traits import (
    BlockMotionCatalog, ORDINARY_GROUND_MODEL_ID, default_block_motion_catalog,
)
from mc2p.motion_nav.body_state import (
    BODY_STATE_DECLARATIONS, PHYSICS_POSES, POSE_HEIGHTS, classify_body_state,
)
from mc2p.motion_nav.geometry import QueryStatus, occupied_cells_for_sweep
from mc2p.motion_nav.hand import movement_restriction
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import (
    CalculationStatus, PhysicsEffect, MotionSegment, PhysicsRuleset, PhysicsState,
    ResourceStatus, ResourceUpdate, StepResult, TickInput,
)
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, BlockPos, CellKnowledge, MAX_BLOCK_COLLISION_Y,
)


_EPSILON = 1.0e-9
_FLOAT32 = Struct("!f")
_INPUT_RETENTION = 0.98
_AIR_RETENTION = 0.91
_VERTICAL_RETENTION = 0.9800000190734863
_GROUND_ACCELERATION_NUMERATOR = 0.21600002
_SPRINT_SPEED_MULTIPLIER = 1.300000011920929


def _float32(value: float) -> float:
    return _FLOAT32.unpack(_FLOAT32.pack(value))[0]


_SINE_TABLE = array("f", (math.sin(index * math.tau / 65536) for index in range(65536)))
_RADIANS_PER_DEGREE = _float32(0.017453292)
_SINE_INDEX_SCALE = _float32(10430.378)


def _vanilla_yaw_sin_cos(yaw_radians: float) -> tuple[float, float]:
    """Apply the float yaw conversion and index truncation used by MathHelper."""
    yaw_degrees = _float32(math.degrees(yaw_radians))
    yaw = _float32(yaw_degrees * _RADIANS_PER_DEGREE)
    scaled = _float32(yaw * _SINE_INDEX_SCALE)
    return (_SINE_TABLE[int(scaled) & 65535],
            _SINE_TABLE[int(_float32(scaled + 16384.0)) & 65535])


# Vanilla 1.21: these effects do not modify player movement input, speed,
# gravity or jumping. Hunger remains unsupported because it affects sprint food.
_NONMOVEMENT_EFFECT_IDS = frozenset(
    effect_id
    for name in (
        "resistance", "absorption", "regeneration", "instant_health",
        "instant_damage", "fire_resistance", "night_vision", "saturation",
        "health_boost", "strength", "weakness", "haste", "mining_fatigue",
        "poison", "wither", "water_breathing", "invisibility", "glowing",
        "luck", "unluck", "bad_omen", "hero_of_the_village", "conduit_power",
        "nausea", "darkness", "trial_omen", "raid_omen",
    )
    for effect_id in (name, f"minecraft:{name}")
)
_SUPPORTED_EFFECT_IDS = _NONMOVEMENT_EFFECT_IDS | {"minecraft:blindness", "blindness"}


def _same_session(state: PhysicsState, world: PhysicsWorldView,
                  ruleset: PhysicsRuleset) -> tuple[str, ...]:
    reasons = []
    if state.session != world.session:
        reasons.append("world_session_mismatch")
    if state.ruleset_id != ruleset.ruleset_id or world.ruleset != ruleset:
        reasons.append("ruleset_mismatch")
    if state.state_schema != ruleset.state_schema:
        reasons.append("state_schema_mismatch")
    return tuple(reasons)


def scale_item_use_axes(forward: float, strafe: float) -> tuple[float, float]:
    """Vanilla's post-sampling input mutation for an unmounted item user."""
    multiplier = _float32(movement_restriction().movement_multiplier)
    return _float32(_float32(forward) * multiplier), _float32(_float32(strafe) * multiplier)


def _input_velocity(strafe: float, forward: float, speed: float,
                    yaw_radians: float) -> tuple[float, float]:
    x, z = strafe * _INPUT_RETENTION, forward * _INPUT_RETENTION
    length_squared = x * x + z * z
    if length_squared < 1.0e-7:
        return 0.0, 0.0
    if length_squared > 1.0:
        length = math.sqrt(length_squared)
        x, z = x / length, z / length
    x, z = x * speed, z * speed
    sine, cosine = _vanilla_yaw_sin_cos(yaw_radians)
    return x * cosine - z * sine, z * cosine + x * sine


def _overlap(a_min: float, a_max: float, b_min: float, b_max: float) -> bool:
    return a_max > b_min + _EPSILON and a_min < b_max - _EPSILON


def _clip_axis(box: Aabb, obstacles: tuple[Aabb, ...], delta: float, axis: int) -> float:
    if abs(delta) <= _EPSILON:
        return 0.0
    value = delta
    for obstacle in obstacles:
        if axis == 0:
            if not (_overlap(box.min_y, box.max_y, obstacle.min_y, obstacle.max_y)
                    and _overlap(box.min_z, box.max_z, obstacle.min_z, obstacle.max_z)):
                continue
            if value > 0 and box.max_x <= obstacle.min_x + _EPSILON:
                value = min(value, obstacle.min_x - box.max_x)
            elif value < 0 and box.min_x >= obstacle.max_x - _EPSILON:
                value = max(value, obstacle.max_x - box.min_x)
        elif axis == 1:
            if not (_overlap(box.min_x, box.max_x, obstacle.min_x, obstacle.max_x)
                    and _overlap(box.min_z, box.max_z, obstacle.min_z, obstacle.max_z)):
                continue
            if value > 0 and box.max_y <= obstacle.min_y + _EPSILON:
                value = min(value, obstacle.min_y - box.max_y)
            elif value < 0 and box.min_y >= obstacle.max_y - _EPSILON:
                value = max(value, obstacle.max_y - box.min_y)
        else:
            if not (_overlap(box.min_x, box.max_x, obstacle.min_x, obstacle.max_x)
                    and _overlap(box.min_y, box.max_y, obstacle.min_y, obstacle.max_y)):
                continue
            if value > 0 and box.max_z <= obstacle.min_z + _EPSILON:
                value = min(value, obstacle.min_z - box.max_z)
            elif value < 0 and box.min_z >= obstacle.max_z - _EPSILON:
                value = max(value, obstacle.max_z - box.min_z)
    return 0.0 if abs(value) <= _EPSILON else value


def _resolve(body: Aabb, requested: tuple[float, float, float],
             obstacles: tuple[Aabb, ...]) -> tuple[float, float, float]:
    dx, dy, dz = requested
    dy = _clip_axis(body, obstacles, dy, 1)
    moved = body.moved(0, dy, 0)
    z_first = abs(dx) < abs(dz)
    if z_first:
        dz = _clip_axis(moved, obstacles, dz, 2)
        moved = moved.moved(0, 0, dz)
    dx = _clip_axis(moved, obstacles, dx, 0)
    moved = moved.moved(dx, 0, 0)
    if not z_first:
        dz = _clip_axis(moved, obstacles, dz, 2)
    return dx, dy, dz


def _irrelevant_lower_owners(body, requested, query, world):
    """Known vertical contact bounds the space any lower owner could affect."""
    if requested[1] >= 0. or not query.boxes:
        return frozenset()
    clipped_y = _clip_axis(body, query.boxes, requested[1], 1)
    if clipped_y <= requested[1] + _EPSILON:
        return frozenset()
    direct = set(occupied_cells_for_sweep(body, requested))
    lowest_feet = body.min_y + clipped_y
    # Shapes stay inside their horizontal owner and below owner_y + 1.5. Known
    # contact clips Y first; subsequent horizontal motion and step-up stay at
    # or above lowest_feet, including their intermediate swept positions.
    irrelevant = {
        position for position in query.missing_cells
        if position not in direct
        and position[1] + MAX_BLOCK_COLLISION_Y <= lowest_feet + _EPSILON
    }
    # A known owner can itself be the obstacle that clips Y. Only discard
    # owners whose entire possible shape stays strictly below the clipped feet.
    irrelevant.update(
        position for position in query.dependencies
        if position not in direct
        and position[1] + MAX_BLOCK_COLLISION_Y < lowest_feet - 1.e-5
    )
    # A combined Y/XZ bounding box can also include a cell under the next
    # step. Y resolves at the current footprint first. If known contact has
    # already kept feet above that cell, only its protrusion could affect XZ.
    if query.missing_cells:
        vertical_cells = set(occupied_cells_for_sweep(body, (0., requested[1], 0.)))
        irrelevant.update(
            position for position in query.missing_cells
            if position in direct and position not in vertical_cells
            and position[1] + 1 <= lowest_feet + _EPSILON
            and world.lower_owner_is_covered(position)
        )
    return frozenset(irrelevant)


_MATERIAL_OFFSET = _float32(0.500001)
_LANDING_OFFSET = _float32(0.2)
_SUPPORT_DEPTH = 1.0e-6


def _position_with_y_offset(
        position: tuple[float, float, float], support: BlockPos | None, offset: float,
        ) -> BlockPos:
    # Supporting fences, walls and fence gates are rejected before this lookup.
    x, y, z = position
    if support is None:
        return math.floor(x), math.floor(y - offset), math.floor(z)
    return support[0], math.floor(y - offset), support[2]


def _find_supporting_block(
        position: tuple[float, float, float], body: Aabb, world: PhysicsWorldView,
        dependencies: set[BlockPos],
        ) -> tuple[BlockPos | None, BlockGeometry | None, tuple[BlockPos, ...], bool]:
    """Find the collision owner in vanilla's thin box immediately below the feet."""
    x, y, z = position
    min_y = y - _SUPPORT_DEPTH
    owner_y = math.floor(y - _EPSILON)
    centre = (math.floor(x), owner_y, math.floor(z))
    fact = world.cell(centre)
    # A full cube in the centre column at this height is the nearest possible
    # owner. At integer X/Z the centre column also wins BlockPos.compareTo.
    if (fact.knowledge is CellKnowledge.BLOCK and fact.block.collision_kind == "full_cube"
            and not fact.block.fluid and min_y < owner_y + 1
            and body.min_x < centre[0] + 1 and body.max_x > centre[0]
            and body.min_z < centre[2] + 1 and body.max_z > centre[2]):
        dependencies.add(centre)
        return centre, fact.block, (), False

    owners = []
    first_y = math.floor(min_y - MAX_BLOCK_COLLISION_Y) + 1
    direct_y = math.floor(min_y)
    for bx in range(math.floor(body.min_x + _EPSILON), math.floor(body.max_x - _EPSILON) + 1):
        for bz in range(math.floor(body.min_z + _EPSILON), math.floor(body.max_z - _EPSILON) + 1):
            for by in range(first_y, owner_y + 1):
                dx, dy, dz = bx + .5 - x, by + .5 - y, bz + .5 - z
                distance = dx * dx + dy * dy + dz * dz
                owners.append((distance, -by, -bz, -bx, (bx, by, bz)))
    missing = []
    for _, _, _, _, owner in sorted(owners):
        if owner[1] < direct_y and world.lower_owner_is_covered(owner):
            dependencies.add((owner[0], owner[1] + 1, owner[2]))
            continue
        dependencies.add(owner)
        owner_fact = fact if owner == centre else world.cell(owner)
        if owner_fact.knowledge is CellKnowledge.UNKNOWN:
            missing.append(owner)
            continue
        if owner_fact.knowledge is CellKnowledge.AIR:
            continue
        block = owner_fact.block
        if block.fluid or block.collision_kind == "unsupported":
            return None, None, tuple(sorted(missing)), True
        if any(
            box.max_y > min_y and box.min_y < y
            and _overlap(body.min_x, body.max_x, box.min_x, box.max_x)
            and _overlap(body.min_z, body.max_z, box.min_z, box.max_z)
            for box in world.collision_boxes(owner)
        ):
            return owner, block, tuple(sorted(missing)), False
    return None, None, tuple(sorted(missing)), False


def _read_material(world, catalog, position, dependencies, *, known_block=None,
                   ground_sample=False, hidden_ground_material=None):
    dependencies.add(position)
    if known_block is None:
        fact = world.cell(position)
        if fact.knowledge is CellKnowledge.AIR:
            return catalog.air_parameters
        if fact.knowledge is CellKnowledge.UNKNOWN:
            if hidden_ground_material is not None:
                return hidden_ground_material(position)
            return StepResult(CalculationStatus.NEEDS_WORLD,
                              dependencies=tuple(sorted(dependencies)), missing_cells=(position,),
                              missing_material_cells=(position,) if ground_sample else ())
        known_block = fact.block
    parameters = catalog.material_parameters(known_block)
    if parameters is None:
        return StepResult(CalculationStatus.UNSUPPORTED,
                          dependencies=tuple(sorted(dependencies)),
                          unsupported_reasons=("surface_motion_rule_not_supported",))
    return parameters


def _contact_material_failure(world, catalog, position, dependencies):
    dependencies.add(position)
    fact = world.cell(position)
    if fact.knowledge is CellKnowledge.UNKNOWN:
        return StepResult(CalculationStatus.NEEDS_WORLD,
                          dependencies=tuple(sorted(dependencies)), missing_cells=(position,))
    if (fact.knowledge is CellKnowledge.BLOCK
            and not catalog.allows_occupancy(fact.block, ORDINARY_GROUND_MODEL_ID)):
        return StepResult(CalculationStatus.UNSUPPORTED,
                          dependencies=tuple(sorted(dependencies)),
                          unsupported_reasons=("contact_material_motion_rule_not_supported",))
    return None


def _support_material_failure(dependencies):
    return StepResult(CalculationStatus.UNSUPPORTED,
                      dependencies=tuple(sorted(dependencies)),
                      unsupported_reasons=("contact_material_motion_rule_not_supported",))


def _resolve_with_step(body: Aabb, requested: tuple[float, float, float],
                       obstacles: tuple[Aabb, ...], step_height: float,
                       was_on_ground: bool, *,
                       base: tuple[float, float, float] | None = None
                       ) -> tuple[tuple[float, float, float], bool]:
    base = _resolve(body, requested, obstacles) if base is None else base
    horizontal_clipped = (not math.isclose(base[0], requested[0], abs_tol=_EPSILON)
                          or not math.isclose(base[2], requested[2], abs_tol=_EPSILON))
    downward_contact = (requested[1] < 0
                        and not math.isclose(base[1], requested[1], abs_tol=_EPSILON))
    if step_height <= 0 or not horizontal_clipped or not (was_on_ground or downward_contact):
        return base, False
    vertical_offset = base[1] if downward_contact else 0.0
    vertical_base = body.moved(0, vertical_offset, 0)
    base_y = _float32(base[1])
    max_height = _float32(step_height)
    heights = sorted({
        height
        for obstacle in obstacles
        for height in (
            _float32(obstacle.min_y - vertical_base.min_y),
            _float32(obstacle.max_y - vertical_base.min_y),
        )
        if 0.0 <= height <= max_height and height != base_y
    })
    base_horizontal = base[0] * base[0] + base[2] * base[2]
    for height in heights:
        relative = _resolve(
            vertical_base, (requested[0], height, requested[2]), obstacles)
        candidate = (relative[0], vertical_offset + relative[1], relative[2])
        candidate_horizontal = relative[0] * relative[0] + relative[2] * relative[2]
        if candidate_horizontal > base_horizontal + _EPSILON:
            # A zero-height candidate can bridge a same-level edge without
            # moving upward. It must not report an actual step-up event.
            return candidate, height > 0.0
    return base, False


def _toward_zero(value: float, amount: float) -> float:
    if abs(value) <= amount:
        return 0.0
    return value - math.copysign(amount, value)


def _adjust_for_sneaking(
        body: Aabb, requested: tuple[float, float, float],
        step_height: float, world: PhysicsWorldView,
        ) -> tuple[tuple[float, float, float] | None, tuple[tuple[int, int, int], ...],
                   tuple[tuple[int, int, int], ...], tuple[tuple[int, int, int], ...]]:
    """Apply vanilla's 0.05-block ledge clipping before ordinary collision."""
    dx, dy, dz = requested
    dependencies = set()
    missing = set()
    unsupported = set()

    def unsupported_offset(offset_x: float, offset_z: float) -> bool | None:
        probe = Aabb(
            body.min_x + offset_x,
            body.min_y - step_height - 1.0e-5,
            body.min_z + offset_z,
            body.max_x + offset_x,
            body.min_y,
            body.max_z + offset_z,
        )
        query = world.shapes_for_sweep(probe, (0.0, 0.0, 0.0))
        dependencies.update(query.dependencies)
        missing.update(query.missing_cells)
        unsupported.update(query.unsupported_cells)
        if query.missing_cells or query.unsupported_cells:
            return None
        return not _intersects_any(probe, query.boxes)

    while abs(dx) > _EPSILON:
        empty = unsupported_offset(dx, 0.0)
        if empty is None:
            return None, tuple(sorted(dependencies)), tuple(sorted(missing)), tuple(sorted(unsupported))
        if not empty:
            break
        dx = _toward_zero(dx, 0.05)
    while abs(dz) > _EPSILON:
        empty = unsupported_offset(0.0, dz)
        if empty is None:
            return None, tuple(sorted(dependencies)), tuple(sorted(missing)), tuple(sorted(unsupported))
        if not empty:
            break
        dz = _toward_zero(dz, 0.05)
    while abs(dx) > _EPSILON and abs(dz) > _EPSILON:
        empty = unsupported_offset(dx, dz)
        if empty is None:
            return None, tuple(sorted(dependencies)), tuple(sorted(missing)), tuple(sorted(unsupported))
        if not empty:
            break
        dx = _toward_zero(dx, 0.05)
        dz = _toward_zero(dz, 0.05)
    return (dx, dy, dz), tuple(sorted(dependencies)), (), ()


def _has_near_ground_support(
        body: Aabb, step_height: float, world: PhysicsWorldView,
        ) -> tuple[bool | None, tuple[tuple[int, int, int], ...],
                   tuple[tuple[int, int, int], ...], tuple[tuple[int, int, int], ...]]:
    probe = Aabb(
        body.min_x, body.min_y - step_height - 1.0e-5, body.min_z,
        body.max_x, body.min_y, body.max_z,
    )
    query = world.shapes_for_sweep(probe, (0.0, 0.0, 0.0))
    if query.missing_cells or query.unsupported_cells:
        return None, query.dependencies, query.missing_cells, query.unsupported_cells
    return _intersects_any(probe, query.boxes), query.dependencies, (), ()


def _contacts_unmodeled_material(
        body: Aabb, applied: tuple[float, float, float], world: PhysicsWorldView,
        catalog: BlockMotionCatalog, *,
        include_support: bool, irrelevant_lower_owners=frozenset(),
        ) -> tuple[bool, tuple[tuple[int, int, int], ...],
                   tuple[tuple[int, int, int], ...]]:
    """Check vanilla's body-cell material callback range, not collision owners."""
    final_body = body.moved(*applied)
    cells = occupied_cells_for_sweep(final_body, (0.0, 0.0, 0.0))
    missing = []
    for position in cells:
        fact = world.cell(position)
        if fact.knowledge is CellKnowledge.UNKNOWN:
            missing.append(position)
            continue
        if fact.knowledge is not CellKnowledge.BLOCK or fact.block is None:
            continue
        block = fact.block
        if catalog.allows_occupancy(block, ORDINARY_GROUND_MODEL_ID):
            continue
        return True, cells, tuple(sorted(missing))
    dependencies = set(cells)
    if include_support:
        support = world.support(final_body, vertical_tolerance=1.0e-5)
        dependencies.update(p for p in support.dependencies if p not in irrelevant_lower_owners)
        missing.extend(p for p in support.missing_cells if p not in irrelevant_lower_owners)
        if (support.status is QueryStatus.UNSUPPORTED
                or any(material not in catalog.ordinary_support_materials
                       for material in support.support_materials)):
            return True, tuple(sorted(dependencies)), tuple(sorted(set(missing)))
    return False, tuple(sorted(dependencies)), tuple(sorted(set(missing)))


def _intersects_any(body: Aabb, obstacles: tuple[Aabb, ...]) -> bool:
    return any(
        _overlap(body.min_x, body.max_x, obstacle.min_x, obstacle.max_x)
        and _overlap(body.min_y, body.max_y, obstacle.min_y, obstacle.max_y)
        and _overlap(body.min_z, body.max_z, obstacle.min_z, obstacle.max_z)
        for obstacle in obstacles
    )


def _pose_candidate_box(state: PhysicsState, height: float) -> Aabb:
    half = state.body_width / 2
    x, y, z = state.position
    return Aabb(x - half, y, z - half, x + half, y + height, z + half)


def _try_taller_pose(state: PhysicsState, world: PhysicsWorldView,
                     candidates: tuple[str, ...]):
    """Return the first collision-free taller pose, or the current pose."""
    dependencies = set()
    for pose in candidates:
        box = _pose_candidate_box(state, POSE_HEIGHTS[pose])
        query = world.shapes_for_sweep(box, (0.0, 0.0, 0.0))
        dependencies.update(query.dependencies)
        if query.missing_cells:
            return None, tuple(sorted(dependencies)), query.missing_cells, ()
        if query.unsupported_cells:
            return None, tuple(sorted(dependencies)), (), query.unsupported_cells
        if not _intersects_any(box, query.boxes):
            return replace(state, pose=pose, body_height=POSE_HEIGHTS[pose]), \
                tuple(sorted(dependencies)), (), ()
    return state, tuple(sorted(dependencies)), (), ()


def _has_effect(state: PhysicsState, *effect_ids: str) -> bool:
    for effect in state.status_effects:
        if effect.effect_id in effect_ids:
            return True
    return False


def _sprint_mode(state: PhysicsState, tick_input: TickInput,
                 forward: float) -> tuple[bool, tuple[str, ...]]:
    events = []
    can_sprint = state.food_points > 6 or state.allow_flying
    # Vanilla checks already-scaled forward input for continuation. Only
    # starting Sprint checks item use. A released robot intent also stops it.
    has_forward = forward > (_float32(1.0e-5) if state.is_using_item else 1.0e-5)
    can_start = (
        not state.sprinting and forward >= 0.8 and can_sprint
        and not state.is_using_item
        and not _has_effect(state, "minecraft:blindness", "blindness")
        and not state.fall_flying
    )
    sprinting = state.sprinting
    if tick_input.sprint and can_start:
        sprinting = True
        events.append("sprint_started")
    elif tick_input.sprint and not sprinting:
        events.append("sprint_intent_refused")
    if sprinting and (
            not tick_input.sprint or not has_forward or not can_sprint
            or state.horizontal_collision):
        sprinting = False
        events.append("sprint_stopped")
    return sprinting, tuple(events)


def step(state: PhysicsState, tick_input: TickInput, world: PhysicsWorldView,
         ruleset: PhysicsRuleset, *,
         sample_positions: dict[str, BlockPos | None] | None = None,
         hidden_ground_material=None) -> StepResult:
    if type(state) is not PhysicsState or type(tick_input) is not TickInput:
        return StepResult(CalculationStatus.INVALID_INPUT,
                          invalid_reasons=("typed_state_and_input_required",))
    if tick_input.jump or tick_input.sneak or state.pose != "standing":
        hidden_ground_material = None
    identity_errors = _same_session(state, world, ruleset)
    if identity_errors:
        return StepResult(CalculationStatus.INVALID_INPUT, invalid_reasons=identity_errors)
    unsupported = []
    if state.pose not in PHYSICS_POSES: unsupported.append("pose_not_supported")
    if not BODY_STATE_DECLARATIONS[classify_body_state(state)].physics_supported:
        unsupported.append("nonordinary_movement_mode")
    if any(effect.effect_id not in _SUPPORTED_EFFECT_IDS for effect in state.status_effects):
        unsupported.append("status_effect_motion_rule_not_supported")
    if unsupported:
        return StepResult(CalculationStatus.UNSUPPORTED,
                          unsupported_reasons=tuple(sorted(set(unsupported))))

    dependencies = set()
    working = state
    pose_events = []
    taller_candidates = ()
    pose_event = None
    if state.pose == "standing" and state.sneaking:
        working = replace(state, pose="crouching", body_height=POSE_HEIGHTS["crouching"])
        pose_events.append("crouch_entered")
    elif state.pose == "crouching" and not state.sneaking:
        taller_candidates, pose_event = ("standing",), "crouch_exited"
    elif (state.pose == "swimming" and not state.swimming
          and not state.submerged_in_water and not state.sneaking):
        taller_candidates, pose_event = ("standing", "crouching"), "crawl_exited"
    if taller_candidates:
        working, pose_dependencies, missing, unsupported_cells = _try_taller_pose(
            state, world, taller_candidates)
        dependencies.update(pose_dependencies)
        if missing:
            return StepResult(CalculationStatus.NEEDS_WORLD,
                              dependencies=tuple(sorted(dependencies)),
                              missing_cells=missing)
        if unsupported_cells:
            return StepResult(CalculationStatus.UNSUPPORTED,
                              dependencies=tuple(sorted(dependencies)),
                              unsupported_reasons=("pose_clearance_shape_not_supported",))
        if working.pose != state.pose:
            pose_events.append(pose_event)

    body = working.body_box
    catalog = default_block_motion_catalog()
    pre_support = pre_support_block = None
    if working.on_ground:
        pre_support, pre_support_block, missing, unsupported_shape = _find_supporting_block(
            working.position, body, world, dependencies)
        if missing:
            return StepResult(CalculationStatus.NEEDS_WORLD,
                              dependencies=tuple(sorted(dependencies)), missing_cells=missing)
        if unsupported_shape:
            return StepResult(CalculationStatus.UNSUPPORTED,
                              dependencies=tuple(sorted(dependencies)),
                              unsupported_reasons=("surface_motion_rule_not_supported",))
        if pre_support is None and working.supporting_block_pos is not None:
            pre_support = working.supporting_block_pos
            dependencies.add(pre_support)
            fact = world.cell(pre_support)
            if fact.knowledge is CellKnowledge.UNKNOWN:
                return StepResult(CalculationStatus.NEEDS_WORLD,
                                  dependencies=tuple(sorted(dependencies)), missing_cells=(pre_support,))
            pre_support_block = fact.block
    pre_sample = _position_with_y_offset(working.position, pre_support, _MATERIAL_OFFSET)
    if sample_positions is not None:
        sample_positions.update(pre_supporting_block_pos=pre_support,
                                pre_velocity_affecting_pos=pre_sample)
    pre_parameters = None
    slipperiness = catalog.air_slipperiness
    if working.on_ground:
        pre_parameters = _read_material(
            world, catalog, pre_sample, dependencies,
            known_block=pre_support_block if pre_sample == pre_support else None,
            ground_sample=True, hidden_ground_material=hidden_ground_material)
        if isinstance(pre_parameters, StepResult):
            return pre_parameters
        slipperiness = pre_parameters[0]
        if (pre_support_block is not None
                and not catalog.allows_support(pre_support_block, ORDINARY_GROUND_MODEL_ID)):
            return _support_material_failure(dependencies)

    forward, strafe = tick_input.forward, tick_input.strafe
    if working.is_using_item:
        # The supported player model is unmounted. This precedes both sprint
        # evaluation and travel, including the takeoff tick.
        forward, strafe = scale_item_use_axes(forward, strafe)
    sprinting, sprint_events = _sprint_mode(working, tick_input, forward)
    cooldown = max(0, working.jumping_cooldown_ticks - 1)
    vx, vy, vz = working.velocity_blocks_per_tick
    # LivingEntity.tickMovement removes per-axis residuals below 0.003 before
    # travel. This is observable when a released key coasts to rest.
    vx = 0.0 if abs(vx) < 0.003 else vx
    vy = 0.0 if abs(vy) < 0.003 else vy
    vz = 0.0 if abs(vz) < 0.003 else vz
    events = list(pose_events + list(sprint_events))
    took_off = tick_input.jump and working.on_ground and cooldown == 0
    if took_off:
        body_parameters = _read_material(
            world, catalog, _position_with_y_offset(working.position, None, 0.), dependencies)
        if isinstance(body_parameters, StepResult):
            return body_parameters
        assert pre_parameters is not None
        jump_multiplier = body_parameters[2] if body_parameters[2] != 1. else pre_parameters[2]
        vy = working.jump_strength_attribute * jump_multiplier
        cooldown = 10
        events.append("takeoff")
        if sprinting:
            sine, cosine = _vanilla_yaw_sin_cos(tick_input.movement_yaw_radians)
            vx -= sine * 0.2
            vz += cosine * 0.2
    elif not tick_input.jump:
        cooldown = 0
    elif state.on_ground and cooldown > 0:
        events.append("jump_blocked_cooldown")

    if working.on_ground:
        effective_speed = working.movement_speed_attribute * (
            _SPRINT_SPEED_MULTIPLIER if sprinting else 1.0)
        acceleration = (effective_speed * _GROUND_ACCELERATION_NUMERATOR
                        / (slipperiness * slipperiness * slipperiness))
    else:
        # LivingEntity uses its flying-speed field while airborne. For an
        # ordinary player this is 0.02, with the active sprint multiplier.
        acceleration = 0.02 * (_SPRINT_SPEED_MULTIPLIER if sprinting else 1.0)
    add_x, add_z = _input_velocity(
        strafe, forward, acceleration,
        tick_input.movement_yaw_radians,
    )
    vx += add_x
    vz += add_z
    requested = (vx, vy, vz)
    can_sneak_clip = False
    if tick_input.sneak and requested[1] <= 0.0:
        can_sneak_clip = working.on_ground
        if (not can_sneak_clip
                and working.fall_distance_blocks < working.step_height_blocks):
            has_support, support_dependencies, missing, unsupported_cells = \
                _has_near_ground_support(
                    body,
                    working.step_height_blocks - working.fall_distance_blocks,
                    world,
                )
            dependencies.update(support_dependencies)
            if missing:
                return StepResult(CalculationStatus.NEEDS_WORLD,
                                  dependencies=tuple(sorted(dependencies)),
                                  missing_cells=missing)
            if unsupported_cells:
                return StepResult(
                    CalculationStatus.UNSUPPORTED,
                    dependencies=tuple(sorted(dependencies)),
                    unsupported_reasons=("sneak_support_shape_not_supported",),
                )
            can_sneak_clip = bool(has_support)
    if can_sneak_clip:
        adjusted, edge_dependencies, missing, unsupported_cells = _adjust_for_sneaking(
            body, requested, working.step_height_blocks, world)
        dependencies.update(edge_dependencies)
        if missing:
            return StepResult(CalculationStatus.NEEDS_WORLD,
                              dependencies=tuple(sorted(dependencies)),
                              missing_cells=missing)
        if unsupported_cells:
            return StepResult(CalculationStatus.UNSUPPORTED,
                              dependencies=tuple(sorted(dependencies)),
                              unsupported_reasons=("sneak_support_shape_not_supported",))
        assert adjusted is not None
        if adjusted != requested:
            events.append("sneak_edge_clipped")
            requested = adjusted

    query = world.shapes_for_sweep(body, requested)
    irrelevant_lower_owners = _irrelevant_lower_owners(body, requested, query, world)
    if irrelevant_lower_owners:
        query = replace(query,
            dependencies=tuple(p for p in query.dependencies if p not in irrelevant_lower_owners),
            missing_cells=tuple(p for p in query.missing_cells if p not in irrelevant_lower_owners),
            unsupported_cells=tuple(p for p in query.unsupported_cells
                                    if p not in irrelevant_lower_owners))
    dependencies.update(query.dependencies)
    if query.missing_cells:
        return StepResult(CalculationStatus.NEEDS_WORLD,
                          dependencies=tuple(sorted(dependencies)),
                          missing_cells=query.missing_cells)
    if query.unsupported_cells:
        return StepResult(CalculationStatus.UNSUPPORTED,
                          dependencies=tuple(sorted(dependencies)),
                          unsupported_reasons=("collision_shape_not_supported",))
    base = _resolve(body, requested, query.boxes)
    horizontal_clipped = (
        not math.isclose(base[0], requested[0], abs_tol=_EPSILON)
        or not math.isclose(base[2], requested[2], abs_tol=_EPSILON)
    )
    downward_contact = (
        requested[1] < 0
        and not math.isclose(base[1], requested[1], abs_tol=_EPSILON)
    )
    step_query = query
    if (working.step_height_blocks > 0 and horizontal_clipped
            and (working.on_ground or downward_contact)):
        vertical_base = body.moved(
            0, base[1] if downward_contact else 0.0, 0)
        step_query = world.shapes_for_sweeps((
            (body, requested),
            (vertical_base, (
                requested[0], working.step_height_blocks, requested[2])),
        ))
        if irrelevant_lower_owners:
            step_query = replace(step_query,
                dependencies=tuple(p for p in step_query.dependencies if p not in irrelevant_lower_owners),
                missing_cells=tuple(p for p in step_query.missing_cells
                                    if p not in irrelevant_lower_owners),
                unsupported_cells=tuple(p for p in step_query.unsupported_cells
                                        if p not in irrelevant_lower_owners))
        dependencies.update(step_query.dependencies)
        if step_query.missing_cells:
            return StepResult(CalculationStatus.NEEDS_WORLD,
                              dependencies=tuple(sorted(dependencies)),
                              missing_cells=step_query.missing_cells)
        if step_query.unsupported_cells:
            return StepResult(CalculationStatus.UNSUPPORTED,
                              dependencies=tuple(sorted(dependencies)),
                              unsupported_reasons=("collision_shape_not_supported",))
    applied, stepped = _resolve_with_step(
        body, requested, step_query.boxes,
        working.step_height_blocks, working.on_ground, base=base)
    vertical_collision = not math.isclose(requested[1], applied[1], abs_tol=_EPSILON)
    on_ground = vertical_collision and requested[1] < 0
    next_position = tuple(a + b for a, b in zip(working.position, applied))
    post_support = None
    shifted_support = None
    if on_ground:
        if (pre_support_block is not None and pre_support_block.collision_kind == "full_cube"
                and next_position[1] == working.position[1]
                and pre_support == _position_with_y_offset(next_position, None, _EPSILON)):
            post_support = pre_support
        else:
            post_support, _, missing, unsupported_shape = _find_supporting_block(
                next_position, body.moved(*applied), world, dependencies)
            if missing:
                return StepResult(CalculationStatus.NEEDS_WORLD,
                                  dependencies=tuple(sorted(dependencies)), missing_cells=missing)
            if unsupported_shape:
                return _support_material_failure(dependencies)
        if post_support is None and (pre_support is not None or not working.on_ground):
            # Entity.updateSupportingBlockPos can retry at the original X/Z
            # footprint after Y clips on the old support and X/Z move past it.
            shifted_support, block, missing, unsupported_shape = _find_supporting_block(
                next_position, body.moved(0., applied[1], 0.), world, dependencies)
            if missing:
                return StepResult(CalculationStatus.NEEDS_WORLD,
                                  dependencies=tuple(sorted(dependencies)), missing_cells=missing)
            if unsupported_shape or (block is not None
                    and not catalog.allows_support(block, ORDINARY_GROUND_MODEL_ID)):
                return _support_material_failure(dependencies)
            post_support = shifted_support
    landing_pos = _position_with_y_offset(next_position, post_support, _LANDING_OFFSET)
    post_sample = _position_with_y_offset(next_position, post_support, _MATERIAL_OFFSET)
    if sample_positions is not None:
        sample_positions.update(post_supporting_block_pos=post_support,
                                post_velocity_affecting_pos=post_sample,
                                landing_pos=landing_pos)
    unmodeled_contact, contact_dependencies, contact_missing = \
        _contacts_unmodeled_material(
            body, applied, world, catalog,
            irrelevant_lower_owners=irrelevant_lower_owners,
            include_support=on_ground,
        )
    dependencies.update(contact_dependencies)
    if contact_missing:
        return StepResult(
            CalculationStatus.NEEDS_WORLD,
            dependencies=tuple(sorted(dependencies)),
            missing_cells=contact_missing,
        )
    if unmodeled_contact:
        return _support_material_failure(dependencies)
    # Entity.move can call onEntityLand when Y was clipped and can call
    # onLandedUpon/onSteppedOn when grounded. All three read getLandingPos.
    # getSteppingPos uses the support owner itself, covered by the support check.
    if vertical_collision and landing_pos != post_support:
        failure = _contact_material_failure(world, catalog, landing_pos, dependencies)
        if failure is not None:
            return failure

    body_parameters = _read_material(
        world, catalog, _position_with_y_offset(next_position, None, 0.), dependencies)
    if isinstance(body_parameters, StepResult):
        return body_parameters
    velocity_multiplier = body_parameters[1]
    if velocity_multiplier == 1.:
        post_parameters = pre_parameters if post_sample == pre_sample else None
        if post_parameters is None:
            post_parameters = _read_material(
                world, catalog, post_sample, dependencies,
                ground_sample=True, hidden_ground_material=hidden_ground_material)
            if isinstance(post_parameters, StepResult):
                return post_parameters
        velocity_multiplier = post_parameters[1]
    horizontal_collision = (not math.isclose(requested[0], applied[0], abs_tol=_EPSILON)
                            or not math.isclose(requested[2], applied[2], abs_tol=_EPSILON))
    if horizontal_collision: events.append("horizontal_collision")
    if vertical_collision: events.append("vertical_collision")
    if stepped: events.append("step_up")
    if working.on_ground and not on_ground: events.append("left_ground")
    if not working.on_ground and on_ground: events.append("landed")
    moved_vx = 0.0 if not math.isclose(requested[0], applied[0], abs_tol=_EPSILON) else vx
    moved_vz = 0.0 if not math.isclose(requested[2], applied[2], abs_tol=_EPSILON) else vz
    moved_vy = 0.0 if vertical_collision else vy
    retention = slipperiness * _AIR_RETENTION if working.on_ground else _AIR_RETENTION
    next_velocity = (
        moved_vx * velocity_multiplier * retention,
        (moved_vy - working.gravity_attribute) * _VERTICAL_RETENTION,
        moved_vz * velocity_multiplier * retention,
    )
    fall_distance = 0.0 if on_ground else (
        working.fall_distance_blocks + max(0.0, -applied[1])
    )
    # Client effects remain present at zero until server synchronization.
    effects = working.status_effects
    if effects:
        effects = tuple(
            PhysicsEffect(effect.effect_id, effect.amplifier, effect.duration_ticks - 1)
            if effect.duration_ticks > 0 else effect
            for effect in effects
        )
    next_state = PhysicsState(
        ruleset_id=working.ruleset_id, state_schema=working.state_schema,
        session=working.session, movement_tick_id=working.movement_tick_id + 1,
        position=next_position, velocity_blocks_per_tick=next_velocity,
        yaw_radians=tick_input.movement_yaw_radians, pitch_radians=working.pitch_radians,
        pose=working.pose, body_width=working.body_width, body_height=working.body_height,
        on_ground=on_ground, horizontal_collision=horizontal_collision,
        vertical_collision=vertical_collision,
        sprinting=sprinting, sneaking=tick_input.sneak,
        jumping_cooldown_ticks=cooldown, fall_distance_blocks=fall_distance,
        movement_speed_attribute=working.movement_speed_attribute,
        step_height_blocks=working.step_height_blocks,
        gravity_attribute=working.gravity_attribute,
        jump_strength_attribute=working.jump_strength_attribute,
        food_points=working.food_points, saturation_points=working.saturation_points,
        game_mode=working.game_mode, status_effects=effects,
        swimming=working.swimming, submerged_in_water=working.submerged_in_water,
        climbing=working.climbing, fall_flying=working.fall_flying,
        flying=working.flying, allow_flying=working.allow_flying,
        is_using_item=working.is_using_item, supporting_block_pos=shifted_support,
    )
    segment = MotionSegment("step_collision_resolution" if stepped else "axis_collision_resolution",
                            requested, applied)
    exhaustion = 0.2 if took_off and sprinting else 0.05 if took_off else 0.0
    resources = ResourceUpdate(
        ResourceStatus.CONDITIONAL, exhaustion,
        ("server_hunger_clock_not_in_physics_state",),
    )
    return StepResult(
        status=CalculationStatus.OK, next_state=next_state,
        events=tuple(events), segments=(segment,),
        dependencies=tuple(sorted(dependencies)), resource_update=resources,
    )
