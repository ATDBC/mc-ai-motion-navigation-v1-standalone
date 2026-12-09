"""Ground safety evaluation and named control/release queries."""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from functools import lru_cache
from typing import Callable, Literal

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.block_motion_traits import (
    ORDINARY_GROUND_MODEL_ID, default_block_motion_catalog,
)
from mc2p.motion_nav.body_state import (
    BODY_STATE_DECLARATIONS, BodyStateKind, RecoveryCandidate, classify_body_state,
)
from mc2p.motion_nav.geometry import (
    QueryStatus, SupportResult, occupied_cells_for_sweep, query_support, sweep,
)
from mc2p.motion_nav.ground_motion import GroundMotionProfile
from mc2p.motion_nav.motion_risk import landing_damage_points
from mc2p.motion_nav.online_motion import (
    InputApplicationLedger, InputResponsibilityDisposition, StateAnchor,
    assess_input_responsibility, ProjectionStatus, project_movement_command,
)
from mc2p.motion_nav.physics_1_21 import (
    _AIR_RETENTION, _EPSILON as _PHYSICS_EPSILON, _VERTICAL_RETENTION,
)
from mc2p.motion_nav.physics_1_21 import step as physics_step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import CalculationStatus, JAVA_1_21_RULESET, PhysicsState
from mc2p.motion_nav.runtime_adapter import BodyState, NavigationFrame
from mc2p.motion_nav.thin_snow import (
    ThinSnowFoundation, thin_snow_foundation, thin_snow_foundations_along, thin_snow_ground_view,
)
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, BlockPos, CellKnowledge, ObservationStamp,
    WorldQueryCache, WorldSessionId, WorldView,
)


@dataclass(frozen=True, slots=True)
class VerifiedGroundRouteCandidate:
    status: QueryStatus
    trajectory: tuple[PhysicsState, ...]
    tracking_end: PhysicsState | None
    minimum_support: float
    dependencies: tuple[BlockPos, ...]
    missing_cells: tuple[BlockPos, ...]
    physics_steps: int
    reason: str
    material_proof: GroundMaterialProof | None = None


class _CachedGroundPhysicsWorld(PhysicsWorldView):
    """Calculator shapes and material reads share the current control-frame cache."""
    def __init__(self, frame: NavigationFrame, cache: WorldQueryCache):
        super().__init__(frame.world, JAVA_1_21_RULESET, query_cache=cache)
        self.cache = cache


def ground_route_state_matches(frame: NavigationFrame, state: PhysicsState | None) -> bool:
    """Only the complete state of this observation can authorize contact replay.

    Body health has no PhysicsState counterpart and is not a projection input;
    it remains outside this state comparison.
    """
    return _route_state_matches(frame, state, allow_subblock=False)


def subblock_walk_state_matches(frame: NavigationFrame, state: PhysicsState | None) -> bool:
    return _route_state_matches(frame, state, allow_subblock=True)


def _route_state_matches(frame, state, *, allow_subblock):
    return (type(state) is PhysicsState
            and state.session == frame.session
            and state.ruleset_id == JAVA_1_21_RULESET.ruleset_id
            and state.state_schema == JAVA_1_21_RULESET.state_schema
            and state.position == frame.body.position
            and all(abs(a-b) <= 1.e-9 for a, b in
                    zip(state.body_box.as_tuple(), frame.body.body_box.as_tuple()))
            and state.yaw_radians == frame.body.yaw_radians
            and state.pitch_radians == frame.body.pitch_radians
            and state.pose == frame.body.pose
            and state.pose in ("standing",)
            and state.on_ground == frame.body.is_on_ground
            and (allow_subblock or state.on_ground)
            and state.horizontal_collision == frame.body.horizontal_collision
            and state.vertical_collision == frame.body.vertical_collision
            and state.sprinting == frame.body.is_sprinting
            and state.sneaking == frame.body.is_sneaking
            and state.swimming == frame.body.is_swimming
            and state.submerged_in_water == frame.body.is_submerged_in_water
            and state.climbing == frame.body.is_climbing
            and state.fall_flying == frame.body.is_fall_flying
            and state.flying == frame.body.is_flying
            and state.allow_flying == frame.body.allow_flying
            and state.is_using_item == frame.body.is_using_item
            and state.fall_distance_blocks == frame.body.fall_distance_blocks
            and state.game_mode == frame.body.game_mode
            and state.food_points == frame.body.food_points
            and state.saturation_points == frame.body.saturation_points
            and tuple((e.effect_id, e.amplifier, e.duration_ticks) for e in state.status_effects)
                == tuple((e.effect_id, e.amplifier, e.duration_ticks) for e in frame.body.status_effects)
            and (frame.body.movement_tick_id is None
                 or state.movement_tick_id == frame.body.movement_tick_id)
            and all(abs(state.velocity_blocks_per_tick[i] * 20
                        - frame.body.velocity_blocks_per_second[i]) <= 1.e-9 for i in range(3))
            and not state.sneaking
            and (not state.sprinting or (allow_subblock and (
                state.on_ground or (state.fall_distance_blocks <= .65
                                    and state.velocity_blocks_per_tick[1] <= 1.e-9))))
            and (classify_body_state(state) is BodyStateKind.GROUND
                 or (allow_subblock and classify_body_state(state) is BodyStateKind.AIR)))


def verified_ground_route_candidate(
    frame: NavigationFrame, state: PhysicsState | None, command: MovementV1,
    *, control_ticks: int, tail_ticks: int, minimum_support: float,
    profile: GroundMotionProfile, query_cache: WorldQueryCache,
) -> VerifiedGroundRouteCandidate:
    """Replay the complete lease and neutral drift; preserve collision positions."""
    query_cache.validate_for(frame.world)
    trajectory: list[PhysicsState] = []
    dependencies: set[BlockPos] = set()
    lowest_support = 1.0
    tracking_end = None
    steps = 0

    def finish(status, reason, missing=()):
        return VerifiedGroundRouteCandidate(status, tuple(trajectory), tracking_end,
                                            lowest_support, tuple(sorted(dependencies)),
                                            tuple(sorted(set(missing))), steps, reason)

    if not ground_route_state_matches(frame, state):
        return finish(QueryStatus.UNSUPPORTED, "state_unavailable_or_mismatched")
    if (command.jump or command.sprint or command.sneak
            or profile.motion_catalog is None or profile.ground_model_id is None):
        return finish(QueryStatus.UNSUPPORTED, "ordinary_model_required")
    assert state is not None
    clearance = sweep(state.body_box, (0., 0., 0.), frame.world, query_cache=query_cache)
    dependencies.update(clearance.dependencies)
    if clearance.status is not QueryStatus.FEASIBLE:
        return finish(clearance.status, "initial_clearance_rejected", clearance.missing_cells)
    if not profile.allows_occupancy_cells(
            frame.world, occupied_cells_for_sweep(state.body_box, (0., 0., 0.)), query_cache):
        return finish(QueryStatus.UNSUPPORTED, "material_outside_active_model")
    current = state
    world = _CachedGroundPhysicsWorld(frame, query_cache)
    trajectory.append(state)
    for index in range(control_ticks + tail_ticks):
        if (index >= control_ticks
                and math.hypot(current.velocity_blocks_per_tick[0],
                               current.velocity_blocks_per_tick[2]) <= 1.e-9):
            return finish(QueryStatus.FEASIBLE, "verified")
        projected = project_movement_command(
            current, command if index < control_ticks else MovementV1(sneak=command.sneak))
        if projected.status is not ProjectionStatus.READY:
            return finish(QueryStatus.UNSUPPORTED, "command_projection_failed")
        steps += 1
        calculated = physics_step(current, projected.tick_input, world, JAVA_1_21_RULESET)
        dependencies.update(calculated.dependencies)
        if calculated.status is CalculationStatus.NEEDS_WORLD:
            return finish(QueryStatus.NEEDS_INFORMATION, "missing_world", calculated.missing_cells)
        if calculated.status is not CalculationStatus.OK:
            return finish(QueryStatus.UNSUPPORTED, "calculator_rejected")
        assert calculated.next_state is not None
        current = calculated.next_state
        trajectory.append(current)
        if index + 1 == control_ticks:
            tracking_end = current
        if (not current.on_ground or abs(current.position[1] - state.position[1]) > 1.e-9
                or current.pose not in ("standing",)
                or current.fall_distance_blocks > 0):
            return finish(QueryStatus.BLOCKED, "vertical_motion_or_lost_ground")
        support = query_support(current.body_box, frame.world, query_cache=query_cache)
        dependencies.update(support.dependencies)
        if not profile.allows_occupancy_cells(
                frame.world, occupied_cells_for_sweep(current.body_box, (0., 0., 0.)), query_cache):
            return finish(QueryStatus.UNSUPPORTED, "material_outside_active_model")
        if support.status is not QueryStatus.FEASIBLE:
            return finish(support.status, "support_rejected", support.missing_cells)
        lowest_support = min(lowest_support, support.support_fraction)
        if (not profile.allows_support_materials(support.support_materials)
                or support.support_fraction < minimum_support):
            return finish(QueryStatus.BLOCKED, "insufficient_support")
    if math.hypot(current.velocity_blocks_per_tick[0], current.velocity_blocks_per_tick[2]) > 1.e-9:
        return finish(QueryStatus.BLOCKED, "stop_tail_did_not_settle")
    return finish(QueryStatus.FEASIBLE, "verified")


def verified_subblock_walk_candidate(
    frame: NavigationFrame, state: PhysicsState | None, command: MovementV1,
    *, control_ticks: int, tail_ticks: int, minimum_support: float,
    profile: GroundMotionProfile, query_cache: WorldQueryCache,
    allows_position: Callable[[tuple[float, float, float]], bool],
    allows_bounds: Callable[[tuple[float, float, float], tuple[float, float, float]], bool],
    support_floor: Callable[[tuple[float, float, float]], float],
    thin_snow_foundations: tuple[ThinSnowFoundation, ...] = (),
    spend_release_step: Callable[[], bool] | None = None,
    on_time_proof: GroundMaterialProof | None = None,
    prior_state: PhysicsState | None = None,
    prior_movements: tuple[MovementV1, ...] = (),
) -> VerifiedGroundRouteCandidate:
    """Replay both release branches of an ordinary lease over a sub-block step."""
    world = _CachedGroundPhysicsWorld(frame, query_cache)
    trajectory = []
    tracking_end = None
    dependencies = set()
    lowest_support = 1.
    steps = 0

    def finish(status, reason, missing=()):
        return VerifiedGroundRouteCandidate(
            status, tuple(trajectory), tracking_end, lowest_support,
            tuple(sorted(dependencies)), tuple(missing), steps, reason,
        )

    if (not subblock_walk_state_matches(frame, state) or not 1 <= control_ticks <= 2
            or command.jump or command.sneak
            or profile.motion_catalog is None or profile.ground_model_id is None):
        return finish(QueryStatus.UNSUPPORTED, "subblock_walk_state_unavailable_or_mismatched")
    assert state is not None
    if (not allows_position(state.position) or state.fall_distance_blocks > .65
            or (not state.on_ground and state.velocity_blocks_per_tick[1] > 1.e-9)):
        return finish(QueryStatus.BLOCKED, "subblock_walk_start_outside_corridor")

    def allows_transition(previous, outcome, *, allow_sprint=False):
        return (landing_damage_points(previous, outcome) == 0.
                and outcome.pose == "standing" and (allow_sprint or not outcome.sprinting)
                and not outcome.sneaking
                and outcome.fall_distance_blocks <= .65
                and (outcome.on_ground or outcome.velocity_blocks_per_tick[1] <= 1.e-9)
                and allows_position(outcome.position))

    @lru_cache(maxsize=128)
    def ground_support(body, physics_world, height_range=None):
        return query_support(body, physics_world._world, query_cache=physics_world._query_cache,
                             allows_support=profile.allows_support, support_height_range=height_range)

    @lru_cache(maxsize=32)
    def allows_swept_cells(physics_world, cells):
        return profile.allows_occupancy_cells(physics_world._world, cells, physics_world._query_cache)

    def validate_transition(previous, outcome, physics_world, movement):
        nonlocal lowest_support
        if not allows_transition(previous, outcome, allow_sprint=movement.sprint):
            return QueryStatus.BLOCKED, (), ()
        if outcome.vertical_collision and not outcome.on_ground:
            return QueryStatus.BLOCKED, (), ()
        cells = occupied_cells_for_sweep(
            previous.body_box, tuple(b - a for a, b in zip(previous.position, outcome.position)))
        if not allows_swept_cells(physics_world, cells):
            return QueryStatus.UNSUPPORTED, (), cells
        if not outcome.on_ground:
            return QueryStatus.FEASIBLE, (), cells
        body = outcome.body_box
        support = ground_support(body, physics_world)
        observed = (*cells, *support.dependencies)
        if support.status in {QueryStatus.NEEDS_INFORMATION, QueryStatus.UNSUPPORTED}:
            return support.status, support.missing_cells, observed
        if not profile.allows_support_materials(support.support_materials):
            return QueryStatus.BLOCKED, (), observed
        if support.support_fraction + 1.e-9 < minimum_support:
            if support.support_fraction > 0.:
                feet_y = outcome.position[1]
                band_low = max(feet_y - outcome.step_height_blocks - .05,
                               support_floor(outcome.position))
                support = ground_support(body, physics_world, (band_low, feet_y + .05))
                observed += support.dependencies
                if support.status is not QueryStatus.FEASIBLE:
                    return support.status, support.missing_cells, observed
                if (support.support_fraction + 1.e-9 < minimum_support
                        or not profile.allows_support_materials(support.support_materials)):
                    return QueryStatus.BLOCKED, (), observed
            else:
                # Vanilla resolves vertical contact before XZ, so a moving
                # departure can still report grounded after clearing the lip.
                if not (previous.on_ground and previous.position[1] == outcome.position[1]
                        and math.hypot(*outcome.velocity_blocks_per_tick[::2]) > 1.e-9):
                    return QueryStatus.BLOCKED, (), observed
        lowest_support = min(lowest_support, support.support_fraction)
        return QueryStatus.FEASIBLE, (), observed

    if on_time_proof is not None:
        return verify_ground_material_window(
            state, command, world, control_ticks=control_ticks, profile=profile,
            allows_transition=allows_transition, allows_bounds=allows_bounds,
            thin_snow_foundations=thin_snow_foundations, subblock_validation=validate_transition,
            tail_ticks=tail_ticks, on_time_proof=on_time_proof, prior_state=prior_state,
            prior_movements=prior_movements,
        )

    active = state
    for held_ticks in range(1, control_ticks + 1):
        current = active
        trajectory = [state] if held_ticks == 1 else trajectory[:held_ticks]
        for index in range(tail_ticks + 1):
            if index and current.on_ground and math.hypot(
                    current.velocity_blocks_per_tick[0], current.velocity_blocks_per_tick[2]) <= 1.e-9:
                break
            movement = command if index == 0 else MovementV1()
            projected = project_movement_command(current, movement)
            if projected.status is not ProjectionStatus.READY:
                return finish(QueryStatus.UNSUPPORTED, "subblock_walk_command_projection_failed")
            result = physics_step(current, projected.tick_input, world, JAVA_1_21_RULESET)
            steps += 1
            dependencies.update(result.dependencies)
            if result.status is CalculationStatus.NEEDS_WORLD:
                if result.missing_material_cells or any(
                    thin_snow_foundation(frame.world, cell, query_cache=query_cache) is not None
                    for cell in result.missing_cells
                ):
                    material = verify_ground_material_window(
                        state, command, world, control_ticks=control_ticks, profile=profile,
                        allows_transition=allows_transition, allows_bounds=allows_bounds,
                        thin_snow_foundations=thin_snow_foundations,
                        subblock_validation=validate_transition, tail_ticks=tail_ticks,
                        spend_release_step=spend_release_step,
                    )
                    return replace(material, physics_steps=steps + material.physics_steps)
                return finish(QueryStatus.NEEDS_INFORMATION, "subblock_walk_missing_world",
                              result.missing_cells)
            if result.status is not CalculationStatus.OK:
                return finish(QueryStatus.UNSUPPORTED, "subblock_walk_calculator_rejected")
            outcome = result.next_state
            status, missing, observed = validate_transition(current, outcome, world, movement)
            dependencies.update(observed)
            if status is not QueryStatus.FEASIBLE:
                return finish(status, "subblock_walk_transition_rejected", missing)
            current = outcome
            trajectory.append(current)
            if index == 0:
                active = tracking_end = current
        if not current.on_ground or math.hypot(current.velocity_blocks_per_tick[0],
                                                current.velocity_blocks_per_tick[2]) > 1.e-9:
            return finish(QueryStatus.BLOCKED, "subblock_walk_release_did_not_settle")
    return finish(QueryStatus.FEASIBLE, "subblock_walk_window_verified")


@dataclass(frozen=True, slots=True)
class _GroundReleaseBounds:
    minimum: tuple[float, float, float]
    maximum: tuple[float, float, float]
    states: tuple[PhysicsState, ...]
    last_tick: int
    level: bool
    samples: tuple[tuple[PhysicsState, ...], ...] = ()
    suffix: _GroundReleaseBounds | None = None

    def contains(self, state: PhysicsState) -> bool:
        if self.samples:
            index = state.movement_tick_id - self.states[0].movement_tick_id - 1
            if index >= len(self.samples) and self.suffix is not None:
                return self.suffix.contains(state)
            return 0 <= index < len(self.samples) and any(
                (state.on_ground, state.horizontal_collision, state.vertical_collision,
                 state.pose, state.sprinting, state.sneaking)
                == (sample.on_ground, sample.horizontal_collision, sample.vertical_collision,
                    sample.pose, sample.sprinting, sample.sneaking)
                and all(abs(a - b) <= _MATERIAL_REPLAY_TOLERANCE
                        for a, b in zip(state.position + state.velocity_blocks_per_tick,
                                        sample.position + sample.velocity_blocks_per_tick))
                for sample in self.samples[index]
            )
        return (self.states[0].movement_tick_id < state.movement_tick_id <= self.last_tick
                and state.pose == "standing"
                and not state.sneaking and not state.sprinting
                and self._allowed_contact(state)
                and all(lo - _MATERIAL_REPLAY_TOLERANCE <= value <= hi + _MATERIAL_REPLAY_TOLERANCE
                        for lo, value, hi in zip(self.minimum, state.position, self.maximum))
                and all(min(0., *(s.velocity_blocks_per_tick[i] for s in self.states))
                        - _MATERIAL_REPLAY_TOLERANCE <= state.velocity_blocks_per_tick[i]
                        <= max(0., *(s.velocity_blocks_per_tick[i] for s in self.states))
                        + _MATERIAL_REPLAY_TOLERANCE for i in (0, 2)))

    def _allowed_contact(self, state: PhysicsState) -> bool:
        falling_velocity = state.velocity_blocks_per_tick[1]
        resting_velocity = -state.gravity_attribute * 0.9800000190734863
        if state.on_ground:
            return (state.vertical_collision
                    and abs(falling_velocity - resting_velocity) <= _MATERIAL_REPLAY_TOLERANCE
                    and (not self.level or not state.horizontal_collision))
        # A short proven down-step can be airborne, but never rises or takes off.
        fall_height = self.maximum[1] - self.minimum[1]
        return (not self.level and not state.vertical_collision
                and -(math.sqrt(2. * state.gravity_attribute * fall_height)
                      + 2. * state.gravity_attribute) <= falling_velocity < 0.)


_MATERIAL_REPLAY_TOLERANCE = 1.e-6


def _material_states_contain(states: tuple[PhysicsState, ...], state: PhysicsState) -> bool:
    compatible = tuple(candidate for candidate in states
        if (candidate.session, candidate.movement_tick_id, candidate.on_ground,
            candidate.vertical_collision, candidate.horizontal_collision,
            candidate.pose, candidate.sprinting, candidate.sneaking)
        == (state.session, state.movement_tick_id, state.on_ground,
            state.vertical_collision, state.horizontal_collision,
            state.pose, state.sprinting, state.sneaking))
    return bool(compatible) and all(
        min(samples) - _MATERIAL_REPLAY_TOLERANCE <= observed
        <= max(samples) + _MATERIAL_REPLAY_TOLERANCE
        for observed, samples in zip(state.position + state.velocity_blocks_per_tick,
            zip(*(sample.position + sample.velocity_blocks_per_tick for sample in compatible))))


def _material_reference_state(states, releases, first_tick, tick, last_active_tick):
    if last_active_tick is None:
        active = tick - first_tick
        return states[active][0] if 0 <= active < len(states) else None
    release = last_active_tick - first_tick
    if not 0 <= release < len(releases):
        return None
    bounds = releases[release]
    if not last_active_tick < tick <= bounds.last_tick:
        return None
    return replace(bounds.states[0], movement_tick_id=tick)


def _material_window_contains(states, releases, first_tick, state, last_active_tick):
    if last_active_tick is not None:
        release = last_active_tick - first_tick
        return (0 <= release < len(releases) and releases[release].contains(state))
    active = state.movement_tick_id - first_tick
    return 0 <= active < len(states) and _material_states_contain(states[active], state)


@dataclass(frozen=True, slots=True)
class DelayedGroundMaterialBranch:
    prior_movement: MovementV1
    prior_yaw_radians: float
    prior_states: tuple[PhysicsState, ...]
    states: tuple[tuple[PhysicsState, ...], ...]
    releases: tuple[_GroundReleaseBounds, ...]

    def contains_prior(self, state: PhysicsState) -> bool:
        return _material_yaw_matches(state.yaw_radians, self.prior_yaw_radians) and (
            _material_states_contain(self.prior_states, state))

    def reference_state(self, tick: int, *, last_active_tick: int | None = None) -> PhysicsState | None:
        return _material_reference_state(self.states, self.releases,
            self.prior_states[0].movement_tick_id + 1, tick, last_active_tick)

    def contains(self, state: PhysicsState, *, last_active_tick: int | None = None) -> bool:
        return state.session == self.prior_states[0].session and _material_window_contains(
            self.states, self.releases, self.prior_states[0].movement_tick_id + 1,
            state, last_active_tick)


def _material_yaw_matches(yaw: float, expected: float) -> bool:
    return abs(math.remainder(yaw - expected, math.tau)) <= _MATERIAL_REPLAY_TOLERANCE


@dataclass(frozen=True, slots=True)
class GroundMaterialProof:
    """Proof for the selected grounded input and each possible neutral release."""
    command: MovementV1
    movement_yaw_radians: float
    start_movement_tick: int
    session: WorldSessionId
    material_cells: tuple[BlockPos, ...]
    dependencies: tuple[BlockPos, ...]
    facts: tuple[tuple[BlockPos, CellKnowledge, BlockGeometry | None], ...]
    states: tuple[tuple[PhysicsState, ...], ...]
    releases: tuple[_GroundReleaseBounds, ...]
    thin_snow_foundations: tuple[ThinSnowFoundation, ...] = ()
    delayed_branches: tuple[DelayedGroundMaterialBranch, ...] = ()

    @property
    def control_ticks(self) -> int:
        return len(self.states)

    @property
    def latest_first_tick(self) -> int:
        return self.start_movement_tick + (2 if self.delayed_branches else 1)

    def delayed_branch_for(self, prior_movement: MovementV1,
                           prior_yaw_radians: float) -> DelayedGroundMaterialBranch | None:
        return next((branch for branch in self.delayed_branches
                     if branch.prior_movement == prior_movement
                     and _material_yaw_matches(prior_yaw_radians, branch.prior_yaw_radians)), None)

    def matches(self, world: WorldView | PhysicsWorldView) -> bool:
        catalog = default_block_motion_catalog()
        return (world.session == self.session
                and all((fact.knowledge, fact.block) == (knowledge, geometry)
                        for position, knowledge, geometry in self.facts
                        for fact in (world.cell(position),))
                and all(fact.knowledge is not CellKnowledge.BLOCK
                        or catalog.material_parameters(fact.block) is not None
                        for position in self.material_cells for fact in (world.cell(position),))
                and all(_snow_foundation_matches(source, world)
                        for source in self.thin_snow_foundations))

    def reference_state(self, tick: int, *, last_active_tick: int | None = None) -> PhysicsState | None:
        return _material_reference_state(self.states, self.releases,
            self.start_movement_tick + 1, tick, last_active_tick)

    def contains(self, state: PhysicsState, *, last_active_tick: int | None = None) -> bool:
        return state.session == self.session and _material_window_contains(
            self.states, self.releases, self.start_movement_tick + 1, state, last_active_tick)


def _snow_foundation_matches(source: ThinSnowFoundation, world: WorldView | PhysicsWorldView) -> bool:
    """A newly seen compatible ordinary floor can narrow the original hypothesis."""
    fact = world.cell(source.floor_cell)
    if fact.knowledge is CellKnowledge.UNKNOWN:
        return True
    if fact.knowledge is not CellKnowledge.BLOCK:
        return False
    catalog = default_block_motion_catalog()
    if (not catalog.allows_support(fact.block, ORDINARY_GROUND_MODEL_ID)
            or catalog.material_parameters(fact.block) != catalog.air_parameters):
        return False
    return (fact.block.collision_kind == "full_cube" or any(
        fact.block.boxes == (Aabb(0, 0, 0, 1, height, 1),) for height in (.875, .9375)
    ))


@lru_cache(maxsize=1)
def _horizontal_material_parameters() -> tuple[tuple[float, float], ...]:
    catalog = default_block_motion_catalog()
    air = catalog.air_parameters[:2]
    return (air, *sorted(set(catalog.horizontal_material_parameters) - {air}))


def ground_material_maybe_needed(state, command, world, ticks) -> bool:
    """Cheaply exclude level lanes whose possible coefficient reads are ordinary."""
    if math.floor(state.position[1] - .500001) >= math.floor(state.position[1] - 1.e-9):
        return False
    catalog = default_block_motion_catalog()
    # Maximum ordinary-player input convolution, followed by neutral drag.
    move = math.hypot(command.forward, command.strafe) > 0
    acceleration = state.movement_speed_attribute * 1.300001 if move else 0.
    offset = ticks * acceleration
    x, y, z = state.position
    vx, _, vz = state.velocity_blocks_per_tick
    reach_x = (abs(vx) + offset) * (ticks + 10.) + state.body_width / 2.
    reach_z = (abs(vz) + offset) * (ticks + 10.) + state.body_width / 2.
    by = math.floor(y - .500001)
    for bx in range(math.floor(x - reach_x), math.floor(x + reach_x) + 1):
        for bz in range(math.floor(z - reach_z), math.floor(z + reach_z) + 1):
            fact = world.cell((bx, by, bz))
            if (fact.knowledge is CellKnowledge.UNKNOWN
                    or (fact.knowledge is CellKnowledge.BLOCK
                        and catalog.material_parameters(fact.block) != catalog.air_parameters)):
                return True
    return False


def nominal_ground_material_step(state, tick_input, world, result=None, *, allowed_material_cells=None):
    """Find a route candidate; live authorization rebinds all material responses."""
    if result is not None and not result.missing_material_cells:
        return result
    ordinary = default_block_motion_catalog().air_parameters
    samples = set()

    def hidden_sample(position):
        samples.add(position)
        return ordinary

    replay = physics_step(state, tick_input, world, JAVA_1_21_RULESET,
                          hidden_ground_material=hidden_sample)
    if allowed_material_cells is not None and not samples.issubset(allowed_material_cells):
        return result if result is not None else physics_step(state, tick_input, world, JAVA_1_21_RULESET)
    if replay.status is not CalculationStatus.OK or not samples:
        return replay
    return replace(replay, dependencies=tuple(p for p in replay.dependencies if p not in samples))


_MaterialBindings = tuple[tuple[BlockPos, float | None, float | None], ...]
_BoundGroundState = tuple[PhysicsState, _MaterialBindings]


def _physics_states(states: tuple[_BoundGroundState, ...]) -> tuple[PhysicsState, ...]:
    return tuple(dict.fromkeys(state for state, _ in states))


@lru_cache(maxsize=16)
def _compatible_horizontal_materials(slip, multiplier):
    return tuple((s, m) for s, m in _horizontal_material_parameters()
                 if (slip is None or slip == s) and (multiplier is None or multiplier == m))


def _material_options(bindings, position):
    for cell, slip, multiplier in bindings:
        if cell == position:
            return _compatible_horizontal_materials(slip, multiplier)
    return _horizontal_material_parameters()


def _bind_material(bindings, position, options):
    first_slip, first_multiplier = options[0]
    slip = first_slip if all(s == first_slip for s, _ in options) else None
    multiplier = first_multiplier if all(m == first_multiplier for _, m in options) else None
    entry = (position, slip, multiplier)
    if entry in bindings:
        return bindings
    return tuple(sorted((entry, *(bound for bound in bindings if bound[0] != position))))


def _bound_slips(bindings, position):
    options = _material_options(bindings, position)
    if len(options) == 1:
        yield options[0][0], bindings
        return
    for slip in dict.fromkeys(s for s, _ in options):
        yield slip, _bind_material(bindings, position, tuple(pair for pair in options if pair[0] == slip))


def _material_velocity_outcomes(result, world, post_cell, responses, *, grounded):
    """Reuse geometry and apply the vanilla multiplier and drag in order."""
    state = result.next_state
    segment, = result.segments
    vx, vz = (
        requested if math.isclose(requested, applied, abs_tol=_PHYSICS_EPSILON) else 0.
        for requested, applied in zip(segment.requested_delta[::2], segment.applied_delta[::2])
    )
    catalog = default_block_motion_catalog()
    body = world.cell(tuple(math.floor(value) for value in state.position))
    multiplier = (catalog.material_parameters(body.block)[1]
                  if body.knowledge is CellKnowledge.BLOCK else 1.)
    post_unknown = False
    if multiplier == 1.:
        post = world.cell(post_cell)
        post_unknown = post.knowledge is CellKnowledge.UNKNOWN
        if post.knowledge is CellKnowledge.BLOCK:
            multiplier = catalog.material_parameters(post.block)[1]
    for slip, bindings in responses:
        retention = slip * _AIR_RETENTION if grounded else _AIR_RETENTION
        if post_unknown:
            options = _material_options(bindings, post_cell)
            if len(options) == 1:
                multipliers = ((options[0][1], bindings),)
            else:
                multipliers = tuple(
                    (m, _bind_material(bindings, post_cell, tuple(pair for pair in options if pair[1] == m)))
                    for m in dict.fromkeys(m for _, m in options))
        else:
            multipliers = ((multiplier, bindings),)
        for mult, bound in multipliers:
            velocity = vx * mult * retention, state.velocity_blocks_per_tick[1], vz * mult * retention
            yield (state if velocity == state.velocity_blocks_per_tick else
                   replace(state, velocity_blocks_per_tick=velocity)), bound


def _neutral_material_outcomes(result, world, pre_cell, post_cell, bindings):
    """Neutral geometry is shared even when hidden ground drag varies."""
    return tuple(_material_velocity_outcomes(
        result, world, post_cell, _bound_slips(bindings, pre_cell), grounded=True))


def _ground_material_step(state, tick_input, world, calculate, bindings: _MaterialBindings):
    """Simulate each compatible input friction once, carrying per-cell material choices."""
    samples = {}
    catalog = default_block_motion_catalog()
    ordinary = catalog.air_parameters
    material_cells = set()
    all_bound = True

    def simulate(slip=None):
        samples.clear()

        def hidden_sample(position):
            nonlocal all_bound
            material_cells.add(position)
            options = _material_options(bindings, position)
            all_bound &= len(options) == 1
            if slip is not None and position == samples["pre_velocity_affecting_pos"]:
                friction, multiplier = next(pair for pair in options if pair[0] == slip)
            else:
                friction, multiplier = options[0]
            return friction, multiplier, 1.

        return calculate(state, tick_input, world, JAVA_1_21_RULESET,
                         sample_positions=samples, hidden_ground_material=hidden_sample)

    first = simulate()
    if first.next_state is None:
        return first, (), ()
    if all_bound:
        return first, ((first.next_state, bindings),), tuple(sorted(material_cells))

    pre_cell = samples["pre_velocity_affecting_pos"]
    post_cell = samples["post_velocity_affecting_pos"]
    pre_unknown = state.on_ground and pre_cell in material_cells
    if not pre_unknown:
        pre = world.cell(pre_cell)
        slip = catalog.material_parameters(pre.block)[0] if (
            state.on_ground and pre.knowledge is CellKnowledge.BLOCK) else ordinary[0]
        outcomes = tuple(_material_velocity_outcomes(
            first, world, post_cell, ((slip, bindings),), grounded=state.on_ground))
        return first, outcomes, tuple(sorted(material_cells))
    if tick_input.forward == tick_input.strafe == 0.:
        outcomes = _neutral_material_outcomes(first, world, pre_cell, post_cell, bindings)
        return first, outcomes, tuple(sorted(material_cells))

    outcomes = {}
    dependencies = set(first.dependencies)
    for index, (slip, bound) in enumerate(_bound_slips(bindings, pre_cell)):
        checked = first if index == 0 else simulate(slip)
        if checked.next_state is None:
            return checked, (), ()
        dependencies.update(checked.dependencies)
        outcomes.update(dict.fromkeys(_material_velocity_outcomes(
            checked, world, samples["post_velocity_affecting_pos"], ((slip, bound),), grounded=True)))
    return (replace(first, dependencies=tuple(sorted(dependencies))), tuple(outcomes),
            tuple(sorted(material_cells)))


def _overlaps_floor_column(body: Aabb, position: BlockPos) -> bool:
    x, _, z = position
    return (body.min_x < x + 1. - 1.e-9 and body.max_x > x + 1.e-9
            and body.min_z < z + 1. - 1.e-9 and body.max_z > z + 1.e-9)


def _homogeneous_snow_sweep(state, result, height_choices) -> frozenset[BlockPos]:
    if result.next_state is None or not result.segments:
        return frozenset()
    segment = result.segments[0]
    dx, dy, dz = segment.requested_delta
    if dy >= 0.:
        return frozenset()
    y = math.floor(state.position[1] - 1.e-9)
    body = state.body_box
    columns = frozenset((x, y, z)
        for x in range(math.floor(body.min_x + min(0., dx) + 1.e-9),
                       math.floor(body.max_x + max(0., dx) - 1.e-9) + 1)
        for z in range(math.floor(body.min_z + min(0., dz) + 1.e-9),
                       math.floor(body.max_z + max(0., dz) - 1.e-9) + 1))
    return columns if columns <= height_choices else frozenset()


def _thin_snow_active_steps(
    state, tick_input, world_for, height_choices, calculate, bindings, *, final_tick,
):
    """Branch only on one-layer foundations read by an actual movement calculation."""
    body = state.body_box
    below_nominal = frozenset(
        position for position in height_choices
        if body.min_y < position[1] + 1. - _MATERIAL_REPLAY_TOLERANCE < body.max_y
        and _overlaps_floor_column(body, position)
    )
    forced_lower = frozenset(position for position in below_nominal
                             if body.min_y < position[1] + .9375 - _MATERIAL_REPLAY_TOLERANCE)
    start = forced_lower, below_nominal - forced_lower
    pending = [start]
    seen = {start}
    while pending:
        lowered, midlevel = pending.pop()
        physics_world = world_for(lowered, midlevel)
        calculated = _ground_material_step(state, tick_input, physics_world, calculate, bindings)
        yield *calculated, physics_world
        result = calculated[0]
        snow_sweep = (_homogeneous_snow_sweep(state, result, height_choices)
                      if final_tick and not calculated[2] else frozenset())
        initial_contact = frozenset(p for p in snow_sweep if _overlaps_floor_column(body, p))
        groups = []
        if initial_contact:
            # Vanilla resolves Y first. The highest floor under the starting
            # footprint determines that clip. Other floors in that footprint
            # are at or below the resolved Y and sample the same coefficients.
            groups.append(initial_contact)
        clip_y = (result.next_state.position[1] if snow_sweep
                  and result.segments[0].kind == "axis_collision_resolution" else None)
        for position in result.dependencies:
            if position not in height_choices or position in lowered:
                continue
            if position in initial_contact:
                continue
            top = position[1] + (.9375 if position in midlevel else 1.)
            if (position in snow_sweep and clip_y is not None and top <= clip_y + 1.e-9):
                continue
            groups.append(frozenset({position}))
        for group in groups:
            choices = ((lowered | group, midlevel - group),)
            if group.isdisjoint(lowered) and not group <= midlevel:
                choices += ((lowered, midlevel | group),)
            for choice in choices:
                if choice not in seen:
                    seen.add(choice)
                    pending.append(choice)


def _split_release_bounds_allow(states, columns, minimum, maximum, allows_bounds):
    """Check the corridor at each known tread and its reachable airborne heights."""
    split_columns = []
    for x, z, height, _ in columns:
        lo_x, hi_x = max(minimum[0], x), min(maximum[0], x + 1)
        lo_z, hi_z = max(minimum[2], z), min(maximum[2], z + 1)
        if lo_x > hi_x or lo_z > hi_z:
            continue
        if any(x <= s.position[0] < x + 1 and z <= s.position[2] < z + 1
               and s.position[1] < height - 1.e-9 for s in states):
            return False
        if not allows_bounds((lo_x, height, lo_z), (hi_x, maximum[1], hi_z)):
            if not allows_bounds((lo_x, height, lo_z), (hi_x, height, hi_z)):
                return False
            split_columns.append((lo_x, hi_x, lo_z, hi_z, height))
    if not split_columns:
        return True

    half = states[0].body_width / 2.
    gravity = states[0].gravity_attribute
    resting_velocity = -gravity * _VERTICAL_RETENTION
    if resting_velocity > -.003 - 1.e-9:
        return False
    # After the last high contact, the body's center can move one tick past
    # the supporting footprint before Y collision reports it airborne.
    fall, vy = 0., resting_velocity
    for ticks in range(1, 7):
        fall -= vy
        if fall >= maximum[1] - minimum[1]:
            break
        vy = (vy - gravity) * _VERTICAL_RETENTION
    else:
        return False
    if any(state.velocity_blocks_per_tick[1] > resting_velocity + 1.e-9 for state in states):
        return False
    scale = (1. - _AIR_RETENTION ** (ticks + 1)) / (1. - _AIR_RETENTION)
    x_speeds, z_speeds = zip(*(s.velocity_blocks_per_tick[::2] for s in states))
    dx_low, dx_high = min(0., *x_speeds) * scale, max(0., *x_speeds) * scale
    dz_low, dz_high = min(0., *z_speeds) * scale, max(0., *z_speeds) * scale
    # Higher feet can come from contact on a known higher tread or from
    # an already high active outcome. Neutral motion only loses XZ speed.
    higher_bands = [
        (x - half + dx_low, x + 1 + half + dx_high,
         z - half + dz_low, z + 1 + half + dz_high, height)
        for x, z, height, _ in columns
    ]
    higher_bands.extend((x + dx_low, x + dx_high, z + dz_low, z + dz_high, height)
                        for x, height, z in (s.position for s in states))
    for lo_x, hi_x, lo_z, hi_z, height in split_columns:
        for left, right, near, far, upper in higher_bands:
            if upper <= height:
                continue
            x0, x1, z0, z1 = max(lo_x, left), min(hi_x, right), max(lo_z, near), min(hi_z, far)
            if x0 <= x1 and z0 <= z1 and not allows_bounds((x0, height, z0), (x1, upper, z1)):
                return False
    return True


def _material_release_bounds(
    states, world, profile, dependencies, material_cells, allows_bounds, *,
    retention=0.91 * 0.989, split_support_height=False,
):
    """Cover neutral drift over a rectangle of fully supported ground columns."""
    # Horizontal input is zero during the tail. A collision can only reduce
    # one component; the per-axis deadband only shortens the geometric sum.
    minimum = [min(state.position[i] for state in states) for i in range(3)]
    maximum = [max(state.position[i] for state in states) for i in range(3)]
    for axis in (0, 2):
        for state in states:
            speed = state.velocity_blocks_per_tick[axis]
            ticks = (0 if abs(speed) < .003
                     else math.floor(math.log(.003 / abs(speed)) / math.log(retention)) + 1)
            drift = speed * (1. - retention ** ticks) / (1. - retention)
            endpoint = state.position[axis] + drift
            minimum[axis] = min(minimum[axis], endpoint)
            maximum[axis] = max(maximum[axis], endpoint)
    state = states[0]
    catalog = default_block_motion_catalog()
    allows_support = (profile.allows_support if profile is not None
                      else lambda shape: catalog.allows_support(shape, ORDINARY_GROUND_MODEL_ID))
    allows_occupancy = (profile.allows_occupancy if profile is not None
                        else lambda shape: catalog.allows_occupancy(shape, ORDINARY_GROUND_MODEL_ID))
    half = state.body_width / 2.
    step_height = state.step_height_blocks
    heights = []
    columns = []
    for x in range(math.floor(minimum[0] - half + 1.e-9),
                   math.floor(maximum[0] + half - 1.e-9) + 1):
        for z in range(math.floor(minimum[2] - half + 1.e-9),
                       math.floor(maximum[2] + half - 1.e-9) + 1):
            selected = None
            low = minimum[1] - step_height
            high = maximum[1] + step_height
            for y in range(math.floor(high), math.floor(low) - 2, -1):
                position = (x, y, z)
                fact = world.cell(position)
                dependencies.add(position)
                if fact.knowledge is not CellKnowledge.BLOCK or not allows_support(fact.block):
                    continue
                for box in world.collision_boxes(position):
                    if (low - 1.e-9 <= box.max_y <= high + 1.e-9
                            and box.min_x <= x and box.max_x >= x + 1
                            and box.min_z <= z and box.max_z >= z + 1):
                        selected = (box.max_y, position)
                        break
                if selected is not None:
                    break
            if selected is None:
                return None
            height, support = selected
            heights.append(height)
            columns.append((x, z, height, support))
    if max(heights) - min(heights) > step_height + 1.e-9:
        return None
    level = all(appears_on_ground.on_ground and
                abs(appears_on_ground.position[1] - heights[0]) <= 1.e-9
                for appears_on_ground in states) and all(
                abs(height - heights[0]) <= 1.e-9 for height in heights)
    if not level and retention < .91:
        return _material_release_bounds(states, world, profile, dependencies,
                                        material_cells, allows_bounds, retention=.91,
                                        split_support_height=split_support_height)
    minimum[1] = min(minimum[1], min(heights))
    maximum[1] = max(maximum[1], max(heights))
    if split_support_height and max(s.position[1] + s.fall_distance_blocks for s in states) - minimum[1] > .65 + 1.e-9:
        return None
    if not allows_bounds(tuple(minimum), tuple(maximum)):
        if not split_support_height or maximum[1] - minimum[1] >= state.body_height:
            return None
        if not _split_release_bounds_allow(states, columns, minimum, maximum, allows_bounds):
            return None
    for x, z, height, support in columns:
        column = Aabb(x, height, z, x + 1, maximum[1] + state.body_height, z + 1)
        clear = sweep(column, (0., 0., 0.), world._world, query_cache=world._query_cache)
        dependencies.update(clear.dependencies)
        if clear.status is not QueryStatus.FEASIBLE:
            return None
        if any(fact.knowledge is CellKnowledge.BLOCK and not allows_occupancy(fact.block)
               for occupied in occupied_cells_for_sweep(column, (0., 0., 0.))
               for fact in (world.cell(occupied),)):
            return None
        # The actual landing callback must be known even when the lower
        # coefficient sample can safely vary. The covered slab is itself known.
        landing = (x, math.floor(height - .200000003), z)
        dependencies.add(landing)
        fact = world.cell(landing)
        if (fact.knowledge is CellKnowledge.UNKNOWN
                or (fact.knowledge is CellKnowledge.BLOCK
                    and not allows_occupancy(fact.block))):
            return None
        for sample_y in range(math.floor(minimum[1] - .500001),
                              math.floor(maximum[1] - .500001) + 1):
            sample = (x, sample_y, z)
            dependencies.add(sample)
            if world.cell(sample).knowledge is CellKnowledge.UNKNOWN:
                material_cells.add(sample)
    max_speed = max(abs(state.velocity_blocks_per_tick[i]) for i in (0, 2) for state in states)
    # Two extra reads allow a released lease's already stopped observation to
    # be reconciled without extending authority to act.
    ticks = 1 if max_speed < .003 else math.ceil(math.log(.003 / max_speed) / math.log(retention)) + 1
    return _GroundReleaseBounds(tuple(minimum), tuple(maximum), states,
                                state.movement_tick_id + ticks + 2, level)


def _thin_snow_release_bounds(states, upper_world, lower_world, profile,
                              dependencies, material_cells, allows_bounds):
    # A mixed foundation can create a brief airborne interval across the 1/8
    # step. Use the higher retention for the entire possible neutral sweep.
    upper = _material_release_bounds(states, upper_world, profile, dependencies,
                                     material_cells, allows_bounds, retention=.91)
    if upper is None:
        return None
    lower = _material_release_bounds(states, lower_world, profile, dependencies,
                                     material_cells, allows_bounds, retention=.91)
    if lower is None:
        return None
    minimum = tuple(min(lo, hi) for lo, hi in zip(lower.minimum, upper.minimum))
    maximum = tuple(max(lo, hi) for lo, hi in zip(lower.maximum, upper.maximum))
    if (maximum[1] - minimum[1] > states[0].step_height_blocks + 1.e-9
            or not allows_bounds(minimum, maximum)):
        return None
    return replace(upper, minimum=minimum, maximum=maximum,
                   level=upper.level and lower.level and minimum[1] == maximum[1])


def verify_ground_material_window(
    state: PhysicsState, command: MovementV1, world: PhysicsWorldView, *,
    control_ticks: int, profile: GroundMotionProfile | None,
    allows_transition: Callable[[PhysicsState, PhysicsState], bool],
    allows_bounds: Callable[[tuple[float, float, float], tuple[float, float, float]], bool],
    thin_snow_foundations: tuple[ThinSnowFoundation, ...] = (),
    subblock_validation=None,
    tail_ticks: int = 30,
    spend_release_step: Callable[[], bool] | None = None,
    on_time_proof: GroundMaterialProof | None = None,
    prior_state: PhysicsState | None = None,
    prior_movements: tuple[MovementV1, ...] = (),
) -> VerifiedGroundRouteCandidate:
    """Prove the leased input and the full coast after every release point."""
    dependencies: set[BlockPos] = set()
    material_cells: set[BlockPos] = set()
    trajectory = [state]
    steps = 0
    delayed_step_limit = 96
    delayed_release_steps = 24

    def finish(status, reason, missing=(), proof=None):
        return VerifiedGroundRouteCandidate(status, tuple(trajectory),
            trajectory[-1] if len(trajectory) > 1 else None, 1.,
            tuple(sorted(dependencies)), tuple(missing), steps, reason, proof)

    if (not 1 <= control_ticks <= 2 or state.pose != "standing"
            or command.jump or command.sneak or state.sneaking):
        return finish(QueryStatus.UNSUPPORTED, "hidden_material_requires_ordinary_ground_input")
    foundations = tuple(source for source in thin_snow_foundations
                        if thin_snow_foundation(world._world, source.floor_cell) == source)
    height_choices = frozenset(source.floor_cell for source in foundations if source.layers == 1)
    snow_worlds = {}

    def world_for(lowered, midlevel=frozenset()):
        choice = lowered, midlevel
        if choice not in snow_worlds:
            projected = thin_snow_ground_view(
                world._world, foundations, lowered=lowered, midlevel=midlevel)
            snow_worlds[choice] = PhysicsWorldView(
                projected, world.ruleset, query_cache=WorldQueryCache(projected))
        return snow_worlds[choice]

    if foundations:
        lowest = world_for(height_choices)
        initial = state if prior_state is None else prior_state
        clear = sweep(initial.body_box, (0., 0., 0.), lowest._world, query_cache=lowest._query_cache)
        dependencies.update(clear.dependencies)
        if clear.status is not QueryStatus.FEASIBLE:
            return finish(clear.status, "thin_snow_start_clearance_unproven", clear.missing_cells)

    class ReleaseBudgetExceeded(Exception):
        pass

    def advance(states, movement, *, final_tick, step_limit=None):
        def calculate(*args, **kwargs):
            nonlocal steps, delayed_step_limit, delayed_release_steps
            if on_time_proof is not None:
                if step_limit is None:
                    if delayed_step_limit == 0:
                        raise ReleaseBudgetExceeded
                    delayed_step_limit -= 1
                else:
                    if delayed_release_steps == 0:
                        raise ReleaseBudgetExceeded
                    delayed_release_steps -= 1
            if step_limit is not None and (steps >= step_limit or (
                    spend_release_step is not None and not spend_release_step())):
                raise ReleaseBudgetExceeded
            steps += 1
            return physics_step(*args, **kwargs)

        next_states = {}
        for previous, bindings in states:
            projected = project_movement_command(previous, movement)
            if projected.status is not ProjectionStatus.READY:
                return (), finish(QueryStatus.UNSUPPORTED, "command_projection_failed")
            if height_choices:
                calculated = _thin_snow_active_steps(
                    previous, projected.tick_input, world_for, height_choices, calculate, bindings,
                    final_tick=final_tick,
                )
            else:
                active_world = world_for(frozenset()) if foundations else world
                calculated = ((*_ground_material_step(
                    previous, projected.tick_input, active_world, calculate, bindings), active_world),)
            for result, outcomes, hidden, physics_world in calculated:
                dependencies.update(result.dependencies)
                material_cells.update(hidden)
                if not outcomes:
                    status = (QueryStatus.NEEDS_INFORMATION if result.status is CalculationStatus.NEEDS_WORLD
                              else QueryStatus.UNSUPPORTED)
                    return (), finish(status, "hidden_material_step_rejected", result.missing_cells)
                for outcome, bound in outcomes:
                    if subblock_validation is not None:
                        status, missing, observed = subblock_validation(
                            previous, outcome, physics_world, movement)
                        dependencies.update(observed)
                        if status is not QueryStatus.FEASIBLE:
                            return (), finish(status, "hidden_material_transition_rejected", missing)
                    elif not allows_transition(previous, outcome):
                        return (), finish(QueryStatus.BLOCKED, "hidden_material_left_verified_corridor")
                    next_states.setdefault((outcome, bound), None)
        return tuple(next_states), None

    def rectangle_release(states):
        if height_choices:
            return _thin_snow_release_bounds(states, world_for(frozenset()), world_for(height_choices),
                profile, dependencies, material_cells, allows_bounds)
        return _material_release_bounds(states, world_for(frozenset()) if foundations else world,
            profile, dependencies, material_cells, allows_bounds,
            split_support_height=subblock_validation is not None)

    def exact_release(states, body_states):
        samples = []
        current = states
        current_bodies = body_states
        suffix = None
        step_limit = steps + 128
        neutral = MovementV1()
        highest_speed = max(abs(s.velocity_blocks_per_tick[i]) for s in body_states for i in (0, 2))
        # Air retention is the upper bound for this ruleset's neutral horizontal
        # speed. Continue through its deadband even on a hidden high-friction variant.
        horizon = max(tail_ticks, 2 + math.ceil(math.log(max(.003, highest_speed) / .003)
                                               / -math.log(.91)))

        def stopped(sample):
            return sample.on_ground and math.hypot(sample.velocity_blocks_per_tick[0],
                                                   sample.velocity_blocks_per_tick[2]) <= 1.e-9

        for _ in range(horizon):
            if all(stopped(s) for s in current_bodies):
                break
            try:
                current, failure = advance(current, neutral, final_tick=False, step_limit=step_limit)
            except ReleaseBudgetExceeded:
                return None, finish(QueryStatus.BLOCKED, "hidden_material_release_step_budget")
            if failure is not None:
                return None, failure
            current_bodies = _physics_states(current)
            samples.append(current_bodies)
            if all(stopped(s) for s in current_bodies):
                break
            suffix = rectangle_release(current_bodies)
            if suffix is not None:
                break
        if suffix is None and not all(stopped(s) for s in current_bodies):
            return None, finish(QueryStatus.BLOCKED, "hidden_material_release_unsettled")
        positions = tuple(s.position for row in (body_states, *samples) for s in row)
        if suffix is not None:
            positions += (suffix.minimum, suffix.maximum)
        minimum = tuple(map(min, zip(*positions)))
        maximum = tuple(map(max, zip(*positions)))
        last_tick = current_bodies[0].movement_tick_id if suffix is None else suffix.last_tick
        return _GroundReleaseBounds(minimum, maximum, body_states, last_tick, False,
                                    tuple(samples), suffix), None

    def prove_release(states, body_states):
        release = rectangle_release(body_states)
        if release is not None:
            return release, None
        if subblock_validation is not None:
            return exact_release(states, body_states)
        return None, finish(QueryStatus.BLOCKED, "hidden_material_release_unproven")

    def prove_command(states):
        observations = []
        releases = []
        for index in range(control_ticks):
            states, failure = advance(states, command, final_tick=index + 1 == control_ticks)
            if failure is not None:
                return (), (), failure
            body_states = _physics_states(states)
            release, failure = prove_release(states, body_states)
            if failure is not None:
                return (), (), failure
            observations.append(body_states)
            releases.append(release)
            if on_time_proof is None:
                trajectory.append(body_states[0])
        return tuple(observations), tuple(releases), None

    branches = []
    if on_time_proof is None:
        observations, releases, failure = prove_command(((state, ()),))
        if failure is not None:
            return failure
    else:
        assert prior_state is not None and prior_movements
        observations, releases = on_time_proof.states, on_time_proof.releases
        same_heading = (prior_state.yaw_radians == state.yaw_radians
                        and prior_state.pitch_radians == state.pitch_radians)
        # A material-free first frame has no bindings to reconstruct.
        reuse_prefix = (control_ticks == 2 and prior_state == state and not on_time_proof.material_cells
                        and all(source in on_time_proof.thin_snow_foundations
                                or source.floor_cell not in on_time_proof.dependencies
                                for source in foundations))
        try:
            for prior in prior_movements:
                if prior == command and reuse_prefix:
                    prior_bodies = observations[0]
                    prefix = tuple((body, ()) for body in prior_bodies)
                else:
                    prefix, failure = advance(((prior_state, ()),), prior, final_tick=False)
                    if failure is not None:
                        return failure
                    prior_bodies = _physics_states(prefix)
                    _, failure = prove_release(prefix, prior_bodies)
                    if failure is not None:
                        return failure
                # Windowed look is applied once, on activation, after t+1.
                activated = prefix if same_heading else tuple(
                    (replace(outcome, yaw_radians=state.yaw_radians, pitch_radians=state.pitch_radians), bound)
                    for outcome, bound in prefix)
                active, tails, failure = prove_command(activated)
                if failure is not None:
                    return failure
                branches.append(DelayedGroundMaterialBranch(
                    prior, prior_state.yaw_radians, prior_bodies, active, tails))
        except ReleaseBudgetExceeded:
            return finish(QueryStatus.BLOCKED, "hidden_material_delayed_step_budget")
    used_foundations = tuple(source for source in foundations if source.floor_cell in dependencies)
    for source in used_foundations:
        dependencies.add(source.snow_cell)
    known_dependencies = tuple(sorted(dependencies - material_cells
                                      - {source.floor_cell for source in used_foundations}))
    facts = tuple((position, fact.knowledge, fact.block) for position in known_dependencies
                  for fact in (world.cell(position),))
    geometry_dependencies = dependencies - material_cells
    if on_time_proof is not None:
        material_cells.update(on_time_proof.material_cells)
        geometry_dependencies.update(on_time_proof.dependencies)
        facts = tuple(sorted(set(facts).union(on_time_proof.facts), key=lambda fact: fact[0]))
        used_foundations = tuple(dict.fromkeys((*on_time_proof.thin_snow_foundations, *used_foundations)))
    proof = GroundMaterialProof(command, state.yaw_radians, state.movement_tick_id,
        state.session, tuple(sorted(material_cells)), tuple(sorted(geometry_dependencies)),
        facts, observations, releases, used_foundations, tuple(branches))
    return finish(QueryStatus.FEASIBLE, "hidden_material_window_verified", proof=proof)



GroundSafetyFailure = Literal[
    "missing_world", "unsupported_physics", "collision",
    "lost_or_insufficient_support", "invalid_start_state",
]


@dataclass(frozen=True, slots=True)
class GroundSafetyEvaluation:
    """Completed means every requested tick met the ground/support contract.

    A rejected tick may still have a calculated state in trajectory. An empty
    trajectory means the starting state was unavailable or mismatched.
    minimum_support is None until a feasible support query was observed.
    details preserves existing calculator/projection reasons for inspection;
    callers must not use these new failure categories to change behavior.
    """
    completed: bool
    failure: GroundSafetyFailure | None
    trajectory: tuple[PhysicsState, ...]
    minimum_support: float | None
    missing_cells: tuple[BlockPos, ...] = ()
    details: tuple[str, ...] = ()
    physics_steps: int = 0

    @property
    def final_state(self) -> PhysicsState | None:
        return self.trajectory[-1] if self.trajectory else None


class RecoveryPhysicsContext:
    """World facts, calculator shapes and support results for one query only."""

    def __init__(self, world: WorldView, *, query_cache: WorldQueryCache | None = None):
        self.world = world
        self.query_cache = WorldQueryCache(world) if query_cache is None else query_cache
        self.physics_world = PhysicsWorldView(world, JAVA_1_21_RULESET,
                                              query_cache=self.query_cache)
        self._support: dict[Aabb, SupportResult] = {}
        self.body_cell_facts: dict[tuple[int, int, int, int, int, int], tuple[frozenset[str], bool]] = {}

    def support(self, body: Aabb) -> SupportResult:
        result = self._support.get(body)
        if result is None:
            result = query_support(body, self.world, query_cache=self.query_cache)
            self._support[body] = result
        return result


def evaluate_ground_rollout(
    frame: NavigationFrame, state: PhysicsState | None,
    command: MovementV1, *, control_ticks: int, tail_ticks: int,
    minimum_support: float, recovery_world: RecoveryPhysicsContext | None = None,
    query_cache: WorldQueryCache | None = None,
    allow_hidden_release: bool = False,
    verified_stationary_material_cells: tuple[BlockPos, ...] = (),
) -> GroundSafetyEvaluation:
    """Replay the existing ground proof, retaining its rejection order."""
    trajectory: list[PhysicsState] = []
    lowest_support = None
    physics_steps = 0

    def finish(failure=None, missing=(), details=()):
        return GroundSafetyEvaluation(failure is None, failure, tuple(trajectory),
                                      lowest_support, tuple(missing), tuple(details), physics_steps)

    if (state is None or state.session != frame.session
            or state.ruleset_id != JAVA_1_21_RULESET.ruleset_id
            or math.dist(state.position, frame.body.position) > .02
            or not state.on_ground):
        return finish("invalid_start_state")
    world = (PhysicsWorldView(frame.world, JAVA_1_21_RULESET, query_cache=query_cache)
             if recovery_world is None
             else recovery_world.physics_world)
    current = state
    trajectory.append(state)
    hidden_release_verified = False
    for index in range(control_ticks + tail_ticks):
        movement = command if index < control_ticks else MovementV1(
            sneak=command.sneak if control_ticks else False,
        )
        projected = project_movement_command(current, movement)
        if projected.status is not ProjectionStatus.READY:
            return finish("unsupported_physics", details=projected.reasons)
        assert projected.tick_input is not None
        physics_steps += 1
        result = physics_step(
            current, projected.tick_input, world, JAVA_1_21_RULESET,
        )
        if verified_stationary_material_cells and result.missing_material_cells:
            result = nominal_ground_material_step(
                current, projected.tick_input, world, result,
                allowed_material_cells=verified_stationary_material_cells,
            )
        elif allow_hidden_release and result.missing_material_cells:
            if not hidden_release_verified:
                release = _material_release_bounds(
                    (current,), world, None, set(), set(), lambda *_: True)
                hidden_release_verified = release is not None and release.level
            if hidden_release_verified:
                result = nominal_ground_material_step(current, projected.tick_input, world, result)
        if result.next_state is None:
            if result.status is CalculationStatus.NEEDS_WORLD:
                return finish("missing_world", result.missing_cells)
            if result.status is CalculationStatus.INVALID_INPUT:
                return finish("invalid_start_state", details=result.invalid_reasons)
            return finish("unsupported_physics", details=result.unsupported_reasons)
        trajectory.append(result.next_state)
        if not result.next_state.on_ground:
            return finish("lost_or_insufficient_support")
        next_state = result.next_state
        delta = tuple(next_state.position[i] - current.position[i]
                      for i in range(3))
        support = (query_support(next_state.body_box, frame.world, query_cache=query_cache)
                   if recovery_world is None
                   else recovery_world.support(next_state.body_box))
        clearance = (sweep(current.body_box, delta, frame.world, query_cache=query_cache)
                     if recovery_world is None
                     else sweep(current.body_box, delta, frame.world,
                                query_cache=recovery_world.query_cache))
        if support.status is QueryStatus.FEASIBLE:
            lowest_support = (support.support_fraction if lowest_support is None
                              else min(lowest_support, support.support_fraction))
        if clearance.status is not QueryStatus.FEASIBLE:
            if clearance.status is QueryStatus.NEEDS_INFORMATION:
                return finish("missing_world", clearance.missing_cells)
            if clearance.status is QueryStatus.UNSUPPORTED:
                return finish("unsupported_physics")
            return finish("collision")
        if support.status is not QueryStatus.FEASIBLE:
            if support.status is QueryStatus.NEEDS_INFORMATION:
                return finish("missing_world", support.missing_cells)
            if support.status is QueryStatus.UNSUPPORTED:
                return finish("unsupported_physics")
            return finish("lost_or_insufficient_support")
        if support.support_fraction < minimum_support:
            return finish("lost_or_insufficient_support")
        if (index >= control_ticks and next_state.position == current.position
                and next_state == replace(current, movement_tick_id=next_state.movement_tick_id)):
            # Neutral input on this fixed world produced the identical complete
            # physics state, apart from its tick number. Induction proves every
            # remaining neutral tick; retain their exact states in the trajectory.
            trajectory.extend(replace(next_state,
                movement_tick_id=next_state.movement_tick_id + offset)
                for offset in range(1, control_ticks + tail_ticks - index))
            return finish()
        current = next_state
    return finish()


def released_ground_tail(frame: NavigationFrame,
                         state: PhysicsState | None, *,
                         recovery_world: RecoveryPhysicsContext | None = None,
                         query_cache: WorldQueryCache | None = None) -> GroundSafetyEvaluation:
    """Can released input keep support for the terminal/ownerless body?"""
    neutral = MovementV1()
    result = evaluate_ground_rollout(frame, state, neutral, control_ticks=0,
                                     tail_ticks=8, minimum_support=.01,
                                     recovery_world=recovery_world, query_cache=query_cache,
                                     allow_hidden_release=True)
    if (result.failure != "missing_world" or state is None or not frame.body.is_on_ground
            or state.pose != "standing" or state.sneaking
            or max(abs(v) for v in state.velocity_blocks_per_tick[::2]) >= .003):
        return result
    position = state.position
    foundations = thin_snow_foundations_along(
        frame.world, position, position, half_width=state.body_width / 2,
    )
    if not foundations:
        return result
    checked = verify_ground_material_window(
        state, neutral, PhysicsWorldView(frame.world, JAVA_1_21_RULESET, query_cache=query_cache),
        control_ticks=1, profile=None, thin_snow_foundations=foundations,
        allows_transition=lambda _, after: after.on_ground and after.position == position
        and not after.horizontal_collision,
        allows_bounds=lambda lo, hi: all(lo[i] == position[i] == hi[i] for i in (0, 2)),
    )
    if checked.material_proof is None:
        return result
    low = frozenset(source.floor_cell for source in foundations if source.layers == 1
                    and abs(position[1] - source.minimum_feet_y) < 1.e-9)
    mid = frozenset(source.floor_cell for source in foundations if source.layers == 1
                    and abs(position[1] - (source.nominal_floor_y - .0625)) < 1.e-9)
    projected = thin_snow_ground_view(frame.world, foundations, lowered=low, midlevel=mid)
    return evaluate_ground_rollout(replace(frame, world=projected), state, neutral,
                                   control_ticks=0, tail_ticks=8, minimum_support=.01,
                                   allow_hidden_release=True,
                                   verified_stationary_material_cells=checked.material_proof.material_cells)


def ground_entry_rest_tail(frame: NavigationFrame,
                           state: PhysicsState | None) -> GroundSafetyEvaluation:
    """Prove the neutral tail after the caller checks old-entry height/speed."""
    return evaluate_ground_rollout(frame, state, MovementV1(),
                                   control_ticks=0, tail_ticks=8, minimum_support=.01)


def neutral_ground_next_tick(frame: NavigationFrame,
                             state: PhysicsState | None) -> GroundSafetyEvaluation:
    """Will the next neutral tick retain enough ground support?"""
    return evaluate_ground_rollout(frame, state, MovementV1(),
                                   control_ticks=1, tail_ticks=0, minimum_support=1.0e-4)


def sneak_ground_settling(frame: NavigationFrame,
                          state: PhysicsState | None) -> GroundSafetyEvaluation:
    """Can one pure sneak tick and its tail retain support?"""
    return evaluate_ground_rollout(frame, state, MovementV1(sneak=True),
                                   control_ticks=1, tail_ticks=8, minimum_support=1.0e-4)


def prewarm_ground_tick(frame: NavigationFrame, state: PhysicsState | None,
                        movement: MovementV1) -> GroundSafetyEvaluation:
    """Can the current prewarm-prefix tick continue?"""
    return evaluate_ground_rollout(frame, state, movement,
                                   control_ticks=1, tail_ticks=0, minimum_support=1.0e-4)


def probe_release_tail(frame: NavigationFrame,
                        state: PhysicsState | None) -> GroundSafetyEvaluation:
    """Does the stopped probe retain broad support throughout release?"""
    return evaluate_ground_rollout(frame, state, MovementV1(),
                                   control_ticks=0, tail_ticks=8, minimum_support=.80)


def probe_stopping_tick(frame: NavigationFrame, state: PhysicsState | None,
                         movement: MovementV1) -> GroundSafetyEvaluation:
    """Prove a probe stopping candidate and its short released tail."""
    return evaluate_ground_rollout(frame, state, movement,
                                   control_ticks=1, tail_ticks=4, minimum_support=.01)


def recovery_ground_tick(frame: NavigationFrame, state: PhysicsState | None,
                          movement: MovementV1) -> GroundSafetyEvaluation:
    """Prove one recovery/return tick and its released sneak tail."""
    return evaluate_ground_rollout(frame, state, movement,
                                   control_ticks=1, tail_ticks=8, minimum_support=1.0e-4)


@dataclass(frozen=True, slots=True)
class BodyReleaseEvaluation:
    can_release: bool
    reason: str
    rollout: GroundSafetyEvaluation | None = None


def evaluate_body_release(
    frame: NavigationFrame, ledger: InputApplicationLedger | None,
    anchor: StateAnchor | None, *, input_floor: int,
    query_cache: WorldQueryCache | None = None,
) -> BodyReleaseEvaluation:
    """Shared evidence, input responsibility, current speed and neutral tail."""
    if (ledger is None or anchor is None
            or anchor.session != frame.session
            or anchor.observation_sequence_id != frame.body.sequence_id):
        return BodyReleaseEvaluation(False, "current_body_or_input_evidence_missing")
    if assess_input_responsibility(
        ledger, anchor, previous_sequence_floor=input_floor,
    ).disposition not in {
        InputResponsibilityDisposition.CLEAR,
        InputResponsibilityDisposition.TRANSFERABLE_FROM_CURRENT_ANCHOR,
    }:
        return BodyReleaseEvaluation(False, "input_responsibility_unresolved")
    return evaluate_body_release_state(frame, anchor.physics_state, query_cache=query_cache)


def evaluate_body_release_state(
    frame: NavigationFrame, state: PhysicsState | None, *,
    recovery_world: RecoveryPhysicsContext | None = None,
    query_cache: WorldQueryCache | None = None,
) -> BodyReleaseEvaluation:
    """The physical release conditions, independent of live input evidence."""
    if math.hypot(
        frame.body.velocity_blocks_per_second[0],
        frame.body.velocity_blocks_per_second[2],
    ) > .10:
        return BodyReleaseEvaluation(False, "current_body_still_moving")
    rollout = released_ground_tail(
        frame, state, recovery_world=recovery_world, query_cache=query_cache,
    )
    if not rollout.completed:
        return BodyReleaseEvaluation(False, "released_input_tail_unproven", rollout)
    predicted = rollout.final_state
    assert predicted is not None
    if math.hypot(
        predicted.velocity_blocks_per_tick[0],
        predicted.velocity_blocks_per_tick[2],
    ) * 20.0 > .10:
        return BodyReleaseEvaluation(False, "released_input_tail_still_moving", rollout)
    return BodyReleaseEvaluation(True, "supported_released_input_tail_verified", rollout)


@dataclass(frozen=True, slots=True)
class RecoveryProgramTick:
    movement: MovementV1
    yaw_radians: float


@dataclass(frozen=True, slots=True)
class RecoveryProgramEvaluation:
    completed: bool
    failure: str | None
    reason: str
    trajectory: tuple[PhysicsState, ...]
    program: tuple[RecoveryProgramTick, ...]
    phase_ticks: tuple[int, int, int]
    missing_cells: tuple[BlockPos, ...] = ()
    release: BodyReleaseEvaluation | None = None
    pruned: bool = False

    @property
    def final_state(self) -> PhysicsState:
        return self.trajectory[-1]


def _recovery_frame(state: PhysicsState, world: WorldView) -> NavigationFrame:
    """Project a predicted body solely for the existing physical release query."""
    stamp = ObservationStamp(state.session, state.movement_tick_id,
                             state.movement_tick_id, "recovery_projection", 0)
    body = BodyState(
        state.session, state.movement_tick_id, stamp, state.position,
        tuple(v * 20 for v in state.velocity_blocks_per_tick),
        state.yaw_radians, state.pitch_radians, state.pose, state.body_box,
        state.on_ground, state.horizontal_collision, state.vertical_collision,
        is_sprinting=state.sprinting, is_sneaking=state.sneaking,
    )
    return NavigationFrame(state.session, body, world, "recovery_projection")


def evaluate_recovery_program(
    state: PhysicsState, world: WorldView, candidate: RecoveryCandidate,
    *, recovery_world: RecoveryPhysicsContext | None = None,
    observer: Callable[[PhysicsState], bool] | None = None,
    before_release: Callable[[PhysicsState], bool] | None = None,
) -> RecoveryProgramEvaluation:
    """Hold through landing, sneak to rest, release sneak and prove handoff.

    Ground-only candidates play one tick before the braking phase. Air
    candidates always play at least one tick, including grounded impulses.
    The eight neutral proof ticks are retained separately in release.rollout;
    trajectory contains exactly the starting body and the playable program.
    """
    current = state
    trajectory = [state]
    program = []
    phase_ticks = [0, 0, 0]
    failure = None
    reason = "completed"
    missing = ()
    release = None
    pruned = False
    physics_world = (PhysicsWorldView(world, JAVA_1_21_RULESET) if recovery_world is None
                     else recovery_world.physics_world)

    def finish(completed=False):
        return RecoveryProgramEvaluation(
            completed, failure, reason, tuple(trajectory), tuple(program),
            tuple(phase_ticks), tuple(missing), release, pruned,
        )

    def advance(movement, yaw, phase):
        nonlocal current, failure, reason, missing, pruned
        projection = project_movement_command(current, movement,
                                              movement_yaw_radians=yaw)
        if projection.status is not ProjectionStatus.READY:
            failure, reason = "unsupported_physics", "command_projection_failed"
            return False
        calculated = physics_step(current, projection.tick_input, physics_world,
                                  JAVA_1_21_RULESET)
        if calculated.next_state is None:
            missing = calculated.missing_cells
            if calculated.status is CalculationStatus.NEEDS_WORLD:
                failure, reason = "missing_world", "missing_world"
            elif calculated.status is CalculationStatus.INVALID_INPUT:
                failure, reason = "invalid_start_state", "calculator_invalid_input"
            else:
                failure, reason = "unsupported_physics", "calculator_rejected"
            return False
        current = calculated.next_state
        trajectory.append(current)
        program.append(RecoveryProgramTick(movement, yaw))
        phase_ticks[phase] += 1
        if observer is not None and not observer(current):
            pruned, reason = True, "dominated_prefix"
            return False
        return True

    if state.session != world.session or state.ruleset_id != JAVA_1_21_RULESET.ruleset_id:
        failure, reason = "invalid_start_state", "state_world_or_ruleset_mismatch"
        return finish()
    if not BODY_STATE_DECLARATIONS[classify_body_state(state)].physics_supported:
        failure, reason = "unsupported_physics", "unsupported_body_state"
        return finish()
    if observer is not None and not observer(state):
        pruned, reason = True, "dominated_prefix"
        return finish()
    yaw = state.yaw_radians if candidate.yaw_radians is None else candidate.yaw_radians
    for _ in range(60 if candidate.until_landing else 1):
        if not advance(candidate.movement, yaw, 0):
            return finish()
        if current.on_ground:
            break
    if candidate.until_landing and not current.on_ground:
        failure, reason = "horizon", "landing_horizon"
        return finish()

    for _ in range(40):
        if (current.on_ground and math.hypot(current.velocity_blocks_per_tick[0],
                                             current.velocity_blocks_per_tick[2]) < .002):
            break
        if not advance(MovementV1(sneak=True), yaw, 1):
            return finish()
    if (not current.on_ground or math.hypot(current.velocity_blocks_per_tick[0],
                                           current.velocity_blocks_per_tick[2]) >= .002):
        failure, reason = "horizon", "braking_horizon"
        return finish()

    for _ in range(5):
        if current.pose == "standing" and not current.sneaking:
            break
        if not advance(MovementV1(), yaw, 2):
            return finish()
    if current.pose != "standing" or current.sneaking:
        failure, reason = "pose", "standing_horizon"
        return finish()
    if before_release is not None and not before_release(current):
        pruned, reason = True, "dominated_before_release"
        return finish()
    release = (evaluate_body_release_state(_recovery_frame(current, world), current)
               if recovery_world is None else evaluate_body_release_state(
                   _recovery_frame(current, world), current, recovery_world=recovery_world))
    if not release.can_release:
        failure, reason = "release", release.reason
        return finish()
    return finish(True)


def verified_ground_recovery_movement(
    frame: NavigationFrame,
    state: PhysicsState | None,
) -> MovementV1 | None:
    """Choose one proved tick that increases support before releasing input."""
    current_support = query_support(frame.body.body_box, frame.world)
    if current_support.status is not QueryStatus.FEASIBLE:
        return None
    best_movement = None
    best_support = current_support.support_fraction
    for candidate in BODY_STATE_DECLARATIONS[BodyStateKind.GROUND].recovery_candidates:
        if candidate.group != "ground_sneak":
            continue
        movement = candidate.movement
        evaluation = recovery_ground_tick(frame, state, movement)
        if not evaluation.completed:
            continue
        predicted = evaluation.final_state
        assert predicted is not None
        support = query_support(predicted.body_box, frame.world)
        if (support.status is QueryStatus.FEASIBLE
                and support.support_fraction > best_support + 1.0e-6):
            best_movement = movement
            best_support = support.support_fraction
    return best_movement


def verified_ground_target_movement(
    frame: NavigationFrame,
    state: PhysicsState | None,
    target_position: tuple[float, float, float],
) -> MovementV1 | None:
    """Choose one safe sneak tick whose released tail approaches a target."""
    if (type(target_position) is not tuple or len(target_position) != 3
            or any(type(value) not in (int, float)
                   or not math.isfinite(float(value))
                   for value in target_position)):
        return None
    current_distance = math.hypot(
        frame.body.position[0] - target_position[0],
        frame.body.position[2] - target_position[2],
    )
    best_movement = None
    best_distance = current_distance
    for candidate in BODY_STATE_DECLARATIONS[BodyStateKind.GROUND].recovery_candidates:
        if candidate.group != "ground_sneak":
            continue
        movement = candidate.movement
        evaluation = recovery_ground_tick(frame, state, movement)
        if not evaluation.completed:
            continue
        predicted = evaluation.final_state
        assert predicted is not None
        distance = math.hypot(
            predicted.position[0] - target_position[0],
            predicted.position[2] - target_position[2],
        )
        if distance + 1.0e-6 < best_distance:
            best_movement = movement
            best_distance = distance
    return best_movement
