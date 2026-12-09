"""B10-B bounded command search for the first one-cell gap capability."""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from enum import StrEnum
import json
import math
from pathlib import Path

from mc2p.contracts.action_v1 import MovementV1
from mc2p.contracts.common import (
    ContractViolation, require_identifier, require_nonnegative_int,
)
from mc2p.motion_nav.online_motion import (
    CandidateExecutionWindow, ProjectionStatus, StateAnchor,
    project_movement_command,
)
from mc2p.motion_nav.motion_chain import (
    FallbackCandidate, FallbackTailProof, PreloadedMotionTail,
    _optional_pickle_state, _restore_optional_pickle_state,
    fallback_terminal_body_ready, preserve_current_neutral_fallback,
    validate_fallback_candidates,
)
from mc2p.motion_nav.motion_risk import (
    TaskDamageBudget, conservative_plain_fall_damage_points,
)
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import (
    CalculationStatus, JAVA_1_21_RULESET, PhysicsState, TickInput, food_allows_sprint,
)
from mc2p.motion_nav.world_model import BlockPos
from mc2p.motion_nav.segment_entry import MotionContinuationRequirement, TURN_SUCCESSOR_ENTRY


SOLVER_ID = "r4-moving-one-cell-gap-command-search-v1"
_PROJECTION_ID = "mc2p.input-projection.v1"
_CARDINAL_DIRECTIONS = frozenset({(0, 1), (1, 0), (0, -1), (-1, 0)})
_MAX_PREPARED_ENTRY_PREFIX_TICKS = 5
# D139 modeled courses: 3 improves continuity; the fourth replay costs more
# than its extra delivery margin saves. JumpUp and ControlledDrop share it.
SAFE_ACTION_START_TICKS = 3
_STABLE_SPEED_LIMIT_PER_TICK = 0.01
HEADING_TOLERANCE_RADIANS = math.radians(1.0)


def _memoized_step():
    """Share complete step results only within one solve or revalidation.

    State, input and ruleset use their complete immutable dataclass keys.
    PhysicsWorldView uses object identity, so distinct snapshots stay distinct.
    Recovery deadlines, accumulated damage and proof assembly remain local to
    each boundary; none of those decisions is cached here.
    """
    results = {}

    def calculate(state, tick_input, world, ruleset):
        key = (state, tick_input, world, ruleset)
        result = results.get(key)
        if result is None:
            result = step(state, tick_input, world, ruleset)
            results[key] = result
        return result

    def read_cells():
        return tuple(sorted({p for result in results.values() for p in result.dependencies}))

    return calculate, read_cells


def _registered_solve_kind(kind) -> bool:
    from mc2p.motion_nav.actions.registry import solving_action_spec
    return type(kind) is str and solving_action_spec(kind) is not None


def _allows_extended_start_window(kind: str) -> bool:
    return maximum_start_ticks(kind) > 2


def minimum_prewarm_prefix_ticks(kind: str) -> int:
    from mc2p.motion_nav.actions.registry import solving_action_spec
    return solving_action_spec(kind).minimum_prewarm_prefix_ticks


def entry_state_can_settle(kind: str) -> bool:
    """D138 T8: kinds whose transient entry speed/yaw may settle on the ground."""
    from mc2p.motion_nav.actions.registry import solving_action_spec
    spec = solving_action_spec(kind)
    return spec is not None and spec.can_settle_on_ground_before_start


def widest_start_window_ticks() -> int:
    """The widest proved start window of any kind; per-kind limits stay below."""
    from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
    return max(spec.maximum_start_ticks for spec in ACTION_REGISTRY.specs)


def maximum_start_ticks(kind: str) -> int:
    from mc2p.motion_nav.actions.registry import solving_action_spec
    return solving_action_spec(kind).maximum_start_ticks


def _allows_ground_wall_contact(request) -> bool:
    """D139: only JumpUp may wait/prepare against its step face while grounded
    at its anchor height. A wider drop window grants no wall-contact permission.
    """
    from mc2p.motion_nav.actions.registry import solving_action_spec
    return (type(request) is AirTransitionSolveRequest
            and solving_action_spec(request.kind).allows_wall_contact_while_preparing)


@dataclass(frozen=True, slots=True)
class AirTransitionCommandTemplate:
    pre_action_forward_ticks: int
    action_forward_axis: int
    jump: bool
    sprint: bool
    post_action_axis: int
    post_action_ticks: int
    post_action_sprint: bool | None = None
    post_action_until_landing: bool = field(default=False, kw_only=True)

    def __getstate__(self):
        return _optional_pickle_state(self, "post_action_until_landing", False)

    def __setstate__(self, state):
        _restore_optional_pickle_state(self, state, "post_action_until_landing", False)

    def __post_init__(self) -> None:
        if (type(self.pre_action_forward_ticks) is not int
                or not 0 <= self.pre_action_forward_ticks <= 6):
            raise ContractViolation("air transition pre-action ticks are invalid")
        if (type(self.action_forward_axis) is not int
                or self.action_forward_axis not in {-1, 0, 1}):
            raise ContractViolation("air transition action axis is invalid")
        if type(self.jump) is not bool or type(self.sprint) is not bool:
            raise ContractViolation("air transition action flags must be boolean")
        if (type(self.post_action_axis) is not int
                or self.post_action_axis not in {-1, 0, 1}
                or type(self.post_action_ticks) is not int
                or not 0 <= self.post_action_ticks <= 19
                or (self.post_action_axis == 0) != (self.post_action_ticks == 0)):
            raise ContractViolation("air transition post-action command is invalid")
        if self.post_action_sprint is not None and type(self.post_action_sprint) is not bool:
            raise ContractViolation("post-action sprint must be explicit or inherited")
        if (type(self.post_action_until_landing) is not bool
                or self.post_action_until_landing and (
                    self.post_action_axis != 1 or not self.jump
                    or self.post_action_sprint is not True)):
            raise ContractViolation("until-landing input requires an explicit forward sprint jump")


@dataclass(frozen=True, slots=True)
class AirTransitionSolverPolicy:
    kind: str
    solver_id: str
    maximum_entry_speed_blocks_per_second: float
    direction_check_minimum_speed_blocks_per_second: float
    maximum_velocity_heading_error_degrees: float
    templates: tuple[AirTransitionCommandTemplate, ...]
    preloaded_air_tail: bool = False

    def __getstate__(self):
        return _optional_pickle_state(self, "preloaded_air_tail", False)

    def __setstate__(self, state):
        _restore_optional_pickle_state(self, state, "preloaded_air_tail", False)

    def __post_init__(self) -> None:
        if type(self.preloaded_air_tail) is not bool:
            raise ContractViolation("preloaded airborne tail declaration must be boolean")
        if not _registered_solve_kind(self.kind):
            raise ContractViolation("air transition policy requires a solve kind")
        require_identifier(self.solver_id, "air transition solver policy id")
        values = (
            self.maximum_entry_speed_blocks_per_second,
            self.direction_check_minimum_speed_blocks_per_second,
            self.maximum_velocity_heading_error_degrees,
        )
        if any(type(value) not in (int, float) or not math.isfinite(float(value))
               for value in values):
            raise ContractViolation("air transition policy values must be finite")
        if (self.maximum_entry_speed_blocks_per_second <= 0
                or self.direction_check_minimum_speed_blocks_per_second < 0
                or self.direction_check_minimum_speed_blocks_per_second
                   > self.maximum_entry_speed_blocks_per_second
                or not 0 < self.maximum_velocity_heading_error_degrees <= 45):
            raise ContractViolation("air transition speed or direction range is invalid")
        if (type(self.templates) is not tuple or not self.templates
                or len(self.templates) > 64
                or any(type(value) is not AirTransitionCommandTemplate
                       for value in self.templates)
                or len(set(self.templates)) != len(self.templates)):
            raise ContractViolation("air transition templates must be bounded and unique")


def load_air_transition_solver_policies(
        path: Path) -> dict[str, AirTransitionSolverPolicy]:
    if not isinstance(path, Path):
        raise ContractViolation("air transition policy path must be a Path")
    from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
    try:
        root = json.loads(path.read_text("utf-8"))
        if root["schema"] != "mc2p.verified-height-transitions.v1":
            raise ContractViolation("unsupported air transition policy schema")
        policies: dict[str, AirTransitionSolverPolicy] = {}
        for raw_kind, value in root["air_transition_solvers"].items():
            kind = raw_kind
            policy = AirTransitionSolverPolicy(
                kind,
                value["solver_id"],
                value["maximum_entry_speed_blocks_per_second"],
                value["direction_check_minimum_speed_blocks_per_second"],
                value["maximum_velocity_heading_error_degrees"],
                tuple(AirTransitionCommandTemplate(
                    item["pre_action_forward_ticks"],
                    item["action_forward_axis"],
                    item["jump"],
                    item["sprint"],
                    item["post_action_axis"],
                    item["post_action_ticks"],
                    item.get("post_action_sprint"),
                    post_action_until_landing=item.get("post_action_until_landing", False),
                ) for item in value["templates"]),
                preloaded_air_tail=value.get("preloaded_air_tail", False),
            )
            if kind in policies:
                raise ContractViolation("duplicate air transition solve kind")
            policies[kind] = policy
        if set(policies) != {spec.kind_name for spec in ACTION_REGISTRY.specs if spec.needs_solving}:
            raise ContractViolation("air transition policies must cover all solve kinds")
        return policies
    except (KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
        if isinstance(error, ContractViolation):
            raise
        raise ContractViolation("air transition policy document is invalid") from error





class SolveStatus(StrEnum):
    SOLVED = "solved"
    HARD_CONFLICT = "hard_conflict"
    NEEDS_WORLD = "needs_world"
    NEEDS_STATE = "needs_state"
    UNSUPPORTED = "unsupported"
    BUDGET_EXHAUSTED = "budget_exhausted"
    NO_SOLUTION_WITHIN_SEARCH = "no_solution_within_search"
    INVALID_INPUT = "invalid_input"
    INTERNAL_ERROR = "internal_error"


_TRAJECTORY_UNSUPPORTED_REASONS = frozenset({
    "pose_clearance_shape_not_supported",
    "surface_motion_rule_not_supported",
    "sneak_support_shape_not_supported",
    "collision_shape_not_supported",
    "contact_material_motion_rule_not_supported",
})


def _trajectory_is_unsupported(reasons: tuple[str, ...]) -> bool:
    # Unsupported body, effects and input projection apply to every template.
    return bool(reasons) and _TRAJECTORY_UNSUPPORTED_REASONS.issuperset(reasons)


@dataclass(frozen=True, slots=True)
class LandingRegion:
    min_x: float
    max_x: float
    min_z: float
    max_z: float
    surface_y: float

    def __post_init__(self) -> None:
        values = (self.min_x, self.max_x, self.min_z, self.max_z, self.surface_y)
        if any(type(value) not in (int, float) or not math.isfinite(float(value))
               for value in values):
            raise ContractViolation("landing region must be finite")
        if self.max_x <= self.min_x or self.max_z <= self.min_z:
            raise ContractViolation("landing region must have positive area")

    def contains(self, state: PhysicsState, *, epsilon: float = 1.0e-7) -> bool:
        return self._contains_with_forward_exit(state, (0, 0), epsilon=epsilon)

    def _contains_with_forward_exit(
            self, state: PhysicsState, forward_exit: tuple[int, int],
            *, epsilon: float = 1.0e-7) -> bool:
        x, y, z = state.position
        dx, dz = forward_exit
        return ((dx == -1 or self.min_x - epsilon <= x)
                and (dx == 1 or x <= self.max_x + epsilon)
                and (dz == -1 or self.min_z - epsilon <= z)
                and (dz == 1 or z <= self.max_z + epsilon)
                and math.isclose(y, self.surface_y, abs_tol=epsilon))


@dataclass(frozen=True, slots=True)
class AirTransitionSolveRequest:
    kind: str
    direction: tuple[int, int]
    landing: LandingRegion
    execution_window: CandidateExecutionWindow
    damage_budget: TaskDamageBudget = TaskDamageBudget()
    max_candidates: int = 64
    max_ticks: int = 40
    exit_direction: tuple[int, int] | None = None
    exit_motion_ticks: int = 0
    policy: AirTransitionSolverPolicy | None = None
    recovery_horizon_ticks: int | None = None
    continuation: MotionContinuationRequirement | None = None
    fallback_candidates: tuple[FallbackCandidate, ...] | None = None
    walk_off_first_all_drop_heights: bool = field(default=True, kw_only=True)
    allow_stable_exit_fallback: bool = field(default=False, kw_only=True)

    def __getstate__(self):
        return _optional_pickle_state(self, "allow_stable_exit_fallback", False)

    def __setstate__(self, state):
        _restore_optional_pickle_state(self, state, "allow_stable_exit_fallback", False)

    def __post_init__(self) -> None:
        if type(self.walk_off_first_all_drop_heights) is not bool:
            raise ContractViolation("walk-off ordering option must be boolean")
        if type(self.allow_stable_exit_fallback) is not bool:
            raise ContractViolation("stable exit fallback option must be boolean")
        if self.allow_stable_exit_fallback and (
                self.continuation is not None or self.exit_direction is None):
            raise ContractViolation("stable exit fallback requires an uncontinued exit direction")
        if not _registered_solve_kind(self.kind):
            raise ContractViolation("air transition request requires a solve kind")
        if self.direction not in _CARDINAL_DIRECTIONS:
            raise ContractViolation("air transition requires a cardinal direction")
        if type(self.landing) is not LandingRegion:
            raise ContractViolation("air transition requires a landing region")
        if self.continuation is not None and type(self.continuation) is not MotionContinuationRequirement:
            raise ContractViolation("air continuation must be typed")
        if type(self.execution_window) is not CandidateExecutionWindow:
            raise ContractViolation("air transition requires an execution window")
        if (self.execution_window.latest_start_tick
                - self.execution_window.earliest_start_tick >= maximum_start_ticks(self.kind)):
            raise ContractViolation("air transition window exceeds its kind's start tick limit")
        if type(self.damage_budget) is not TaskDamageBudget:
            raise ContractViolation("air transition damage budget must be typed")
        if (type(self.policy) is not AirTransitionSolverPolicy
                or self.policy.kind != self.kind):
            raise ContractViolation("air transition request policy is detached")
        if type(self.max_candidates) is not int or not 1 <= self.max_candidates <= 64:
            raise ContractViolation("air transition candidate budget is invalid")
        if type(self.max_ticks) is not int or not 12 <= self.max_ticks <= 80:
            raise ContractViolation("air transition tick budget is invalid")
        recovery_ticks = (
            self.max_ticks if self.recovery_horizon_ticks is None
            else self.recovery_horizon_ticks
        )
        if type(recovery_ticks) is not int or not 1 <= recovery_ticks <= 80:
            raise ContractViolation("air recovery horizon must be within 1..80")
        object.__setattr__(self, "recovery_horizon_ticks", recovery_ticks)
        fallbacks = self.fallback_candidates
        if fallbacks is None:
            fallbacks = (preserve_current_neutral_fallback(),)
            object.__setattr__(self, "fallback_candidates", fallbacks)
        validate_fallback_candidates(fallbacks)
        if self.policy.preloaded_air_tail and any(
                candidate.tick_input.forward != 0.0
                or candidate.tick_input.strafe != 0.0
                or candidate.tick_input.jump or candidate.tick_input.sneak
                or candidate.tick_input.sprint for candidate in fallbacks):
            raise ContractViolation("preloaded airborne tail must release to neutral")
        if self.exit_direction is None:
            if self.exit_motion_ticks != 0:
                raise ContractViolation("stable air transition cannot carry exit ticks")
        elif (self.exit_direction not in _CARDINAL_DIRECTIONS
              or type(self.exit_motion_ticks) is not int
              or not 1 <= self.exit_motion_ticks <= 4):
            raise ContractViolation("moving air transition exit is invalid")


@dataclass(frozen=True, slots=True)
class MotionCommandTick:
    movement: MovementV1
    required_movement_yaw_radians: float

    def __post_init__(self) -> None:
        if type(self.movement) is not MovementV1:
            raise ContractViolation("motion command requires MovementV1")
        if (type(self.required_movement_yaw_radians) not in (int, float)
                or not math.isfinite(float(self.required_movement_yaw_radians))):
            raise ContractViolation("motion command yaw must be finite")


@dataclass(frozen=True, slots=True)
class VerifiedMotionStartVariant:
    """One fully checked command replay for a concrete first application tick."""

    start_tick: int
    entry_state: PhysicsState
    tick_inputs: tuple[TickInput, ...]
    trajectory: tuple[PhysicsState, ...]
    step_events: tuple[tuple[str, ...], ...]
    exit_state: PhysicsState
    release_safe_command_indices: tuple[int, ...]
    world_dependencies: tuple[BlockPos, ...]
    resource_incomplete_reasons: tuple[str, ...]
    fallback_tails: tuple[FallbackTailProof, ...] = ()
    preloaded_tail: PreloadedMotionTail | None = field(default=None, kw_only=True)

    def __getstate__(self):
        return _optional_pickle_state(self, "preloaded_tail")

    def __setstate__(self, state):
        _restore_optional_pickle_state(self, state, "preloaded_tail")

    def __post_init__(self) -> None:
        require_nonnegative_int(self.start_tick, "verified start tick")
        count = len(self.tick_inputs)
        if (count == 0 or len(self.step_events) != count
                or len(self.trajectory) != count + 1):
            raise ContractViolation("verified start variant records disagree")
        if (self.trajectory[0] != self.entry_state
                or self.trajectory[-1] != self.exit_state):
            raise ContractViolation("verified start variant is detached")
        if self.entry_state.movement_tick_id + 1 != self.start_tick:
            raise ContractViolation("verified start variant uses another tick")
        if (self.release_safe_command_indices
                != tuple(sorted(set(self.release_safe_command_indices)))
                or any(type(index) is not int or not 0 <= index < count
                       for index in self.release_safe_command_indices)):
            raise ContractViolation("verified start release indices are invalid")
        if self.world_dependencies != tuple(sorted(set(self.world_dependencies))):
            raise ContractViolation("verified start dependencies must be unique")
        if (self.resource_incomplete_reasons
                != tuple(sorted(set(self.resource_incomplete_reasons)))):
            raise ContractViolation("verified start resource reasons must be unique")
        _validate_fallback_references(
            self.trajectory, self.fallback_tails,
            self.world_dependencies, self.resource_incomplete_reasons,
            self.release_safe_command_indices, self.preloaded_tail, self.tick_inputs)


def _validate_fallback_references(
        trajectory, tails, dependencies, resource_reasons, release_safe_indices,
        preloaded_tail=None, tick_inputs=()):
    if (type(tails) is not tuple or len(tails) != len(trajectory)
            or any(state.session != trajectory[0].session
                   or state.movement_tick_id != trajectory[0].movement_tick_id + index
                   for index, state in enumerate(trajectory))):
        raise ContractViolation("verified main trajectory or fallback references are incomplete")
    if preloaded_tail is not None:
        if (type(preloaded_tail) is not PreloadedMotionTail
                or preloaded_tail.jump_command_index >= len(trajectory) - 1
                or not trajectory[preloaded_tail.jump_command_index].on_ground
                or trajectory[preloaded_tail.jump_command_index + 1].on_ground
                or preloaded_tail.end_boundary_index >= len(trajectory)
                or not trajectory[preloaded_tail.end_boundary_index].on_ground
                or any(state.on_ground for state in trajectory[
                    preloaded_tail.jump_command_index + 1:preloaded_tail.end_boundary_index])):
            raise ContractViolation("preloaded tail must finish at the first landing")
    for index, tail in enumerate(tails):
        if type(tail) is not FallbackTailProof:
            raise ContractViolation("verified fallback must be typed")
        remaining = 0 if preloaded_tail is None else preloaded_tail.remaining_ticks(index)
        if tail.preloaded_inputs != tuple(tick_inputs[index:index + remaining]):
            raise ContractViolation("fallback preloaded prefix differs from the parent's remaining tail")
        if (type(tail) is not FallbackTailProof or tail.boundary_index != index
                or tail.recovery_boundary_index != index
                or tail.trajectory[0] != trajectory[tail.recovery_boundary_index]
                or not set(tail.dependencies).issubset(dependencies)
                or not set(tail.resource_incomplete_reasons).issubset(resource_reasons)):
            raise ContractViolation("verified fallback is detached from its parent")
    if release_safe_indices != _immediate_release_indices(tails):
        raise ContractViolation("release-safe indices must name only immediate fallback boundaries")


def _immediate_release_indices(tails):
    return tuple(tail.boundary_index for tail in tails[:-1]
                 if tail.recovery_boundary_index == tail.boundary_index)


@dataclass(frozen=True, slots=True)
class TrajectoryValidation:
    accepted: bool
    reasons: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if type(self.accepted) is not bool:
            raise ContractViolation("trajectory validation requires a boolean result")
        if self.accepted == bool(self.reasons):
            raise ContractViolation("trajectory validation result and reasons disagree")


@dataclass(frozen=True, slots=True)
class VerifiedMotionPreparation:
    """A conditional ground prefix, bound to an actual observed source anchor.

    These records describe a prediction, not an applied input or a new observed
    anchor. Admission must check the real input ledger before using its entry.
    """

    source_anchor: StateAnchor
    commands: tuple[MotionCommandTick, ...]
    tick_inputs: tuple[TickInput, ...]
    trajectory: tuple[PhysicsState, ...]
    world_dependencies: tuple[BlockPos, ...]
    resource_incomplete_reasons: tuple[str, ...]

    def __post_init__(self) -> None:
        count = len(self.commands)
        if (type(self.source_anchor) is not StateAnchor
                or type(self.commands) is not tuple
                or not 1 <= count <= _MAX_PREPARED_ENTRY_PREFIX_TICKS
                or any(type(command) is not MotionCommandTick
                       for command in self.commands)
                or type(self.tick_inputs) is not tuple
                or len(self.tick_inputs) != count
                or any(type(value) is not TickInput for value in self.tick_inputs)
                or type(self.trajectory) is not tuple
                or len(self.trajectory) != count + 1
                or any(type(state) is not PhysicsState for state in self.trajectory)):
            raise ContractViolation("verified preparation records disagree")
        source = self.source_anchor
        if (self.trajectory[0] != source.physics_state
                or source.physics_state.movement_tick_id != source.movement_tick_id
                or any(
                    state.session != source.session
                    or state.movement_tick_id != source.movement_tick_id + index
                    or not state.on_ground
                    for index, state in enumerate(self.trajectory)
                )):
            raise ContractViolation("verified preparation is detached from its source")
        if any(
                command.movement.jump
                or _angle_error(command.required_movement_yaw_radians,
                                source.physics_state.yaw_radians) > 1.0e-9
                for command in self.commands):
            raise ContractViolation("verified preparation is not a ground prefix")
        if self.world_dependencies != tuple(sorted(set(self.world_dependencies))):
            raise ContractViolation("verified preparation dependencies must be unique")
        if (self.resource_incomplete_reasons
                != tuple(sorted(set(self.resource_incomplete_reasons)))):
            raise ContractViolation("verified preparation resource reasons must be unique")


@dataclass(frozen=True, slots=True)
class VerifiedMotionResult:
    solver_id: str
    solver_policy: AirTransitionSolverPolicy
    ruleset_id: str
    input_projection_version: str
    anchor_observation_sequence_id: int
    anchor_movement_tick_id: int
    entry_state: PhysicsState
    commands: tuple[MotionCommandTick, ...]
    tick_inputs: tuple[TickInput, ...]
    trajectory: tuple[PhysicsState, ...]
    step_events: tuple[tuple[str, ...], ...]
    exit_state: PhysicsState
    landing: LandingRegion
    release_safe_command_indices: tuple[int, ...]
    world_dependencies: tuple[BlockPos, ...]
    resource_incomplete_reasons: tuple[str, ...]
    execution_window: CandidateExecutionWindow
    direction: tuple[int, int]
    exit_direction: tuple[int, int] | None
    exit_motion_ticks: int
    delayed_start_variants: tuple[VerifiedMotionStartVariant, ...] = ()
    kind: str = 'jump_gap'
    maximum_expected_damage_points: float = 0.0
    damage_budget: TaskDamageBudget = TaskDamageBudget()
    recovery_horizon_ticks: int = field(kw_only=True)
    preparation: VerifiedMotionPreparation | None = None
    continuation: MotionContinuationRequirement | None = field(default=None, kw_only=True)
    fallback_candidates: tuple[FallbackCandidate, ...] = field(default=(), kw_only=True)
    fallback_tails: tuple[FallbackTailProof, ...] = field(default=(), kw_only=True)
    world_dependency_versions: tuple[tuple[BlockPos, int], ...] = field(default=(), kw_only=True)
    preloaded_tail: PreloadedMotionTail | None = field(default=None, kw_only=True)

    def __getstate__(self):
        return _optional_pickle_state(self, "preloaded_tail")

    def __setstate__(self, state):
        _restore_optional_pickle_state(self, state, "preloaded_tail")

    def __post_init__(self) -> None:
        require_identifier(self.solver_id, "solver id")
        if self.continuation is not None:
            if type(self.continuation) is not MotionContinuationRequirement:
                raise ContractViolation("verified continuation must be typed")
            if not self.continuation.accepts(self.exit_state):
                raise ContractViolation("verified exit misses its successor entry")
        if (type(self.recovery_horizon_ticks) is not int
                or not 1 <= self.recovery_horizon_ticks <= 80):
            raise ContractViolation("verified recovery horizon must be within 1..80")
        if (type(self.solver_policy) is not AirTransitionSolverPolicy
                or self.solver_policy.solver_id != self.solver_id):
            raise ContractViolation("verified motion solver policy is detached")
        if not _registered_solve_kind(self.kind):
            raise ContractViolation("verified motion kind must be typed")
        if self.solver_policy.kind != self.kind:
            raise ContractViolation("verified motion kind and policy disagree")
        if (type(self.maximum_expected_damage_points) not in (int, float)
                or not math.isfinite(float(self.maximum_expected_damage_points))
                or self.maximum_expected_damage_points < 0.0
                or type(self.damage_budget) is not TaskDamageBudget):
            raise ContractViolation("verified motion damage evidence is invalid")
        if (self.maximum_expected_damage_points
                > self.damage_budget.maximum_expected_damage_points + 1.0e-9):
            raise ContractViolation("verified motion exceeds its damage budget")
        require_identifier(self.ruleset_id, "ruleset id")
        require_identifier(self.input_projection_version, "input projection version")
        count = len(self.commands)
        if (count == 0 or len(self.tick_inputs) != count
                or len(self.step_events) != count
                or len(self.trajectory) != count + 1):
            raise ContractViolation("verified motion records have different horizons")
        if self.trajectory[0] != self.entry_state or self.trajectory[-1] != self.exit_state:
            raise ContractViolation("verified motion entry or exit is detached")
        if self.entry_state.session != self.exit_state.session:
            raise ContractViolation("verified motion crosses world sessions")
        if self.anchor_movement_tick_id != self.entry_state.movement_tick_id:
            raise ContractViolation("verified motion anchor tick does not match entry")
        if self.preparation is not None:
            preparation = self.preparation
            if (type(preparation) is not VerifiedMotionPreparation
                    or preparation.trajectory[-1] != self.entry_state
                    or preparation.source_anchor.observation_sequence_id
                    != self.anchor_observation_sequence_id
                    or preparation.source_anchor.ruleset_id != self.ruleset_id
                    or preparation.source_anchor.input_projection_version
                    != self.input_projection_version
                    or not set(preparation.world_dependencies).issubset(
                        self.world_dependencies)
                    or not set(preparation.resource_incomplete_reasons).issubset(
                        self.resource_incomplete_reasons)):
                raise ContractViolation("verified motion preparation is detached")
        if (self.release_safe_command_indices
                != tuple(sorted(set(self.release_safe_command_indices)))
                or any(type(index) is not int or not 0 <= index < count
                       for index in self.release_safe_command_indices)):
            raise ContractViolation("release-safe command indices are invalid")
        if self.world_dependencies != tuple(sorted(set(self.world_dependencies))):
            raise ContractViolation("world dependencies must be sorted and unique")
        if type(self.world_dependency_versions) is not tuple:
            raise ContractViolation("world dependency versions must be immutable")
        if self.world_dependency_versions:
            if tuple(pos for pos, _ in self.world_dependency_versions) != self.world_dependencies:
                raise ContractViolation("bound world versions must cover the exact parent dependencies")
            for _, version in self.world_dependency_versions:
                require_nonnegative_int(version, "parent world semantic version")
        validate_fallback_candidates(self.fallback_candidates)
        _validate_fallback_references(
            self.trajectory, self.fallback_tails,
            self.world_dependencies, self.resource_incomplete_reasons,
            self.release_safe_command_indices, self.preloaded_tail, self.tick_inputs)
        if self.solver_policy.preloaded_air_tail != (self.preloaded_tail is not None):
            raise ContractViolation("preloaded airborne tail and policy declaration must agree")
        expected_delayed_ticks = tuple(range(
            self.execution_window.earliest_start_tick + 1,
            self.execution_window.latest_start_tick + 1,
        ))
        actual_delayed_ticks = tuple(
            variant.start_tick for variant in self.delayed_start_variants
        )
        if actual_delayed_ticks != expected_delayed_ticks:
            raise ContractViolation("verified motion start window is incomplete")
        if any(
            len(variant.tick_inputs) != count
            or variant.entry_state.session != self.entry_state.session
            or not set(variant.world_dependencies).issubset(self.world_dependencies)
            or not set(variant.resource_incomplete_reasons).issubset(
                self.resource_incomplete_reasons
            )
            for variant in self.delayed_start_variants
        ):
            raise ContractViolation("verified delayed start is detached")
        for variant in (self, *self.delayed_start_variants):
            if (variant.preloaded_tail is None) != (self.preloaded_tail is None):
                raise ContractViolation("delayed start preloaded tail is missing")
            if variant.preloaded_tail is not None:
                tail = variant.preloaded_tail
                jump = tail.jump_command_index
                if (self.commands[jump].movement != MovementV1(forward=1, jump=True, sprint=True)
                        or any(command.movement.jump for index, command in enumerate(self.commands)
                               if index != jump)
                        or any(command.movement != tail.movement
                               or command.required_movement_yaw_radians != tail.movement_yaw_radians
                               for command in self.commands[jump + 1:tail.end_boundary_index])):
                    raise ContractViolation("preloaded tail differs from the proved commands")
            if len(variant.release_safe_command_indices) != count:
                raise ContractViolation("ordinary verified motion requires immediate fallback at every boundary")
            for index, command in enumerate(self.commands):
                projected = project_movement_command(
                    variant.trajectory[index], command.movement,
                    movement_yaw_radians=command.required_movement_yaw_radians)
                if (projected.status is not ProjectionStatus.READY
                        or projected.tick_input != variant.tick_inputs[index]):
                    raise ContractViolation("verified command differs from its exact parent input")
            for tail in variant.fallback_tails:
                route = (variant.trajectory[:tail.recovery_boundary_index]
                         + tail.trajectory)
                if (tail.candidate not in self.fallback_candidates
                        or tail.expected_damage_points > self.maximum_expected_damage_points + 1.0e-9
                        or _trajectory_damage_points(route) > self.maximum_expected_damage_points + 1.0e-9
                        or tail.recovery_boundary_index - tail.boundary_index + len(tail.inputs)
                           > 2 * self.recovery_horizon_ticks):
                    raise ContractViolation("verified fallback exceeds its declaration or route limits")
        if self.direction not in _CARDINAL_DIRECTIONS:
            raise ContractViolation("verified gap motion requires a cardinal direction")
        if self.exit_direction is None:
            if self.exit_motion_ticks != 0:
                raise ContractViolation("stable verified motion cannot carry exit ticks")
        elif (self.exit_direction not in _CARDINAL_DIRECTIONS
              or type(self.exit_motion_ticks) is not int
              or not 1 <= self.exit_motion_ticks <= 4):
            raise ContractViolation("verified moving exit is invalid")

    def start_variant(self, start_tick: int) -> VerifiedMotionStartVariant | None:
        require_nonnegative_int(start_tick, "verified start tick")
        if start_tick == self.execution_window.earliest_start_tick:
            return VerifiedMotionStartVariant(
                start_tick,
                self.entry_state,
                self.tick_inputs,
                self.trajectory,
                self.step_events,
                self.exit_state,
                self.release_safe_command_indices,
                self.world_dependencies,
                self.resource_incomplete_reasons,
                self.fallback_tails,
                preloaded_tail=self.preloaded_tail,
            )
        return next((
            variant for variant in self.delayed_start_variants
            if variant.start_tick == start_tick
        ), None)


@dataclass(frozen=True, slots=True)
class SolveResult:
    status: SolveStatus
    proof: VerifiedMotionResult | None = None
    candidates_evaluated: int = 0
    missing_cells: tuple[BlockPos, ...] = ()
    reasons: tuple[str, ...] = ()
    read_cells: tuple[BlockPos, ...] = ()

    def __post_init__(self) -> None:
        if type(self.status) is not SolveStatus:
            raise ContractViolation("invalid solve status")
        if (self.status is SolveStatus.SOLVED) != (type(self.proof) is VerifiedMotionResult):
            raise ContractViolation("only a solved result can carry a proof")
        if type(self.candidates_evaluated) is not int or self.candidates_evaluated < 0:
            raise ContractViolation("invalid evaluated candidate count")


def _angle_error(a: float, b: float) -> float:
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def _required_yaw(direction: tuple[int, int]) -> float:
    dx, dz = direction
    return math.atan2(-dx, dz)


def gap_entry_heading_delta_radians(
        yaw_radians: float, direction: tuple[int, int]) -> float:
    """Return the shortest turn needed before a verified gap solve."""
    if (type(yaw_radians) not in (int, float)
            or not math.isfinite(yaw_radians)
            or type(direction) is not tuple
            or direction not in _CARDINAL_DIRECTIONS):
        raise ContractViolation("gap entry heading requires a finite yaw and direction")
    delta = _required_yaw(direction) - float(yaw_radians)
    return math.atan2(math.sin(delta), math.cos(delta))


def gap_entry_heading_is_aligned(
        yaw_radians: float, direction: tuple[int, int]) -> bool:
    """Use the same heading rule for entry preparation and the solver."""
    return abs(gap_entry_heading_delta_radians(
        yaw_radians, direction,
    )) <= HEADING_TOLERANCE_RADIANS


def check_motion_entry(anchor: StateAnchor, world: PhysicsWorldView,
                 request: AirTransitionSolveRequest
                 ) -> SolveResult | None:
    """Cheap necessary conditions shared by solving and current-state admission."""
    if (type(anchor) is not StateAnchor or type(world) is not PhysicsWorldView
            or type(request) is not AirTransitionSolveRequest):
        raise ContractViolation("motion solving requires an anchor, world and request")
    state = anchor.physics_state
    if (world.session != anchor.session or state.session != anchor.session
            or anchor.ruleset_id != JAVA_1_21_RULESET.ruleset_id
            or world.ruleset != JAVA_1_21_RULESET):
        return SolveResult(SolveStatus.INVALID_INPUT,
                           reasons=("session_or_ruleset_mismatch",))
    if anchor.input_projection_version != _PROJECTION_ID:
        return SolveResult(SolveStatus.UNSUPPORTED,
                           reasons=("input_projection_version",))
    kind = request.kind
    from mc2p.motion_nav.actions.registry import solving_action_spec
    spec = solving_action_spec(kind)
    supported_pose = any(
        state.pose == pose and (sneaking is None or state.sneaking == sneaking)
        for pose, sneaking in spec.entry_poses
    )
    if (not supported_pose or state.swimming or state.climbing
            or state.fall_flying or state.flying):
        return SolveResult(SolveStatus.UNSUPPORTED,
                           reasons=("entry_movement_mode",))
    if not state.on_ground or state.jumping_cooldown_ticks != 0:
        return SolveResult(SolveStatus.NEEDS_STATE,
                           reasons=("grounded_jump_ready",))
    if spec.requires_sprint_food and not food_allows_sprint(state.food_points):
        return SolveResult(SolveStatus.NEEDS_STATE,
                           reasons=("sprint_eligibility",))
    horizontal_speed = math.hypot(
        state.velocity_blocks_per_tick[0], state.velocity_blocks_per_tick[2],
    )
    if (horizontal_speed
            > request.policy.maximum_entry_speed_blocks_per_second / 20.0
              + 1.0e-9):
        return SolveResult(SolveStatus.NEEDS_STATE,
                           reasons=("entry_speed_outside_trial",))
    # JumpUp 和 LongJump 的横向速度由完整轨迹验证、落点、
    # 释放恢复与延迟启动证明兜底。
    # JumpGap 和 ControlledDrop 保留入口速度方向预检。
    if (spec.checks_entry_velocity_direction and horizontal_speed
            >= request.policy.direction_check_minimum_speed_blocks_per_second
               / 20.0 - 1.0e-9):
        velocity_yaw = math.atan2(
            -state.velocity_blocks_per_tick[0],
            state.velocity_blocks_per_tick[2],
        )
        if (_angle_error(velocity_yaw, _required_yaw(request.direction))
                > math.radians(
                    request.policy.maximum_velocity_heading_error_degrees,
                ) + 1.0e-9):
            return SolveResult(SolveStatus.NEEDS_STATE,
                               reasons=("entry_velocity_direction",))
    if not gap_entry_heading_is_aligned(
            state.yaw_radians, request.direction):
        return SolveResult(SolveStatus.NEEDS_STATE,
                           reasons=("heading_alignment",))
    landing_delta = request.landing.surface_y - state.position[1]
    landing_level_valid = spec.landing_height_matches(landing_delta)
    if not landing_level_valid:
        return SolveResult(SolveStatus.HARD_CONFLICT,
                           reasons=("landing_level",))
    return None


def validate_gap_trajectory(
        trajectory: tuple[PhysicsState, ...],
        step_events: tuple[tuple[str, ...], ...],
        request: AirTransitionSolveRequest,
        ) -> TrajectoryValidation:
    if (type(trajectory) is not tuple or not trajectory
            or any(type(state) is not PhysicsState for state in trajectory)
            or type(step_events) is not tuple
            or any(type(events) is not tuple for events in step_events)
            or len(step_events) != len(trajectory) - 1
            or type(request) is not AirTransitionSolveRequest):
        raise ContractViolation("invalid trajectory validation input")
    reasons: list[str] = []
    flattened = tuple(event for events in step_events for event in events)
    kind = request.kind
    from mc2p.motion_nav.actions.registry import solving_action_spec
    spec = solving_action_spec(kind)
    if spec.requires_observed_takeoff and "takeoff" not in flattened:
        reasons.append("no_observed_takeoff")
    if "left_ground" not in flattened:
        reasons.append("no_observed_left_ground")
    if "landed" not in flattened:
        reasons.append("no_observed_landing")
    if (not spec.allows_horizontal_collision
            and any(state.horizontal_collision for state in trajectory[1:])):
        reasons.append("horizontal_collision")
    if any(
        "vertical_collision" in events
        and trajectory[index].velocity_blocks_per_tick[1] > 0.0
        for index, events in enumerate(step_events)
    ):
        reasons.append("ceiling_collision")
    exit_state = trajectory[-1]
    if not exit_state.on_ground:
        reasons.append("not_grounded_at_exit")
    if request.continuation is not None:
        continuation = request.continuation
        if not continuation.accepts(exit_state):
            reasons.append("successor_entry")
        elif continuation.entry_window.profile_id == TURN_SUCCESSOR_ENTRY:
            # The successor window owns the forward bound of a turning exit.
            forward = (request.exit_direction if request.exit_direction
                       == continuation.entry_window.horizontal_approach_direction else (0, 0))
            if not request.landing._contains_with_forward_exit(exit_state, forward):
                reasons.append("landing_recovery_margin")
    elif not request.landing.contains(exit_state):
        reasons.append("landing_recovery_margin")
    speed = math.hypot(
        exit_state.velocity_blocks_per_tick[0],
        exit_state.velocity_blocks_per_tick[2],
    )
    maximum_exit_speed = (
        _STABLE_SPEED_LIMIT_PER_TICK
        if request.exit_direction is None else .22
    )
    if request.continuation is None and speed > maximum_exit_speed + 1.0e-9:
        reasons.append("exit_speed")
    if (request.exit_direction is not None
            and _angle_error(exit_state.yaw_radians,
                             _required_yaw(request.exit_direction))
            > HEADING_TOLERANCE_RADIANS):
        reasons.append("exit_heading")
    return TrajectoryValidation(not reasons, tuple(reasons))


@dataclass(frozen=True, slots=True)
class _FallbackAttempt:
    proof: FallbackTailProof | None
    status: SolveStatus | None
    missing_cells: tuple[BlockPos, ...] = ()
    reasons: tuple[str, ...] = ()


@dataclass(frozen=True, slots=True)
class _ReleaseRecoveryEvidence:
    safe_indices: tuple[int, ...]
    fallback_tails: tuple[FallbackTailProof, ...]
    dependencies: tuple[BlockPos, ...]
    resource_incomplete_reasons: tuple[str, ...]
    status: SolveStatus | None = None
    missing_cells: tuple[BlockPos, ...] = ()
    reasons: tuple[str, ...] = ()


def _prove_fallback_candidate(
        boundary_index, release_state, candidate, world, request,
        minimum_support_y, normal_damage, preloaded_tail=None,
        *, physics_step=None,
):
    if physics_step is None:
        physics_step = step
    current = release_state
    states = [current]
    inputs = []
    dependencies = set()
    resource_reasons = set()
    maximum_fall = current.fall_distance_blocks
    settled = False
    remaining = 0 if preloaded_tail is None else preloaded_tail.remaining_ticks(boundary_index)
    horizon = min(candidate.maximum_ticks, 2 * request.recovery_horizon_ticks)
    for recovery_tick in range(horizon):
        if recovery_tick >= request.recovery_horizon_ticks and not settled:
            break
        if recovery_tick < remaining:
            projected = project_movement_command(
                current, preloaded_tail.movement,
                movement_yaw_radians=preloaded_tail.movement_yaw_radians)
            if projected.status is not ProjectionStatus.READY or projected.tick_input is None:
                return _FallbackAttempt(None, SolveStatus.UNSUPPORTED, (), projected.reasons)
            command = projected.tick_input
        else:
            command = candidate.materialize(current)
        calculated = physics_step(current, command, world, JAVA_1_21_RULESET)
        dependencies.update(calculated.dependencies)
        if calculated.status is CalculationStatus.NEEDS_WORLD:
            return _FallbackAttempt(
                None, SolveStatus.NEEDS_WORLD, calculated.missing_cells,
                ("release_recovery_world_incomplete",),
            )
        if calculated.status is CalculationStatus.UNSUPPORTED:
            return _FallbackAttempt(
                None, SolveStatus.UNSUPPORTED, (), calculated.unsupported_reasons)
        if calculated.status is not CalculationStatus.OK or calculated.next_state is None:
            return _FallbackAttempt(
                None, SolveStatus.INVALID_INPUT, (),
                calculated.invalid_reasons or ("release_recovery_physics_invalid",),
            )
        assert calculated.resource_update is not None
        resource_reasons.update(calculated.resource_update.incomplete_reasons)
        inputs.append(command)
        current = calculated.next_state
        states.append(current)
        maximum_fall = max(maximum_fall, current.fall_distance_blocks)
        damage = conservative_plain_fall_damage_points(maximum_fall)
        if current.position[1] < minimum_support_y - 1.0e-7 or damage > normal_damage + 1.0e-9:
            break
        speed = math.hypot(
            current.velocity_blocks_per_tick[0],
            current.velocity_blocks_per_tick[2],
        )
        if current.on_ground and speed <= _STABLE_SPEED_LIMIT_PER_TICK + 1.0e-9:
            settled = True
        if recovery_tick + 1 >= remaining and fallback_terminal_body_ready(candidate, current):
            proof = FallbackTailProof(
                boundary_index, boundary_index, candidate, tuple(inputs), tuple(states),
                tuple(sorted(dependencies)), tuple(sorted(resource_reasons)),
                damage, preloaded_inputs=tuple(inputs[:remaining]),
            )
            return _FallbackAttempt(proof, None)
    return _FallbackAttempt(
        None, SolveStatus.NO_SOLUTION_WITHIN_SEARCH, (),
        ("release_recovery_not_safe",),
    )


def _release_recovery_evidence(
        trajectory: tuple[PhysicsState, ...], world: PhysicsWorldView,
        request: AirTransitionSolveRequest,
        preloaded_tail: PreloadedMotionTail | None = None,
        *, physics_step=None,
) -> _ReleaseRecoveryEvidence:
    """Prove the remaining preloaded input, then fallback, at each boundary."""
    safe = []
    tails = []
    dependencies = set()
    resource_reasons = set()
    minimum_support_y = min(trajectory[0].position[1], request.landing.surface_y)
    normal_damage = _trajectory_damage_points(trajectory)
    for index, release_state in enumerate(trajectory):
        failures = []
        selected = None
        for candidate in request.fallback_candidates:
            attempt = _prove_fallback_candidate(
                index, release_state, candidate, world, request,
                minimum_support_y, normal_damage, preloaded_tail,
                physics_step=physics_step,
            )
            if attempt.proof is not None:
                selected = attempt.proof
                break
            failures.append(attempt)
        if selected is None:
            missing = tuple(sorted({
                cell for failure in failures
                if failure.status is SolveStatus.NEEDS_WORLD
                for cell in failure.missing_cells
            }))
            if missing:
                return _ReleaseRecoveryEvidence(
                    tuple(safe), tuple(tails),
                    tuple(sorted(dependencies)),
                    tuple(sorted(resource_reasons)), SolveStatus.NEEDS_WORLD,
                    missing, ("release_recovery_world_incomplete",),
                )
            unsupported = next((failure for failure in failures
                                if failure.status is SolveStatus.UNSUPPORTED), None)
            invalid = next((failure for failure in failures
                            if failure.status is SolveStatus.INVALID_INPUT), None)
            failure = unsupported or invalid
            status = (failure.status if failure is not None
                      else SolveStatus.NO_SOLUTION_WITHIN_SEARCH)
            reasons = (failure.reasons if failure is not None
                       else ("final_exit_stop_tail_not_safe",)
                       if index == len(trajectory) - 1
                       else ("release_recovery_not_safe",))
            return _ReleaseRecoveryEvidence(
                tuple(safe), tuple(tails),
                tuple(sorted(dependencies)), tuple(sorted(resource_reasons)),
                status, (), reasons,
            )
        tails.append(selected)
        dependencies.update(selected.dependencies)
        resource_reasons.update(selected.resource_incomplete_reasons)
        if index < len(trajectory) - 1:
            safe.append(index)
    if any(tail.recovery_boundary_index - tail.boundary_index + len(tail.inputs)
           > 2 * request.recovery_horizon_ticks for tail in tails):
        return _ReleaseRecoveryEvidence(
            (), (), tuple(sorted(dependencies)), tuple(sorted(resource_reasons)),
            SolveStatus.NO_SOLUTION_WITHIN_SEARCH, (), ("release_recovery_not_safe",))
    return _ReleaseRecoveryEvidence(
        _immediate_release_indices(tails), tuple(tails), tuple(sorted(dependencies)),
        tuple(sorted(resource_reasons)))

def _preloaded_tail_for_commands(trajectory, commands, request):
    if not request.policy.preloaded_air_tail:
        return None
    jump = next((index for index, command in enumerate(commands)
                 if command.movement.jump), None)
    if jump is None or trajectory[jump + 1].on_ground:
        return None
    landing = next((index for index in range(jump + 2, len(trajectory))
                    if trajectory[index].on_ground), None)
    if landing is None or not 1 <= landing - jump - 1 <= 20:
        return None
    return PreloadedMotionTail(
        MovementV1(forward=1, sprint=True), jump, landing - jump - 1,
        commands[jump].required_movement_yaw_radians)


def _replay_verified_commands(
        entry_state: PhysicsState,
        commands: tuple[MotionCommandTick, ...],
        world: PhysicsWorldView,
        request: AirTransitionSolveRequest,
        *, start_tick: int,
        inherited_dependencies: tuple[BlockPos, ...] = (),
        inherited_resource_reasons: tuple[str, ...] = (),
        physics_step=None,
) -> tuple[VerifiedMotionStartVariant | None, SolveResult | None]:
    """Replay one immutable command list from one concrete pre-start state."""
    if physics_step is None:
        physics_step = step
    current = entry_state
    states = [current]
    inputs: list[TickInput] = []
    events: list[tuple[str, ...]] = []
    dependencies = set(inherited_dependencies)
    resource_reasons = set(inherited_resource_reasons)
    for command in commands:
        projected = project_movement_command(
            current, command.movement,
            movement_yaw_radians=command.required_movement_yaw_radians,
        )
        if projected.status is not ProjectionStatus.READY or projected.tick_input is None:
            return None, SolveResult(
                SolveStatus.UNSUPPORTED, reasons=projected.reasons,
            )
        calculated = physics_step(current, projected.tick_input, world, JAVA_1_21_RULESET)
        dependencies.update(calculated.dependencies)
        if calculated.status is CalculationStatus.NEEDS_WORLD:
            return None, SolveResult(
                SolveStatus.NEEDS_WORLD,
                missing_cells=calculated.missing_cells,
                reasons=("trajectory_world_incomplete",),
            )
        if calculated.status is CalculationStatus.UNSUPPORTED:
            return None, SolveResult(
                SolveStatus.UNSUPPORTED,
                reasons=calculated.unsupported_reasons,
            )
        if calculated.status is not CalculationStatus.OK or calculated.next_state is None:
            return None, SolveResult(
                SolveStatus.INVALID_INPUT,
                reasons=calculated.invalid_reasons or ("physics_step_invalid",),
            )
        assert calculated.resource_update is not None
        resource_reasons.update(calculated.resource_update.incomplete_reasons)
        inputs.append(projected.tick_input)
        events.append(calculated.events)
        current = calculated.next_state
        states.append(current)
    trajectory = tuple(states)
    step_events = tuple(events)
    validation = validate_gap_trajectory(trajectory, step_events, request)
    if not validation.accepted:
        return None, SolveResult(
            SolveStatus.NEEDS_STATE,
            reasons=("start_window_commands_failed", *validation.reasons),
        )
    preloaded_tail = _preloaded_tail_for_commands(trajectory, commands, request)
    if request.policy.preloaded_air_tail and preloaded_tail is None:
        return None, SolveResult(SolveStatus.NO_SOLUTION_WITHIN_SEARCH,
                                 reasons=("preloaded_tail_not_bounded",))
    recovery = _release_recovery_evidence(
        trajectory, world, request, preloaded_tail, physics_step=physics_step)
    if recovery.status is not None:
        return None, SolveResult(
            recovery.status,
            missing_cells=recovery.missing_cells,
            reasons=(("start_window_release_recovery_not_safe", *recovery.reasons)
                     if recovery.status is SolveStatus.NO_SOLUTION_WITHIN_SEARCH
                     else recovery.reasons),
        )
    if (len(recovery.fallback_tails) != len(trajectory)
            or len(recovery.safe_indices) != len(commands)):
        return None, SolveResult(
            SolveStatus.NO_SOLUTION_WITHIN_SEARCH,
            reasons=("start_window_release_recovery_not_safe",),
        )
    dependencies.update(recovery.dependencies)
    resource_reasons.update(recovery.resource_incomplete_reasons)
    return VerifiedMotionStartVariant(
        start_tick,
        entry_state,
        tuple(inputs),
        trajectory,
        step_events,
        trajectory[-1],
        recovery.safe_indices,
        tuple(sorted(dependencies)),
        tuple(sorted(resource_reasons)),
        recovery.fallback_tails,
        preloaded_tail=preloaded_tail,
    ), None


def _prove_delayed_starts(
        anchor: StateAnchor,
        commands: tuple[MotionCommandTick, ...],
        world: PhysicsWorldView,
        request: AirTransitionSolveRequest,
        *, physics_step=None, reject_unsupported_trajectory=False,
) -> tuple[
        tuple[VerifiedMotionStartVariant, ...],
        tuple[BlockPos, ...], tuple[str, ...], SolveResult | None,
]:
    if physics_step is None:
        physics_step = step
    window = request.execution_window
    if window.earliest_start_tick != anchor.movement_tick_id + 1:
        return (), (), (), SolveResult(
            SolveStatus.INVALID_INPUT,
            reasons=("execution_window_detached_from_anchor",),
        )
    current = anchor.physics_state
    # D139 separates window truncation from permission to contact a wall.
    # Support, height and full delayed replay/recovery remain mandatory.
    extended_window = _allows_extended_start_window(
        request.kind)
    ground_wall_contact = _allows_ground_wall_contact(request)
    prelude_dependencies: set[BlockPos] = set()
    prelude_resource_reasons: set[str] = set()
    variants: list[VerifiedMotionStartVariant] = []

    def finish(failure: SolveResult | None = None):
        # Keep only a continuous, fully proved prefix. The original two starts
        # remain mandatory; strict kinds retain their original failure path.
        if failure is not None and not (extended_window and variants):
            return (), (), (), failure
        dependencies = tuple(sorted({
            dependency for variant in variants
            for dependency in variant.world_dependencies
        }))
        resource_reasons = tuple(sorted({
            reason for variant in variants
            for reason in variant.resource_incomplete_reasons
        }))
        return tuple(variants), dependencies, resource_reasons, None

    for start_tick in range(
            window.earliest_start_tick + 1,
            window.latest_start_tick + 1):
        target_entry_tick = start_tick - 1
        while current.movement_tick_id < target_entry_tick:
            projected = project_movement_command(
                current, MovementV1(),
                movement_yaw_radians=current.yaw_radians,
            )
            if projected.status is not ProjectionStatus.READY or projected.tick_input is None:
                return finish(SolveResult(
                    SolveStatus.UNSUPPORTED, reasons=projected.reasons,
                ))
            calculated = physics_step(
                current, projected.tick_input, world, JAVA_1_21_RULESET,
            )
            prelude_dependencies.update(calculated.dependencies)
            if calculated.status is CalculationStatus.NEEDS_WORLD:
                return finish(SolveResult(
                    SolveStatus.NEEDS_WORLD,
                    missing_cells=calculated.missing_cells,
                    reasons=("start_window_world_incomplete",),
                ))
            if calculated.status is CalculationStatus.UNSUPPORTED:
                return finish(SolveResult(
                    SolveStatus.UNSUPPORTED,
                    reasons=calculated.unsupported_reasons,
                ))
            if (calculated.status is not CalculationStatus.OK
                    or calculated.next_state is None):
                return finish(SolveResult(
                    SolveStatus.INVALID_INPUT,
                    reasons=calculated.invalid_reasons
                    or ("start_window_physics_invalid",),
                ))
            assert calculated.resource_update is not None
            prelude_resource_reasons.update(
                calculated.resource_update.incomplete_reasons
            )
            current = calculated.next_state
            if (not current.on_ground
                    or (current.horizontal_collision and not ground_wall_contact)
                    or not math.isclose(
                        current.position[1], anchor.physics_state.position[1],
                        abs_tol=1.0e-7,
                    )):
                return finish(SolveResult(
                    SolveStatus.NO_SOLUTION_WITHIN_SEARCH,
                    reasons=("start_window_neutral_prelude_not_safe",),
                ))
        variant, failure = _replay_verified_commands(
            current, commands, world, request,
            start_tick=start_tick,
            inherited_dependencies=tuple(sorted(prelude_dependencies)),
            inherited_resource_reasons=tuple(sorted(prelude_resource_reasons)),
            physics_step=physics_step,
        )
        if failure is not None:
            if (reject_unsupported_trajectory
                    and failure.status is SolveStatus.UNSUPPORTED
                    and _trajectory_is_unsupported(failure.reasons)):
                failure = replace(failure, status=SolveStatus.NO_SOLUTION_WITHIN_SEARCH)
            return finish(failure)
        assert variant is not None
        variants.append(variant)
    return finish()


def _candidate_templates(
        request: AirTransitionSolveRequest):
    yield from request.policy.templates


def _trajectory_damage_points(
        trajectory: tuple[PhysicsState, ...]) -> float:
    return conservative_plain_fall_damage_points(max(
        state.fall_distance_blocks for state in trajectory
    ))


def _revalidation_request(
        proof: VerifiedMotionResult,
        execution_window: CandidateExecutionWindow,
) -> AirTransitionSolveRequest:
    return AirTransitionSolveRequest(
        proof.kind, proof.direction, proof.landing, execution_window,
        proof.damage_budget,
        max_candidates=1, max_ticks=max(12, len(proof.commands)),
        exit_direction=proof.exit_direction,
        exit_motion_ticks=proof.exit_motion_ticks,
        policy=proof.solver_policy,
        recovery_horizon_ticks=proof.recovery_horizon_ticks,
        continuation=proof.continuation,
        fallback_candidates=proof.fallback_candidates,
    )


def revalidate_gap_motion(
        proof: VerifiedMotionResult, anchor: StateAnchor,
        world: PhysicsWorldView,
        execution_window: CandidateExecutionWindow, *,
        entry_prefix: tuple[MotionCommandTick, ...] = ()) -> SolveResult:
    """Replay one old verified air command sequence without searching.

    The worker uses the same preparation predictor as an initial solve. It
    keeps the command sequence and only proves its declared start variants.
    """
    if (type(proof) is not VerifiedMotionResult
            or type(anchor) is not StateAnchor
            or type(world) is not PhysicsWorldView
            or type(execution_window) is not CandidateExecutionWindow
            or type(entry_prefix) is not tuple or len(entry_prefix) > 5
            or any(type(command) is not MotionCommandTick for command in entry_prefix)):
        raise ContractViolation("gap revalidation requires proof, anchor, world and window")
    if (anchor.session != world.session
            or anchor.ruleset_id != proof.ruleset_id
            or anchor.state_schema != proof.entry_state.state_schema
            or anchor.input_projection_version != proof.input_projection_version):
        return SolveResult(
            SolveStatus.INVALID_INPUT,
            reasons=("revalidation_identity_changed",),
        )
    request = _revalidation_request(proof, execution_window)
    if entry_prefix:
        return _prepare_air_transition(
            anchor, world, request, entry_prefix, revalidate_proof=proof,
        )
    rejected = check_motion_entry(anchor, world, request)
    if rejected is not None:
        return rejected
    physics_step, read_cells = _memoized_step()
    primary, failure = _replay_verified_commands(
        anchor.physics_state,
        proof.commands,
        world,
        request,
        start_tick=execution_window.earliest_start_tick,
        physics_step=physics_step,
    )
    if failure is not None:
        if failure.status in {
                SolveStatus.NEEDS_STATE,
                SolveStatus.NO_SOLUTION_WITHIN_SEARCH}:
            return SolveResult(
                SolveStatus.NEEDS_STATE,
                missing_cells=failure.missing_cells,
                reasons=(
                    "entry_state_outside_revalidation_envelope",
                    "revalidated_commands_failed",
                    *failure.reasons,
                ),
                read_cells=read_cells(),
            )
        return replace(failure, read_cells=read_cells())
    assert primary is not None
    (delayed_variants, delayed_dependencies, delayed_resource_reasons,
     delayed_failure) = _prove_delayed_starts(
        anchor, proof.commands, world, request,
        physics_step=physics_step,
    )
    if delayed_failure is not None:
        return replace(delayed_failure, read_cells=read_cells())
    dependencies = set(primary.world_dependencies)
    dependencies.update(delayed_dependencies)
    resource_reasons = set(primary.resource_incomplete_reasons)
    resource_reasons.update(delayed_resource_reasons)
    refreshed = VerifiedMotionResult(
        proof.solver_id, proof.solver_policy,
        proof.ruleset_id, proof.input_projection_version,
        anchor.observation_sequence_id, anchor.movement_tick_id,
        anchor.physics_state, proof.commands, primary.tick_inputs,
        primary.trajectory, primary.step_events, primary.exit_state,
        proof.landing, primary.release_safe_command_indices,
        tuple(sorted(dependencies)), tuple(sorted(resource_reasons)),
        CandidateExecutionWindow(execution_window.earliest_start_tick,
                                 execution_window.earliest_start_tick + len(delayed_variants)),
        proof.direction, proof.exit_direction,
        proof.exit_motion_ticks, delayed_variants, proof.kind,
        max((
            _trajectory_damage_points(primary.trajectory),
            *(_trajectory_damage_points(variant.trajectory)
              for variant in delayed_variants),
        )), proof.damage_budget,
        recovery_horizon_ticks=proof.recovery_horizon_ticks,
        continuation=proof.continuation,
        fallback_candidates=proof.fallback_candidates,
        fallback_tails=primary.fallback_tails,
        preloaded_tail=primary.preloaded_tail,
    )
    return SolveResult(SolveStatus.SOLVED, refreshed, candidates_evaluated=0)


def revalidate_air_transition(
        proof: VerifiedMotionResult, anchor: StateAnchor,
        world: PhysicsWorldView,
        execution_window: CandidateExecutionWindow, *,
        entry_prefix: tuple[MotionCommandTick, ...] = ()) -> SolveResult:
    return revalidate_gap_motion(
        proof, anchor, world, execution_window, entry_prefix=entry_prefix,
    )


@dataclass(frozen=True, slots=True)
class _AirRollout:
    commands: tuple[MotionCommandTick, ...]
    inputs: tuple[TickInput, ...]
    states: tuple[PhysicsState, ...]
    events: tuple[tuple[str, ...], ...]
    dependencies: tuple[BlockPos, ...]
    resource_reasons: tuple[str, ...]
    failure: SolveResult | None


def _rollout_air_template(
        anchor, world, request, template, *, physics_step=None) -> _AirRollout:
    if physics_step is None:
        physics_step = step
    current = anchor.physics_state
    commands: list[MotionCommandTick] = []
    inputs: list[TickInput] = []
    states = [current]
    events: list[tuple[str, ...]] = []
    dependencies: set[BlockPos] = set()
    resource_reasons: set[str] = set()
    incomplete: SolveResult | None = None
    observed_airborne = False
    observed_landing = False
    exit_motion_applied = 0
    for tick in range(request.max_ticks):
        if observed_landing and request.exit_direction is not None:
            command = MotionCommandTick(
                MovementV1(forward=1),
                _required_yaw(request.exit_direction),
            )
            exit_motion_applied += 1
        else:
            if tick < template.pre_action_forward_ticks:
                movement = MovementV1(forward=1, sprint=template.sprint)
            elif tick == template.pre_action_forward_ticks:
                movement = MovementV1(
                    forward=template.action_forward_axis,
                    jump=template.jump,
                    sprint=template.sprint,
                )
            elif ((template.post_action_until_landing and not observed_landing
                   and tick <= template.pre_action_forward_ticks + 20)
                  or (not template.post_action_until_landing
                      and tick <= template.pre_action_forward_ticks
                                  + template.post_action_ticks)):
                movement = MovementV1(
                    forward=template.post_action_axis,
                    sprint=(template.sprint if template.post_action_sprint is None
                            else template.post_action_sprint)
                               and template.post_action_axis == 1,
                )
            else:
                movement = MovementV1()
            command = MotionCommandTick(
                movement, _required_yaw(request.direction),
            )
        commands.append(command)
        projected = project_movement_command(
            current, command.movement,
            movement_yaw_radians=command.required_movement_yaw_radians,
        )
        if projected.status is not ProjectionStatus.READY or projected.tick_input is None:
            incomplete = SolveResult(
                SolveStatus.UNSUPPORTED, candidates_evaluated=0,
                reasons=projected.reasons,
            )
            break
        calculated = physics_step(current, projected.tick_input, world, JAVA_1_21_RULESET)
        dependencies.update(calculated.dependencies)
        if (observed_landing and request.continuation is not None
                and calculated.status is CalculationStatus.OK
                and calculated.next_state is not None
                and math.hypot(*calculated.next_state.velocity_blocks_per_tick[::2]) * 20.0
                    > request.continuation.entry_window.maximum_speed_blocks_per_second + 1.0e-9):
            # The next segment can require braking. Do not blindly append one
            # forward tick after every landing; predict the real input first.
            command = MotionCommandTick(MovementV1(), _required_yaw(request.exit_direction))
            commands[-1] = command
            projected = project_movement_command(current, command.movement,
                movement_yaw_radians=command.required_movement_yaw_radians)
            if projected.status is not ProjectionStatus.READY or projected.tick_input is None:
                incomplete = SolveResult(SolveStatus.UNSUPPORTED, reasons=projected.reasons)
                break
            calculated = physics_step(current, projected.tick_input, world, JAVA_1_21_RULESET)
            dependencies.update(calculated.dependencies)
        if calculated.status is CalculationStatus.NEEDS_WORLD:
            incomplete = SolveResult(
                SolveStatus.NEEDS_WORLD, candidates_evaluated=0,
                missing_cells=calculated.missing_cells,
                reasons=("trajectory_world_incomplete",),
            )
            break
        if calculated.status is CalculationStatus.UNSUPPORTED:
            incomplete = SolveResult(
                SolveStatus.UNSUPPORTED, candidates_evaluated=0,
                reasons=calculated.unsupported_reasons,
            )
            break
        if calculated.status is not CalculationStatus.OK or calculated.next_state is None:
            incomplete = SolveResult(
                SolveStatus.INVALID_INPUT, candidates_evaluated=0,
                reasons=calculated.invalid_reasons or ("physics_step_invalid",),
            )
            break
        inputs.append(projected.tick_input)
        events.append(calculated.events)
        assert calculated.resource_update is not None
        resource_reasons.update(calculated.resource_update.incomplete_reasons)
        current = calculated.next_state
        states.append(current)
        if not current.on_ground:
            observed_airborne = True
        if observed_airborne and current.on_ground:
            observed_landing = True
        if (observed_landing and request.exit_direction is not None
                and exit_motion_applied >= request.exit_motion_ticks
                and (request.continuation is None or request.continuation.accepts(current))):
            break
        if observed_landing and request.exit_direction is None:
            horizontal_speed = math.hypot(
                current.velocity_blocks_per_tick[0],
                current.velocity_blocks_per_tick[2],
            )
            if horizontal_speed <= _STABLE_SPEED_LIMIT_PER_TICK + 1.0e-9:
                break
    return _AirRollout(tuple(commands), tuple(inputs), tuple(states), tuple(events),
                       tuple(sorted(dependencies)), tuple(sorted(resource_reasons)), incomplete)


def _ranked_air_rollouts(anchor, world, request, *, physics_step=None):
    from mc2p.motion_nav.actions.registry import solving_action_spec
    from mc2p.motion_nav.actions.contracts import AirTemplateOrder
    order = solving_action_spec(request.kind).template_order
    templates = request.policy.templates
    # Try walk-off first at every drop height, independent of landing sight.
    # False preserves the legacy order for drops higher than one block.
    if (order is AirTemplateOrder.FORWARD_FIRST
            or (order is AirTemplateOrder.WALK_OFF_FIRST
                and (request.walk_off_first_all_drop_heights
                     or math.isclose(anchor.physics_state.position[1] - request.landing.surface_y,
                                     1.0, abs_tol=1.0e-7)))):
        # Sort templates only; each rollout and its full proof stay lazy.
        # Python's stable sort preserves configuration order for equal keys.
        templates = sorted(templates, key=lambda template: (
            template.pre_action_forward_ticks,
            {1: 0, 0: 1, -1: 2}[template.post_action_axis],
            -template.post_action_ticks if template.post_action_axis == 1
            else template.post_action_ticks if template.post_action_axis == -1
            else 0,
        ))
        for template in templates[:request.max_candidates]:
            yield _rollout_air_template(
                anchor, world, request, template, physics_step=physics_step)
        return
    if request.continuation is None or order is not AirTemplateOrder.CONTINUATION:
        for template in templates[:request.max_candidates]:
            yield _rollout_air_template(
                anchor, world, request, template, physics_step=physics_step)
        return
    # Ranking is pure, deterministic and bounded. Unknown or unsafe candidates
    # are not promoted into proofs. Full release/late-start proofs follow rank.
    continuation = request.continuation
    ranked = []
    for index, template in enumerate(templates[:request.max_candidates]):
        rollout = _rollout_air_template(
            anchor, world, request, template, physics_step=physics_step)
        if (rollout.failure is not None
                and rollout.failure.status is SolveStatus.UNSUPPORTED
                and not _trajectory_is_unsupported(rollout.failure.reasons)):
            yield rollout
            return
        valid = rollout.failure is None and validate_gap_trajectory(
            rollout.states, rollout.events, request).accepted
        progress = continuation.progress(rollout.states[-1].position)
        remaining = max(0.0, continuation.entry_window.maximum_longitudinal_offset_blocks - progress)
        cruise_per_tick = max(.01, continuation.entry_window.maximum_speed_blocks_per_second / 20.0)
        common_target_ticks = len(rollout.commands) + remaining / cruise_per_tick
        reverse = sum(c.movement.forward < 0 for c in rollout.commands)
        idle = sum(c.movement == MovementV1() for c in rollout.commands)
        ranked.append(((not valid, common_target_ticks, reverse, idle, index), rollout))
    for _, rollout in sorted(ranked, key=lambda item: item[0]):
        yield rollout


def solve_air_transition(
        anchor: StateAnchor, world: PhysicsWorldView,
        request: AirTransitionSolveRequest) -> SolveResult:
    if type(request) is not AirTransitionSolveRequest:
        raise ContractViolation("air transition solver requires a typed request")
    physics_step, read_cells = _memoized_step()
    result = _solve_air_transition(anchor, world, request, physics_step)
    if result.status is SolveStatus.SOLVED:
        return result
    return replace(result, read_cells=read_cells())


def _solve_air_transition(anchor, world, request, physics_step):
    primary = _solve_air_transition_once(anchor, world, request, physics_step)
    if (request.allow_stable_exit_fallback
            and primary.status is SolveStatus.NO_SOLUTION_WITHIN_SEARCH
            and primary.reasons
            and primary.reasons[0] in ("validated_candidates_failed", "release_recovery_not_safe")):
        fallback_request = replace(
            request, exit_direction=None, exit_motion_ticks=0, allow_stable_exit_fallback=False,
        )
        fallback = _solve_air_transition_once(anchor, world, fallback_request, physics_step)
        if fallback.status is SolveStatus.SOLVED:
            return replace(fallback, candidates_evaluated=(
                primary.candidates_evaluated + fallback.candidates_evaluated))
    return primary


def _solve_air_transition_once(anchor, world, request, physics_step):
    from mc2p.motion_nav.actions.registry import solving_action_spec
    from mc2p.motion_nav.actions.contracts import AirTemplateOrder
    spec = solving_action_spec(request.kind)
    rejected = check_motion_entry(anchor, world, request)
    if rejected is not None:
        return rejected
    evaluated = 0
    saw_validation_failure = False
    saw_release_recovery_failure = False
    saw_damage_budget_failure = False
    saw_missing_cells: set[BlockPos] = set()
    candidate_failures: list[tuple[str, ...]] = []

    def failed_search(status, reason, missing_cells=()):
        details = tuple(
            f"candidate_{index}:{detail}"
            for index, reasons in enumerate(candidate_failures, 1)
            for detail in reasons
        )
        return SolveResult(status, candidates_evaluated=evaluated,
                           missing_cells=missing_cells, reasons=(reason, *details))

    for rollout in _ranked_air_rollouts(
            anchor, world, request, physics_step=physics_step):
        evaluated += 1
        commands, inputs = rollout.commands, rollout.inputs
        trajectory, step_events = rollout.states, rollout.events
        dependencies, resource_reasons = set(rollout.dependencies), set(rollout.resource_reasons)
        incomplete = rollout.failure
        if incomplete is not None:
            if incomplete.status is SolveStatus.NEEDS_WORLD:
                saw_missing_cells.update(incomplete.missing_cells)
                candidate_failures.append(incomplete.reasons)
                continue
            if (incomplete.status is SolveStatus.UNSUPPORTED
                    and _trajectory_is_unsupported(incomplete.reasons)):
                saw_validation_failure = True
                candidate_failures.append(incomplete.reasons)
                continue
            return replace(incomplete, candidates_evaluated=evaluated)
        validation = validate_gap_trajectory(trajectory, step_events, request)
        if not validation.accepted:
            saw_validation_failure = True
            candidate_failures.append(validation.reasons)
            continue
        maximum_expected_damage = _trajectory_damage_points(trajectory)
        if not request.damage_budget.allows(
                maximum_expected_damage,
                health_points=anchor.health_points,
                absorption_points=anchor.absorption_points):
            saw_damage_budget_failure = True
            candidate_failures.append(("damage_budget_exceeded",))
            continue
        preloaded_tail = _preloaded_tail_for_commands(trajectory, commands, request)
        if request.policy.preloaded_air_tail and preloaded_tail is None:
            saw_validation_failure = True
            candidate_failures.append(("preloaded_tail_not_bounded",))
            continue
        recovery = _release_recovery_evidence(
            trajectory, world, request, preloaded_tail, physics_step=physics_step)
        if (recovery.status is SolveStatus.NO_SOLUTION_WITHIN_SEARCH
                or (recovery.status is SolveStatus.UNSUPPORTED
                    and _trajectory_is_unsupported(recovery.reasons))):
            saw_release_recovery_failure = True
            candidate_failures.append(recovery.reasons)
            continue
        if recovery.status is not None:
            return SolveResult(
                recovery.status, candidates_evaluated=evaluated,
                missing_cells=recovery.missing_cells, reasons=recovery.reasons,
            )
        if (len(recovery.fallback_tails) != len(trajectory)
                or len(recovery.safe_indices) != len(commands)):
            saw_release_recovery_failure = True
            candidate_failures.append(("release_recovery_not_safe",))
            continue
        dependencies.update(recovery.dependencies)
        resource_reasons.update(recovery.resource_incomplete_reasons)
        (delayed_variants, delayed_dependencies, delayed_resource_reasons,
         delayed_failure) = _prove_delayed_starts(
            anchor, tuple(commands), world, request,
            physics_step=physics_step, reject_unsupported_trajectory=True,
        )
        if delayed_failure is not None:
            if delayed_failure.status in {
                    SolveStatus.NEEDS_STATE,
                    SolveStatus.NO_SOLUTION_WITHIN_SEARCH}:
                saw_validation_failure = True
                candidate_failures.append(delayed_failure.reasons)
                continue
            return SolveResult(
                delayed_failure.status,
                candidates_evaluated=evaluated,
                missing_cells=delayed_failure.missing_cells,
                reasons=delayed_failure.reasons,
            )
        dependencies.update(delayed_dependencies)
        resource_reasons.update(delayed_resource_reasons)
        maximum_expected_damage = max((
            maximum_expected_damage,
            *(_trajectory_damage_points(variant.trajectory)
              for variant in delayed_variants),
        ))
        if not request.damage_budget.allows(
                maximum_expected_damage,
                health_points=anchor.health_points,
                absorption_points=anchor.absorption_points):
            saw_damage_budget_failure = True
            candidate_failures.append(("damage_budget_exceeded",))
            continue
        proof = VerifiedMotionResult(
            request.policy.solver_id, request.policy,
            JAVA_1_21_RULESET.ruleset_id, _PROJECTION_ID,
            anchor.observation_sequence_id, anchor.movement_tick_id,
            anchor.physics_state, tuple(commands), tuple(inputs), trajectory,
            step_events, trajectory[-1], request.landing,
            recovery.safe_indices,
            tuple(sorted(dependencies)), tuple(sorted(resource_reasons)),
            CandidateExecutionWindow(request.execution_window.earliest_start_tick,
                                     request.execution_window.earliest_start_tick + len(delayed_variants)),
            request.direction,
            request.exit_direction, request.exit_motion_ticks,
            delayed_variants, request.kind, maximum_expected_damage,
            request.damage_budget,
            recovery_horizon_ticks=request.recovery_horizon_ticks,
            continuation=request.continuation,
            fallback_candidates=request.fallback_candidates,
            fallback_tails=recovery.fallback_tails,
            preloaded_tail=preloaded_tail,
        )
        return SolveResult(
            SolveStatus.SOLVED, proof=proof,
            candidates_evaluated=(min(len(request.policy.templates), request.max_candidates)
                                  if request.continuation is not None
                                  and spec.template_order is AirTemplateOrder.CONTINUATION else evaluated),
        )
    if evaluated < len(request.policy.templates) and evaluated >= request.max_candidates:
        return failed_search(SolveStatus.BUDGET_EXHAUSTED, "candidate_budget")
    if saw_damage_budget_failure:
        return failed_search(SolveStatus.NO_SOLUTION_WITHIN_SEARCH, "damage_budget_exceeded")
    if saw_missing_cells:
        return failed_search(
            SolveStatus.NEEDS_WORLD, "trajectory_world_incomplete",
            tuple(sorted(saw_missing_cells)),
        )
    return failed_search(
        SolveStatus.NO_SOLUTION_WITHIN_SEARCH,
        ("release_recovery_not_safe" if saw_release_recovery_failure else
         "validated_candidates_failed" if saw_validation_failure else "empty_candidate_space"),
    )


def solve_prepared_air_transition(
        anchor: StateAnchor,
        world: PhysicsWorldView,
        request: AirTransitionSolveRequest,
        entry_prefix: tuple[MotionCommandTick, ...]) -> SolveResult:
    """Solve at the entry predicted by one already-selected short ground prefix."""
    return _prepare_air_transition(anchor, world, request, entry_prefix)


def _prepare_air_transition(
        anchor: StateAnchor,
        world: PhysicsWorldView,
        request: AirTransitionSolveRequest,
        entry_prefix: tuple[MotionCommandTick, ...], *,
        revalidate_proof: VerifiedMotionResult | None = None) -> SolveResult:
    """Predict one prefix for either search or unchanged-command revalidation.

    The original anchor remains the only observation. The conditional anchor
    below is local to pure calculation and never authorizes the prefix.
    """
    if (type(anchor) is not StateAnchor or type(world) is not PhysicsWorldView
            or type(request) is not AirTransitionSolveRequest
            or type(entry_prefix) is not tuple
            or len(entry_prefix) > _MAX_PREPARED_ENTRY_PREFIX_TICKS
            or any(type(command) is not MotionCommandTick
                   for command in entry_prefix)):
        raise ContractViolation("motion preparation requires typed bounded inputs")
    entry_check = check_motion_entry(anchor, world, request)
    if entry_check is not None:
        return entry_check
    earliest = anchor.movement_tick_id + len(entry_prefix) + 1
    if (request.execution_window.earliest_start_tick != earliest
            or request.execution_window.latest_start_tick >= earliest + maximum_start_ticks(
                request.kind)):
        return SolveResult(
            SolveStatus.INVALID_INPUT,
            reasons=("preparation_execution_window_detached",),
        )
    if not entry_prefix:
        return solve_air_transition(anchor, world, request)
    current = anchor.physics_state
    trajectory = [current]
    inputs: list[TickInput] = []
    dependencies: set[BlockPos] = set()
    resource_reasons: set[str] = set()
    # As in the delayed-start prelude, JumpUp may slide along a step side
    # while grounded at its anchor height. Other kinds retain only their
    # neutral, fixed-look stopped-contact exception. All later checks remain.
    ground_wall_contact = _allows_ground_wall_contact(request)
    neutral_fixed_look = all(
        command.movement == MovementV1()
        and _angle_error(command.required_movement_yaw_radians,
                         anchor.physics_state.yaw_radians) <= 1.0e-9
        for command in entry_prefix
    )
    for command in entry_prefix:
        if (command.movement.jump
                or _angle_error(command.required_movement_yaw_radians,
                                anchor.physics_state.yaw_radians) > 1.0e-9):
            return SolveResult(
                SolveStatus.INVALID_INPUT,
                reasons=("preparation_requires_ground_input_and_fixed_look",),
            )
        projected = project_movement_command(
            current, command.movement,
            movement_yaw_radians=command.required_movement_yaw_radians,
        )
        if projected.status is not ProjectionStatus.READY or projected.tick_input is None:
            return SolveResult(SolveStatus.UNSUPPORTED, reasons=projected.reasons)
        calculated = step(current, projected.tick_input, world, JAVA_1_21_RULESET)
        dependencies.update(calculated.dependencies)
        if calculated.status is CalculationStatus.NEEDS_WORLD:
            return SolveResult(
                SolveStatus.NEEDS_WORLD, missing_cells=calculated.missing_cells,
                reasons=("preparation_world_incomplete",),
            )
        if calculated.status is CalculationStatus.UNSUPPORTED:
            return SolveResult(
                SolveStatus.UNSUPPORTED, reasons=calculated.unsupported_reasons,
                read_cells=tuple(sorted(dependencies)),
            )
        if calculated.status is not CalculationStatus.OK or calculated.next_state is None:
            return SolveResult(
                SolveStatus.INVALID_INPUT,
                reasons=calculated.invalid_reasons or ("preparation_physics_invalid",),
            )
        current = calculated.next_state
        if not current.on_ground:
            return SolveResult(
                SolveStatus.NEEDS_STATE,
                reasons=("preparation_left_ground_support",),
                read_cells=tuple(sorted(dependencies)),
            )
        if (current.horizontal_collision
                and not (math.isclose(
                    current.position[1], anchor.physics_state.position[1],
                    abs_tol=1.0e-7,
                ) if ground_wall_contact else neutral_fixed_look and math.hypot(
                    current.velocity_blocks_per_tick[0],
                    current.velocity_blocks_per_tick[2]) <= 1.0e-9)):
            return SolveResult(
                SolveStatus.HARD_CONFLICT,
                reasons=("preparation_horizontal_collision",),
                read_cells=tuple(sorted(dependencies)),
            )
        assert calculated.resource_update is not None
        resource_reasons.update(calculated.resource_update.incomplete_reasons)
        inputs.append(projected.tick_input)
        trajectory.append(current)
    preparation = VerifiedMotionPreparation(
        anchor, entry_prefix, tuple(inputs), tuple(trajectory),
        tuple(sorted(dependencies)), tuple(sorted(resource_reasons)),
    )
    # This conditional state is not published as a fresh observation and never
    # increments the observation ID or the input ledger's actual applied range.
    predicted_entry = replace(
        anchor, movement_tick_id=current.movement_tick_id, physics_state=current,
    )
    solved = (revalidate_air_transition(
                  revalidate_proof, predicted_entry, world, request.execution_window)
              if revalidate_proof is not None else
              solve_air_transition(predicted_entry, world, request))
    if solved.status is not SolveStatus.SOLVED:
        return replace(solved, read_cells=tuple(sorted(dependencies | set(solved.read_cells))))
    assert solved.proof is not None
    proof = replace(
        solved.proof,
        preparation=preparation,
        world_dependencies=tuple(sorted(
            set(solved.proof.world_dependencies) | dependencies,
        )),
        resource_incomplete_reasons=tuple(sorted(
            set(solved.proof.resource_incomplete_reasons) | resource_reasons,
        )),
    )
    return replace(solved, proof=proof)


DEFAULT_AIR_TRANSITION_POLICIES = load_air_transition_solver_policies(
    Path(__file__).parents[2]
    / "config" / "motion-navigation" / "verified-height-transitions-v1.json"
)
