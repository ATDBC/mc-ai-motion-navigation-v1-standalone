"""Small immutable contracts shared by motion proof and later handoff stages.

This module declares which bounded control pattern a caller permits as a
fallback.  It does not choose a successor, own a worker, or grant execution
authority.
"""
from __future__ import annotations

from dataclasses import dataclass, fields, replace
from enum import StrEnum
import math
from mc2p.contracts.action_v1 import MovementV1
from mc2p.contracts.common import ContractViolation, require_identifier, require_nonnegative_int
from mc2p.contracts.motion_activation import validate_frozen_value
from mc2p.motion_nav.online_motion import CandidateExecutionWindow
from mc2p.motion_nav.physics_types import PhysicsState, TickInput
from mc2p.motion_nav.world_model import BlockPos

def _optional_pickle_state(value, field_name, absent_value=None):
    """Keep the existing slot state unchanged when an optional field is absent."""
    state = [getattr(value, item.name) for item in fields(value)]
    if getattr(value, field_name) == absent_value:
        state.pop()
    return state


def _restore_optional_pickle_state(value, state, field_name, absent_value=None):
    for item, content in zip(fields(value), state):
        object.__setattr__(value, item.name, content)
    if len(state) < len(fields(value)):
        object.__setattr__(value, field_name, absent_value)


@dataclass(frozen=True, slots=True)
class PreloadedMotionTail:
    """Client inputs after a sampled jump, counted in movement ticks."""

    movement: MovementV1
    jump_command_index: int
    tick_count: int
    movement_yaw_radians: float
    start_tick_offset: int = 1

    def __post_init__(self):
        validate_frozen_value(self)
        if (type(self.movement) is not MovementV1
                or self.movement != MovementV1(forward=1, sprint=True)):
            raise ContractViolation("preloaded tail requires forward sprint without jump")
        require_nonnegative_int(self.jump_command_index, "preloaded jump command index")
        if (type(self.start_tick_offset) is not int or self.start_tick_offset != 1
                or type(self.tick_count) is not int or not 1 <= self.tick_count <= 20
                or type(self.movement_yaw_radians) not in (int, float)
                or not math.isfinite(float(self.movement_yaw_radians))):
            raise ContractViolation("preloaded tail requires +1 start and 1..20 ticks")

    @property
    def end_boundary_index(self):
        return self.jump_command_index + self.start_tick_offset + self.tick_count

    def remaining_ticks(self, boundary_index):
        if self.jump_command_index < boundary_index < self.end_boundary_index:
            return self.end_boundary_index - boundary_index
        return 0


class FallbackTerminalMode(StrEnum):
    STANDARD_SUPPORT = "standard_support"


class FallbackYawMode(StrEnum):
    EXACT = "exact"
    PRESERVE_CURRENT = "preserve_current"


@dataclass(frozen=True, slots=True)
class FallbackCandidate:
    candidate_id: str
    tick_input: TickInput
    maximum_ticks: int = 40
    terminal_mode: FallbackTerminalMode = FallbackTerminalMode.STANDARD_SUPPORT
    yaw_mode: FallbackYawMode = FallbackYawMode.EXACT

    def __post_init__(self) -> None:
        validate_frozen_value(self)
        require_identifier(self.candidate_id, "fallback candidate id")
        if type(self.tick_input) is not TickInput:
            raise ContractViolation("fallback candidate requires an exact tick input")
        if type(self.terminal_mode) is not FallbackTerminalMode:
            raise ContractViolation("fallback candidate requires a typed terminal mode")
        if type(self.yaw_mode) is not FallbackYawMode:
            raise ContractViolation("fallback candidate requires a typed yaw mode")
        if (self.yaw_mode is FallbackYawMode.PRESERVE_CURRENT
                and (self.tick_input.movement_yaw_radians != 0.0
                     or math.copysign(
                         1.0, self.tick_input.movement_yaw_radians) < 0.0)):
            raise ContractViolation(
                "preserve-current fallback requires the canonical zero yaw placeholder")
        require_nonnegative_int(self.maximum_ticks, "fallback maximum ticks")
        if not 1 <= self.maximum_ticks <= 40:
            raise ContractViolation("fallback maximum ticks must be within 1..40")

    def materialize(self, state: PhysicsState) -> TickInput:
        if type(state) is not PhysicsState:
            raise ContractViolation("fallback materialization requires a physics state")
        return (self.tick_input if self.yaw_mode is FallbackYawMode.EXACT else
                replace(self.tick_input,
                        movement_yaw_radians=state.yaw_radians))

    def matches_materialized(self, value: TickInput, state: PhysicsState) -> bool:
        return type(value) is TickInput and value == self.materialize(state)


def neutral_fallback(yaw_radians: float) -> FallbackCandidate:
    return FallbackCandidate(
        "neutral",
        TickInput(0.0, 0.0, False, False, False, float(yaw_radians)),
    )


def preserve_current_neutral_fallback() -> FallbackCandidate:
    return FallbackCandidate(
        "neutral",
        TickInput(0.0, 0.0, False, False, False, 0.0),
        yaw_mode=FallbackYawMode.PRESERVE_CURRENT,
    )


def validate_fallback_candidates(candidates: tuple[FallbackCandidate, ...]) -> None:
    if (type(candidates) is not tuple or not 1 <= len(candidates) <= 3
            or any(type(candidate) is not FallbackCandidate for candidate in candidates)):
        raise ContractViolation("fallback candidates must be a bounded typed tuple")
    identities = tuple(candidate.candidate_id for candidate in candidates)
    controls = tuple((candidate.tick_input, candidate.yaw_mode) for candidate in candidates)
    if len(set(identities)) != len(identities) or len(set(controls)) != len(controls):
        raise ContractViolation("fallback candidates must have unique identities and inputs")


def fallback_terminal_body_ready(candidate: FallbackCandidate,
                                 state: PhysicsState) -> bool:
    if type(candidate) is not FallbackCandidate or type(state) is not PhysicsState:
        raise ContractViolation("fallback terminal rule requires typed values")
    speed = math.hypot(state.velocity_blocks_per_tick[0],
                       state.velocity_blocks_per_tick[2])
    return state.on_ground and speed <= 1.0e-9


@dataclass(frozen=True, slots=True)
class FallbackTailProof:
    """An exact immediate fallback segment for one parent boundary."""

    boundary_index: int
    recovery_boundary_index: int
    candidate: FallbackCandidate
    inputs: tuple[TickInput, ...]
    trajectory: tuple[PhysicsState, ...]
    dependencies: tuple[BlockPos, ...]
    resource_incomplete_reasons: tuple[str, ...]
    expected_damage_points: float
    preloaded_inputs: tuple[TickInput, ...] = ()

    def __getstate__(self):
        return _optional_pickle_state(self, "preloaded_inputs", ())

    def __setstate__(self, state):
        _restore_optional_pickle_state(self, state, "preloaded_inputs", ())

    def __post_init__(self) -> None:
        validate_frozen_value(self)
        require_nonnegative_int(self.boundary_index, "fallback boundary index")
        require_nonnegative_int(self.recovery_boundary_index, "fallback recovery boundary index")
        if self.recovery_boundary_index != self.boundary_index:
            raise ContractViolation("fallback recovery must start at its boundary")
        if (type(self.candidate) is not FallbackCandidate
                or type(self.inputs) is not tuple
                or not 1 <= len(self.inputs) <= self.candidate.maximum_ticks
                or any(type(value) is not TickInput for value in self.inputs)
                or type(self.trajectory) is not tuple
                or len(self.trajectory) != len(self.inputs) + 1
                or any(type(value) is not PhysicsState for value in self.trajectory)):
            raise ContractViolation("fallback tail requires a bounded exact replay")
        if type(self.preloaded_inputs) is not tuple:
            raise ContractViolation("fallback preloaded inputs must be an exact bounded prefix")
        prefix_count = len(self.preloaded_inputs)
        if (prefix_count > 20 or prefix_count > len(self.inputs)
                or self.inputs[:prefix_count] != self.preloaded_inputs
                or any(type(value) is not TickInput for value in self.preloaded_inputs)):
            raise ContractViolation("fallback preloaded inputs must be an exact bounded prefix")
        if any(not self.candidate.matches_materialized(value, self.trajectory[index])
               for index, value in enumerate(self.inputs) if index >= prefix_count):
            raise ContractViolation("fallback tail inputs differ from the selected candidate")
        first = self.trajectory[0]
        if any(
                state.session != first.session
                or state.movement_tick_id != first.movement_tick_id + index
                for index, state in enumerate(self.trajectory)):
            raise ContractViolation("fallback tail trajectory is not contiguous")
        if not fallback_terminal_body_ready(self.candidate, self.trajectory[-1]):
            raise ContractViolation("fallback tail terminal body is not safely stopped")
        if self.dependencies != tuple(sorted(set(self.dependencies))):
            raise ContractViolation("fallback dependencies must be ordered and unique")
        if self.resource_incomplete_reasons != tuple(sorted(set(
                self.resource_incomplete_reasons))):
            raise ContractViolation("fallback resource reasons must be ordered and unique")
        if (type(self.expected_damage_points) not in (int, float)
                or not math.isfinite(float(self.expected_damage_points))
                or self.expected_damage_points < 0.0):
            raise ContractViolation("fallback expected damage must be finite and nonnegative")


@dataclass(frozen=True, slots=True)
class ProvenFallbackSelection:
    candidate: FallbackCandidate
    generation_id: str
    owner_id: str
    route_id: str
    action_index: int
    input_start_index: int | None
    first_effect_tick: int | None
    permitted_window: CandidateExecutionWindow | None

    def __post_init__(self) -> None:
        validate_frozen_value(self)
        if type(self.candidate) is not FallbackCandidate:
            raise ContractViolation("proved fallback selection requires its declared candidate")
        require_identifier(self.generation_id, "fallback generation id")
        require_identifier(self.owner_id, "fallback owner id")
        require_identifier(self.route_id, "fallback route id")
        require_nonnegative_int(self.action_index, "fallback action index")
        applied = self.input_start_index is not None
        if applied != (self.first_effect_tick is not None) or applied != (self.permitted_window is not None):
            raise ContractViolation("fallback effect index, tick and window must be present together")
        if applied:
            require_nonnegative_int(self.input_start_index, "fallback input start index")
            require_nonnegative_int(self.first_effect_tick, "fallback first effect tick")
            if type(self.permitted_window) is not CandidateExecutionWindow:
                raise ContractViolation("proved fallback selection requires a typed window")
            if (self.permitted_window.earliest_start_tick != self.first_effect_tick
                    or self.permitted_window.latest_start_tick != self.first_effect_tick):
                raise ContractViolation("proved fallback window must name the exact first effect tick")

    @property
    def applied(self) -> bool:
        return self.input_start_index is not None
