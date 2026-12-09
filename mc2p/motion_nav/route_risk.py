"""Read-only checks of a complete route and the next proposed body input.

Positions use blocks, velocities use blocks/tick, and preview ticks are
relative to the supplied observation. Unknown future input stays unknown.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
import math
from typing import Protocol

from mc2p.contracts.common import ContractViolation

Position = tuple[float, float, float]
Movement = tuple[int, int, bool, bool, bool]
Preview = tuple[tuple[int, Position], ...]


class RouteRiskDisposition(StrEnum):
    ALLOW = "allow"
    PREFER_REPLAN = "prefer_replan"
    RETREAT_REQUIRED = "retreat_required"
    UNSUPPORTED = "unsupported"


class RouteRiskHook(StrEnum):
    ADMISSION = "admission"
    EXECUTION = "execution"


class RouteRiskUnsupported(StrEnum):
    ACTIVE_AIR = "active_air_action_not_supported"
    PROBE = "active_probe_not_supported"
    ACQUISITION = "precondition_acquisition_not_supported"


def _finite_tuple(value, length):
    return (type(value) is tuple and len(value) == length
            and all(type(item) in (int, float) and math.isfinite(item) for item in value))


@dataclass(frozen=True, slots=True)
class RouteRiskInput:
    world_session: str
    observation_sequence: int
    movement_tick: int | None
    evaluated_at_ns: int
    position: Position
    velocity_blocks_per_tick: Position
    body_box: tuple[float, float, float, float, float, float]
    on_ground: bool
    mode: str
    fact_basis: str
    hook: RouteRiskHook
    route_id: str | None
    route_revision: int | None
    action_index: int | None
    action_kinds: tuple[str, ...]
    route_geometry: tuple[tuple[Position, ...], ...]
    preview: Preview
    timing_quality: str
    unknown_after_tick: int | None
    proposed_movement: Movement | None = None

    def __post_init__(self):
        if (type(self.hook) is not RouteRiskHook
                or not _finite_tuple(self.position, 3)
                or not _finite_tuple(self.velocity_blocks_per_tick, 3)
                or not _finite_tuple(self.body_box, 6)
                or type(self.on_ground) is not bool
                or type(self.fact_basis) is not str
                or not self.world_session or type(self.world_session) is not str
                or type(self.mode) is not str
                or self.timing_quality not in {"exact", "estimated", "unknown"}):
            raise ContractViolation("route risk body and provenance must be immutable basic values")
        for value in (self.observation_sequence, self.evaluated_at_ns,
                      self.movement_tick, self.route_revision, self.action_index,
                      self.unknown_after_tick):
            if value is not None and (type(value) is not int or value < 0):
                raise ContractViolation("route risk identity ticks must be nonnegative")
        if (type(self.action_kinds) is not tuple
                or any(type(kind) is not str for kind in self.action_kinds)
                or type(self.route_geometry) is not tuple
                or any(type(part) is not tuple or not part
                       or any(not _finite_tuple(point, 3) for point in part)
                       for part in self.route_geometry)
                or len(self.action_kinds) != len(self.route_geometry)):
            raise ContractViolation("route risk requires complete immutable geometry")
        if (type(self.preview) is not tuple or not self.preview
                or self.preview[0] != (0, self.position)
                or any(type(sample) is not tuple or len(sample) != 2
                       or type(sample[0]) is not int or not 0 <= sample[0] <= 40
                       or not _finite_tuple(sample[1], 3) for sample in self.preview)
                or any(a[0] >= b[0] for a, b in zip(self.preview, self.preview[1:]))):
            raise ContractViolation("route risk preview must start at observed relative tick zero")
        movement = self.proposed_movement
        if (movement is not None and (type(movement) is not tuple or len(movement) != 5
                or any(type(axis) is not int or axis not in (-1, 0, 1) for axis in movement[:2])
                or any(type(flag) is not bool for flag in movement[2:]))):
            raise ContractViolation("route risk input must carry basic movement values")


@dataclass(frozen=True, slots=True)
class RouteRiskVerdict:
    disposition: RouteRiskDisposition
    reason: str = ""

    def __post_init__(self):
        if type(self.disposition) is not RouteRiskDisposition or type(self.reason) is not str:
            raise ContractViolation("route risk callback must return a typed verdict")


@dataclass(frozen=True, slots=True)
class RouteRiskSignal:
    hook: RouteRiskHook
    disposition: RouteRiskDisposition
    reason: str
    fact_basis: str
    world_session: str
    observation_sequence: int
    movement_tick: int | None
    route_id: str | None
    route_revision: int | None
    action_index: int | None
    body_owner_id: str = ""


class RouteRiskPolicy(Protocol):
    """A callback must not reenter navigation or advance a backend."""
    def __call__(self, request: RouteRiskInput) -> RouteRiskVerdict: ...


def complete_route_geometry(route, initial_position=None):
    """Preserve every action, including admission connections and exact tails."""
    from mc2p.motion_nav.actions.registry import action_spec
    parts = []
    kinds = []
    fixed = route.fixed_route
    previous = (initial_position if fixed is None else
        (fixed.points[0].x, fixed.points[0].y, fixed.points[0].z))
    if previous is None:
        raise ContractViolation("route geometry requires its initial body position")
    for action in route.action_route.actions:
        spec = action_spec(action)
        fixed = getattr(action, "fixed_route", None)
        points = (tuple((point.x, point.y, point.z) for point in fixed.points)
                  if fixed is not None else (previous, spec.segment_end_position(action)))
        parts.append(points)
        kinds.append(spec.kind_name)
        previous = points[-1]
    return tuple(kinds), tuple(parts)


def admission_preview(frame, route, profile, ground_modes=None):
    """Use existing ground prediction; this is an estimate, never a score ETA."""
    from mc2p.motion_nav.ground_motion import (
        PlanarBodyState, predict_ground, world_direction_control,
    )
    kinds, geometry = complete_route_geometry(route, frame.body.position)
    initial = (0, frame.body.position)
    first_plan = getattr(route.action_route.actions[0], "traversal_plan", None)
    if (first_plan is not None
            and first_plan.trajectory[0].position == frame.body.position):
        samples = tuple((tick, state.position)
            for tick, state in enumerate(first_plan.trajectory[:41]))
        # The stored proof contains physical ticks, independently of search
        # scores. It is only an estimate from this observation's full state.
        return samples, "estimated", (None if len(samples) == 41 else len(samples) - 1)
    if (any(kind != "walk" for kind in kinds) or not frame.body.is_on_ground
            or any(abs(point[1] - frame.body.position[1]) > 1.e-9
                   for part in geometry for point in part)):
        return (initial,), "unknown", 0
    # Each step uses the existing calibrated ground predictor. Steering is a
    # time estimate only; it neither validates nor changes execution geometry.
    points = []
    profiles = []
    from mc2p.motion_nav.movement_transition import MovementMode
    for action, part in zip(route.action_route.actions, geometry):
        mode = MovementMode.WALK if action.transition is None else action.transition.mode
        if mode is MovementMode.WALK:
            active_profile = profile
        elif ground_modes is None or mode not in ground_modes.modes:
            return (initial,), "unknown", 0
        else:
            active_profile = ground_modes.require(mode).motion
        points.extend(part[1:])
        profiles.extend([active_profile] * (len(part) - 1))
    state = PlanarBodyState(frame.body.position[0], frame.body.position[2],
        frame.body.velocity_blocks_per_second[0], frame.body.velocity_blocks_per_second[2],
        frame.body.yaw_radians)
    samples = [initial]
    target = 0
    for tick in range(1, 41):
        while target < len(points) and math.hypot(points[target][0] - state.x,
                                                 points[target][2] - state.z) <= .2:
            target += 1
        dx, dz = ((0., 0.) if target == len(points) else
                  (points[target][0] - state.x, points[target][2] - state.z))
        length = math.hypot(dx, dz)
        control = world_direction_control(dx / length if length else 0.,
            dz / length if length else 0., state.yaw_radians)
        active_profile = profiles[min(target, len(profiles) - 1)]
        state = predict_ground(state, (control,), active_profile)[-1]
        samples.append((tick, (state.x, frame.body.position[1], state.z)))
    return tuple(samples), "estimated", None


def execution_preview(frame, anchor, movement, look):
    """Replay the actual one-tick proposal; later controller choices are unknown."""
    from dataclasses import replace
    from mc2p.motion_nav.online_motion import ProjectionStatus, project_movement_command
    from mc2p.motion_nav.physics_adapter import PhysicsWorldView
    from mc2p.motion_nav.physics_1_21 import step
    from mc2p.motion_nav.physics_types import CalculationStatus, JAVA_1_21_RULESET
    initial = (0, frame.body.position)
    if (movement is None or anchor is None
            or anchor.observation_sequence_id != frame.body.sequence_id
            or anchor.session != frame.session):
        return (initial,), "unknown", 0
    state = anchor.physics_state
    if state.position != frame.body.position:
        return (initial,), "unknown", 0
    if look is not None:
        state = replace(state, yaw_radians=state.yaw_radians + math.radians(look.yaw_delta_degrees))
    projected = project_movement_command(state, movement)
    if projected.status is not ProjectionStatus.READY:
        return (initial,), "unknown", 0
    result = step(state, projected.tick_input, PhysicsWorldView(frame.world, JAVA_1_21_RULESET),
                  JAVA_1_21_RULESET)
    if result.status is not CalculationStatus.OK or result.next_state is None:
        return (initial,), "unknown", 0
    return (initial, (1, result.next_state.position)), "estimated", 1
