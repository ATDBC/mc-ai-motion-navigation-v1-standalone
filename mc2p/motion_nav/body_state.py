"""Body classification and shape declarations shared by motion consumers."""
from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
import math
from types import MappingProxyType
from typing import TYPE_CHECKING, Callable, Mapping

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.physics_types import PhysicsState

if TYPE_CHECKING:
    from mc2p.motion_nav.movement_transition import MovementMode
    from mc2p.motion_nav.runtime_adapter import BodyState
    from mc2p.motion_nav.support_surfaces import SurfaceNodeId
    from mc2p.motion_nav.world_model import BlockPos, WorldView


POSE_HEIGHTS: Mapping[str, float] = MappingProxyType({
    "standing": 1.8,
    "crouching": 1.5,
    "swimming": .6,
    "fall_flying": .6,
    "spin_attack": .6,
    "sleeping": .2,
    "dying": .2,
})

# These are separate consumer contracts even where their current values agree.
OBSERVATION_POSES = frozenset({
    "standing", "crouching", "swimming", "fall_flying", "spin_attack",
    "sleeping", "dying",
})
PHYSICS_POSES = frozenset({"standing", "crouching", "swimming"})
PLANNING_POSES = frozenset({"standing", "crouching", "swimming"})
EVIDENCE_POSES = frozenset({"standing", "crouching", "swimming"})


class BodyStateKind(StrEnum):
    GROUND = "ground"
    AIR = "air"
    SWIMMING = "swimming"
    SUBMERGED = "submerged"
    CLIMBING = "climbing"
    FALL_FLYING = "fall_flying"
    FLYING = "flying"


@dataclass(frozen=True, slots=True)
class RecoveryCandidate:
    """Data-only first segment; braking and standing are evaluated by safety."""

    name: str
    group: str
    movement: MovementV1
    yaw_radians: float | None = None
    until_landing: bool = True


_AIR_RECOVERY_CANDIDATES = (
    RecoveryCandidate("neutral", "neutral", MovementV1()),
    *(RecoveryCandidate(f"air_{index}", "air16", MovementV1(forward=1),
                        index * math.pi / 8) for index in range(16)),
)
_GROUND_RECOVERY_CANDIDATES = (
    *_AIR_RECOVERY_CANDIDATES,
    RecoveryCandidate("ground_neutral", "ground", MovementV1(), until_landing=False),
    RecoveryCandidate("ground_brake", "ground", MovementV1(sneak=True), until_landing=False),
    *(RecoveryCandidate(f"ground_sneak_{forward}_{strafe}", "ground_sneak",
                        MovementV1(forward=forward, strafe=strafe, sneak=True),
                        until_landing=False)
      for forward, strafe in ((-1, 0), (1, 0), (0, -1), (0, 1),
                              (-1, -1), (-1, 1), (1, -1), (1, 1))),
)


@dataclass(frozen=True, slots=True)
class BodyStateDeclaration:
    """Static state facts and queries; consumers also check accepted poses.

    For example GROUND with a sleeping pose still fails the physics pose gate.
    """

    physics_supported: bool
    pose_heights: Mapping[str, float]
    observed_mode: Callable[[BodyState], MovementMode | None]
    start_surface: Callable[
        [WorldView, BodyState], tuple[SurfaceNodeId | None, tuple[BlockPos, ...]]
    ]
    can_start_route: Callable[[BodyState], bool]
    recovery_candidates: tuple[RecoveryCandidate, ...] = ()


def _b08_mode(body: BodyState) -> MovementMode | None:
    from mc2p.motion_nav.ground_modes import _observed_b08_ground_mode
    return _observed_b08_ground_mode(body)


def _solid_start_surface(
    world: WorldView, body: BodyState,
) -> tuple[SurfaceNodeId | None, tuple[BlockPos, ...]]:
    from mc2p.motion_nav.support_surfaces import _solid_surface_for_body
    return _solid_surface_for_body(world, body.position, body.body_box)


def _on_ground_route_entry(body: BodyState) -> bool:
    return body.is_on_ground


# 特殊状态沿用地面的模式、选面和入口判断是现有行为，不代表支持；加能力时只改该状态声明。
BODY_STATE_DECLARATIONS: Mapping[BodyStateKind, BodyStateDeclaration] = MappingProxyType({
    BodyStateKind.GROUND: BodyStateDeclaration(
        True, POSE_HEIGHTS, _b08_mode, _solid_start_surface, _on_ground_route_entry,
        _GROUND_RECOVERY_CANDIDATES,
    ),
    BodyStateKind.AIR: BodyStateDeclaration(
        True, POSE_HEIGHTS, _b08_mode, _solid_start_surface, _on_ground_route_entry,
        _AIR_RECOVERY_CANDIDATES,
    ),
    BodyStateKind.SWIMMING: BodyStateDeclaration(
        False, POSE_HEIGHTS, _b08_mode, _solid_start_surface, _on_ground_route_entry,
    ),
    BodyStateKind.SUBMERGED: BodyStateDeclaration(
        False, POSE_HEIGHTS, _b08_mode, _solid_start_surface, _on_ground_route_entry,
    ),
    BodyStateKind.CLIMBING: BodyStateDeclaration(
        False, POSE_HEIGHTS, _b08_mode, _solid_start_surface, _on_ground_route_entry,
    ),
    BodyStateKind.FALL_FLYING: BodyStateDeclaration(
        False, POSE_HEIGHTS, _b08_mode, _solid_start_surface, _on_ground_route_entry,
    ),
    BodyStateKind.FLYING: BodyStateDeclaration(
        False, POSE_HEIGHTS, _b08_mode, _solid_start_surface, _on_ground_route_entry,
    ),
})


def classify_body_state(state: BodyState | PhysicsState) -> BodyStateKind:
    """Classify existing facts; a crawling pose alone does not imply swimming.

    Special flags take precedence over ground contact in the existing physics
    rejection order. Classification does not prove support or physical safety.
    """
    if isinstance(state, PhysicsState):
        swimming = state.swimming
        submerged = state.submerged_in_water
        climbing = state.climbing
        fall_flying = state.fall_flying
        flying = state.flying
        on_ground = state.on_ground
    else:
        swimming = state.is_swimming
        submerged = state.is_submerged_in_water
        climbing = state.is_climbing
        fall_flying = state.is_fall_flying
        flying = state.is_flying
        on_ground = state.is_on_ground
    if swimming:
        return BodyStateKind.SWIMMING
    if submerged:
        return BodyStateKind.SUBMERGED
    if climbing:
        return BodyStateKind.CLIMBING
    if fall_flying:
        return BodyStateKind.FALL_FLYING
    if flying:
        return BodyStateKind.FLYING
    return BodyStateKind.GROUND if on_ground else BodyStateKind.AIR
