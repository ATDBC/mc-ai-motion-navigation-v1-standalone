"""Shared stand-point geometry and navigation goal regions."""
from __future__ import annotations

from enum import StrEnum
import math

from mc2p.contracts.common import ContractViolation
from mc2p.contracts.observation import Vec3V0
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
from mc2p.motion_nav.world_model import Aabb


class StandoffHeight(StrEnum):
    SPAN_SELF_AND_STAND = "span_self_and_stand"
    AT_STAND = "at_stand"


def stable_attack_position(
    self_position: Vec3V0,
    target_relative_position: Vec3V0,
    stand_distance_blocks: float = 2.5,
) -> Vec3V0:
    if type(self_position) is not Vec3V0 or type(target_relative_position) is not Vec3V0:
        raise ContractViolation("stable attack position requires typed vectors")
    if (type(stand_distance_blocks) not in (int, float) or isinstance(stand_distance_blocks, bool)
            or not math.isfinite(stand_distance_blocks) or stand_distance_blocks <= 0):
        raise ContractViolation("stable attack distance must be positive and finite")
    length = math.hypot(target_relative_position.x, target_relative_position.z)
    if length == 0:
        raise ContractViolation("stable attack direction has zero horizontal length")
    target_x = self_position.x + target_relative_position.x
    target_z = self_position.z + target_relative_position.z
    return Vec3V0(
        target_x - target_relative_position.x / length * stand_distance_blocks,
        self_position.y + target_relative_position.y,
        target_z - target_relative_position.z / length * stand_distance_blocks,
    )


def standoff_point(self_position: Vec3V0, target_relative_position: Vec3V0,
                   distance_blocks: float) -> Vec3V0:
    return stable_attack_position(self_position, target_relative_position, distance_blocks)


def standoff_region(stand: Vec3V0, self_position: Vec3V0, *,
                    half_extent_blocks: float, height: StandoffHeight) -> GoalState:
    if height is StandoffHeight.SPAN_SELF_AND_STAND:
        min_y = min(self_position.y, stand.y) - .1
        max_y = max(self_position.y, stand.y) + .1
    elif height is StandoffHeight.AT_STAND:
        min_y, max_y = stand.y - .1, stand.y + .1
    else:
        raise ContractViolation("invalid standoff height")
    return GoalState(
        Aabb(
            stand.x - half_extent_blocks, min_y, stand.z - half_extent_blocks,
            stand.x + half_extent_blocks, max_y, stand.z + half_extent_blocks,
        ),
        GoalSupport.SOLID,
        frozenset({MovementMode.WALK}),
        frozenset({"standing"}),
        .6,
    )


def standoff_goal(self_position: Vec3V0, target_relative_position: Vec3V0, *,
                  distance_blocks: float, half_extent_blocks: float,
                  height: StandoffHeight) -> tuple[Vec3V0, GoalState]:
    stand = standoff_point(self_position, target_relative_position, distance_blocks)
    return stand, standoff_region(
        stand, self_position, half_extent_blocks=half_extent_blocks, height=height,
    )
