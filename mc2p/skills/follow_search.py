"""Known-map observation points for a lost follow target."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Literal

from mc2p.contracts.observation import Vec3V0
from mc2p.motion_nav.world_model import CellFact, CellKnowledge, WorldView


SHORT_LOSS_HOLD_NS = 2_000_000_000
SHORT_LOSS_IDLE_NS = 500_000_000
SEARCH_MAX_DURATION_NS = 30_000_000_000
SEARCH_MAX_DISTANCE_BLOCKS = 24.0
SEARCH_SWEEP_TICKS = 12
SEARCH_VANTAGE_PAUSE_TICKS = 8
SEARCH_VANTAGE_TIMEOUT_NS = 6_000_000_000
SEARCH_MAX_RADIUS_BLOCKS = 8


FollowSearchPhase = Literal[
    "short_loss", "going_to_last_seen", "searching_vantages", "target_lost_waiting",
]


@dataclass(frozen=True, slots=True)
class SearchVantage:
    cell: tuple[int, int, int]
    position: Vec3V0
    aim_position: Vec3V0
    score: float
    unknown_neighbors: int


def sweep_aim_point(
    own_position: Vec3V0, eye_height: float,
    base_direction: tuple[float, float] | None,
    fallback_yaw_degrees: float, sweep_step: int,
) -> Vec3V0:
    yaw = (fallback_yaw_degrees if base_direction is None
           else math.degrees(math.atan2(-base_direction[0], base_direction[1])))
    angle = math.radians(yaw + (0., 55., -55.)[sweep_step % 3])
    return Vec3V0(own_position.x - 4. * math.sin(angle),
                 own_position.y + eye_height, own_position.z + 4. * math.cos(angle))


def _passable(fact: CellFact) -> bool:
    return (fact.knowledge is CellKnowledge.AIR
            or (fact.block is not None and not fact.block.fluid
                and fact.block.collision_kind == "empty"))


def _standing_position(world: WorldView, x: int, y: int, z: int) -> Vec3V0 | None:
    support_cell = x, y - 1, z
    support = world.cell(support_cell)
    block = support.block
    if (support.knowledge is not CellKnowledge.BLOCK or block is None or block.fluid
            or block.collision_kind in {"empty", "unsupported"}):
        return None
    if not (_passable(world.cell((x, y, z))) and _passable(world.cell((x, y + 1, z)))):
        return None
    center_x, center_z = x + .5, z + .5
    tops = [box.max_y for box in block.world_boxes(support_cell)
            if box.min_x <= center_x <= box.max_x and box.min_z <= center_z <= box.max_z]
    if not tops or max(tops) > y:
        return None
    return Vec3V0(center_x, max(tops), center_z)


def select_search_vantage(
    world: WorldView, own_position: Vec3V0, last_seen_position: Vec3V0,
    last_seen_direction: tuple[float, float] | None, visited_cells: set[tuple[int, int, int]],
    *, max_radius_blocks: int = SEARCH_MAX_RADIUS_BLOCKS,
) -> SearchVantage | None:
    """Rank known standing points by proximity, heading, and unexplored sightlines."""
    last_x, last_y, last_z = map(math.floor, (
        last_seen_position.x, last_seen_position.y, last_seen_position.z,
    ))
    dx, dz = last_seen_direction or (0., 0.)
    best = None
    for x in range(last_x - max_radius_blocks, last_x + max_radius_blocks + 1):
        for z in range(last_z - max_radius_blocks, last_z + max_radius_blocks + 1):
            own_distance = math.hypot(x + .5 - own_position.x, z + .5 - own_position.z)
            if own_distance < 1.5 or any(math.hypot(x - vx, z - vz) < 1.5
                                         for vx, _, vz in visited_cells):
                continue
            offset_x, offset_z = x + .5 - last_seen_position.x, z + .5 - last_seen_position.z
            distance = math.hypot(offset_x, offset_z)
            forward = offset_x * dx + offset_z * dz
            alignment = forward / distance if distance else 0.
            for y in range(last_y - 2, last_y + 3):
                cell = x, y, z
                position = _standing_position(world, *cell)
                if position is None:
                    continue
                unknowns = [(ox, oz) for ox in range(-2, 3) for oz in range(-2, 3)
                            if (ox or oz) and world.cell((x + ox, y + 1, z + oz)).knowledge
                            is CellKnowledge.UNKNOWN]
                if not unknowns and not (.5 <= distance <= 6. and alignment >= .5):
                    continue
                height_difference = position.y - last_seen_position.y
                score = (1.5 * max(0., alignment) + .16 * len(unknowns)
                         - .45 * math.hypot(distance, height_difference) - .2 * own_distance)
                if best is not None and score <= best.score:
                    continue
                if unknowns:
                    ox, oz = max(unknowns, key=lambda offset: (
                        (offset[0] * dx + offset[1] * dz) / math.hypot(*offset),
                        -math.hypot(*offset),
                    ))
                    aim = Vec3V0(position.x + ox, y + 1.5, position.z + oz)
                else:
                    aim = sweep_aim_point(position, 1.62, last_seen_direction, 0., 0)
                best = SearchVantage(cell, position, aim, score, len(unknowns))
    return best
