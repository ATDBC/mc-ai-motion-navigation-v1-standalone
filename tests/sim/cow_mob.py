"""Opt-in adult-cow panic fixture for D173 melee gauge; no production imports.

Values follow D:/My_project/mc_ai/.tmp/d173/vanilla-facts.md (Minecraft 1.21
yarn jar: CowEntity.initGoals, EscapeDangerGoal(mob, 2.0),
NoPenaltyTargeting.find(mob, 5, 4), LivingEntity). Never reads config/combat/
or config/interaction/.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import random

from tests.sim.hostile_mobs import EPS, _box, _move

# Adult cow dimensions from Minecraft 1.21 EntityType.COW (0.9F x 1.4F).
COW_SIZE = (0.9, 1.4, 0.9)
COW_MAX_HEALTH = 10.0
COW_MOVEMENT_SPEED = 0.2
COW_PANIC_SPEED_MULTIPLIER = 2.0
# EscapeDangerGoal checks getRecentDamageSource() (40 ticks after last damage).
COW_PANIC_DURATION_TICKS = 40
# NoPenaltyTargeting.find(mob, 5, 4): horizontal radius 5 blocks.
COW_PANIC_RADIUS_BLOCKS = 5.0
# Vanilla ground slipperiness 0.6 * air drag 0.91 = 0.546; steady panicked speed
# (0.2 * 2.0)^2 / (1 - 0.546) = 0.16 / 0.454 ~= 0.3524 blocks/tick.
COW_GROUND_DRAG = 0.6 * 0.91
COW_AIR_DRAG = 0.91
COW_PANIC_GROUND_ACCEL = (COW_MOVEMENT_SPEED * COW_PANIC_SPEED_MULTIPLIER) ** 2
COW_KNOCKBACK_STRENGTH = 0.4
COW_KNOCKBACK_HORIZONTAL_RETENTION = 0.6
COW_ARRIVAL_RADIUS_BLOCKS = 0.5


@dataclass(slots=True)
class CowState:
    """Mutable simulation state for one adult cow."""
    position: tuple[float, float, float]
    velocity: tuple[float, float, float] = (0., 0., 0.)
    move_velocity: tuple[float, float] = (0., 0.)
    impulse: tuple[float, float, float] = (0., 0., 0.)
    health: float = COW_MAX_HEALTH
    hurt: int = 0
    immunity: int = 0
    panic_until_tick: int = -1
    destination: tuple[float, float, float] | None = None
    destinations_chosen: int = 0


def knock_back_cow(
    cow: CowState,
    attacker_position: tuple[float, float, float],
    strength: float = COW_KNOCKBACK_STRENGTH,
) -> tuple[float, float, float]:
    """Apply melee knockback impulse to a cow, matching zombie knockback."""
    dx = cow.position[0] - attacker_position[0]
    dz = cow.position[2] - attacker_position[2]
    length = math.hypot(dx, dz)
    away = (dx / length, dz / length) if length > EPS else (0., 1.)
    cow.impulse = (
        cow.impulse[0] / 2 + away[0] * strength,
        min(.4, cow.impulse[1] / 2 + strength),
        cow.impulse[2] / 2 + away[1] * strength,
    )
    return cow.impulse


def hurt_cow(
    cow: CowState,
    attacker_position: tuple[float, float, float],
    tick: int,
) -> tuple[float, float, float]:
    """Register damage on a cow: start/extend 40-tick panic window and knock back."""
    cow.hurt = 10
    cow.immunity = 10
    cow.panic_until_tick = tick + COW_PANIC_DURATION_TICKS
    return knock_back_cow(cow, attacker_position)


def _standable_destinations(
    position: tuple[float, float, float],
    scene,
) -> list[tuple[float, float, float]]:
    """Return standable block-center destinations within horizontal 5 blocks."""
    px, py, pz = position
    cy = math.floor(py + 1e-6)
    (x0, x1), (y0, y1), (z0, z1) = scene.volume
    lo_x = max(x0, math.floor(px - COW_PANIC_RADIUS_BLOCKS))
    hi_x = min(x1, math.floor(px + COW_PANIC_RADIUS_BLOCKS))
    lo_z = max(z0, math.floor(pz - COW_PANIC_RADIUS_BLOCKS))
    hi_z = min(z1, math.floor(pz + COW_PANIC_RADIUS_BLOCKS))
    candidates: list[tuple[float, float, float]] = []
    if not (y0 <= cy - 1 and cy + 1 <= y1):
        return candidates
    for cx in range(lo_x, hi_x + 1):
        for cz in range(lo_z, hi_z + 1):
            tx, tz = cx + 0.5, cz + 0.5
            dist = math.hypot(tx - px, tz - pz)
            if dist <= COW_ARRIVAL_RADIUS_BLOCKS or dist > COW_PANIC_RADIUS_BLOCKS + EPS:
                continue
            if (cx, cy - 1, cz) not in scene.solids:
                continue
            if (cx, cy, cz) in scene.solids or (cx, cy + 1, cz) in scene.solids:
                continue
            candidates.append((tx, float(cy), tz))
    return candidates


def pick_cow_destination(
    cow: CowState,
    scene,
    rng: random.Random,
) -> tuple[float, float, float] | None:
    """Pick a deterministic random standable point within 5 horizontal blocks."""
    candidates = _standable_destinations(cow.position, scene)
    if not candidates:
        return None
    choice = candidates[rng.randrange(len(candidates))]
    cow.destination = choice
    cow.destinations_chosen += 1
    return choice


def step_cow(
    cow: CowState,
    tick: int,
    obstacles,
    scene,
    rng: random.Random,
) -> tuple[float, float, float]:
    """Advance one live cow by one movement tick and return actual displacement."""
    cow.hurt = max(0, cow.hurt - 1)
    cow.immunity = max(0, cow.immunity - 1)

    panicking = tick <= cow.panic_until_tick
    airborne = cow.impulse[1] > EPS or (cow.position[1] - math.floor(cow.position[1] + 1e-6)) > 1e-4

    if cow.destination is not None:
        dist_dest = math.hypot(cow.destination[0] - cow.position[0],
                               cow.destination[2] - cow.position[2])
        if dist_dest <= COW_ARRIVAL_RADIUS_BLOCKS:
            cow.destination = None

    if cow.destination is None and panicking:
        pick_cow_destination(cow, scene, rng)

    if cow.destination is not None and not airborne:
        dx = cow.destination[0] - cow.position[0]
        dz = cow.destination[2] - cow.position[2]
        dist = math.hypot(dx, dz)
        ux, uz = (dx / dist, dz / dist) if dist > EPS else (0., 0.)
        mvx = cow.move_velocity[0] * COW_GROUND_DRAG + COW_PANIC_GROUND_ACCEL * ux
        mvz = cow.move_velocity[1] * COW_GROUND_DRAG + COW_PANIC_GROUND_ACCEL * uz
    else:
        drag = COW_AIR_DRAG if airborne else COW_GROUND_DRAG
        mvx = cow.move_velocity[0] * drag
        mvz = cow.move_velocity[1] * drag
        if math.hypot(mvx, mvz) < 1e-4:
            mvx, mvz = 0., 0.
    cow.move_velocity = (mvx, mvz)

    delta = (
        cow.move_velocity[0] + cow.impulse[0],
        cow.impulse[1] - .08,
        cow.move_velocity[1] + cow.impulse[2],
    )
    cow.position, actual = _move(cow.position, COW_SIZE, delta, obstacles)
    cow.velocity = actual
    cow.impulse = (
        cow.impulse[0] * COW_KNOCKBACK_HORIZONTAL_RETENTION if abs(actual[0] - delta[0]) < EPS else 0.,
        actual[1] * .98 if abs(actual[1] - delta[1]) < EPS else 0.,
        cow.impulse[2] * COW_KNOCKBACK_HORIZONTAL_RETENTION if abs(actual[2] - delta[2]) < EPS else 0.,
    )

    hit_wall = abs(actual[0] - delta[0]) > EPS or abs(actual[2] - delta[2]) > EPS
    if hit_wall:
        cow.move_velocity = (0., 0.)
        cow.destination = None
        if panicking:
            pick_cow_destination(cow, scene, rng)

    return actual
