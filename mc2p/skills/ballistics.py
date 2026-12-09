"""Nominal Minecraft 1.21 arrow aim and clearance through known space."""
from __future__ import annotations

from collections.abc import Mapping
from functools import lru_cache
import json
import math
from pathlib import Path

from mc2p.motion_nav.world_model import BlockPos, CellKnowledge, WorldView
from mc2p.skills.projectile_motion import (
    ARROW_DRAG, ARROW_GRAVITY, arrow_hit_fraction, arrow_step, segment_box_entry,
)
from mc2p.skills.ranged_shot import BOW_MAX_FLIGHT_TICKS, AimBlock, AimRequest, AimSolution, FireMode, RangedProfile
from mc2p.skills.threat_spatial_risk import arrow_cover_block


_WEAPONS_CONFIG = Path(__file__).resolve().parents[2] / "config/combat/weapons-v1.json"
# PersistentProjectileEntity's shooter constructor subtracts 0.1f from eye Y.
_ARROW_SPAWN_BELOW_EYE = 0.10000000149011612
Point = tuple[float, float, float]
Box = tuple[float, float, float, float, float, float]


def load_ranged_profiles(path: Path = _WEAPONS_CONFIG) -> dict[str, RangedProfile]:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data["schema_version"] != "mc2p.weapons.v1":
        raise ValueError("unsupported weapon configuration")
    profiles = {}
    for entry in data.get("ranged_weapons", ()):
        fields = {name: value for name, value in entry.items() if name != "sources"}
        fields["ammo_item_ids"] = tuple(fields["ammo_item_ids"])
        fields["fire_mode"] = FireMode(fields.get("fire_mode", FireMode.RELEASE))
        profile = RangedProfile(**fields)
        if profile.item_id in profiles:
            raise ValueError(f"duplicate ranged profile: {profile.item_id}")
        profiles[profile.item_id] = profile
    return profiles


@lru_cache(maxsize=1)
def _default_ranged_profiles() -> dict[str, RangedProfile]:
    return load_ranged_profiles()


def ranged_profile_for(item_id: str | None) -> RangedProfile | None:
    return _default_ranged_profiles().get(item_id)


def _arrival_time(point: Point, drift: Point, reach: float, growth: float) -> float | None:
    """First time the growing radius reaches the linearly moving point."""
    x, y, z = point
    dx, dy, dz = drift
    c = x*x + y*y + z*z - reach*reach
    if c <= 0.0:
        return 0.0
    b = x*dx + y*dy + z*dz - reach*growth
    a = dx*dx + dy*dy + dz*dz - growth*growth
    discriminant = b*b - a*c
    if discriminant < 0.0:
        return None
    denominator = -b + math.sqrt(discriminant)
    return c / denominator if denominator > 0.0 else None


def _box_arrival_time(
    center: Point, drift: Point, half_size: Point, reach: float, growth: float,
) -> float | None:
    # As the box moves, the nearest point to the origin is piecewise linear.
    # Its slope changes only when a face crosses one of the origin's axes.
    breaks = [0.0, 1.0]
    for c, d, half in zip(center, drift, half_size):
        if d:
            for edge in (c - half, c + half):
                crossing = -edge / d
                if 0.0 < crossing < 1.0:
                    breaks.append(crossing)
    breaks.sort()
    for start, end in zip(breaks, breaks[1:]):
        mid = (start + end) * 0.5
        point, slope = [], []
        for c, d, half in zip(center, drift, half_size):
            relative = c + d * mid
            if abs(relative) <= half:
                point.append(0.0)
                slope.append(0.0)
            else:
                point.append(c + d * start - math.copysign(half, relative))
                slope.append(d)
        offset = _arrival_time(tuple(point), tuple(slope), reach + growth * start, growth)
        if offset is not None and offset <= end - start:
            return start + offset
    return None


def _intercept(
    offset: Point, vx: float, vz: float, speed: float, max_ticks: int, inherited: Point,
    *, half_size: Point | None = None,
) -> tuple[float, Point] | None:
    # At time t the arrow is on a sphere with radius speed * sum(drag**i),
    # centered below the origin by the gravity accumulated through arrow_step.
    # Within each tick both terms are linear. Solve for the first contact
    # with the led target and recover the corresponding low-arc yaw and pitch.
    x, y, z = offset
    reach = drop = drop_rate = 0.0
    growth = speed
    for tick in range(max_ticks):
        travel = reach / speed
        drag = growth / speed
        ix, iy, iz = inherited
        center = (x + vx * tick - ix * travel, y + drop - iy * travel, z + vz * tick - iz * travel)
        drift = (vx - ix * drag, drop_rate - iy * drag, vz - iz * drag)
        if half_size is None:
            fraction = _arrival_time(center, drift, reach, growth)
        else:
            fraction = _box_arrival_time(center, drift, half_size, reach, growth)
        if fraction is not None and fraction <= 1.0:
            point = tuple(c + d * fraction for c, d in zip(center, drift))
            if half_size is not None:
                point = tuple(math.copysign(max(0.0, abs(c) - half), c)
                              for c, half in zip(point, half_size))
            return tick + fraction, point
        reach += growth
        drop += drop_rate
        growth *= ARROW_DRAG
        drop_rate = drop_rate * ARROW_DRAG + ARROW_GRAVITY
    return None


class _ShotLine:
    """Capture unknown cells while arrow_cover_block owns the full-cube test."""

    def __init__(self, world: WorldView) -> None:
        self.world = world
        self.last_cell: BlockPos | None = None
        self.unknown: BlockPos | None = None

    def cell(self, position: BlockPos):
        fact = self.world.cell(position)
        self.last_cell = position
        if self.unknown is None and fact.knowledge is CellKnowledge.UNKNOWN:
            self.unknown = position
        return fact

    def _cover_at(self, point: Point) -> BlockPos | None:
        # The cover ray excludes its origin and endpoint boundary. Enter this
        # point's voxel from +X so the shared rule also tests an isolated voxel.
        x, y, z = point
        column = math.floor(x)
        if self.last_cell == (column, math.floor(y), math.floor(z)):
            return None
        return arrow_cover_block(self, (column + 1.5, y, z), point, 0.0)

    def obstruction(self, start: Point, end: Point) -> tuple[AimBlock, BlockPos | None]:
        solid = self._cover_at(start)
        if solid is None and self.unknown is None:
            solid = arrow_cover_block(self, start, end, 0.0)
        if solid is None and self.unknown is None:
            solid = self._cover_at(end)
        if self.unknown is not None:
            return AimBlock.UNKNOWN_CELL, self.unknown
        if solid is not None:
            return AimBlock.BLOCK, solid
        return AimBlock.CLEAR, None


def _point_at(start: Point, end: Point, fraction: float) -> Point:
    return tuple(a + (b - a) * fraction for a, b in zip(start, end))


def _voxel_entry(start: Point, end: Point, cell: BlockPos) -> Point:
    entry = 0.0
    for lo, a, b in zip(cell, start, end):
        if a != b:
            entry = max(entry, (lo + (b < a) - a) / (b - a))
    return _point_at(start, end, min(entry, 1.0))


def _target_entry(
    start: Point, end: Point, box: Box, vx: float, vz: float, age: int,
) -> float | None:
    if vx or vz:
        # Sweep in the target's frame so the target moves throughout the tick.
        start = (start[0] - vx * age, start[1], start[2] - vz * age)
        end = (end[0] - vx * (age + 1), end[1], end[2] - vz * (age + 1))
    return segment_box_entry(start, end, box)


def solve_aim(
    request: AimRequest, world: WorldView, entities: Mapping[str, Box], *,
    target_identity: str | None, launch_angles: tuple[float, float] | None = None,
) -> AimSolution:
    """Aim a zero-spread launch at a horizontally led target.

    When supplied, launch_angles checks the already observed camera direction
    before release using the same collision sweep.
    """
    x, y, z = request.shooter_eye
    origin = (x, y - _ARROW_SPAWN_BELOW_EYE, z)
    out_of_range = AimSolution(0.0, 0.0, 0, origin, 0, AimBlock.OUT_OF_RANGE)
    speed = request.launch_speed
    if speed <= 0.0 or request.max_flight_ticks <= 0:
        return out_of_range

    box = request.target_box
    vx, _, vz = request.target_velocity
    age = request.sample_age_ticks
    offset = ((box[0] + box[3]) * 0.5 - origin[0] + vx * age,
              (box[1] + box[4]) * 0.5 - origin[1],
              (box[2] + box[5]) * 0.5 - origin[2] + vz * age)
    inherited = request.shooter_velocity
    intercept = _intercept(offset, vx, vz, speed, request.max_flight_ticks, inherited)
    if intercept is None:
        half_size = tuple((box[i + 3] - box[i]) * 0.5 for i in range(3))
        intercept = _intercept(offset, vx, vz, speed, request.max_flight_ticks, inherited,
                               half_size=half_size)
        if intercept is None:
            return out_of_range

    time, (dx, dy, dz) = intercept
    yaw = math.atan2(-dx, dz)
    pitch = math.atan2(-dy, math.hypot(dx, dz))
    yaw_degrees, pitch_degrees = math.degrees(yaw), math.degrees(pitch)
    if launch_angles is not None:
        yaw_degrees, pitch_degrees = launch_angles
        yaw, pitch = map(math.radians, launch_angles)
    lead_ticks = age + math.ceil(time)
    # BowItem.shoot passes roll=0. The mean of vanilla's spread is zero.
    horizontal = speed * math.cos(pitch)
    velocity = (inherited[0] - math.sin(yaw) * horizontal, inherited[1] - math.sin(pitch) * speed,
                inherited[2] + math.cos(yaw) * horizontal)
    blockers = tuple((identity, bounds) for identity, bounds in entities.items()
                     if identity != target_identity)
    line = _ShotLine(world)
    start = origin
    for tick in range(1, request.max_flight_ticks + 1):
        end, velocity = arrow_step(start, velocity)
        target = _target_entry(start, end, box, vx, vz, age + tick - 1)
        fraction = math.inf if target is None else target
        blocking_entity = None
        for identity, bounds in blockers:
            hit = arrow_hit_fraction(start, end, bounds)
            if hit is not None and hit < fraction:
                fraction, blocking_entity = hit, identity
        impact = end if fraction == math.inf else _point_at(start, end, fraction)
        block, cell = line.obstruction(start, impact)
        if cell is not None:
            return AimSolution(yaw_degrees, pitch_degrees, tick,
                               _voxel_entry(start, impact, cell), lead_ticks, block)
        if blocking_entity is not None:
            return AimSolution(yaw_degrees, pitch_degrees, tick, impact, lead_ticks,
                               AimBlock.ENTITY, blocking_entity)
        if target is not None:
            return AimSolution(yaw_degrees, pitch_degrees, tick, impact, lead_ticks,
                               AimBlock.CLEAR)
        start = end
    return out_of_range


def shot_clear_from(
    eye: Point, target_box: Box, target_velocity: Point,
    world: WorldView, entities: Mapping[str, Box], *, profile: RangedProfile,
    target_identity: str | None = None, sample_age_ticks: int = 0,
) -> AimSolution:
    """Check a full draw from a stationary stand."""
    return solve_aim(
        AimRequest(eye, profile.full_launch_speed, target_box, target_velocity, sample_age_ticks,
                   BOW_MAX_FLIGHT_TICKS),
        world, entities, target_identity=target_identity,
    )
