"""Where to stand relative to an entity target (D170 §3.2).

Stands lie on the floor the target stands on.  Candidates are tried in a fixed
order; cross-height targets, walls and cliff edges are not special cases, only
candidates that cannot be stood on or that Reach reported unreachable.  This
module chooses *which* stand; Reach alone decides *when* to submit it.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from enum import StrEnum
import math
from typing import Callable, Iterable

from mc2p.contracts.observation import Vec3V0
from mc2p.motion_nav.goal_motion import GoalMotion
from mc2p.motion_nav.ground_motion import GroundMotionProfile
from mc2p.motion_nav.movement_transition import GoalState
from mc2p.motion_nav.world_model import Aabb
from mc2p.skills.ballistics import Box, Point, shot_clear_from
from mc2p.skills.combat_tactics import RETREAT_EXIT_HYSTERESIS_TICKS
from mc2p.skills.follow_trail import FollowTrail
from mc2p.skills.reach import Destination
from mc2p.skills.ranged_shot import AimBlock, AimSolution, RangedProfile
from mc2p.skills.safe_travel_driver import KnownWorldThreatGeometry
from mc2p.skills.standoff import StandoffHeight, standoff_point, standoff_region
from mc2p.skills.target_track import GroundStatus, TargetEstimate, TargetTrack
from mc2p.skills.threat_spatial_risk import arrow_cover_block

PLATFORM_HALF_EXTENT_BLOCKS = .75
RETREAT_HALF_EXTENT_BLOCKS = .25
STAND_HEIGHT_MATCH_BLOCKS = .6
STAND_STEADY_BLOCKS = .5
_RING_DIRECTIONS = 8
_RETREAT_ANGLE_OFFSETS_RAD = (0.0, math.pi / 4.0, -math.pi / 4.0, math.pi / 2.0, -math.pi / 2.0)
_ESCAPE_MAX_BLOCKS = 16.0
_AIRBORNE_GROUND_SEARCH_DEPTH_BLOCKS = 4
_AIRBORNE_GROUND_MAX_DEPTH_BLOCKS = 8
STAND_KINDS = frozenset(("stand_trail", "stand_line", "stand_line_expanded", "stand_ring", "stand_retreat", "platform"))

SurfaceStatus = Callable[[GoalState], str]
GoalSurface = Callable[[GoalState], tuple[float, float, float] | None]
SightCheck = Callable[[Vec3V0, Vec3V0, float], bool]


def _goal_center(goal: GoalState) -> Vec3V0:
    region = goal.region
    return Vec3V0((region.min_x + region.max_x) / 2, region.min_y + .1,
                  (region.min_z + region.max_z) / 2)


def _keeps_clear_of_zone(
    start: Vec3V0, end: Vec3V0, center: Vec3V0, radius: float, closing_ratio: float,
) -> bool:
    """Check the closest clearance to a zone that grows as its owner can approach."""
    dx, dz = end.x - start.x, end.z - start.z
    ox, oz = start.x - center.x, start.z - center.z
    dy = start.y - center.y
    length = math.hypot(dx, dz)
    if length == 0.0:
        return True
    along = (ox * dx + oz * dz) / length
    across = math.hypot(dy, (ox * dz - oz * dx) / length)
    closest = length if closing_ratio >= 1.0 else min(length, max(
        0.0, closing_ratio * across / math.sqrt(1.0 - closing_ratio**2) - along,
    ))
    clearance = math.hypot(along + closest, across) - closing_ratio * closest
    # Allow a body already inside the zone to move out.
    return clearance >= min(radius, math.hypot(along, across))


@dataclass(frozen=True, slots=True)
class DistanceSpec:
    stand_distance_blocks: float
    arrival_half_extent_blocks: float
    fallback_arrival_half_extent_blocks: float
    resume_distance_blocks: float
    retreat_distance_blocks: float | None
    target_still_displacement_blocks: float
    standoff_source: str
    track_moving_target: bool
    height_policy: str = "last_ground"
    max_stand_to_target_blocks: float | None = None


class StandStatus(StrEnum):
    KEEP = "keep"
    NEW = "new"
    HOLD_POSITION = "hold_position"
    UNAVAILABLE = "unavailable"


@dataclass(frozen=True, slots=True)
class StandDecision:
    status: StandStatus
    destination: Destination | None
    reason: str
    observe_point: Vec3V0 | None = None


@dataclass(frozen=True, slots=True)
class Body:
    position: Vec3V0
    yaw: float
    on_ground: bool


@dataclass(frozen=True, slots=True)
class EscapeThreat:
    position: Vec3V0
    follow_range: float
    height: float


@dataclass(frozen=True, slots=True)
class BowStand:
    destination: Destination | None
    travel_ticks: int
    aim: AimSolution


@dataclass(frozen=True, slots=True)
class _WalkPreview:
    start: Vec3V0
    goal: Vec3V0
    length: float
    horizon: float
    tick_seconds: float
    speed: float
    initial_speed: float
    acceleration: float
    ramp_seconds: float
    ramp_distance: float

    def distance_at(self, tick: float) -> float:
        seconds = tick * self.tick_seconds
        ramp = min(seconds, self.ramp_seconds)
        return min(self.length, self.initial_speed * ramp + .5 * self.acceleration * ramp**2
                   + self.speed * (seconds - ramp))

    def point_at(self, distance: float) -> Vec3V0:
        if distance <= 0:
            return self.start
        if distance >= self.length:
            return self.goal
        part = distance / self.length
        return Vec3V0(self.start.x + (self.goal.x - self.start.x) * part, self.start.y,
                      self.start.z + (self.goal.z - self.start.z) * part)

    def samples(self, end_tick: float) -> Iterable[tuple[float, Vec3V0]]:
        """Interior half-block samples. The caller already knows both endpoints."""
        for step in range(1, math.ceil(self.distance_at(end_tick) / .5)):
            distance = step * .5
            if distance <= self.ramp_distance and self.acceleration:
                seconds = (math.sqrt(self.initial_speed**2 + 2 * self.acceleration * distance)
                           - self.initial_speed) / self.acceleration
            else:
                seconds = self.ramp_seconds + (distance - self.ramp_distance) / self.speed
            yield seconds / self.tick_seconds, self.point_at(distance)


class StandPolicy:
    def __init__(self, spec: DistanceSpec) -> None:
        self.spec = spec
        self.footwork_score_count = 0
        self._footwork_destination: Destination | None = None
        self._last_direction: tuple[float, float] | None = None
        self._pending_urgent: str | None = None
        self.source_counts: dict[str, int] = {}
        self.last_source: str | None = None
        self.motion_static_fallback_reason: str | None = None

    # ---- caller notifications ----
    def clear_footwork(self) -> None:
        self._footwork_destination = None

    def set_spec(self, spec: DistanceSpec) -> None:
        if spec != self.spec:
            self.spec = spec
            self._pending_urgent = "spec_change"

    def note_reacquired(self) -> None:
        self._pending_urgent = self._pending_urgent or "target_reacquired"

    def height_matches(self, a: Vec3V0, b: Vec3V0) -> bool:
        return (self.spec.height_policy != "last_ground"
                or abs(a.y - b.y) <= STAND_HEIGHT_MATCH_BLOCKS)

    def attack_approach(self, body: Body, target: Vec3V0, height: float, *,
                        surface: GoalSurface, sight: SightCheck) -> Destination | None:
        """Choose one observed, standable position in swing range for both routes."""
        heading = math.atan2(body.position.z - target.z, body.position.x - target.x)
        for offset in _RETREAT_ANGLE_OFFSETS_RAD:
            angle = heading + offset
            x = math.floor(target.x + 1.8 * math.cos(angle)) + .5
            z = math.floor(target.z + 1.8 * math.sin(angle)) + .5
            point = Vec3V0(x, target.y, z)
            goal = standoff_region(point, body.position, half_extent_blocks=.3,
                                   height=StandoffHeight.AT_STAND)
            stand = surface(goal)
            if stand is not None and sight(Vec3V0(*stand), target, height):
                return Destination(goal, point, "cover_approach", "cover_approach", urgent=True)
        return None

    def bow_stand(self, body: Body, eye_height: float, world, *,
                  target_box: Box, velocity: Point, sample_age_ticks: int,
                  entities: dict[str, Box], target_identity: str, profile: RangedProfile,
                  flat_reachable: Callable[[Vec3V0, Vec3V0], bool], walk_speed: float,
                  unreachable: tuple = ()) -> BowStand | None:
        """Prefer shooting here, then try the nearest proven local walking stands."""
        if not body.on_ground:
            return None
        origin = body.position

        def clear_from(point):
            return shot_clear_from((point.x, point.y + eye_height, point.z), target_box, velocity,
                                   world, entities, profile=profile, target_identity=target_identity,
                                   sample_age_ticks=sample_age_ticks)

        here = clear_from(origin)
        if here.block is AimBlock.CLEAR:
            return BowStand(None, 0, here)
        directions = ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1))
        x, z = math.floor(origin.x) + .5, math.floor(origin.z) + .5
        candidates = (Vec3V0(x + dx * radius, origin.y, z + dz * radius)
                      for radius in (1, 2, 3) for dx, dz in directions)

        def distance(point):
            return math.hypot(point.x - origin.x, point.z - origin.z)

        for point in sorted(candidates, key=distance):
            goal = self._region(point, body, .2)
            if near_unreachable(goal, unreachable) or not flat_reachable(origin, point):
                continue
            aim = clear_from(point)
            if aim.block is AimBlock.CLEAR:
                destination = Destination(goal, point, "bow_stand", "bow_stand", urgent=True)
                return BowStand(destination, math.ceil(distance(point) / walk_speed), aim)
        return None

    def concealed_approach(self, body: Body, eye, velocity, world, *, walk_speed: float,
                           shared: bool) -> tuple[Destination, bool, int] | None:
        """Try both ends of the known wall, using flat chords and observed shooter motion."""
        origin = (body.position.x, body.position.y, body.position.z)
        wall = arrow_cover_block(world, eye, origin, 1.8)
        if wall is None:
            return None
        across = 0 if abs(eye[0] - origin[0]) > abs(eye[2] - origin[2]) else 2
        along = 2 - across
        near = wall[across] + (-.5 if origin[across] < wall[across] else 1.5)
        geometry = KnownWorldThreatGeometry(world)

        def stand_on_near_side(lateral):
            point = list(origin)
            point[across], point[along] = near, lateral
            return tuple(point)

        def covered_chord(end):
            if not geometry.flat_path((origin, end)):
                return False
            steps = max(1, math.ceil(math.dist(origin, end) * 2))
            return all(arrow_cover_block(world, eye,
                tuple(a + (b-a)*i/steps for a, b in zip(origin, end)), 1.8) is not None
                for i in range(1, steps + 1))

        ends = []
        for side in (-1, 1):
            cell = list(wall)
            for _ in range(8):
                cell[along] += side
                fact = world.cell(tuple(cell))
                if fact.block is None or fact.block.collision_kind != "full_cube":
                    break
            else:
                continue
            end = stand_on_near_side(cell[along] + .5 - side)
            # The adjacent stand must be reachable too, even though we stop short of it.
            outside = stand_on_near_side(cell[along] + .5)
            if not covered_chord(end) or not geometry.flat_path((end, outside)):
                continue
            eta = math.ceil(math.dist(origin, end) / walk_speed)
            # Time to the end's lateral coordinate from observed outward motion.
            outward = velocity[along] * side
            mob_eta = ((outside[along] - eye[along]) * side / outward
                       if outward > .035 else math.inf)
            preferred = eta + 3 < mob_eta < math.inf
            ends.append((not preferred, eta, end))

        common = stand_on_near_side(origin[along])
        ranked = sorted(ends)
        tied = len(ranked) == 2 and ranked[0][0] == ranked[1][0] and ranked[1][1] - ranked[0][1] <= 4
        use_common = (shared and (not ranked or tied) and math.dist(origin, common) > .75
                      and covered_chord(common))
        if use_common:
            point = common
        elif ranked:
            _, _, point = ranked[0]
        else:
            return None
        anchor = Vec3V0(*point)
        goal = standoff_region(anchor, body.position, half_extent_blocks=.18, height=StandoffHeight.AT_STAND)
        return (Destination(goal, anchor, "cover_approach", "concealed_approach", urgent=True),
                use_common, math.ceil(math.dist(origin, point) / walk_speed))

    # ---- decision ----
    def decide(self, estimate: TargetEstimate, track: TargetTrack, body: Body,
               current: Destination | None, *, satisfied: bool, direct: bool,
               surface_status: SurfaceStatus, sight: SightCheck,
               unreachable: tuple = (),
               allow_moving_extrapolation: bool | None = None,
               goal_surface: GoalSurface | None = None,
               keep_motion_when_airborne: bool = False) -> StandDecision:
        spec = self.spec
        if estimate.position is None:
            return StandDecision(StandStatus.UNAVAILABLE, None, "no_target")
        anchor = self._anchor(estimate, track)
        stand_current = (
            current is not None
            and current.kind in STAND_KINDS
            and current.kind != "stand_retreat"
        )
        current_ok = (stand_current and not near_unreachable(current.goal, unreachable)
                      and surface_status(current.goal) != "unavailable"
                      and (current.kind == "platform"
                           or sight(_goal_center(current.goal), estimate.position,
                                    estimate.height_blocks)))
        urgent = self._pending_urgent
        if current_ok and urgent is None and not body.on_ground and current.motion is None:
            return StandDecision(StandStatus.KEEP, current, "self_airborne")
        if (not keep_motion_when_airborne
                and allow_moving_extrapolation is not False
                and current_ok and urgent is None
                and estimate.ground_status is GroundStatus.AIRBORNE
                and math.hypot(anchor.x - current.anchor.x,
                               anchor.z - current.anchor.z) < STAND_STEADY_BLOCKS):
            if current.motion is not None:
                # Stop extrapolating a jumper's motion; hold the last floor stand.
                return StandDecision(StandStatus.NEW, replace(
                    current, motion=None, target_still=True, urgent=True, reason="target_airborne"),
                    "target_airborne")
            return StandDecision(StandStatus.KEEP, current, "target_airborne")
        distance = math.hypot(anchor.x - body.position.x, anchor.z - body.position.z)
        height_match = self.height_matches(body.position, anchor)
        level_changed = stand_current and not self.height_matches(current.anchor, anchor)
        track_moving = (spec.track_moving_target if allow_moving_extrapolation is None
                        else (spec.track_moving_target and allow_moving_extrapolation))
        retreat = (spec.retreat_distance_blocks is not None and height_match
                   and (track_moving or satisfied)
                   and distance <= spec.retreat_distance_blocks)
        moving = track_moving and not estimate.still
        if (current_ok and urgent is None and not level_changed and not retreat
                and satisfied and height_match and current.kind != "platform"):
            hold_distance = (spec.resume_distance_blocks if estimate.still or not track_moving
                             else spec.stand_distance_blocks)
            if distance <= hold_distance + 1.0e-9:
                if moving and direct:
                    # A moving stand keeps its motion fresh; Reach throttles the revision.
                    fresh = self._select(estimate, track, body, anchor, distance, height_match, retreat,
                                         True, surface_status, sight, unreachable, None,
                                         goal_surface=goal_surface)
                    if fresh.destination is not None and fresh.destination.motion is not None:
                        return fresh
                if current.motion is None:
                    return StandDecision(StandStatus.KEEP, current, "holding")
        if (current_ok and urgent is None and not level_changed and not retreat
                and current.motion is None
                and math.dist((anchor.x, anchor.y, anchor.z),
                              (current.anchor.x, current.anchor.y, current.anchor.z)) < STAND_STEADY_BLOCKS):
            if keep_motion_when_airborne and moving and direct:
                fresh = self._select(estimate, track, body, anchor, distance, height_match, retreat,
                                     True, surface_status, sight, unreachable, None,
                                     goal_surface=goal_surface)
                if fresh.destination is not None and fresh.destination.motion is not None:
                    return fresh
            # The stand depends on the robot's position (line, ring); while the
            # target stays put, re-deriving it from a moving robot only churns.
            return StandDecision(StandStatus.KEEP, current, "anchor_steady")
        if urgent is None:
            if not stand_current:
                urgent = "target_selected"
            elif level_changed:
                urgent = "target_changed_level"
            elif not current_ok:
                urgent = "stand_invalid"
            elif self._stand_out_of_reach(current, anchor):
                urgent = "stand_out_of_reach"
        decision = self._select(estimate, track, body, anchor, distance, height_match, retreat,
                                moving and direct, surface_status, sight, unreachable, urgent,
                                goal_surface=goal_surface)
        destination = decision.destination
        if destination is not None:
            self._pending_urgent = None
            if (stand_current and destination.kind != current.kind and not destination.urgent):
                decision = replace(decision, destination=replace(
                    destination, urgent=True, reason="stand_kind_changed"))
        return decision

    def select_retreat(
        self,
        estimate: TargetEstimate,
        track: TargetTrack,
        body: Body,
        current: Destination | None,
        *,
        satisfied: bool,
        surface_status: SurfaceStatus,
        sight: SightCheck,
        band,
        unreachable: tuple = (),
        anchor_offset: tuple[float, float] = (0.0, 0.0),
        goal_surface: GoalSurface | None = None,
        keep_current: bool = True,
        escape_distance: float | None = None,
        flat_reachable: Callable[[Vec3V0, Vec3V0], bool] | None = None,
        escape_avoid_zones: tuple[tuple[Vec3V0, float, float], ...] = (),
    ) -> StandDecision:
        """Pick or hold a known-standable, visible mid-band retreat stand (D173 §9)."""
        if estimate.position is None:
            return StandDecision(StandStatus.HOLD_POSITION, None, "no_target")
        if escape_distance is not None:
            return self._escape_stand(
                estimate.position, body, None if escape_avoid_zones and satisfied else current,
                escape_distance, surface_status,
                flat_reachable, unreachable, escape_avoid_zones,
            )
        anchor = self._anchor(estimate, track)
        retreat_current = keep_current and current is not None and current.kind == "stand_retreat"
        if retreat_current:
            center = _goal_center(current.goal)
            current_ok = (
                not near_unreachable(current.goal, unreachable)
                and surface_status(current.goal) == "available"
                and sight(center, estimate.position, estimate.height_blocks)
            )
            if current_ok and (not satisfied or band.point_safe(center.x - (anchor.x + anchor_offset[0]),
                                                        center.z - (anchor.z + anchor_offset[1]))):
                return StandDecision(StandStatus.KEEP, current, "holding_retreat")
        half = RETREAT_HALF_EXTENT_BLOCKS
        # T379: airborne melee stands may resolve to known support below the target.
        airborne = (estimate.ground_status is GroundStatus.AIRBORNE
                    and self.spec.height_policy == "span_self_and_stand")
        for stand in self.retreat_points(estimate, track, body, band, anchor_offset):
            if airborne and goal_surface is not None:
                goal, status = self._resolve_candidate_goal(
                    stand, body, half, airborne=True, target_y=estimate.position.y,
                    surface_status=surface_status, goal_surface=goal_surface,
                )
                ok = (not near_unreachable(goal, unreachable)
                      and status == "available"
                      and sight(_goal_center(goal), estimate.position, estimate.height_blocks))
            else:
                goal = self._region(stand, body, half)
                ok = (not near_unreachable(goal, unreachable)
                      and surface_status(goal) == "available"
                      and sight(_goal_center(goal), estimate.position, estimate.height_blocks))
            if ok:
                self.source_counts["retreat"] = self.source_counts.get("retreat", 0) + 1
                self.last_source = "retreat"
                return StandDecision(
                    StandStatus.NEW,
                    Destination(
                        goal, anchor, "stand_retreat", "tactics_retreat",
                        urgent=True, motion=None, target_still=True,
                    ),
                    "retreat",
                )
        return StandDecision(StandStatus.HOLD_POSITION, None, "no_retreat_stand")

    def _escape_stand(
        self, anchor: Vec3V0, body: Body, current: Destination | None,
        distance: float, surface_status: SurfaceStatus,
        flat_reachable: Callable[[Vec3V0, Vec3V0], bool] | None, unreachable: tuple,
        avoid_zones: tuple[tuple[Vec3V0, float, float], ...],
        *,
        threats: tuple[EscapeThreat, ...] = (),
        sight: SightCheck | None = None,
    ) -> StandDecision:
        own = body.position
        def available(point, goal, status=None):
            return (all(_keeps_clear_of_zone(own, point, center, radius, closing_ratio)
                        for center, radius, closing_ratio in avoid_zones)
                    and not near_unreachable(goal, unreachable)
                    and (surface_status(goal) if status is None else status) == "available"
                    and (flat_reachable is None or flat_reachable(own, point))
                    )

        def retreat(goal):
            return StandDecision(StandStatus.NEW, Destination(
                goal, anchor, "stand_retreat", "tactics_retreat",
                urgent=True, motion=None, target_still=True,
            ), "retreat")

        dx, dz = own.x - anchor.x, own.z - anchor.z
        heading = math.atan2(dz, dx)
        offsets = _RETREAT_ANGLE_OFFSETS_RAD
        if threats:
            return self._escape_prefix(body, current, threats, sight, surface_status, available, offsets)
        partial_distance, partial_goal = math.hypot(dx, dz), None
        if current is not None and current.kind == "stand_retreat":
            center = _goal_center(current.goal)
            separation = math.hypot(center.x - anchor.x, center.z - anchor.z)
            if separation > partial_distance + .2 and available(center, current.goal):
                if separation >= distance - .15:
                    return StandDecision(StandStatus.KEEP, current, "holding_retreat")
                partial_distance, partial_goal = separation, current.goal

        blocked = []
        if avoid_zones and 0.0 < math.hypot(dx, dz) < distance:
            # Include paths that leave the robot at right angles to the blast
            # bearing, for cases where both outward diagonals meet a threat.
            side = math.acos(math.hypot(dx, dz) / distance)
            offsets = (*offsets[:3], side, -side, *offsets[3:])
        for offset in offsets:
            angle = heading + offset
            x, z = math.cos(angle), math.sin(angle)
            if dx * x + dz * z > distance:
                continue
            point = Vec3V0(anchor.x + distance * x, own.y, anchor.z + distance * z)
            goal = self._region(point, body, RETREAT_HALF_EXTENT_BLOCKS)
            if available(point, goal):
                return retreat(goal)
            blocked.append(point)

        # Even when the full exit is obstructed or unknown, moving along a
        # known prefix can open distance or break sight before detonation.
        if current is not None and partial_goal is current.goal:
            return StandDecision(StandStatus.KEEP, current, "holding_retreat")
        for point in blocked:
            vx, vz = point.x - own.x, point.z - own.z
            length = math.hypot(vx, vz)
            if length <= .75 or dx * vx + dz * vz < 0:
                continue
            for travel in (3.0, 1.5, .75):
                if length <= travel:
                    continue
                end = Vec3V0(own.x + travel * vx / length, own.y, own.z + travel * vz / length)
                separation = math.hypot(end.x - anchor.x, end.z - anchor.z)
                if separation <= partial_distance + .2:
                    continue
                goal = self._region(end, body, RETREAT_HALF_EXTENT_BLOCKS)
                if available(end, goal):
                    partial_distance, partial_goal = separation, goal
                    break
        if partial_goal is not None:
            return retreat(partial_goal)
        if avoid_zones:
            return self._escape_stand(
                anchor, body, current, distance, surface_status, flat_reachable, unreachable, (),
            )
        return StandDecision(StandStatus.HOLD_POSITION, None, "no_retreat_stand")

    def escape(
        self, body: Body, current: Destination | None, threats: tuple[EscapeThreat, ...], *,
        surface_status: SurfaceStatus, flat_reachable: Callable[[Vec3V0, Vec3V0], bool],
        sight: SightCheck, unreachable: tuple,
    ) -> StandDecision:
        if not threats:
            return StandDecision(StandStatus.HOLD_POSITION, None, "no_threat_position")
        return self._escape_stand(
            threats[0].position, body, current, _ESCAPE_MAX_BLOCKS, surface_status, flat_reachable,
            unreachable, (), threats=threats, sight=sight,
        )

    def _escape_prefix(
        self, body, current, threats, sight, surface_status, available, offsets,
    ) -> StandDecision:
        """Choose one proved prefix toward follow range or a sight break."""
        own = body.position
        origins = tuple(math.hypot(own.x - threat.position.x, own.z - threat.position.z)
                        for threat in threats)
        nearest = min(range(len(threats)), key=origins.__getitem__)
        anchor = threats[nearest].position
        bearings = tuple(math.atan2(own.z - threat.position.z, own.x - threat.position.x)
                         for threat in threats)
        dx = sum(math.cos(bearing) for bearing in bearings)
        dz = sum(math.sin(bearing) for bearing in bearings)
        away = math.atan2(dz, dx) if math.hypot(dx, dz) > .001 else bearings[nearest]
        current_center = (_goal_center(current.goal) if current is not None
                          and current.reason == "encounter_retreat" else None)
        current_bearing = (None if current_center is None else
                           math.atan2(current_center.z - own.z, current_center.x - own.x))
        headings = [away + offset for offset in offsets]
        headings.extend(bearings)
        # Tangent directions along block faces can open an exit at the end
        # of a wall even when every outward diagonal meets the wall.
        headings.extend((0., math.pi / 2, math.pi, -math.pi / 2))
        if current_bearing is not None:
            headings.insert(0, current_bearing)
        headings = tuple(dict.fromkeys(round(math.remainder(angle, math.tau), 7) for angle in headings))

        def spacing(point):
            distances = tuple(math.hypot(point.x - threat.position.x, point.z - threat.position.z)
                              for threat in threats)
            clearances = tuple(distance - previous for distance, previous in zip(distances, origins))
            if min(clearances) < -.05 or max(clearances) < .2:
                return None
            outside = sum(distance >= threat.follow_range for distance, threat in zip(distances, threats))
            return outside, min(clearances)

        def score(point, clearance):
            hidden = sum(not sight(point, threat.position, threat.height) for threat in threats)
            return (hidden, *clearance)

        best = keep = None
        missing = False
        preferred = None
        cap = _ESCAPE_MAX_BLOCKS if current_center is not None else 8.0
        travel = min(cap, max(3.0, max(t.follow_range - d + 1.0 for t, d in zip(threats, origins))))
        for heading in headings:
            aligned = current_bearing is not None and math.cos(heading - current_bearing) > .999
            for length in dict.fromkeys((travel, min(travel, 8.0), min(travel, 4.0), 2.0, 1.0)):
                point = Vec3V0(own.x + length * math.cos(heading), own.y,
                               own.z + length * math.sin(heading))
                if preferred is None:
                    preferred = point
                clearance = spacing(point)
                if clearance is None:
                    continue
                holding = aligned and current_center is not None and .9 < math.hypot(
                    current_center.x - own.x, current_center.z - own.z,
                ) <= _ESCAPE_MAX_BLOCKS
                if holding and keep is None:
                    old_clearance = spacing(current_center)
                    if old_clearance is not None and available(current_center, current.goal):
                        keep = score(current_center, old_clearance), current
                goal = self._region(point, body, RETREAT_HALF_EXTENT_BLOCKS)
                status = surface_status(goal)
                missing |= status == "needs_information"
                if not available(point, goal, status):
                    continue
                exposure = score(point, clearance)
                candidate = exposure, Destination(goal, anchor, "stand_retreat", "encounter_retreat",
                                                  urgent=True)
                if best is None or exposure > best[0]:
                    best = candidate
                break
        if keep is not None and (best is None or (
                keep[0][:2] >= best[0][:2] and best[0][2] <= keep[0][2] + 2.0)):
            return StandDecision(StandStatus.KEEP, keep[1], "holding_retreat")
        if best is not None:
            return StandDecision(StandStatus.NEW, best[1], "retreat")
        return StandDecision(StandStatus.HOLD_POSITION, None,
                             "retreat_needs_information" if missing else "no_retreat_stand",
                             preferred)

    def retreat_points(self, estimate: TargetEstimate, track: TargetTrack, body: Body,
                       band, anchor_offset: tuple[float, float]) -> Iterable[Vec3V0]:
        anchor = self._anchor(estimate, track)
        dx, dz = body.position.x - anchor.x, body.position.z - anchor.z
        length = math.hypot(dx, dz)
        if length >= 1.0e-6:
            bx, bz = dx / length, dz / length
        elif self._last_direction is not None:
            bx, bz = -self._last_direction[0], -self._last_direction[1]
        else:
            radians = math.radians(body.yaw)
            bx, bz = math.sin(radians), -math.cos(radians)
        limit = (self.spec.max_stand_to_target_blocks
                 if self.spec.max_stand_to_target_blocks is not None else band.hi)
        ref_x, ref_z = anchor.x + anchor_offset[0], anchor.z + anchor_offset[1]
        for offset in _RETREAT_ANGLE_OFFSETS_RAD:
            cos_a, sin_a = math.cos(offset), math.sin(offset)
            rx, rz = bx * cos_a - bz * sin_a, bx * sin_a + bz * cos_a
            dist = band.retreat_distance(rx, rz, limit, RETREAT_HALF_EXTENT_BLOCKS)
            yield Vec3V0(ref_x + rx * dist, anchor.y, ref_z + rz * dist)

    def _anchor(self, estimate: TargetEstimate, track: TargetTrack) -> Vec3V0:
        if self.spec.height_policy == "span_self_and_stand":
            # Melee (T379): an airborne target's stand sits at its last ground height.
            if (estimate.ground_status in (GroundStatus.STANDING, GroundStatus.AIRBORNE)
                    and estimate.ground_y is not None):
                return Vec3V0(estimate.position.x, estimate.ground_y, estimate.position.z)
            return estimate.position
        if estimate.ground_status is GroundStatus.AIRBORNE and estimate.ground_y is None:
            track.note_ground_fallback()
        return estimate.anchor

    def ranged_sidestep(self, body: Body, source: Vec3V0, side: int, *,
                       current: Destination | None, contacts: Callable[[Vec3V0], tuple[float, float]],
                       surface_status: SurfaceStatus,
                       flat_reachable: Callable[[Vec3V0, Vec3V0], bool], unreachable: tuple,
                       cover_reach: float, open_distance: bool) -> StandDecision | None:
        """Take cover that fits within the time remaining before the shot."""
        own = body.position
        if current is not None and current.kind == "ranged_sidestep":
            return StandDecision(StandStatus.KEEP, current, "keep_" + current.kind)
        dx, dz = source.x - own.x, source.z - own.z
        length = math.hypot(dx, dz)
        if length <= 1e-9 or not body.on_ground:
            return None
        fx, fz = dx / length, dz / length
        inward_ratio = -.40 if open_distance else .45
        candidates = []
        for direction in (side, -side):
            tx, tz = -direction * fz, direction * fx
            for sideward in (2.75, 1.5, 1.0):
                inward = inward_ratio * sideward
                travel = math.hypot(inward, sideward)
                if travel > cover_reach:
                    continue
                wx, wz = tx * sideward + fx * inward, tz * sideward + fz * inward
                point = Vec3V0(own.x + wx, own.y, own.z + wz)
                goal = self._region(point, body, RETREAT_HALF_EXTENT_BLOCKS)
                if (not flat_reachable(own, point) or near_unreachable(goal, unreachable)
                        or surface_status(goal) != "available"):
                    continue
                contact, other_contact = contacts(point)
                if math.isinf(contact):
                    other_margin = min(2., other_contact - math.ceil(travel / .22))
                    rank = (other_margin, direction == side, -travel)
                    candidates.append((rank, point, goal))
        if not candidates:
            return None
        _, point, goal = max(candidates, key=lambda entry: entry[0])
        kind = "ranged_sidestep"
        destination = Destination(goal, point, kind, kind, urgent=True, target_still=True)
        return StandDecision(StandStatus.NEW, destination, kind)

    def score_threat_stands(
        self,
        nominal: StandDecision,
        body: Body,
        *,
        current: Destination | None,
        threat_positions: tuple[tuple[float, float, float], ...],
        contacts: Callable[[Vec3V0], tuple[float, float]],
        swing_ready: Callable[[Vec3V0, int, bool], bool],
        first_swing: bool,
        strike_ticks: float,
        cooldown_ticks: float,
        walk: GroundMotionProfile,
        velocity: tuple[float, float],
        surface_status: SurfaceStatus,
        flat_reachable: Callable[[Vec3V0, Vec3V0], bool],
        unreachable: tuple,
        threat_contacts: Callable[[Vec3V0], tuple[float, ...]] | None = None,
    ) -> StandDecision:
        """Keep the nominal path unless another threat can reach it before a swing."""
        own = body.position
        original = nominal.destination
        preferred = own if original is None else _goal_center(original.goal)
        incumbent = None if current is None else _goal_center(current.goal)
        committed = self._footwork_destination
        horizon = strike_ticks + cooldown_ticks
        cap = 2.0
        speed = walk.maximum_speed_blocks_per_second
        acceleration = walk.acceleration_blocks_per_second2

        def path(point: Vec3V0) -> _WalkPreview:
            dx, dz = point.x - own.x, point.z - own.z
            length = math.hypot(dx, dz)
            initial = (
                max(0.0, min(speed, (dx * velocity[0] + dz * velocity[1]) / (length * walk.tick_seconds)))
                if length else 0.0
            )
            if not acceleration:
                return _WalkPreview(own, point, length, horizon, walk.tick_seconds,
                                    initial, initial, 0.0, 0.0, 0.0)
            ramp = (speed - initial) / acceleration
            return _WalkPreview(own, point, length, horizon, walk.tick_seconds, speed,
                                initial, acceleration, ramp, (speed + initial) * ramp / 2)

        def goal_for(point: Vec3V0) -> GoalState:
            if point == preferred and original is not None:
                return original.goal
            return self._region(point, body, RETREAT_HALF_EXTENT_BLOCKS)

        def feasible(point: Vec3V0, goal: GoalState | None = None) -> bool:
            if point == own:
                return body.on_ground
            if abs(point.y - own.y) > .05 or not flat_reachable(own, point):
                return False
            goal = goal or goal_for(point)
            return not near_unreachable(goal, unreachable) and surface_status(goal) == "available"

        def first_legal(preview: _WalkPreview, *, focus_only: bool = False) -> float:
            for tick in range(math.floor(preview.horizon) + 1):
                if swing_ready(preview.point_at(preview.distance_at(tick)), tick, focus_only):
                    return float(tick)
            return math.inf

        def margin(preview: _WalkPreview, until: float, threat_index: int,
                   floor: float = -math.inf) -> float:
            end = preview.point_at(preview.distance_at(until))
            value = min(contacts(own)[threat_index], contacts(end)[threat_index] - until)
            for tick, point in preview.samples(until):
                if value < floor:
                    break
                value = min(value, contacts(point)[threat_index] - tick)
            return value

        if not feasible(preferred):
            self.clear_footwork()
            return nominal
        if committed is not None:
            region = committed.goal.region
            end = _goal_center(committed.goal)
            if ((region.min_x <= own.x <= region.max_x
                    and region.min_y <= own.y <= region.max_y
                    and region.min_z <= own.z <= region.max_z)
                    or not feasible(end, committed.goal)):
                self.clear_footwork()
                committed = None
        preferred_path = path(preferred)
        if first_swing:
            first_focus = first_legal(preferred_path, focus_only=True)
            if math.isfinite(first_focus) and margin(preferred_path, first_focus, 0, 0.0) > 0:
                self.clear_footwork()
                return nominal

        next_swing = first_legal(preferred_path)
        if committed is None and next_swing == 0:
            return nominal
        before_swing = math.nextafter(next_swing, 0) if math.isfinite(next_swing) else horizon
        exit_margin = 0.0 if committed is None else RETREAT_EXIT_HYSTERESIS_TICKS
        preferred_margin = margin(preferred_path, before_swing, 1, exit_margin)
        if preferred_margin > 0 and preferred_margin >= exit_margin:
            self.clear_footwork()
            return nominal

        self.footwork_score_count += 1
        cx = sum(p[0] for p in threat_positions) / len(threat_positions)
        cz = sum(p[2] for p in threat_positions) / len(threat_positions)

        def retreat_space(point: Vec3V0) -> float:
            dx, dz = point.x - cx, point.z - cz
            length = math.hypot(dx, dz)
            if length > 1e-9:
                for blocks in (4.0, 3.0, 2.0, 1.0):
                    end = Vec3V0(point.x + blocks * dx / length, point.y, point.z + blocks * dz / length)
                    if flat_reachable(point, end):
                        return blocks
            return 0.0

        candidates = [own]
        axis = 1
        if len(threat_positions) > 2 and threat_contacts is not None:
            # Reuse the nominal path samples and their cached per-mob contacts.
            earliest = list(threat_contacts(own))
            end = preferred_path.point_at(preferred_path.distance_at(before_swing))
            for tick, point in (*preferred_path.samples(before_swing), (before_swing, end)):
                for index, contact in enumerate(threat_contacts(point)[1:], 1):
                    earliest[index] = min(earliest[index], max(tick, contact))
            axis = min(range(1, len(threat_positions)), key=lambda index: (
                earliest[index],
                math.hypot(threat_positions[index][0] - own.x, threat_positions[index][2] - own.z),
            ))
        bx, _, bz = threat_positions[axis]
        dx, dz = bx - own.x, bz - own.z
        length = math.hypot(dx, dz)
        if length > 1e-9:
            for side in (1.5, -1.5):
                candidates.append(Vec3V0(own.x - side * dz / length, own.y,
                                         own.z + side * dx / length))

        # Horizon endpoint and start bound the result. Rejected bounds need no
        # interior contact sampling, ground lookup, or aim checks.
        ranked = []
        own_contact = contacts(own)[0]
        # Only a candidate at the cap can displace a sidestep still in progress.
        if committed is not None:
            keep = StandDecision(StandStatus.KEEP, committed, "holding_threat_stand")
            if own_contact < cap:
                return keep
            if margin(path(_goal_center(committed.goal)), horizon, 0, cap) >= cap:
                return keep
        for point in candidates:
            preview = path(point)
            end = preview.point_at(preview.distance_at(horizon))
            bound = min(cap, own_contact, contacts(end)[0] - horizon)
            ranked.append((bound, preview))
        ranked.sort(key=lambda candidate: candidate[0], reverse=True)
        best_margin = -math.inf if committed is None else cap
        tied = []
        for bound, preview in ranked:
            if bound < best_margin:
                break
            if not feasible(preview.goal):
                continue
            value = min(cap, margin(preview, horizon, 0, best_margin))
            if value > best_margin:
                best_margin, tied = value, [preview]
            elif value == best_margin:
                tied.append(preview)

        if not tied:
            return nominal if committed is None else keep
        if len(tied) > 1:
            swings = [(first_legal(preview), preview) for preview in tied]
            soonest = min(swing for swing, _ in swings)
            tied = [preview for swing, preview in swings if swing == soonest]
        point = tied[0].goal if len(tied) == 1 else max(tied, key=lambda p: retreat_space(p.goal)).goal
        if incumbent is not None and math.dist(
            (incumbent.x, incumbent.y, incumbent.z), (point.x, point.y, point.z),
        ) <= .25:
            self._footwork_destination = None if point == own else current
            return StandDecision(StandStatus.KEEP, current, "holding_threat_stand")
        if point == own:
            self.clear_footwork()
            return StandDecision(StandStatus.HOLD_POSITION, None, "hold_threat_stand")
        destination = Destination(goal_for(point), point, "stand_retreat", "tactics_retreat",
                                  urgent=True, motion=None, target_still=True)
        self._footwork_destination = destination
        return StandDecision(
            StandStatus.NEW, destination, "threat_footwork",
        )

    def _probe_airborne_support(
        self,
        stand: Vec3V0,
        template: GoalState,
        half: float,
        *,
        target_y: float,
        surface_status: SurfaceStatus,
        goal_surface: GoalSurface,
    ) -> tuple[GoalState, str]:
        """Resolve a known, clearance-valid support height under an airborne candidate."""
        def _band(lo: float, hi: float) -> GoalState:
            return replace(
                template,
                region=Aabb(stand.x - half, lo, stand.z - half, stand.x + half, hi, stand.z + half),
            )

        def _try_band(lo: float, hi: float) -> tuple[GoalState, str] | None:
            probe = _band(lo, hi)
            probe_status = surface_status(probe)
            if probe_status == "available":
                pos = goal_surface(probe)
                if pos is not None:
                    return _band(pos[1] - .1, pos[1] + .1), "available"
            elif probe_status == "needs_information":
                return probe, "needs_information"
            return None

        if target_y > template.region.max_y:
            found = _try_band(template.region.max_y, target_y + .1)
            if found is not None:
                return found
        top_y = template.region.min_y
        depth = max(
            _AIRBORNE_GROUND_SEARCH_DEPTH_BLOCKS,
            min(_AIRBORNE_GROUND_MAX_DEPTH_BLOCKS,
                math.ceil(max(0.0, top_y - target_y)) + _AIRBORNE_GROUND_SEARCH_DEPTH_BLOCKS),
        )
        wide = _band(top_y - depth, top_y)
        wide_status = surface_status(wide)
        if wide_status == "unavailable":
            return template, "unavailable"
        if wide_status == "available":
            pos = goal_surface(wide)
            if pos is not None:
                # Check once above pos[1] in case a higher floor exists (multi-story).
                if top_y - pos[1] > 1.0:
                    above = _try_band(pos[1] + .1, top_y)
                    if above is not None and above[1] == "available":
                        return above
                return _band(pos[1] - .1, pos[1] + .1), "available"
        for step in range(1, depth + 1):
            found = _try_band(top_y - step, top_y - (step - 1))
            if found is not None:
                return found
        return template, "unavailable"

    def _resolve_candidate_goal(
        self,
        stand: Vec3V0,
        body: Body,
        half: float,
        *,
        airborne: bool,
        target_y: float,
        surface_status: SurfaceStatus,
        goal_surface: GoalSurface | None,
    ) -> tuple[GoalState, str]:
        goal = self._region(stand, body, half)
        status = surface_status(goal)
        if status != "unavailable" or not airborne or goal_surface is None:
            return goal, status
        return self._probe_airborne_support(
            stand, goal, half, target_y=target_y,
            surface_status=surface_status, goal_surface=goal_surface,
        )

    def _stand_out_of_reach(self, current: Destination, anchor: Vec3V0) -> bool:
        limit = self.spec.max_stand_to_target_blocks
        if limit is None or current.motion is not None:
            return False
        region = current.goal.region
        cx, cz = (region.min_x + region.max_x) / 2, (region.min_z + region.max_z) / 2
        radius = math.sqrt(2.) * (region.max_x - region.min_x) / 2
        return math.hypot(cx - anchor.x, cz - anchor.z) + radius > limit

    @property
    def _height(self) -> StandoffHeight:
        return (StandoffHeight.SPAN_SELF_AND_STAND if self.spec.height_policy == "span_self_and_stand"
                else StandoffHeight.AT_STAND)

    def _region(self, stand: Vec3V0, body: Body, half: float) -> GoalState:
        return standoff_region(stand, body.position, half_extent_blocks=half, height=self._height)

    def _line_point(self, anchor: Vec3V0, own: Vec3V0, yaw: float, *, remember: bool) -> Vec3V0:
        dx, dz = anchor.x - own.x, anchor.z - own.z
        length = math.hypot(dx, dz)
        if length >= 1.0e-6:
            if remember:
                self._last_direction = dx / length, dz / length
            origin, relative = own, Vec3V0(dx, anchor.y - own.y, dz)
        else:
            direction = self._last_direction
            if direction is None:
                radians = math.radians(yaw)
                direction = (-math.sin(radians), math.cos(radians))
            origin = Vec3V0(anchor.x - direction[0], own.y, anchor.z - direction[1])
            relative = Vec3V0(direction[0], anchor.y - own.y, direction[1])
        return standoff_point(origin, relative, self.spec.stand_distance_blocks)

    def _select(self, estimate, track, body, anchor, distance, height_match, retreat, moving,
                surface_status, sight, unreachable, urgent, *,
                goal_surface: GoalSurface | None = None) -> StandDecision:
        spec = self.spec
        half = spec.arrival_half_extent_blocks
        stand_dist = spec.stand_distance_blocks
        # T379: the airborne support probe is for melee stands only; follow keeps its
        # pre-T379 stands (live stairs: probing pulled the stand below a jumping leader).
        airborne = (estimate.ground_status is GroundStatus.AIRBORNE
                    and self.spec.height_policy == "span_self_and_stand")
        target_y = estimate.position.y

        def make(goal, kind, source, *, motion=None) -> StandDecision:
            self.source_counts[source] = self.source_counts.get(source, 0) + 1
            self.last_source = source
            return StandDecision(StandStatus.NEW, Destination(
                goal, anchor, kind, urgent or "target_moved", urgent=urgent is not None,
                motion=motion, target_still=estimate.still), source)

        def usable(goal, kind):
            return not near_unreachable(goal, unreachable)

        def visible_from(goal):
            return sight(_goal_center(goal), estimate.position, estimate.height_blocks)

        # 1. Back along the target's own trail (doorways, corners).
        if spec.standoff_source == "trail":
            point = track.trail.stand_point(anchor.x, anchor.z, body.position.x, body.position.z,
                                            stand_dist)
            if point is not None:
                stand = (Vec3V0(point[0], anchor.y, point[2])
                         if spec.height_policy == "span_self_and_stand" else Vec3V0(*point))
                goal = self._region(stand, body, half)
                if airborne and goal_surface is not None:
                    goal, trail_status = self._resolve_candidate_goal(
                        stand, body, half, airborne=True, target_y=target_y,
                        surface_status=surface_status, goal_surface=goal_surface,
                    )
                    trail_ok = usable(goal, "stand_trail") and visible_from(goal) and trail_status != "unavailable"
                else:
                    trail_ok = usable(goal, "stand_trail") and visible_from(goal) and surface_status(goal) != "unavailable"
                if trail_ok:
                    goal, motion = self._moving(goal, body, estimate, track, "stand_trail", moving,
                                                surface_status, anchor=anchor)
                    return make(goal, "stand_trail", "trail", motion=motion)
        # 2. On the line between robot and target.
        raw = self._line_point(anchor, body.position, body.yaw, remember=True)
        line_point = Vec3V0(raw.x, anchor.y, raw.z)
        if airborne and goal_surface is not None:
            line, raw_line_status = self._resolve_candidate_goal(
                line_point, body, half, airborne=True, target_y=target_y,
                surface_status=surface_status, goal_surface=goal_surface,
            )
            line_status = (raw_line_status if usable(line, "stand_line") and visible_from(line)
                           else "unavailable")
        else:
            line = self._region(line_point, body, half)
            line_status = (surface_status(line) if usable(line, "stand_line") and visible_from(line)
                           else "unavailable")
        if line_status == "available":
            goal, motion = self._moving(line, body, estimate, track, "stand_line", moving,
                                        surface_status, anchor=anchor)
            return make(goal, "stand_line", "line", motion=motion)
        if airborne and goal_surface is not None:
            expanded, raw_expanded_status = self._resolve_candidate_goal(
                line_point, body, spec.fallback_arrival_half_extent_blocks,
                airborne=True, target_y=target_y,
                surface_status=surface_status, goal_surface=goal_surface,
            )
            expanded_status = (raw_expanded_status if usable(expanded, "stand_line_expanded")
                               else "unavailable")
        else:
            expanded = self._region(line_point, body, spec.fallback_arrival_half_extent_blocks)
            expanded_status = (surface_status(expanded) if usable(expanded, "stand_line_expanded")
                               else "unavailable")
        if line_status == "needs_information" and not (height_match and retreat):
            if expanded_status == "available" and visible_from(expanded):
                return make(expanded, "stand_line_expanded", "line_expanded")
            return make(line, "stand_line", "line")
        # 3. The line stand cannot be stood on (or Reach excluded it).
        if (height_match and expanded_status == "unavailable" and spec.retreat_distance_blocks is not None
                and spec.retreat_distance_blocks <= distance <= spec.resume_distance_blocks):
            return StandDecision(StandStatus.HOLD_POSITION, None, "line_unavailable_within_hold")
        ring = []
        for index in range(_RING_DIRECTIONS):
            angle = 2 * math.pi * index / _RING_DIRECTIONS
            stand = Vec3V0(anchor.x + math.cos(angle) * stand_dist, anchor.y,
                           anchor.z + math.sin(angle) * stand_dist)
            if airborne and goal_surface is not None:
                goal, ring_status = self._resolve_candidate_goal(
                    stand, body, half, airborne=True, target_y=target_y,
                    surface_status=surface_status, goal_surface=goal_surface,
                )
                ring_ok = usable(goal, "stand_ring") and visible_from(goal) and ring_status == "available"
            else:
                goal = self._region(stand, body, half)
                ring_ok = usable(goal, "stand_ring") and visible_from(goal) and surface_status(goal) == "available"
            if ring_ok:
                ring.append((math.hypot(stand.x - body.position.x, stand.z - body.position.z), index, goal))
        if ring:
            return make(min(ring)[2], "stand_ring", "ring")
        if expanded_status != "unavailable" and visible_from(expanded):
            return make(expanded, "stand_line_expanded", "line_expanded")
        platform = standoff_region(anchor, body.position, half_extent_blocks=PLATFORM_HALF_EXTENT_BLOCKS,
                                   height=StandoffHeight.AT_STAND)
        if usable(platform, "platform") and surface_status(platform) != "unavailable":
            return make(platform, "platform", "platform")
        if airborne and goal_surface is not None:
            grounded_platform, platform_status = self._probe_airborne_support(
                anchor, platform, PLATFORM_HALF_EXTENT_BLOCKS,
                target_y=target_y, surface_status=surface_status, goal_surface=goal_surface,
            )
            if usable(grounded_platform, "platform") and platform_status != "unavailable":
                return make(grounded_platform, "platform", "platform")
        return StandDecision(StandStatus.UNAVAILABLE, None, "no_standable_candidate")

    # ---- moving targets (D159 3a, D160, T351), moved from KeepDistance ----
    def _moving(self, goal, body, estimate, track, kind, moving, surface_status, *,
                anchor: Vec3V0 | None = None):
        self.motion_static_fallback_reason = None
        if not moving:
            return goal, None
        line = kind == "stand_line" and self.spec.standoff_source == "line"
        if not line and kind != "stand_trail":
            self.motion_static_fallback_reason = "trail_short"
            return goal, None
        positions = track.positions
        tick = positions[-1][0] if positions else None
        # Fabric observations can skip a movement tick; use the newest sample
        # at least five ticks old and divide by the real tick gap.
        previous = next((p for p in reversed(positions) if tick is not None and p[0] <= tick - 5), None)
        points = track.trail.points
        if (tick is None or previous is None
                or (not line and (not points or points[0][0] > tick - 5))
                or positions[-1][0] <= previous[0]):
            self.motion_static_fallback_reason = "velocity_samples_short"
            return goal, None
        _, target_x, target_z = positions[-1]
        region = goal.region
        reference = ((region.min_x + region.max_x) / 2, (region.min_y + region.max_y) / 2,
                     (region.min_z + region.max_z) / 2)
        trail = None
        if line:
            target = estimate.position
            y = (reference[1] if estimate.ground_status is GroundStatus.AIRBORNE
                 else ((anchor.y if anchor is not None else target.y)
                       if self.spec.height_policy == "span_self_and_stand" else reference[1]))
            stand = self._line_point(Vec3V0(target.x, y, target.z), body.position, body.yaw, remember=False)
            reference = stand.x, stand.y, stand.z
            # Recompute the old stand at the current robot position so the
            # robot's own movement contributes no reference velocity.
            old = self._line_point(Vec3V0(previous[1], y, previous[2]), body.position, body.yaw,
                                   remember=False)
            gap = tick - previous[0]
            vx, vz = (reference[0] - old.x) / gap, (reference[2] - old.z) / gap
            speed = math.hypot(vx, vz)
            if speed * 20 < .2:
                self.motion_static_fallback_reason = "reference_still"
                return goal, None
            tangent = vx / speed, vz / speed
        else:
            segment = track.trail.point_and_tangent(target_x, target_z, self.spec.stand_distance_blocks)
            if segment is None or math.dist(segment[0], reference) > 1.0e-6:
                self.motion_static_fallback_reason = "no_trail_segment"
                return goal, None
            speed = math.hypot(target_x - previous[1], target_z - previous[2]) / (tick - previous[0])
            tangent = segment[1]
            trail = FollowTrail()
            trail._points.extend(points)
        motion = GoalMotion(reference_position=reference,
                            velocity_blocks_per_tick=(tangent[0] * speed, 0., tangent[1] * speed),
                            sample_movement_tick=tick, goal_revision=0)
        extended = extend_moving_goal(
            goal, body.position, motion, target_x=target_x, target_z=target_z, speed=speed,
            tangent=None if trail is not None else tangent, trail=trail,
            stand_distance=self.spec.stand_distance_blocks, height=self._height,
            surface_status=surface_status)
        return extended, motion


def near_unreachable(goal: GoalState, unreachable: tuple, *, tolerance_blocks: float = .5) -> bool:
    """A stand within half a block of one Reach could not reach shares its verdict."""
    if not unreachable:
        return False
    a = goal.region.as_tuple()
    for _, b in unreachable:
        if (abs((a[0] + a[3]) - (b[0] + b[3])) / 2 <= tolerance_blocks
                and abs((a[2] + a[5]) - (b[2] + b[5])) / 2 <= tolerance_blocks
                and abs(a[1] - b[1]) <= .6):
            return True
    return False


def extend_moving_goal(goal, own_position, motion, *, target_x, target_z, speed, tangent, trail,
                       stand_distance, height, surface_status) -> GoalState:
    """Widen a moving stand along its motion so arrival does not brake (T351)."""
    reference = motion.reference_position
    region = goal.region
    extension = max(1., min(4., speed * 20))
    if trail is not None:
        extension = min(extension, max(0., stand_distance - 1.))
    while extension > 1.0e-9:
        if trail is None:
            endpoint = Vec3V0(reference[0] + tangent[0] * extension, reference[1],
                              reference[2] + tangent[1] * extension)
        else:
            segment = trail.point_and_tangent(target_x, target_z, stand_distance - extension)
            endpoint = None if segment is None else Vec3V0(*segment[0])
        if endpoint is not None and math.hypot(target_x - endpoint.x, target_z - endpoint.z) >= 1.:
            coverage = standoff_region(endpoint, own_position,
                                       half_extent_blocks=(region.max_x - region.min_x) / 2, height=height)
            if surface_status(coverage) == "available":
                return coverage
        extension = max(0., extension - .5)
    return goal
