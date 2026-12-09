"""Pure single-target melee tactics: distance band and approach/hold/retreat intent (D173 §9).

Species names appear only here (via species-v1.json) and in the species profile catalog.
All calculations are O(1) per frame with no navigation or body-control side effects.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from functools import lru_cache
import math
from typing import Literal

from mc2p.contracts.observation import Vec3V0
from mc2p.motion_nav.hand import BlockingProfile, WeaponProfile
from mc2p.skills.fixed_melee import MAX_COARSE_ATTACK_DISTANCE_BLOCKS
from mc2p.skills.target_track import GroundStatus, TargetEstimate
from mc2p.skills.threat_assessment import RangedProfile, SpeciesProfile, explosion_damage, load_species_profiles


# Vanilla player horizontal half-width (0.6 / 2).
PLAYER_HALF_WIDTH_BLOCKS = 0.3
DEFAULT_TARGET_HALF_WIDTH_BLOCKS = 0.3
# Reach margin inside _within_attack_distance (3.0 blocks) so band hold does not
# oscillate across the coarse attack boundary (D173 §9).
ATTACK_REACH_MARGIN_BLOCKS = 0.1
# Client EntityTrackerEntry trackingTickInterval (3 ticks) * zombie nominal ground
# speed (0.115 b/t) = 0.345 -> 0.35 blocks (D173 §9, advisor 203 #4).
OBSERVATION_LAG_TICKS = 3
MELEE_LO_MARGIN_BLOCKS = 0.35
# Vanilla 1.21 LivingEntity.travel ground drag = slipperiness (0.6) * air drag (0.91).
# Geometric coasting displacement after releasing movement keys:
#   brake_disp = v + k*v + k^2*v + ... = v / (1 - k) ~= 2.2026 * v.
GROUND_FRICTION_DECAY = 0.6 * 0.91
BRAKE_DISPLACEMENT_FACTOR = 1.0 / (1.0 - GROUND_FRICTION_DECAY)
# Client tracker needs 1-2 ticks after a confirmed hit to deliver airborne knockback.
POST_HIT_TRACKER_LAG_TICKS = 2
# Fabric T415 frames: local use reaches the server in 0–2 ticks, and
# the skeleton's use flag can arrive one tick after the server transition.
ITEM_USE_SERVER_LAG_TICKS = 2
RANGED_DRAW_OBSERVATION_LAG_TICKS = 1
# The action based on this observation first applies on the next client tick.
ITEM_USE_REQUEST_LATENCY_TICKS = 1
RANGED_ARRIVAL_GRACE_TICKS = 2
# Knockback residual-velocity window: vanilla ground drag decays knockback velocity below
# the receding threshold in ~4 ticks, plus ~3 ticks client interpolation lag and the airborne arc.
KNOCKBACK_RESIDUAL_TICKS = 12
# Startup delay before retreating motion opens distance on grounded species-speed estimate.
RETREAT_STARTUP_TICKS = 1.0
# Dispatched but unconfirmed strikes only retreat when danger is imminent (<= 2 ticks).
UNCONFIRMED_IMMINENT_DANGER_TICKS = 2.0
# Hysteresis around approach<->hold and hold<->retreat boundaries (T374).
APPROACH_HOLD_HYSTERESIS_BLOCKS = 0.15
RETREAT_EXIT_HYSTERESIS_TICKS = 2.0
# Flat-ground vertical tolerance for species-speed worst-case danger estimation.
FLAT_GROUND_MAX_DY_BLOCKS = 0.6
# Cap retreat lead horizon so slow-weapon retreat lands mid-band when strike is ready.
MAX_RETREAT_LEAD_TICKS = 12.0
# Minimum outward radial speed (0.4 b/s) to treat a target as receding.
RECEDING_RADIAL_SPEED_BLOCKS_PER_TICK = 0.02
# Vertical gap above which horizontal band hold cannot strike (e.g. ledges).
BAND_MAX_VERTICAL_DIFF_BLOCKS = 1.5


CombatIntentValue = Literal["approach", "hold", "retreat"]
TargetMotionValue = Literal["receding", "approaching_or_still"]
SWITCH_MARGIN_TICKS = 10

INTENT_APPROACH: CombatIntentValue = "approach"
INTENT_HOLD: CombatIntentValue = "hold"
INTENT_RETREAT: CombatIntentValue = "retreat"

MOTION_RECEDING: TargetMotionValue = "receding"
MOTION_APPROACHING_OR_STILL: TargetMotionValue = "approaching_or_still"


@dataclass(frozen=True, slots=True)
class DistanceBand:
    """Horizontal distance band [lo, hi] along the current target direction."""

    lo: float
    hi: float
    chebyshev_lo: float
    touch_chebyshev: float = 0.0

    def retreat_distance(
        self,
        dir_x: float,
        dir_z: float,
        max_stand_to_target_blocks: float,
        half_extent_blocks: float,
    ) -> float:
        """Mid-band stand distance along unit direction (dir_x, dir_z), within both
        Chebyshev and Euclidean bounds and StandPolicy._stand_out_of_reach."""
        length = math.hypot(dir_x, dir_z)
        axis_factor = (max(abs(dir_x), abs(dir_z)) / length) if length > 1.0e-9 else 1.0
        dir_lo = (
            (self.touch_chebyshev + MELEE_LO_MARGIN_BLOCKS) / axis_factor
            if self.touch_chebyshev > 0.0
            else 0.0
        )
        mid = 0.5 * (dir_lo + self.hi)
        reach_cap = max_stand_center_distance(max_stand_to_target_blocks, half_extent_blocks)
        return min(mid, self.hi, reach_cap)

    def point_safe(self, dx: float, dz: float) -> bool:
        """True when offset (dx, dz) from target stays outside the Chebyshev lower bound."""
        if self.touch_chebyshev <= 0.0:
            return True
        return max(abs(dx), abs(dz)) >= self.touch_chebyshev + MELEE_LO_MARGIN_BLOCKS


@dataclass(frozen=True, slots=True)
class TacticsDecision:
    band: DistanceBand
    intent: CombatIntentValue
    motion_kind: TargetMotionValue
    use_motion_extrapolation: bool
    reason: str
    t_danger: float = math.inf
    t_strike: float = 0.0
    retreat_anchor_offset: tuple[float, float] = (0.0, 0.0)
    target_airborne: bool = False
    pursue_fleeing: bool = False
    attack_allowed: bool = True
    escape_distance: float | None = None
    release_gaze: bool = False
    blast_threat_identity: str | None = field(default=None, metadata={"omit_trace_default": True})


@dataclass(frozen=True, slots=True)
class TimedDefense:
    identity: str
    source: Vec3V0
    release_tick: int
    end_tick: int
    block: bool
    side: int = 0
    flight_identity: str | None = None
    explosive: bool = False
    open_distance: bool = False


def respond_to_draw(identity: str, source: Vec3V0, *, tick: int, release_in: int,
                    contact_in: int, profile: RangedProfile, equipment: BlockingProfile | None,
                    side: int) -> TimedDefense | None:
    ready_in = None if equipment is None else (
        equipment.warmup_ticks + profile.reaction_margin_ticks
        + ITEM_USE_REQUEST_LATENCY_TICKS + ITEM_USE_SERVER_LAG_TICKS
        + RANGED_DRAW_OBSERVATION_LAG_TICKS
    )
    if ready_in is not None and contact_in > ready_in + 1:
        return None  # Keep sprinting until the last reliable raise.
    block = ready_in is not None and contact_in >= ready_in
    close = contact_in - release_in <= 3
    if not block and (release_in > profile.response_window_ticks or (not close and release_in > 5)):
        return None
    grace = RANGED_ARRIVAL_GRACE_TICKS if block else 1
    return TimedDefense(identity, source, tick + release_in, tick + contact_in + grace, block,
                        side, open_distance=close)


def respond_to_blast(identity: str, source: Vec3V0, *, tick: int, blast_in: int,
                     distance: float, radius: float, escape_speed: float,
                     equipment: BlockingProfile) -> TimedDefense | None:
    # Use the best-case outward sprint to decide whether escape is still viable.
    # Four points is two hearts, more than one ordinary zombie hit at normal difficulty.
    if not equipment.warmup_ticks <= blast_in <= equipment.warmup_ticks + 1:
        return None
    if explosion_damage(distance + blast_in * escape_speed, radius) < 4.0:
        return None
    # Local swelling is conservatively aged by three ticks in ExplosionProfile.
    return TimedDefense(identity, source, tick + blast_in, tick + blast_in + 4, True, explosive=True)


@dataclass(frozen=True, slots=True)
class ExplosionSignal:
    direction: int | None
    progress: float | None
    charged: bool
    fuse_ticks_remaining: int | None = field(default=None, metadata={"omit_trace_default": True})

    @classmethod
    def from_entity(cls, entity) -> ExplosionSignal:
        if entity is None:
            return cls(None, None, False)
        return cls(entity.creeper_swell_direction, entity.creeper_swell_progress,
                   entity.creeper_charged is True)


@dataclass(frozen=True, slots=True)
class TargetChoiceCandidate:
    identity: str
    track_id: str | None
    contact_ticks: float
    distance_blocks: float
    hittable_now: bool
    confirmed_hits: int
    species: SpeciesProfile | None
    earliest_strike_ticks: float = math.inf


@dataclass(frozen=True, slots=True)
class TargetChoiceDecision:
    identity: str | None
    track_id: str | None
    switched: bool
    reason: str


def is_finishable_in_one_hit(
    confirmed_hits: int,
    species: SpeciesProfile | None,
    weapon: WeaponProfile,
) -> bool:
    """True when estimated remaining health is at most one hit of the current weapon."""
    if species is None or weapon.attack_damage <= 0.0:
        return False
    remaining = species.max_health_points - confirmed_hits * weapon.attack_damage
    return remaining <= weapon.attack_damage + 1.0e-9


def choose_target(
    *,
    candidates: tuple[TargetChoiceCandidate, ...],
    current_identity: str | None,
    weapon: WeaponProfile,
    no_current_reason: str = "initial",
) -> TargetChoiceDecision:
    """Keep the encounter focus until a visible candidate warrants a switch."""
    if not candidates:
        return TargetChoiceDecision(None, None, False, "no_candidate")

    def urgency(c: TargetChoiceCandidate) -> tuple[float, float, str]:
        return c.contact_ticks, c.distance_blocks, c.track_id or c.identity

    current = next((c for c in candidates if c.identity == current_identity), None)
    if current is None:
        best = min(candidates, key=urgency)
        return TargetChoiceDecision(best.identity, best.track_id, True, no_current_reason)
    if not current.hittable_now:
        finishable = [
            c for c in candidates
            if c.hittable_now and is_finishable_in_one_hit(c.confirmed_hits, c.species, weapon)
        ]
        if finishable:
            best = min(finishable, key=urgency)
            return TargetChoiceDecision(best.identity, best.track_id, True, "finishable")
        best = min(candidates, key=urgency)
        # Focusing a close threat can change where we stand or retreat before striking.
        requires_early_strike = best.species is not None and best.species.engagement == "ranged"
        if (best.contact_ticks + SWITCH_MARGIN_TICKS < current.contact_ticks
                and (not requires_early_strike or best.earliest_strike_ticks < best.contact_ticks)):
            return TargetChoiceDecision(best.identity, best.track_id, True, "more_urgent")
    return TargetChoiceDecision(current.identity, current.track_id, False, "keep")


@lru_cache(maxsize=1)
def _species_profile_map() -> dict[str, SpeciesProfile]:
    return {profile.entity_type: profile for profile in load_species_profiles()}


def species_profile_for(entity_type: str | None) -> SpeciesProfile | None:
    if entity_type is None:
        return None
    return _species_profile_map().get(entity_type)


def max_stand_center_distance(
    max_stand_to_target_blocks: float,
    half_extent_blocks: float,
) -> float:
    """Largest stand center distance passing StandPolicy._stand_out_of_reach.

    Matches StandPolicy._stand_out_of_reach: center_dist + sqrt(2) * half_extent <= limit.
    """
    return max(0.0, max_stand_to_target_blocks - math.sqrt(2.0) * half_extent_blocks)


def compute_distance_band(
    dx: float,
    dz: float,
    species: SpeciesProfile | None,
    *,
    target_half_width_blocks: float = DEFAULT_TARGET_HALF_WIDTH_BLOCKS,
    attack_reach_blocks: float = MAX_COARSE_ATTACK_DISTANCE_BLOCKS,
) -> DistanceBand:
    """Compute horizontal distance band [lo, hi] for the current direction (dx, dz)."""
    hi = max(0.0, attack_reach_blocks - ATTACK_REACH_MARGIN_BLOCKS)
    if (species is None
            or species.engagement != "melee"
            or species.melee_box_expansion_blocks is None):
        return DistanceBand(lo=0.0, hi=hi, chebyshev_lo=0.0, touch_chebyshev=0.0)
    # Vanilla MobEntity.getAttackBox expands the mob AABB by expansion along X and Z;
    # horizontal overlap with the player box holds iff max(|dx|, |dz|) < 0.3 + expansion + target_half.
    touch_chebyshev = (
        PLAYER_HALF_WIDTH_BLOCKS
        + species.melee_box_expansion_blocks
        + target_half_width_blocks
    )
    dist = math.hypot(dx, dz)
    axis_factor = (max(abs(dx), abs(dz)) / dist) if dist > 1.0e-9 else 1.0
    # Along direction (dx, dz), Euclidean touch distance is touch_chebyshev / axis_factor;
    # add the 3-tick observation lag travel margin along the approach line.
    lo = touch_chebyshev / axis_factor + MELEE_LO_MARGIN_BLOCKS
    chebyshev_lo = touch_chebyshev + MELEE_LO_MARGIN_BLOCKS * axis_factor
    return DistanceBand(
        lo=lo, hi=hi, chebyshev_lo=chebyshev_lo, touch_chebyshev=touch_chebyshev,
    )


def classify_target_motion(
    *,
    dx: float,
    dz: float,
    target_velocity: tuple[float, float],
) -> TargetMotionValue:
    """Classify target horizontal motion into receding or approaching_or_still."""
    dist = math.hypot(dx, dz)
    if dist <= 1.0e-9:
        return MOTION_APPROACHING_OR_STILL
    radial_speed = (dx * target_velocity[0] + dz * target_velocity[1]) / dist
    if radial_speed >= RECEDING_RADIAL_SPEED_BLOCKS_PER_TICK:
        return MOTION_RECEDING
    return MOTION_APPROACHING_OR_STILL


def estimate_danger_ticks(
    *,
    dx: float,
    dz: float,
    target_velocity: tuple[float, float],
    own_velocity: tuple[float, float],
    species: SpeciesProfile | None,
    target_half_width_blocks: float = DEFAULT_TARGET_HALF_WIDTH_BLOCKS,
    use_species_speed: bool = False,
    startup_ticks: float = 0.0,
) -> float:
    """Estimate ticks until target attack box intersects our box if we stop moving now.

    Accounts ONCE for client tracking lag (OBSERVATION_LAG_TICKS = 3 ticks) and for
    our ground braking coast under vanilla 1.21 friction:
      brake = own_velocity / (1 - 0.6 * 0.91)
      d0 = (target - self) + lag * target_velocity - brake
    When ``use_species_speed`` is True (grounded melee target on unobstructed flat ground),
    assumes the target closes at its species movement speed directly toward us instead of
    using the lagged observed velocity, and subtracts ``startup_ticks`` once.
    Then solves the 2D slab intersection of d0 + target_velocity * t with
    [-touch, touch]^2 for t >= 0.
    """
    if (species is None
            or species.engagement != "melee"
            or species.melee_box_expansion_blocks is None):
        return math.inf
    touch = (
        PLAYER_HALF_WIDTH_BLOCKS
        + species.melee_box_expansion_blocks
        + target_half_width_blocks
    )
    ovx, ovz = own_velocity
    dist = math.hypot(dx, dz)
    if use_species_speed and species.movement_speed_blocks_per_tick > 0.0:
        if dist <= 1.0e-9:
            return 0.0
        ux, uz = dx / dist, dz / dist
        tvx = -species.movement_speed_blocks_per_tick * ux
        tvz = -species.movement_speed_blocks_per_tick * uz
    else:
        tvx, tvz = target_velocity
    # Only braking momentum *toward* the target shrinks the safety margin; crediting
    # backward retreat momentum would prematurely cancel an active retreat.
    if dist > 1.0e-9:
        ux, uz = dx / dist, dz / dist
        v_toward = max(0.0, ovx * ux + ovz * uz)
        brake_x = v_toward * ux * BRAKE_DISPLACEMENT_FACTOR
        brake_z = v_toward * uz * BRAKE_DISPLACEMENT_FACTOR
    else:
        brake_x = brake_z = 0.0
    dx0 = dx + OBSERVATION_LAG_TICKS * tvx - brake_x
    dz0 = dz + OBSERVATION_LAG_TICKS * tvz - brake_z
    t_enter = 0.0
    t_exit = math.inf
    for d0, v in ((dx0, tvx), (dz0, tvz)):
        if abs(v) <= 1.0e-9:
            if abs(d0) >= touch:
                return math.inf
            continue
        t1 = (-touch - d0) / v
        t2 = (touch - d0) / v
        lo_t, hi_t = (t1, t2) if t1 <= t2 else (t2, t1)
        if hi_t < 0.0:
            return math.inf
        t_enter = max(t_enter, lo_t)
        t_exit = min(t_exit, hi_t)
        if t_enter > t_exit:
            return math.inf
    return max(0.0, t_enter - max(0.0, startup_ticks))


def estimate_strike_ticks(
    *,
    weapon: WeaponProfile,
    attack_cooldown: float,
    target_hurt_ticks: int,
) -> float:
    """Estimate ticks until our next damaging strike is ready."""
    if attack_cooldown >= 1.0 - 1.0e-9:
        cooldown_ticks = 0.0
    else:
        speed = max(weapon.attack_speed, 1.0e-6)
        cooldown_ticks = (1.0 - max(0.0, attack_cooldown)) * 20.0 / speed
    return max(cooldown_ticks, float(max(0, target_hurt_ticks)))


def _explosive_target_tactics(
    species: SpeciesProfile, signal: ExplosionSignal, band: DistanceBand,
    motion_kind: TargetMotionValue, dist: float, t_strike: float, *,
    target_airborne: bool, own_speed_toward: float, visible_aim_ticks: int | None,
    confirmed_hits: int, health_points: float | None, weapon: WeaponProfile,
) -> TacticsDecision:
    blast = species.explosion
    assert blast is not None
    ignition_standoff = blast.ignition_distance + .55
    common = dict(band=band, motion_kind=motion_kind, use_motion_extrapolation=False,
                  t_strike=t_strike, target_airborne=target_airborne)
    if signal.direction == 1:
        fuse_left = signal.fuse_ticks_remaining
        if fuse_left is None:
            fuse_left = blast.remaining_ticks(signal.progress)
        return swelling_response(
            TacticsDecision(intent=INTENT_HOLD, reason="finish_before_blast", **common),
            species, weapon, fuse_left, visible_aim_ticks, confirmed_hits, health_points,
        )
    # Re-entry itself spends fuse decay ticks. Leave at most a quarter of
    # the fuse at the ignition line, preserving time for the next retreat.
    decay_before_reentry = max(0.0, dist - blast.ignition_distance) / .5
    high_residual = (signal.progress is not None
                     and signal.progress * blast.fuse_ticks > decay_before_reentry + blast.fuse_ticks / 4)
    if t_strike > 0.0 or high_residual:
        if dist - own_speed_toward * BRAKE_DISPLACEMENT_FACTOR < ignition_standoff:
            return TacticsDecision(
                intent=INTENT_RETREAT, reason="clear_ignition_zone", attack_allowed=False,
                escape_distance=ignition_standoff, **common,
            )
        return TacticsDecision(intent=INTENT_HOLD, reason="wait_outside_ignition",
                               attack_allowed=False, **common)
    if visible_aim_ticks is not None:
        return TacticsDecision(intent=INTENT_HOLD, reason="ready_single_strike", **common)
    return TacticsDecision(intent=INTENT_APPROACH, reason="approach_single_strike", **common)


def swelling_response(
    nominal: TacticsDecision, species: SpeciesProfile, weapon: WeaponProfile,
    fuse_left: int, aim_ticks: int | None, confirmed_hits: int, health_points: float | None,
) -> TacticsDecision:
    blast = species.explosion
    assert blast is not None
    finishable = (is_finishable_in_one_hit(confirmed_hits, species, weapon)
                  if health_points is None else 0 < health_points <= weapon.attack_damage)
    # Turning and weapon recovery can overlap. Leave a dispatch tick and
    # require the impact strictly before the earliest estimated blast.
    if (finishable and aim_ticks is not None
            and max(math.ceil(nominal.t_strike), aim_ticks) + 1 < fuse_left):
        return replace(
            nominal, intent=INTENT_HOLD, reason="finish_before_blast", t_danger=fuse_left,
            use_motion_extrapolation=False, escape_distance=None, attack_allowed=True,
            release_gaze=False,
        )
    return replace(
        nominal, intent=INTENT_RETREAT, reason="escape_blast", t_danger=fuse_left,
        use_motion_extrapolation=False, escape_distance=blast.defuse_distance + .45,
        attack_allowed=False, release_gaze=True,
    )


def decide_tactics(
    *,
    estimate: TargetEstimate,
    own_position: Vec3V0,
    species: SpeciesProfile | None,
    weapon: WeaponProfile,
    attack_cooldown: float,
    target_hurt_ticks: int,
    own_velocity: tuple[float, float] = (0.0, 0.0),
    ticks_since_last_hit: int | None = None,
    hit_caused_airborne: bool = False,
    target_half_width_blocks: float = DEFAULT_TARGET_HALF_WIDTH_BLOCKS,
    sight_clear: bool = True,
    enable_retreat: bool = True,
    flat_direct_path_clear: bool = True,
    strike_pending_confirmation: bool = False,
    previous_intent: CombatIntentValue | None = None,
    other_danger_ticks: tuple[float, ...] = (),
    explosion_signal: ExplosionSignal | None = None,
    visible_aim_ticks: int | None = None,
    confirmed_hits: int = 0,
    health_points: float | None = None,
) -> TacticsDecision:
    """Decide combat distance band and approach/hold/retreat intent."""
    if estimate.position is None:
        band = DistanceBand(
            lo=0.0,
            hi=max(0.0, MAX_COARSE_ATTACK_DISTANCE_BLOCKS - ATTACK_REACH_MARGIN_BLOCKS),
            chebyshev_lo=0.0,
            touch_chebyshev=0.0,
        )
        return TacticsDecision(
            band=band,
            intent=INTENT_APPROACH,
            motion_kind=MOTION_APPROACHING_OR_STILL,
            use_motion_extrapolation=False,
            reason="no_target_position",
        )
    dx = estimate.position.x - own_position.x
    dy = estimate.position.y - own_position.y
    dz = estimate.position.z - own_position.z
    dist = math.hypot(dx, dz)
    band = compute_distance_band(
        dx, dz, species, target_half_width_blocks=target_half_width_blocks,
    )
    target_airborne = estimate.ground_status is GroundStatus.AIRBORNE
    motion_kind = classify_target_motion(
        dx=dx,
        dz=dz,
        target_velocity=estimate.velocity_blocks_per_tick,
    )
    t_strike = estimate_strike_ticks(
        weapon=weapon,
        attack_cooldown=attack_cooldown,
        target_hurt_ticks=target_hurt_ticks,
    )
    if species is not None and species.engagement == "hit_and_retreat":
        own_speed_toward = (
            max(0.0, (dx * own_velocity[0] + dz * own_velocity[1]) / dist) if dist > 0 else 0.0
        )
        return _explosive_target_tactics(
            species, explosion_signal or ExplosionSignal.from_entity(None), band, motion_kind,
            math.hypot(dist, dy), t_strike, target_airborne=target_airborne,
            own_speed_toward=own_speed_toward, visible_aim_ticks=visible_aim_ticks,
            confirmed_hits=confirmed_hits, health_points=health_points, weapon=weapon,
        )
    if species is not None and species.ranged_attack is not None:
        # D173's upper band still governs attacks. An archer has no melee
        # envelope, so a receding or obstructed target always warrants pursuit.
        inside = (estimate.visible and sight_clear and abs(dy) <= BAND_MAX_VERTICAL_DIFF_BLOCKS
                  and dist <= band.hi and motion_kind != MOTION_RECEDING)
        return TacticsDecision(
            band, INTENT_HOLD if inside else INTENT_APPROACH, motion_kind, False,
            "ranged_melee_band" if inside else "close_on_ranged_target",
            t_strike=t_strike, target_airborne=target_airborne, pursue_fleeing=not inside,
        )
    # D173 §3.1: only melee-capable species use the distance band; non-melee (e.g. cow)
    # and unknown species retain the pre-T371 pursuit behavior unchanged.
    if species is None or species.engagement != "melee":
        return TacticsDecision(
            band=band,
            intent=INTENT_APPROACH,
            motion_kind=motion_kind,
            use_motion_extrapolation=True,
            reason="non_melee_legacy_pursuit",
            t_danger=math.inf,
            t_strike=t_strike,
            target_airborne=target_airborne,
            pursue_fleeing=(
                species is not None and species.panic_window_ticks is not None
            ),
        )
    # T374: grounded melee target on clear flat ground uses species speed for worst-case danger.
    use_species_danger = (
        estimate.ground_status is GroundStatus.STANDING
        and abs(dy) <= FLAT_GROUND_MAX_DY_BLOCKS
        and flat_direct_path_clear
        and species.movement_speed_blocks_per_tick > 0.0
    )
    current_t_danger = estimate_danger_ticks(
        dx=dx,
        dz=dz,
        target_velocity=estimate.velocity_blocks_per_tick,
        own_velocity=own_velocity,
        species=species,
        target_half_width_blocks=target_half_width_blocks,
        use_species_speed=use_species_danger,
        startup_ticks=(RETREAT_STARTUP_TICKS if use_species_danger else 0.0),
    )
    other_min_danger = min(other_danger_ticks) if other_danger_ticks else math.inf
    t_danger = min(current_t_danger, other_min_danger)
    # T375 resume-2: disable motion extrapolation only while the target is airborne or
    # within the post-hit knockback residual window after actually being knocked airborne.
    knockback_residual = (
        target_airborne
        or (hit_caused_airborne
            and ticks_since_last_hit is not None
            and 0 <= ticks_since_last_hit <= KNOCKBACK_RESIDUAL_TICKS)
    )
    allow_extrapolation = (
        not knockback_residual
        and motion_kind == MOTION_RECEDING
    )
    retreat_threshold = (
        t_strike + RETREAT_EXIT_HYSTERESIS_TICKS
        if previous_intent == INTENT_RETREAT else t_strike
    )
    other_can_wait = other_min_danger >= retreat_threshold
    if other_can_wait and (
        not estimate.visible or not sight_clear or abs(dy) > BAND_MAX_VERTICAL_DIFF_BLOCKS
    ):
        return TacticsDecision(
            band=band,
            intent=INTENT_APPROACH,
            motion_kind=motion_kind,
            use_motion_extrapolation=allow_extrapolation,
            reason="approach_target_unobstructed_band",
            t_danger=t_danger,
            t_strike=t_strike,
            target_airborne=target_airborne,
        )
    if other_can_wait and allow_extrapolation:
        return TacticsDecision(
            band=band,
            intent=INTENT_APPROACH,
            motion_kind=motion_kind,
            use_motion_extrapolation=True,
            reason="pursue_receding_target",
            t_danger=t_danger,
            t_strike=t_strike,
            target_airborne=target_airborne,
        )
    # Full cooldown + no target invulnerability + within reach: striking takes priority over retreat.
    if (attack_cooldown >= 1.0 - 1.0e-9
            and target_hurt_ticks <= 0
            and dist <= MAX_COARSE_ATTACK_DISTANCE_BLOCKS):
        return TacticsDecision(
            band=band,
            intent=INTENT_HOLD,
            motion_kind=motion_kind,
            use_motion_extrapolation=False,
            reason="hold_strike_ready",
            t_danger=t_danger,
            t_strike=0.0,
            target_airborne=target_airborne,
        )
    post_hit_lag = (
        ticks_since_last_hit is not None
        and 0 <= ticks_since_last_hit <= POST_HIT_TRACKER_LAG_TICKS
    )
    # T374: do not retreat while a dispatched strike awaits hit confirmation unless imminent.
    unconfirmed_protected = (
        strike_pending_confirmation
        and t_danger > UNCONFIRMED_IMMINENT_DANGER_TICKS
    )
    if (enable_retreat
            and not post_hit_lag
            and not unconfirmed_protected
            and t_danger < retreat_threshold):
        if use_species_danger and dist > 1.0e-9:
            tvx = -species.movement_speed_blocks_per_tick * (dx / dist)
            tvz = -species.movement_speed_blocks_per_tick * (dz / dist)
        else:
            tvx, tvz = estimate.velocity_blocks_per_tick
            # When another threat triggered retreat while the current target is
            # knocked back / receding, never extrapolate retreat_anchor forward.
            if other_min_danger < current_t_danger and dx * tvx + dz * tvz > 0.0:
                if dist > 1.0e-9 and species.movement_speed_blocks_per_tick > 0.0:
                    tvx = -species.movement_speed_blocks_per_tick * (dx / dist)
                    tvz = -species.movement_speed_blocks_per_tick * (dz / dist)
                else:
                    tvx = tvz = 0.0
        pred_dist = math.hypot(dx + tvx * t_strike, dz + tvz * t_strike)
        if pred_dist <= band.hi or dist <= band.hi or other_min_danger < retreat_threshold:
            lead = OBSERVATION_LAG_TICKS + min(t_strike, MAX_RETREAT_LEAD_TICKS)
            return TacticsDecision(
                band=band,
                intent=INTENT_RETREAT,
                motion_kind=motion_kind,
                use_motion_extrapolation=False,
                reason="retreat_danger_before_strike",
                t_danger=t_danger,
                t_strike=t_strike,
                retreat_anchor_offset=(tvx * lead, tvz * lead),
                target_airborne=target_airborne,
            )
    approach_threshold = (
        band.hi - APPROACH_HOLD_HYSTERESIS_BLOCKS
        if previous_intent == INTENT_APPROACH else band.hi
    )
    if dist > approach_threshold:
        # After retreating (or holding on cooldown), do not immediately surge forward
        # if a closing melee target will enter band.hi on its own before t_strike.
        if (previous_intent != INTENT_APPROACH
                and t_strike > 0.0
                and dist > 1.0e-9):
            obs_closing = -(
                estimate.velocity_blocks_per_tick[0] * dx
                + estimate.velocity_blocks_per_tick[1] * dz
            ) / dist
            closing_speed = obs_closing
            if previous_intent == INTENT_RETREAT and use_species_danger:
                closing_speed = max(obs_closing, species.movement_speed_blocks_per_tick)
            if (closing_speed > 0.02
                    and dist - closing_speed * (OBSERVATION_LAG_TICKS + t_strike) <= band.hi):
                return TacticsDecision(
                    band=band,
                    intent=INTENT_HOLD,
                    motion_kind=motion_kind,
                    use_motion_extrapolation=False,
                    reason="hold_wait_target_closing",
                    t_danger=t_danger,
                    t_strike=t_strike,
                    target_airborne=target_airborne,
                )
        return TacticsDecision(
            band=band,
            intent=INTENT_APPROACH,
            motion_kind=motion_kind,
            use_motion_extrapolation=allow_extrapolation,
            reason="approach_outside_band",
            t_danger=t_danger,
            t_strike=t_strike,
            target_airborne=target_airborne,
        )
    if dist < band.lo:
        return TacticsDecision(
            band=band,
            intent=INTENT_HOLD,
            motion_kind=motion_kind,
            use_motion_extrapolation=False,
            reason="hold_inside_lo_band",
            t_danger=t_danger,
            t_strike=t_strike,
            target_airborne=target_airborne,
        )
    return TacticsDecision(
        band=band,
        intent=INTENT_HOLD,
        motion_kind=motion_kind,
        use_motion_extrapolation=False,
        reason="hold_in_band",
        t_danger=t_danger,
        t_strike=t_strike,
        target_airborne=target_airborne,
    )
