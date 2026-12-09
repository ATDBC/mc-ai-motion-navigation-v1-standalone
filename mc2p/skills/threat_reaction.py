"""D146 stateless, read-only near-threat assessment (blocks / game tick).

The broad phase scans every fact without deleting it. The narrow phase uses
vanilla's horizontally expanded attack AABB, never body contact time. Future
opportunities use a conservative axis-wise movement envelope, not a predicted
AI path or a promise that an attack will happen. Enemy cooldown is unknown.

Species configuration provides nominal speeds, NOT trusted upper bounds. A
caller may supply separately justified bounds. Geometry is supplied through a
small read-only protocol: a blocked eye ray alone is never a separation proof.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Callable, Protocol

from mc2p.skills.projectile_motion import (
    ARROW_ENTITY_TYPE, ARROW_HIT_MARGIN, arrow_hit_fraction, arrow_step, segment_box_entry,
)
from mc2p.skills.threat_assessment import explosion_damage, load_species, load_species_profiles
from mc2p.skills.threat_facts import (
    NOMINAL_GAME_TICK_NS, Point, ThreatFactsSnapshot, ThreatSourceSample, predict_sample,
)

# 待校准：计算范围与迫近分档，不是安全保证或攻击冷却。
REACTION_HORIZON_TICKS = 40
IMMINENT_ATTACK_TICKS = 5
ATTACK_LOOKAHEAD_TICKS = (5, 10, 20)
_SPECIES = load_species()
_PROFILES = load_species_profiles()
_COVER_SPECIES = frozenset(p.entity_type for p in _PROFILES)
_EXPLOSIVE_SPECIES = {p.entity_type: p for p in _PROFILES if p.explosion is not None}
_RANGED_SPECIES = {p.entity_type: p.ranged_attack for p in _PROFILES if p.ranged_attack is not None}
_ARROW_HORIZON = max((model.projectile_horizon_ticks for model in _RANGED_SPECIES.values()), default=16)
Trajectory = tuple[tuple[int, Point], ...]


@dataclass(frozen=True, slots=True)
class ReactionEvidence:
    """value=None means unknown/no estimated event; consult uncertainties.

    Boolean checks, relative integer ticks and trend labels share this small
    evidence record. A future False means no overlap in this model, not proven
    unreachable. Empty uncertainties do not certify future AI behavior.
    """
    value: bool | int | str | None
    basis: tuple[str, ...]
    uncertainties: tuple[str, ...] = ()


@dataclass(frozen=True, slots=True)
class ReactionBody:
    position: Point
    velocity: Point
    candidate_speed_upper: float | None
    size: Point = (.6, 1.8, .6)
    position_error: float = 0.
    on_ground: bool | None = None


@dataclass(frozen=True, slots=True)
class ThreatMotionBound:
    """Justified horizontal displacement bound, including applicable impulses.

    The species nominal speed alone is insufficient justification.
    """
    entity_type: str
    speed_upper: float | None
    basis: str
    position_error: float = 0.


class ReactionGeometry(Protocol):
    def separation(self, sample: ThreatSourceSample, body: ReactionBody,
                   trajectory: Trajectory, horizon_ticks: int, *, now_ns: int) -> ReactionEvidence:
        """True only for certified movement AND attack separation for horizon.

        The certificate must cover age/error, actual sizes and the supplied
        trajectory. A finite wall/blocked straight path or Y difference alone
        is insufficient. False means not separated; None means no proof.
        Only cheap certificate lookups belong here, never a new route search.
        """
        ...

    def line_of_sight(self, start: Point, end: Point) -> ReactionEvidence:
        """Attack eye ray: True/False/None, with lawful geometry basis.

        This is mob attack visibility, not collector FOV or player hit-ray
        collision. Unsupported opacity/eye heights must return unknown.
        """
        ...


@dataclass(frozen=True, slots=True)
class ThreatScreening:
    identity: str
    source: str
    selected: ReactionEvidence
    envelope_xz: tuple[float, float] | None


@dataclass(frozen=True, slots=True)
class NearbyThreat:
    identity: str
    source: str
    sampling_basis: tuple
    age_ticks: float
    predicted_position: Point
    in_attack_box: ReactionEvidence
    line_of_sight: ReactionEvidence
    future_opportunities: tuple[tuple[int, ReactionEvidence], ...]
    earliest_attack: ReactionEvidence
    route_overlap: ReactionEvidence
    separation_trend: ReactionEvidence
    separation_rate: float


@dataclass(frozen=True, slots=True)
class ReactionSummary:
    total_count: int
    selected_count: int
    nearest_attack_tick: int | None
    observation_unavailable: bool
    coverage_uncertain: bool
    source_status: tuple[tuple[str, str, tuple], ...]


@dataclass(frozen=True, slots=True)
class ThreatReactionResult:
    facts_version: int
    decision_ns: int
    screening: tuple[ThreatScreening, ...]
    threats: tuple[NearbyThreat, ...]  # Per source; identities may repeat.
    most_urgent_identity: str | None
    earliest_attack_tick: int | None
    immediate_retreat: bool
    # imminent / exposed / uncertain / clear / not_provided
    route_risk: str
    summary: ReactionSummary


def _validate(body, bounds, trajectory):
    for point in (body.position, body.velocity, body.size):
        if len(point) != 3 or any(not math.isfinite(v) for v in point):
            raise ValueError("body requires finite 3D points")
    if any(v <= 0 for v in body.size):
        raise ValueError("body size must be positive")
    for value in (body.candidate_speed_upper, body.position_error,
                  *(v for b in bounds for v in (b.speed_upper, b.position_error))):
        if value is not None and (not math.isfinite(value) or value < 0):
            raise ValueError("bounds/errors must be nonnegative finite values or unknown")
    if len({b.entity_type for b in bounds}) != len(bounds):
        raise ValueError("duplicate species motion bounds")
    if any(b.speed_upper is not None and not b.basis for b in bounds):
        raise ValueError("trusted bounds require a basis")
    previous = -1
    for tick, point in trajectory:
        if type(tick) is not int or tick < 0 or tick <= previous:
            raise ValueError("trajectory ticks must be nonnegative strictly increasing integers")
        if len(point) != 3 or any(not math.isfinite(v) for v in point):
            raise ValueError("trajectory positions must be finite 3D points")
        if tick == 0 and tuple(point) != tuple(body.position):
            raise ValueError("trajectory tick zero must match current body")
        previous = tick


def _translated_box(sample, point, expansion):
    b, p = sample.bounding_box, sample.position
    return (b[0]+point[0]-p[0]-expansion, b[1]+point[1]-p[1],
            b[2]+point[2]-p[2]-expansion, b[3]+point[0]-p[0]+expansion,
            b[4]+point[1]-p[1], b[5]+point[2]-p[2]+expansion)


def _intersects(box, point, size):
    return (box[0] < point[0]+size[0]/2 and box[3] > point[0]-size[0]/2
            and box[1] < point[1]+size[1] and box[4] > point[1]
            and box[2] < point[2]+size[2]/2 and box[5] > point[2]-size[2]/2)


def _segments(body, trajectory):
    if not trajectory:
        velocity = _body_velocity(body)
        return ((0, body.position, ATTACK_LOOKAHEAD_TICKS[-1], tuple(
            body.position[i]+velocity[i]*ATTACK_LOOKAHEAD_TICKS[-1] for i in range(3))),)
    points = trajectory if trajectory[0][0] == 0 else ((0, body.position),)+trajectory
    if len(points) == 1:
        return ((0, body.position, 0, body.position),)
    result = []
    for (a, start), (b, end) in zip(points, points[1:]):
        if a >= REACTION_HORIZON_TICKS:
            break
        if b > REACTION_HORIZON_TICKS:
            end = tuple(start[i]+(end[i]-start[i])*(REACTION_HORIZON_TICKS-a)/(b-a)
                        for i in range(3))
            b = REACTION_HORIZON_TICKS
        result.append((a, start, b, end))
    return tuple(result)


def _body_velocity(body):
    if body.on_ground is True and body.velocity[1] < 0:
        return body.velocity[0], 0., body.velocity[2]
    return body.velocity


def _first_overlap(box, size, segments, speed, pad, vertical_unknown):
    """First discrete tick in a growing AABB, solved per segment in O(1).

    Axis-wise expansion overapproximates turning movement at a speed bound;
    strict inequalities match vanilla Box.intersects, including diagonal hits.
    """
    for start_tick, start, end_tick, end in segments:
        duration = end_tick-start_tick
        low, high, constraints = float(start_tick), float(end_tick), []
        for axis in range(3):
            velocity = (end[axis]-start[axis])/duration if duration else 0.
            growth = speed if axis != 1 or vertical_unknown else 0.
            lower_offset = 0. if axis == 1 else -size[axis]/2
            upper_offset = size[axis] if axis == 1 else size[axis]/2
            # a + b*t > 0 on both faces, in absolute relative-tick time.
            constraints.extend(((start[axis]+upper_offset-velocity*start_tick-box[axis]+pad,
                                 velocity+growth),
                                (box[axis+3]+pad-start[axis]-lower_offset+velocity*start_tick,
                                 growth-velocity)))
        impossible = False
        for a, b in constraints:
            if b > 0:
                low = max(low, -a/b)
            elif b < 0:
                high = min(high, -a/b)
            elif a <= 0:
                impossible = True
                break
        if impossible or low > high:
            continue
        tick = max(start_tick, math.ceil(low))
        if not all(a+b*tick > 0 for a, b in constraints):
            tick += 1
        if tick <= high and all(a+b*tick > 0 for a, b in constraints):
            return tick
    return None


@dataclass(frozen=True, slots=True)
class _PreparedAttackSource:
    identity: str
    sample: ThreatSourceSample
    point: Point
    age: float
    bound: ThreatMotionBound | None
    supported: bool
    expansion: float
    upper: float | None
    unknown: tuple[str, ...]
    error: float
    pad: float
    box: tuple
    current: bool | None
    raw_attack: bool
    vertical: bool
    speed: float


def _prepare_attack_source(identity, sample, body, now, models, bounds):
    prediction = predict_sample(identity, sample, now)
    point, age = prediction.position, prediction.age_upper_ns/NOMINAL_GAME_TICK_NS
    model, bound = models.get(sample.entity_type), bounds.get(sample.entity_type)
    supported = model is not None and not model.ranged and not model.explodes
    expansion = model.melee_box_expansion_blocks if supported else 0.
    upper = None if bound is None else bound.speed_upper
    measured = math.hypot(sample.velocity[0], sample.velocity[2])
    if upper is not None and measured > upper+1e-9:
        upper = None
    unknown = (() if upper is not None else ("unknown_mob_speed_upper",))
    unknown += (() if body.candidate_speed_upper is not None else ("unknown_player_speed_upper",))
    if not supported:
        unknown += ("unsupported_attack_model",)
    error = body.position_error+(0. if bound is None else bound.position_error)
    pad = error+((upper if upper is not None else measured)+measured)*age
    box = _translated_box(sample, point, expansion)
    current = _intersects(box, body.position, body.size) if supported else None
    raw_attack = supported and _intersects(_translated_box(sample, sample.position, expansion),
                                           body.position, body.size)
    vertical = abs(point[1]-body.position[1]) > .05 or abs(_body_velocity(body)[1]) > 1e-9
    vertical |= sample.on_ground is not True and abs(sample.velocity[1]) > 1e-9
    speed = upper if upper is not None else max(model.movement_speed_blocks_per_tick, measured) if supported else 0.
    return _PreparedAttackSource(identity, sample, point, age, bound, supported, expansion,
        upper, unknown, error, pad, box, current, raw_attack, vertical, speed)


def _candidate_speed(body, segments):
    speed = body.candidate_speed_upper
    if speed is not None:
        speed = max(speed, math.dist((0., 0., 0.), body.velocity),
            *(math.dist(a, b)/(tb-ta) if tb > ta else 0. for ta, a, tb, b in segments))
    return speed


def _screen_attack_source(source, body, player_speed, trajectory, geometry, now):
    sample, upper = source.sample, source.upper
    envelope = None
    if upper is not None and player_speed is not None and source.supported:
        travel = (upper+player_speed)*REACTION_HORIZON_TICKS+source.pad
        b = sample.bounding_box
        envelope = ((b[3]-b[0]+body.size[0])/2+source.expansion+travel,
                    (b[5]-b[2]+body.size[2])/2+source.expansion+travel)
    separation = None
    if source.current or source.raw_attack:
        selected = ReactionEvidence(True, ("current_or_sample_attack_box",), source.unknown)
    elif envelope is not None and (
        abs((sample.bounding_box[0]+sample.bounding_box[3])/2-body.position[0]) > envelope[0]
        or abs((sample.bounding_box[2]+sample.bounding_box[5])/2-body.position[2]) > envelope[1]):
        selected = ReactionEvidence(False, ("trusted_motion_envelope", source.bound.basis))
    else:
        separation = (geometry.separation(sample, body, trajectory, REACTION_HORIZON_TICKS, now_ns=now)
                      if geometry is not None else
                      ReactionEvidence(None, (), ("unknown_geometric_separation",)))
        if separation.value is True:
            selected = ReactionEvidence(False, separation.basis, separation.uncertainties)
        else:
            selected = ReactionEvidence(True, ("within_motion_envelope",) if envelope else
                                        ("unbounded_motion_or_attack_model",), source.unknown)
    return selected, envelope, separation


def _attack_line_of_sight(source, body, geometry):
    return _sample_attack_line_of_sight(source.sample, source.point, body, geometry,
                                      source.supported)


def _sample_attack_line_of_sight(sample, point, body, geometry, supported):
    # Vanilla adult zombie eye height; other sizes need an eye contract.
    if (geometry is not None and supported and abs(sample.size[1]-1.95) < .01
            and abs(body.size[1]-1.8) < .01):
        return geometry.line_of_sight((point[0], point[1]+1.74, point[2]),
                                     (body.position[0], body.position[1]+1.62, body.position[2]))
    return ReactionEvidence(None, ("attack_visibility",), ("unknown_line_of_sight",))


def stationary_attack(sample: ThreatSourceSample, mob_position: Point,
                      body: ReactionBody, *, geometry: ReactionGeometry | None = None,
                      horizontal_padding: float = 0.) -> ReactionEvidence:
    """Check one fixed mob/body placement, with no age or speed extrapolation.

    False means these stationary attack boxes do not overlap, or their eye ray
    is blocked. Unknown species or overlapping boxes with unknown sight return
    None. Padding enlarges the horizontal endpoint placement envelope only.
    """
    model = next((model for model in _SPECIES if model.entity_type == sample.entity_type), None)
    supported = model is not None and not model.ranged and not model.explodes
    if not supported:
        return ReactionEvidence(None, ('stationary_attack',), ('unsupported_attack_model',))
    expansion = model.melee_box_expansion_blocks + horizontal_padding + body.position_error
    box = _translated_box(sample, mob_position, expansion)
    if not _intersects(box, body.position, body.size):
        return ReactionEvidence(False, ('stationary_attack_box',))
    sight = _sample_attack_line_of_sight(sample, mob_position, body, geometry, supported)
    return ReactionEvidence(sight.value, ('stationary_attack_box',)+sight.basis,
                            sight.uncertainties)


def _attack_vertical(source, segments):
    return source.vertical or any(abs(a[1]-b[1]) > .05 for _, a, _, b in segments)


def _source_earliest_attack(source, body, segments, vertical, los, separation):
    earliest = _first_overlap(source.box, body.size, segments, source.speed, source.pad, vertical) if source.supported else None
    # Blocked current sight does not prove future route separation.
    if source.current and los.value is not False:
        earliest = 0
    elif earliest == 0 and los.value is False:
        future_segments = tuple((max(1, a), tuple(p[i]+(q[i]-p[i])*(max(1, a)-a)/(b-a)
            for i in range(3)), b, q) for a, p, b, q in segments if b >= 1 and b > a)
        earliest = _first_overlap(source.box, body.size, future_segments, source.speed, source.pad, vertical)
    if separation is not None and separation.value is True:
        earliest = 0 if source.current and los.value is not False else None
    return earliest


@dataclass(frozen=True, slots=True)
class PreparedAttackEvaluation:
    """One body's source predictions and current sight, reused across previews.

    This is valid only for the supplied facts/body/geometry at this decision.
    No forecast is a safety guarantee; missing facts remain unknown.
    """
    body: ReactionBody
    now_ns: int
    motion_bounds: tuple[ThreatMotionBound, ...]
    geometry: ReactionGeometry | None
    sources: tuple[tuple[_PreparedAttackSource, ReactionEvidence], ...]
    explosions: tuple[_ExplosionContact, ...] = ()
    ranged: tuple[_RangedContact, ...] = ()


@dataclass(frozen=True, slots=True)
class _ExplosionContact:
    identity: str
    position: Point
    ignition_distance: float
    closing_speed: float
    fuse_ticks: int | None
    radius: float

    def contact_ticks(self, segments) -> int | None:
        for start, a, end, b in segments:
            if self.fuse_ticks is None and a == b:
                gap = math.dist(self.position, a) - self.ignition_distance
                tick = max(math.ceil(start), math.floor(gap / self.closing_speed) + 1)
                if tick <= end:
                    return tick
                continue
            ticks = (range(math.ceil(start), math.floor(end) + 1) if self.fuse_ticks is None
                     else (self.fuse_ticks,) if start <= self.fuse_ticks <= end else ())
            for tick in ticks:
                fraction = (tick - start) / (end - start) if end > start else 0.0
                point = tuple(p + (q - p) * fraction for p, q in zip(a, b))
                distance = math.dist(self.position, point)
                if self.fuse_ticks is None:
                    if distance < self.ignition_distance + tick * self.closing_speed:
                        return tick
                elif explosion_damage(distance, self.radius) > 0:
                    return tick
        return None


def _prepare_explosion(fact, profile, now):
    vision = next((sample for sample in fact.sources if sample.source == "vision"), None)
    best = vision if vision is not None and vision.validity == "valid" else next(
        (sample for sample in fact.sources if sample.validity == "valid"), None,
    )
    if best is None:
        return None
    model = profile.explosion
    age = 0.0 if vision is None else vision.age_at(now) / NOMINAL_GAME_TICK_NS
    swelling = (vision is not None and vision.creeper_swell_direction == 1
                and age <= model.fuse_ticks)
    fuse_ticks = fact.ignition_fuse_ticks
    if fuse_ticks is None and swelling:
        fuse_ticks = model.remaining_ticks(vision.creeper_swell_progress, age)
    return best, _ExplosionContact(
        fact.identity, predict_sample(fact.identity, best, now).position,
        model.ignition_distance, profile.movement_speed_blocks_per_tick,
        fuse_ticks,
        model.radius(vision is not None and vision.creeper_charged is True),
    )


@dataclass(frozen=True, slots=True)
class _RangedContact:
    identity: str
    origin: Point
    sample: ThreatSourceSample | None
    release_ticks: int | None = None
    speed: float = 1.6
    flight: tuple[tuple[Point, Point], ...] = ()
    heard_shot_ticks: int | None = None

    def contact_ticks(self, segments, size, geometry) -> int | None:
        if self.heard_shot_ticks is not None:
            return self.heard_shot_ticks
        if self.release_ticks is not None:
            for start, a, end, b in segments:
                if start <= self.release_ticks <= end:
                    fraction = (self.release_ticks - start) / (end - start) if end > start else 0.
                    feet = tuple(p + fraction * (q - p) for p, q in zip(a, b))
                    return self.draw_contact(feet, size, geometry)
            return None
        for tick, (start, end) in enumerate(self.flight, 1):
            for before, a, after, b in segments:
                if before <= tick <= after:
                    fraction = (tick - before) / (after - before) if after > before else 0.
                    x, y, z = (p + fraction * (q - p) for p, q in zip(a, b))
                    sx, sy, sz = size
                    box = (x - sx/2, y, z - sz/2, x + sx/2, y + sy, z + sz/2)
                    if arrow_hit_fraction(start, end, box) is not None:
                        return tick
                    break
        return None

    def draw_contact(self, feet, size, geometry):
        eye = (feet[0], feet[1] + .9 * size[1], feet[2])
        if geometry is None or geometry.line_of_sight(self.origin, eye).value is not True:
            return None
        return self.release_ticks + max(1, math.ceil(math.dist(self.origin, eye) / self.speed))


def _prepare_ranged(fact, model, body, geometry):
    sight = next((s for s in fact.sources if s.source == "vision" and s.validity == "valid"), None)
    if sight is None:
        return None
    x, y, z = sight.position
    if model is not None:
        if not sight.drawing:
            return None
        release = (1 if sight.draw_started_tick is None else
                   max(1, sight.draw_started_tick + model.draw_ticks - sight.draw_seen_tick))
        if sight.last_shot_tick is not None:
            # A positively matched release supplies the earliest next full
            # draw, even if its start fell between our visual samples.
            release = max(release, sight.last_shot_tick + model.cooldown_ticks
                          + model.draw_ticks - sight.draw_seen_tick)
        origin = (x, y + .875 * sight.size[1], z)
        known_fire = None if geometry is None else getattr(geometry, "known_line_of_fire", None)
        feet = body.position
        if known_fire is not None and not known_fire(origin, (feet[0], feet[1] + .9 * body.size[1], feet[2])):
            return None
        return _RangedContact(fact.identity, origin, sight,
                              release_ticks=release, speed=model.projectile_speed)
    position, velocity = sight.position, sight.velocity
    if math.hypot(*velocity) < .05:
        return None
    flight = []
    for _ in range(_ARROW_HORIZON):
        end, velocity = arrow_step(position, velocity)
        if geometry is not None and geometry.line_of_sight(position, end).value is False:
            break
        flight.append((position, end))
        position = end
    return _RangedContact(fact.identity, sight.position, sight, flight=tuple(flight))


def _ranged_contacts(facts, body, geometry):
    for fact in facts.entries:
        if not fact.sources:
            continue
        kind = fact.sources[0].entity_type
        if kind in _RANGED_SPECIES or kind == ARROW_ENTITY_TYPE:
            contact = _prepare_ranged(fact, _RANGED_SPECIES.get(kind), body, geometry)
            if contact is not None:
                yield contact
    for cue in facts.ranged_cues:
        yaw = math.radians(cue.listener_yaw + {"front": 0, "left": -90, "right": 90}[cue.direction])
        x, y, z = body.position
        # A subtitle gives a sector. Use its bearing for candidate direction,
        # and treat a shot from that sector as potentially arriving next tick.
        yield _RangedContact(f"sound:{cue.heard_tick}:{cue.direction}",
                             (x - math.sin(yaw), y, z + math.cos(yaw)), None, heard_shot_ticks=1)


def prepare_attack_evaluation(facts: ThreatFactsSnapshot, body: ReactionBody, *,
                              now_ns: int | None = None,
                              motion_bounds: tuple[ThreatMotionBound, ...] = (),
                              geometry: ReactionGeometry | None = None) -> PreparedAttackEvaluation:
    """Prepare source predictions/attack boxes/current sight once per decision."""
    _validate(body, motion_bounds, ())
    now = facts.decision_ns if now_ns is None else now_ns
    if now < facts.decision_ns:
        raise ValueError("decision precedes facts snapshot")
    models = {s.entity_type: s for s in _SPECIES}
    bounds = {b.entity_type: b for b in motion_bounds}
    sources = []
    explosions = []
    for fact in facts.entries:
        kind = fact.sources[0].entity_type if fact.sources else None
        profile = _EXPLOSIVE_SPECIES.get(kind)
        if profile is not None:
            if (explosive := _prepare_explosion(fact, profile, now)) is not None:
                explosions.append(explosive[1])
            continue
        if kind == ARROW_ENTITY_TYPE or (kind in _RANGED_SPECIES and any(
                sample.drawing is not None for sample in fact.sources)):
            continue
        for sample in fact.sources:
            if sample.validity != "valid":
                continue
            prepared = _prepare_attack_source(fact.identity, sample, body, now, models, bounds)
            sources.append((prepared, _attack_line_of_sight(prepared, body, geometry)))
    return PreparedAttackEvaluation(body, now, motion_bounds, geometry, tuple(sources), tuple(explosions),
                                    tuple(_ranged_contacts(facts, body, geometry)))


def evaluate_earliest_attacks_by_identity(
    prepared: PreparedAttackEvaluation, *, trajectory: Trajectory = (),
) -> dict[str, int | None]:
    """Return earliest attack tick per distinct threat identity (None when none)."""
    body, geometry = prepared.body, prepared.geometry
    _validate(body, prepared.motion_bounds, trajectory)
    segments = _segments(body, trajectory)
    player_speed = _candidate_speed(body, segments)
    by_identity = {blast.identity: blast.contact_ticks(segments) for blast in prepared.explosions}
    by_identity.update((r.identity, r.contact_ticks(segments, body.size, geometry)) for r in prepared.ranged)
    for source, los in prepared.sources:
        by_identity.setdefault(source.identity, None)
        selected, _, separation = _screen_attack_source(source, body, player_speed,
            trajectory, geometry, prepared.now_ns)
        if not selected.value:
            continue
        if separation is None and geometry is not None:
            separation = geometry.separation(source.sample, body, trajectory, REACTION_HORIZON_TICKS,
                                             now_ns=prepared.now_ns)
        tick = _source_earliest_attack(source, body, segments, _attack_vertical(source, segments), los, separation)
        if tick is not None:
            current = by_identity[source.identity]
            if current is None or tick < current:
                by_identity[source.identity] = tick
    return by_identity


def ranged_cover_at_stands(prepared: PreparedAttackEvaluation, facts: ThreatFactsSnapshot,
                           dead_tracks: frozenset[str]):
    """Build the temporary cover check once for this frame's candidate stands."""
    mobs = []
    for entry in facts.entries:
        if any(track in dead_tracks for track in entry.visual_track_ids):
            continue
        sample = next((s for s in entry.sources
                       if s.validity == "valid" and s.entity_type in _COVER_SPECIES), None)
        if sample is None:
            continue
        now = predict_sample(entry.identity, sample, prepared.now_ns).position
        velocity = sample.velocity
        if sample.on_ground and velocity[1] < 0.:
            velocity = velocity[0], 0., velocity[2]
        mobs.append((entry.identity, sample, now, velocity))
    boxes_by_tick = {}
    sx, sy, sz = prepared.body.size

    def covered(shot: _RangedContact, feet: Point, arrival: int) -> bool:
        x, y, z = feet
        center = (x, y + sy / 2, z)
        target_box = (x - sx / 2, y, z - sz / 2, x + sx / 2, y + sy, z + sz / 2)
        target_depth = arrow_hit_fraction(shot.origin, center, target_box)
        if target_depth == 0.:
            return False
        if arrival not in boxes_by_tick:
            boxes_by_tick[arrival] = tuple(
                (identity, _translated_box(sample, tuple(p + v * arrival for p, v in zip(now, velocity)),
                                           ARROW_HIT_MARGIN))
                for identity, sample, now, velocity in mobs
            )
        if any(identity != shot.identity and (depth := segment_box_entry(shot.origin, center, box)) is not None
               and depth < target_depth for identity, box in boxes_by_tick[arrival]):
            return True
        near_body = tuple(a + (b - a) * target_depth for a, b in zip(shot.origin, center))
        return (prepared.geometry is not None
                and prepared.geometry.line_of_sight(shot.origin, near_body).value is False)

    return covered


def stationary_contact_ticks(
    prepared: PreparedAttackEvaluation, position: Point, identities: tuple[str, ...],
    *, covered: Callable[[_RangedContact, Point, int], bool] | None = None,
) -> tuple[float, ...]:
    """Preview contact at a stand using the same species-speed envelopes."""
    # A newly considered stand gets no melee credit for unproven attack occlusion.
    by_identity = {}
    segments = ((0, position, REACTION_HORIZON_TICKS, position),)
    for blast in prepared.explosions:
        if blast.identity in identities and (tick := blast.contact_ticks(segments)) is not None:
            by_identity[blast.identity] = tick
    for threat in prepared.ranged:
        if threat.identity in identities:
            tick = threat.contact_ticks(segments, prepared.body.size, prepared.geometry)
            if tick is not None and not (
                covered is not None and threat.release_ticks is not None and covered(threat, position, tick)
            ):
                by_identity[threat.identity] = tick
    for source, _ in prepared.sources:
        if not source.supported or source.identity not in identities:
            continue
        tick = _first_overlap(
            source.box, prepared.body.size, segments, source.speed, source.pad,
            source.vertical or abs(source.point[1] - position[1]) > .05,
        )
        if tick is not None:
            by_identity[source.identity] = min(tick, by_identity.get(source.identity, tick))
    return tuple(by_identity.get(identity, math.inf) for identity in identities)


def evaluate_earliest_attack(prepared: PreparedAttackEvaluation, *, trajectory: Trajectory = ()) -> int | None:
    """Return exactly evaluate_reaction(...).earliest_attack_tick for a preview.

    Only candidate ranking should use this reduced result. It does not report
    fact validity, coverage, uncertainties or future attack opportunities.
    """
    by_identity = evaluate_earliest_attacks_by_identity(prepared, trajectory=trajectory)
    ticks = [tick for tick in by_identity.values() if tick is not None]
    return min(ticks) if ticks else None


def evaluate_reaction(facts: ThreatFactsSnapshot, body: ReactionBody, *,
                      now_ns: int | None = None, trajectory: Trajectory = (),
                      motion_bounds: tuple[ThreatMotionBound, ...] = (),
                      geometry: ReactionGeometry | None = None) -> ThreatReactionResult:
    """Evaluate one tick, without state, control writes, or simulator access.

    route_overlap is attack-envelope overlap along a piecewise linear timed
    preview, not body collision. Only its supplied prefix (at most 40 ticks)
    is assessed. Without a preview, earliest_attack uses current player velocity
    for 20 ticks. Current in-box attacks always count even if a preview is empty.
    Missing trusted bounds retain nominal estimates AND explicit uncertainty.
    """
    _validate(body, motion_bounds, trajectory)
    now = facts.decision_ns if now_ns is None else now_ns
    if now < facts.decision_ns:
        raise ValueError("decision precedes facts snapshot")
    models = {s.entity_type: s for s in _SPECIES}
    bounds = {b.entity_type: b for b in motion_bounds}
    segments = _segments(body, trajectory)
    player_speed = _candidate_speed(body, segments)
    screening, threats, selected_ids = [], [], set()
    ranged = {contact.identity: contact for contact in _ranged_contacts(facts, body, geometry)}
    for fact in facts.entries:
        kind = fact.sources[0].entity_type if fact.sources else None
        if kind == ARROW_ENTITY_TYPE or (kind in _RANGED_SPECIES and any(
                sample.drawing is not None for sample in fact.sources)):
            contact = ranged.pop(fact.identity, None)
            if contact is not None:
                tick = contact.contact_ticks(segments, body.size, geometry)
                sample = contact.sample
                timing = ReactionEvidence(tick, ("observed_ranged_attack",), ("projectile_forecast",))
                screening.append(ThreatScreening(fact.identity, sample.source,
                                                 ReactionEvidence(tick is not None, timing.basis), None))
                if tick is not None:
                    selected_ids.add(fact.identity)
                    threats.append(NearbyThreat(
                        fact.identity, sample.source, sample.sampling_basis, sample.age_at(now) / NOMINAL_GAME_TICK_NS,
                        contact.origin, ReactionEvidence(False, timing.basis), ReactionEvidence(None, ()),
                        (), timing, timing if trajectory else ReactionEvidence(None, ("no_route_preview",)),
                        ReactionEvidence(None, ()), 0.0,
                    ))
            continue
        profile = _EXPLOSIVE_SPECIES.get(fact.sources[0].entity_type) if fact.sources else None
        if profile is not None:
            model = _prepare_explosion(fact, profile, now)
            if model is None:
                continue
            sample, blast = model
            tick = blast.contact_ticks(segments)
            basis = ("natural_ignition_zone",) if blast.fuse_ticks is None else ("full_exposure_blast",)
            uncertainties = ("movement_envelope_not_ai_path", "blast_occlusion_unmodeled")
            timing = ReactionEvidence(tick, basis, uncertainties)
            screening.append(ThreatScreening(fact.identity, sample.source,
                ReactionEvidence(tick is not None, basis), None))
            if tick is not None:
                selected_ids.add(fact.identity)
                threats.append(NearbyThreat(
                    fact.identity, sample.source, sample.sampling_basis,
                    sample.age_at(now) / NOMINAL_GAME_TICK_NS, blast.position,
                    ReactionEvidence(tick == 0, basis, uncertainties),
                    ReactionEvidence(None, (), ("unknown_line_of_sight",)), (), timing,
                    timing if trajectory else ReactionEvidence(None, ("no_route_preview",)),
                    ReactionEvidence(None, (), ("movement_envelope_not_ai_path",)), 0.0,
                ))
            continue
        for sample in fact.sources:
            if sample.validity != "valid":
                continue
            prepared = _prepare_attack_source(fact.identity, sample, body, now, models, bounds)
            point, age, supported = prepared.point, prepared.age, prepared.supported
            unknown, error, box, current = prepared.unknown, prepared.error, prepared.box, prepared.current
            pad, speed = prepared.pad, prepared.speed
            selected, envelope, separation = _screen_attack_source(prepared, body, player_speed,
                trajectory, geometry, now)
            screening.append(ThreatScreening(fact.identity, sample.source, selected, envelope))
            if not selected.value:
                continue
            selected_ids.add(fact.identity)
            if separation is None and geometry is not None:
                separation = geometry.separation(sample, body, trajectory, REACTION_HORIZON_TICKS, now_ns=now)
            uncertainties = unknown
            if age:
                uncertainties += ("sample_age_upper_not_exact", "unvalidated_age_extrapolation")
            if error:
                uncertainties += ("position_error",)
            vertical = _attack_vertical(prepared, segments)
            if vertical:
                uncertainties += ("unsupported_vertical_motion",)
            los = _attack_line_of_sight(prepared, body, geometry)
            timing_unknown = uncertainties+("movement_envelope_not_ai_path", "enemy_cooldown_unknown")
            if geometry is None:
                timing_unknown += ("unknown_geometry",)
            else:
                timing_unknown += ("future_path_and_visibility_unvalidated",)
            timing_unknown += los.uncertainties
            if los.value is None and "unknown_line_of_sight" not in timing_unknown:
                timing_unknown += ("unknown_line_of_sight",)
            earliest = _source_earliest_attack(prepared, body, segments, vertical, los, separation)
            basis = ("vanilla_attack_aabb", "axiswise_movement_envelope",
                     "timed_route_preview" if trajectory else "current_player_velocity")+los.basis
            if separation is not None and separation.value is True:
                basis += separation.basis
            timing = ReactionEvidence(earliest, basis, timing_unknown)
            future = []
            for tick in ATTACK_LOOKAHEAD_TICKS:
                segment = next((s for s in segments if s[0] <= tick <= s[2]), None)
                if segment is None:
                    future.append((tick, ReactionEvidence(None, basis, timing_unknown+("outside_route_preview",))))
                    continue
                ta, a, tb, b = segment
                player = tuple(a[i]+(b[i]-a[i])*(tick-ta)/(tb-ta) if tb > ta else a[i] for i in range(3))
                hit = (_first_overlap(box, body.size, ((tick, player, tick, player),),
                                      speed, pad, vertical) is not None) if supported else None
                if separation is not None and separation.value is True:
                    hit = False
                future.append((tick, ReactionEvidence(hit, basis, timing_unknown)))
            dx, dz = point[0]-body.position[0], point[2]-body.position[2]
            distance = math.hypot(dx, dz)
            rate = ((dx*(sample.velocity[0]-body.velocity[0])+dz*(sample.velocity[2]-body.velocity[2]))
                    /distance if distance else 0.)
            trend = "closing" if rate < -1e-6 else "separating" if rate > 1e-6 else "steady"
            threats.append(NearbyThreat(fact.identity, sample.source, sample.sampling_basis, age, point,
                ReactionEvidence(current, ("vanilla_attack_aabb",), uncertainties), los, tuple(future), timing,
                timing if trajectory else ReactionEvidence(None, ("no_route_preview",)),
                ReactionEvidence(trend, ("horizontal_relative_velocity",), uncertainties), rate))
    for contact in ranged.values():
        timing = ReactionEvidence(contact.heard_shot_ticks, ("unresolved_ranged_sound",),
                                  ("source_sector_only",))
        selected_ids.add(contact.identity)
        threats.append(NearbyThreat(
            contact.identity, "sound", (), 0., contact.origin, ReactionEvidence(False, timing.basis),
            ReactionEvidence(None, ()), (), timing,
            timing if trajectory else ReactionEvidence(None, ("no_route_preview",)),
            ReactionEvidence(None, ()), 0.,
        ))
    events = [(t.earliest_attack.value, t.identity) for t in threats
              if type(t.earliest_attack.value) is int]
    earliest, urgent = min(events) if events else (None, None)
    # With no time estimate, still identify an uncertain nearby threat.
    if urgent is None and threats:
        urgent = min(threats, key=lambda t: math.dist(t.predicted_position, body.position)).identity
    unavailable = not any(state == "valid" for _, state, _ in facts.source_status)
    coverage_unknown = not facts.source_status or any(state != "valid" or "truncated" in coverage
        for _, state, coverage in facts.source_status)
    missing_samples = any(not any(s.validity == "valid" for s in f.sources) for f in facts.entries)
    uncertain = coverage_unknown or missing_samples or bool(threats)
    if earliest is not None:
        risk = "imminent" if earliest <= IMMINENT_ATTACK_TICKS else "exposed"
    elif uncertain:
        risk = "uncertain"
    elif not trajectory:
        risk = "not_provided"
    else:
        risk = "clear"
    summary = ReactionSummary(len(facts.entries), len(selected_ids), earliest,
                              unavailable, bool(coverage_unknown), facts.source_status)
    return ThreatReactionResult(facts.version, now, tuple(screening), tuple(threats), urgent, earliest,
                               earliest is not None and earliest <= IMMINENT_ATTACK_TICKS, risk, summary)
