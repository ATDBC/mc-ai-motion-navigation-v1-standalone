"""D146 source-separated lawful samples; owns neither navigation nor combat.

All positions are absolute feet positions, velocities blocks / nominal game
tick. Age uses controller monotonic time and the existing probe contract, never
the difference between Minecraft tick counters. Predictions are separate data.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace

from mc2p.contracts.common import FieldStatusV0
from mc2p.contracts.observation_v3 import HeardSoundV3, ObservationSnapshotV3
from mc2p.contracts.server_aggro import (
    SERVER_AGGRO_MAX_AGE_NS, ServerAggroObservationV1, ServerAggroPathV1,
    server_aggro_age_upper_ns, usable_server_aggro,
)
from mc2p.motion_nav.hand import is_drawing
from mc2p.perception.heard_sound import quantize_sound, sound_direction_matches
from mc2p.perception.sound_profile import SOUND_PROFILES, SoundProfile
from mc2p.skills.engagement_memory import POSITION_FRESHNESS_NS
from mc2p.skills.entity_facts import world_vector
from mc2p.skills.threat_assessment import load_species_profiles

Point = tuple[float, float, float]
NOMINAL_GAME_TICK_NS = 50_000_000
_SOUND_CUE_TICKS = 40
_IGNITION_EXPIRY_TICKS = 35
_IGNITION_TICKS_TO_EXPLOSION = 29  # The sound is emitted on the 0 -> 1 fuse tick.
_IGNITION_MARGIN_TICKS = 1
_IGNITION = "creeper_ignition"
_PRESENCE = "hostile_presence"
_RANGED_SHOT = "ranged_shot"
_RANGED_MODELS = {p.entity_type: p.ranged_attack for p in load_species_profiles() if p.ranged_attack is not None}
_RANGED_SOUND_TICKS = 12  # Unit-volume shot audible up to 16 blocks at 1.6 blocks/tick.
_EXPLOSION = "explosion"
_LOUDNESS_BANDS = {"faint": 0, "medium": 1, "loud": 2}


@dataclass(frozen=True, slots=True)
class UnresolvedSoundCue:
    meaning: str
    direction: str
    loudness: str
    heard_tick: int
    listener_yaw: float

    @property
    def urgent(self) -> bool:
        return self.meaning in (_IGNITION, _RANGED_SHOT)


def _point(value) -> Point:
    return value.x, value.y, value.z


def server_identity(key) -> str:
    return f"server:{key.server_session_id}/{key.dimension}/{key.entity_uuid}"


@dataclass(frozen=True, slots=True)
class ThreatSourceSample:
    source: str
    # Observation sequence, client sampling clock/start/end, optional server
    # tick/sequence/probe. The original sample basis is never restamped.
    sampling_basis: tuple
    sampled_at_decision_ns: int
    age_upper_ns: int
    validity: str
    coverage: tuple
    position: Point
    velocity: Point
    bounding_box: tuple[float, float, float, float, float, float]
    entity_type: str
    on_ground: bool | None
    visual_track_id: str | None
    path: ServerAggroPathV1 | None = None
    bounding_box_size: Point | None = None
    hurt_animation_ticks: int | None = None
    relative_position: Point | None = None
    relative_velocity: Point | None = None
    using_item: bool | None = field(default=None, metadata={"omit_trace_default": True})
    active_hand: str | None = field(default=None, metadata={"omit_trace_default": True})
    creeper_swell_direction: int | None = field(default=None, metadata={"omit_trace_default": True})
    creeper_swell_progress: float | None = field(default=None, metadata={"omit_trace_default": True})
    creeper_charged: bool | None = field(default=None, metadata={"omit_trace_default": True})
    draw_seen_tick: int | None = field(default=None, metadata={"omit_trace_default": True})
    drawing: bool | None = field(default=None, metadata={"omit_trace_default": True})
    draw_started_tick: int | None = field(default=None, metadata={"omit_trace_default": True})
    last_shot_tick: int | None = field(default=None, metadata={"omit_trace_default": True})

    @property
    def size(self) -> Point:
        if self.bounding_box_size is not None:
            return self.bounding_box_size
        b = self.bounding_box
        return b[3]-b[0], b[4]-b[1], b[5]-b[2]

    def age_at(self, now_ns: int) -> int:
        if now_ns < self.sampled_at_decision_ns:
            raise ValueError("decision time precedes sample projection")
        return self.age_upper_ns + now_ns - self.sampled_at_decision_ns


@dataclass(frozen=True, slots=True)
class ThreatFact:
    identity: str
    server_key: tuple[str, str, str] | None
    visual_track_ids: tuple[str, ...]
    sources: tuple[ThreatSourceSample, ...]
    ignition_heard_tick: int | None = field(default=None, metadata={"omit_trace_default": True})
    ignition_fuse_ticks: int | None = field(default=None, metadata={"omit_trace_default": True})
    swelling_seen_tick: int | None = field(default=None, metadata={"omit_trace_default": True})


@dataclass(frozen=True, slots=True)
class ThreatFactsSnapshot:
    version: int
    decision_ns: int
    entries: tuple[ThreatFact, ...]
    # Availability/coverage describes the sample population, including empty.
    source_status: tuple[tuple[str, str, tuple], ...]
    ranged_cues: tuple[UnresolvedSoundCue, ...] = field(default=(), metadata={"omit_trace_default": True})


@dataclass(frozen=True, slots=True)
class ThreatFactsDelta:
    inserted: tuple[str, ...]
    updated: tuple[str, ...]
    removed: tuple[str, ...]
    reidentified: tuple[tuple[str, str], ...]
    revoked: tuple[tuple[str, str, str], ...]
    self_destructed: tuple[str, ...] = field(default=(), metadata={"omit_trace_default": True})


@dataclass(frozen=True, slots=True)
class ThreatPositionPrediction:
    identity: str
    source: str
    sampling_basis: tuple
    decision_ns: int
    age_upper_ns: int
    position: Point
    status: str


def predict_sample(identity: str, sample: ThreatSourceSample,
                   now_ns: int) -> ThreatPositionPrediction:
    """Constant-velocity estimate only; geometry must validate this separately.

    Grounded downward gravity is cancelled, while the raw sample is preserved.
    An age upper bound is an estimate input, not an exact sampling instant.
    """
    age = sample.age_at(now_ns)
    velocity = sample.velocity
    if sample.on_ground and velocity[1] <= 0:
        velocity = velocity[0], 0., velocity[2]
    position = tuple(sample.position[i] + velocity[i]*age/NOMINAL_GAME_TICK_NS
                     for i in range(3))
    return ThreatPositionPrediction(identity, sample.source, sample.sampling_basis,
                                    now_ns, age, position, "unvalidated_geometry")


class ThreatFacts:
    """Incremental identity union. Construct one instance per observer/world.

    A complete visual list revokes missing visual samples, not server samples.
    Truncated/missing vision retains its own samples only until the existing
    position freshness limit. An unavailable server group revokes that source
    immediately, as required by usable_server_aggro. No engagement grants enter.
    """

    def __init__(self):
        self._entries: dict[str, ThreatFact] = {}
        self._links: dict[str, str] = {}
        self._version = 0
        self._last_sequence = -1
        self._episode = None
        self._last_now = -1
        self._source_status = ()
        self._source_deadlines = {}
        self._pending_sounds: dict[HeardSoundV3, SoundProfile] = {}
        self._unresolved_cues: tuple[UnresolvedSoundCue, ...] = ()
        self._blast_sounds: dict[HeardSoundV3, None] = {}
        self._missing_swelling: dict[str, tuple[int, ThreatSourceSample]] = {}

    @property
    def unresolved_cues(self) -> tuple[UnresolvedSoundCue, ...]:
        return self._unresolved_cues

    def snapshot(self, now_ns: int) -> ThreatFactsSnapshot:
        self.expire(now_ns)
        entries = tuple(replace(fact, sources=tuple(replace(s,
            age_upper_ns=s.age_at(now_ns), sampled_at_decision_ns=now_ns)
            for s in fact.sources)) for _, fact in sorted(self._entries.items()))
        return ThreatFactsSnapshot(self._version, now_ns, entries, self._source_status,
                                   tuple(cue for cue in self._unresolved_cues if cue.meaning == _RANGED_SHOT))

    def expire(self, now_ns: int) -> ThreatFactsDelta:
        if now_ns < self._last_now:
            raise ValueError("facts require a monotonic decision clock")
        self._last_now = now_ns
        removed, updated, revoked = [], [], []
        for identity, fact in tuple(self._entries.items()):
            sources = []
            for sample in fact.sources:
                limit = (SERVER_AGGRO_MAX_AGE_NS if sample.source == "server_aggro"
                         else POSITION_FRESHNESS_NS)
                if sample.validity == "valid" and sample.age_at(now_ns) > limit:
                    sample = replace(sample, validity="stale")
                    revoked.append((identity, sample.source, "stale"))
                sources.append(sample)
            if not any(s.validity == "valid" for s in sources):
                del self._entries[identity]
                removed.append(identity)
            elif tuple(sources) != fact.sources:
                self._entries[identity] = replace(fact, sources=tuple(sources))
                updated.append(identity)
        self._links = {k: v for k, v in self._links.items() if v in self._entries}
        status = tuple((source, "stale" if state == "valid" and
            now_ns > self._source_deadlines.get(source, now_ns) else state, coverage)
            for source, state, coverage in self._source_status)
        if removed or updated or status != self._source_status:
            self._version += 1
        self._source_status = status
        return ThreatFactsDelta((), tuple(updated), tuple(removed), (), tuple(revoked))

    def update(self, observation: ObservationSnapshotV3, *, now_ns: int) -> ThreatFactsDelta:
        if type(observation) is not ObservationSnapshotV3:
            raise TypeError("threat facts require a formal V3 observation")
        if now_ns < observation.received_at_monotonic_ns or now_ns < self._last_now:
            raise ValueError("decision precedes observation or previous decision")
        if self._episode not in (None, observation.episode_id):
            raise ValueError("construct a new facts table for a new observer/world episode")
        if observation.sequence_id < self._last_sequence:
            raise ValueError("out-of-order observation")
        if observation.sequence_id == self._last_sequence:
            return self.expire(now_ns)
        self._episode = observation.episode_id
        self._last_sequence = observation.sequence_id
        self._last_now = now_ns
        before = dict(self._entries)
        reidentified, revoked = [], []
        group = usable_server_aggro(observation, now_ns)
        meta = group.metadata
        server = () if group.value is None else group.value.entities
        # Current UUID-verified links take priority over old track associations.
        for entity in server:
            identity = server_identity(entity.key)
            track = entity.visual_track_id
            if track is not None:
                old = "visual:" + track
                if old in self._entries:
                    prior = self._entries.pop(old)
                    existing = self._entries.get(identity)
                    sources = prior.sources if existing is None else tuple(
                        s for s in existing.sources if s.source != "vision") + prior.sources
                    ignition = prior
                    if (existing is not None and existing.ignition_heard_tick is not None
                            and (prior.ignition_heard_tick is None
                                 or existing.ignition_heard_tick >= prior.ignition_heard_tick)):
                        ignition = existing
                    self._entries[identity] = replace(
                        prior, identity=identity, sources=sources,
                        ignition_heard_tick=ignition.ignition_heard_tick,
                        ignition_fuse_ticks=ignition.ignition_fuse_ticks,
                        swelling_seen_tick=max(
                            (fact.swelling_seen_tick for fact in (prior, existing)
                             if fact is not None and fact.swelling_seen_tick is not None),
                            default=None,
                        ),
                    )
                    reidentified.append((old, identity))
                self._links[track] = identity
        incoming: dict[str, dict[str, ThreatSourceSample]] = {}
        keys = {}
        for entity in server:
            identity = server_identity(entity.key)
            keys[identity] = (entity.key.server_session_id, entity.key.dimension, entity.key.entity_uuid)
            b = entity.bounding_box
            incoming.setdefault(identity, {})["server_aggro"] = ThreatSourceSample(
                "server_aggro", (observation.sequence_id, observation.client_sample.clock_id,
                    observation.client_sample.started_at_monotonic_ns,
                    observation.client_sample.completed_at_monotonic_ns,
                    meta.server_tick, meta.sequence, meta.probe_sent_at_client_monotonic_ns),
                now_ns, server_aggro_age_upper_ns(observation, now_ns), "valid",
                (meta.server_session_id, meta.dimension, meta.scope_id, "complete"),
                _point(entity.position), _point(entity.velocity_blocks_per_tick),
                (b.min_x, b.min_y, b.min_z, b.max_x, b.max_y, b.max_z),
                entity.entity_type, None, entity.visual_track_id, entity.path)
        perception = observation.perception.value
        own = observation.self_state.value
        visual_valid = (observation.perception.status is FieldStatusV0.VALID
                        and observation.self_state.status is FieldStatusV0.VALID
                        and perception is not None and own is not None
                        and now_ns-observation.received_at_monotonic_ns <= POSITION_FRESHNESS_NS)
        visual_coverage = (() if perception is None else
            ("visible_entities", perception.entity_max_distance, perception.horizontal_fov_degrees,
             perception.vertical_fov_degrees, "truncated" if perception.entities_truncated else "complete",
             () if own is None else (_point(own.position), own.yaw_degrees, own.pitch_degrees)))
        if visual_valid:
            for entity in perception.visible_entities:
                identity = self._links.get(entity.track_id, "visual:" + entity.track_id)
                position = _point(world_vector(own.position, entity.relative_position))
                velocity = _point(world_vector(own.velocity, entity.relative_velocity))
                x, y, z = position
                sx, sy, sz = _point(entity.bounding_box_size)
                draw = {}
                model = _RANGED_MODELS.get(entity.entity_type)
                if model is not None and own.movement_tick_id is not None:
                    tick = own.movement_tick_id
                    drawing = is_drawing(entity) and entity.pose != "dying"
                    old = self._entries.get(identity)
                    previous = None if old is None else next(
                        (s for s in old.sources if s.source == "vision"), None)
                    started = None
                    if drawing and previous is not None:
                        # A brief camera gap cannot fit a second draw before
                        # this one has completed its draw and post-shot cooldown.
                        prior_start = previous.draw_started_tick
                        if prior_start is not None and tick < prior_start + model.draw_ticks + model.cooldown_ticks:
                            started = prior_start
                        elif (previous.drawing is False and previous.validity == "valid"
                              and previous.draw_seen_tick >= tick - 1):
                            started = tick
                    draw = dict(draw_seen_tick=tick, drawing=drawing, draw_started_tick=started,
                                last_shot_tick=None if previous is None else previous.last_shot_tick)
                incoming.setdefault(identity, {})["vision"] = ThreatSourceSample(
                    "vision", (observation.sequence_id, observation.client_sample.clock_id,
                        observation.client_sample.started_at_monotonic_ns,
                        observation.client_sample.completed_at_monotonic_ns),
                    now_ns, now_ns-observation.request_started_at_monotonic_ns, "valid", visual_coverage,
                    position, velocity, (x-sx/2, y, z-sz/2, x+sx/2, y+sy, z+sz/2),
                    entity.entity_type, entity.is_on_ground, entity.track_id,
                    bounding_box_size=(sx, sy, sz),
                    hurt_animation_ticks=entity.hurt_animation_ticks,
                    relative_position=_point(entity.relative_position),
                    relative_velocity=_point(entity.relative_velocity),
                    using_item=entity.using_item, active_hand=entity.active_hand,
                    creeper_swell_direction=entity.creeper_swell_direction,
                    creeper_swell_progress=entity.creeper_swell_progress,
                    creeper_charged=entity.creeper_charged, **draw)
        tick = None if own is None else own.movement_tick_id
        tracked = observation.tracked_entity.value
        for identity in self._entries.keys() | incoming.keys():
            old = self._entries.get(identity)
            samples = {} if old is None else {s.source: s for s in old.sources}
            for source, sample in tuple(samples.items()):
                if source in incoming.get(identity, {}):
                    continue
                complete = source == "server_aggro" or (visual_valid and not perception.entities_truncated)
                limit = SERVER_AGGRO_MAX_AGE_NS if source == "server_aggro" else POSITION_FRESHNESS_NS
                reason = "revoked" if complete else "stale" if sample.age_at(now_ns) > limit else None
                if reason is not None and sample.validity == "valid":
                    samples[source] = replace(sample, validity=reason)
                    revoked.append((identity, source, reason))
            samples.update(incoming.get(identity, {}))
            if not any(s.validity == "valid" for s in samples.values()):
                self._entries.pop(identity, None)
                continue
            kinds = {s.entity_type for s in samples.values() if s.validity == "valid"}
            if len(kinds) > 1:
                raise ValueError("UUID-linked sources disagree on species")
            tracks = tuple(sorted({s.visual_track_id for s in samples.values()
                                   if s.visual_track_id is not None}))
            vision = incoming.get(identity, {}).get("vision")
            swelling_seen = (
                (vision is not None and vision.creeper_swell_direction is not None)
                or (tracked is not None and tracked.creeper_swell_direction is not None
                    and tracked.track_id in tracks)
            )
            swelling_seen_tick = None if old is None else old.swelling_seen_tick
            if tick is not None and swelling_seen:
                swelling_seen_tick = tick
            self._entries[identity] = ThreatFact(
                identity, keys.get(identity, None if old is None else old.server_key), tracks,
                tuple(samples[k] for k in sorted(samples)),
                None if old is None else old.ignition_heard_tick,
                None if old is None else old.ignition_fuse_ticks,
                swelling_seen_tick,
            )
        self._update_sounds(observation, own)
        self_destructed = self._confirm_unseen_explosions(observation, group, before)
        self._links = {k: v for k, v in self._links.items() if v in self._entries}
        self._source_status = (
            ("vision", "valid" if visual_valid else "unavailable", visual_coverage),
            ("server_aggro", str(group.status), () if meta is None else
             (meta.server_session_id, meta.dimension, meta.scope_id)))
        self._source_deadlines = {}
        if visual_valid:
            self._source_deadlines["vision"] = observation.request_started_at_monotonic_ns+POSITION_FRESHNESS_NS
        if group.value is not None:
            self._source_deadlines["server_aggro"] = now_ns+SERVER_AGGRO_MAX_AGE_NS-server_aggro_age_upper_ns(observation, now_ns)
        self._version += 1
        promoted_old = {a for a, _ in reidentified}
        promoted_new = {b for _, b in reidentified}
        return ThreatFactsDelta(
            tuple(sorted(self._entries.keys()-before.keys()-promoted_new)),
            tuple(sorted(k for k in self._entries if k in before and self._entries[k] != before[k])),
            tuple(sorted(before.keys()-self._entries.keys()-promoted_old)),
            tuple(reidentified), tuple(revoked), self_destructed)

    def _sound_candidates(self, sound: HeardSoundV3, profile: SoundProfile, eye: Point):
        for fact in self._entries.values():
            if profile.meaning == _RANGED_SHOT:
                samples = (s for s in fact.sources if s.source == "vision" and s.validity == "valid"
                           and (model := _RANGED_MODELS.get(s.entity_type)) is not None
                           and model.shot_sound == sound.subtitle_key)
            else:
                samples = (s for s in fact.sources if s.validity == "valid" and s.entity_type == profile.species)
            sample = max(
                samples,
                key=lambda s: (s.sampling_basis[0], s.source == "vision"), default=None,
            )
            if sample is None:
                continue
            bands = quantize_sound(sample.position, eye, sound.listener_yaw,
                                   profile.nominal_volume, profile.attenuation_radius)
            if (bands is not None
                    and sound_direction_matches(sound.direction, sample.position, eye, sound.listener_yaw)
                    and abs(_LOUDNESS_BANDS[bands[1]] - _LOUDNESS_BANDS[sound.loudness]) <= 1):
                yield fact

    def _update_sounds(self, observation: ObservationSnapshotV3, own) -> None:
        if (not observation.heard_sounds and not self._pending_sounds
                and not any(fact.ignition_heard_tick is not None for fact in self._entries.values())):
            return
        if own is None or own.movement_tick_id is None:
            return
        tick = own.movement_tick_id
        for sound in observation.heard_sounds:
            profile = SOUND_PROFILES.get(sound.subtitle_key)
            if profile is not None and profile.meaning in (_IGNITION, _PRESENCE, _RANGED_SHOT):
                self._pending_sounds[sound] = profile

        if self._pending_sounds:
            eye = (None if own.eye_height_blocks is None
                   else (own.position.x, own.position.y + own.eye_height_blocks, own.position.z))
            for sound, profile in tuple(self._pending_sounds.items()):
                age = tick - sound.heard_movement_tick
                expiry = _RANGED_SOUND_TICKS if profile.meaning == _RANGED_SHOT else _SOUND_CUE_TICKS
                if age >= expiry:
                    del self._pending_sounds[sound]
                    continue
                if eye is None or age < 0:
                    continue
                candidates = tuple(self._sound_candidates(sound, profile, eye))
                if not candidates:
                    continue
                if profile.meaning == _RANGED_SHOT:
                    if len(candidates) == 1:
                        fact, = candidates
                        self._entries[fact.identity] = replace(fact, sources=tuple(
                            replace(s, last_shot_tick=max(s.last_shot_tick or 0, sound.heard_movement_tick))
                            if s.source == "vision" else s for s in fact.sources))
                        del self._pending_sounds[sound]
                    continue
                del self._pending_sounds[sound]
                if profile.meaning != _IGNITION or age >= _IGNITION_EXPIRY_TICKS:
                    continue
                for fact in candidates:
                    heard = fact.ignition_heard_tick
                    if heard is None or sound.heard_movement_tick > heard:
                        # A lone match identifies the source. With several matches
                        # each candidate could be swelling.
                        self._entries[fact.identity] = replace(
                            fact, ignition_heard_tick=sound.heard_movement_tick,
                            ignition_fuse_ticks=self._sound_fuse_ticks(age),
                        )
            self._unresolved_cues = tuple(
                UnresolvedSoundCue(profile.meaning, sound.direction, sound.loudness,
                                   sound.heard_movement_tick, sound.listener_yaw)
                for sound, profile in self._pending_sounds.items()
                if sound.heard_movement_tick <= tick
            )
        for identity, fact in self._entries.items():
            heard = fact.ignition_heard_tick
            if heard is None:
                continue
            age = tick - heard
            if age >= _IGNITION_EXPIRY_TICKS:
                self._entries[identity] = replace(fact, ignition_heard_tick=None, ignition_fuse_ticks=None)
                continue
            if fact.ignition_fuse_ticks is None:
                continue  # A visual observation already superseded this sound.
            seen = fact.swelling_seen_tick is not None and fact.swelling_seen_tick >= heard
            exploded = any(
                event.damage_type in {"minecraft:explosion", "minecraft:player_explosion"}
                and (event.source_entity_ref in fact.visual_track_ids
                     or event.direct_source_entity_ref in fact.visual_track_ids)
                for event in observation.damage_events
            )
            self._entries[identity] = replace(
                fact, ignition_fuse_ticks=None if seen or exploded else self._sound_fuse_ticks(age),
            )

    def _confirm_unseen_explosions(
        self, observation: ObservationSnapshotV3, group: ServerAggroObservationV1,
        before: dict[str, ThreatFact],
    ) -> tuple[str, ...]:
        own = observation.self_state.value
        if own is None or own.movement_tick_id is None or own.eye_height_blocks is None:
            return ()
        tick = own.movement_tick_id
        for sound in observation.heard_sounds:
            profile = SOUND_PROFILES.get(sound.subtitle_key)
            if profile is not None and profile.meaning == _EXPLOSION:
                self._blast_sounds[sound] = None
        # The two channels can cross in flight. Retain evidence only for the
        # remaining fuse window, and discard a disappearance if the mob returns.
        for sound in tuple(self._blast_sounds):
            if tick - sound.heard_movement_tick >= _IGNITION_EXPIRY_TICKS - _IGNITION_TICKS_TO_EXPLOSION:
                del self._blast_sounds[sound]
        for identity, (heard, _) in tuple(self._missing_swelling.items()):
            if identity in self._entries or tick - heard >= _IGNITION_EXPIRY_TICKS:
                del self._missing_swelling[identity]

        # Only a usable complete sample of the same scope establishes absence.
        if group.value is None:
            return ()
        meta = group.metadata
        scope = (meta.server_session_id, meta.dimension, meta.scope_id, "complete")
        for identity in before.keys() - self._entries.keys():
            fact = before[identity]
            heard = fact.ignition_heard_tick
            if (fact.ignition_fuse_ticks is None or heard is None
                    or not _IGNITION_TICKS_TO_EXPLOSION - _IGNITION_MARGIN_TICKS
                    <= tick - heard < _IGNITION_EXPIRY_TICKS):
                continue
            sample = next((s for s in fact.sources if s.source == "server_aggro"
                           and s.validity == "valid" and s.coverage == scope), None)
            if sample is not None:
                self._missing_swelling[identity] = (heard, sample)

        if not self._blast_sounds or not self._missing_swelling:
            return ()
        confirmed = []
        eye = own.position.x, own.position.y + own.eye_height_blocks, own.position.z
        for sound in tuple(self._blast_sounds):
            if sound.heard_movement_tick > tick:
                continue
            candidates = [
                identity for identity, (heard, sample) in self._missing_swelling.items()
                if sample.coverage == scope
                and _IGNITION_TICKS_TO_EXPLOSION <= sound.heard_movement_tick - heard < _IGNITION_EXPIRY_TICKS
                and sound_direction_matches(sound.direction, sample.position, eye, sound.listener_yaw)
            ]
            if len(candidates) == 1:
                identity, = candidates
                confirmed.append(identity)
                del self._missing_swelling[identity]
                del self._blast_sounds[sound]
        return tuple(sorted(confirmed))

    @staticmethod
    def _sound_fuse_ticks(age: int) -> int:
        return max(0, _IGNITION_TICKS_TO_EXPLOSION - age - _IGNITION_MARGIN_TICKS)
