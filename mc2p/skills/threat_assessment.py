"""Pure D146 adult-zombie estimates; no navigation or body-control integration.

Positions are absolute feet positions, velocities blocks/tick. Predictions assume
constant observed world velocity, with downward displacement cancelled for
explicitly grounded bodies; contact time assumes constant *relative*
velocity (including the player's observed velocity), not an inferred AI target.
Geometry supports only straight travel on one level. Walls, gaps and height
changes block that model; unknown cells remain unknown. Consequently "blocked"
means this simple path is blocked, never that the mob cannot find another path.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import json
import math
from pathlib import Path
from typing import Literal

from mc2p.contracts.common import FieldStatusV0
from mc2p.contracts.observation_v3 import ObservationSnapshotV3
from mc2p.contracts.server_aggro import (
    ServerAggroObservationV1, server_aggro_age_upper_ns, usable_server_aggro,
)

Point = tuple[float, float, float]
Cell = tuple[int, int, int]
Reachability = Literal["clear", "blocked", "unknown"]
_PLAYER_SIZE = (.6, 1.8, .6)
# Convert the existing blocks/game-tick velocity for the constant-velocity
# estimate. Server tick counters never supply elapsed wall time.
NOMINAL_GAME_TICK_NS = 50_000_000
_CONFIG = Path(__file__).resolve().parents[2] / "config/combat/species-v1.json"


@dataclass(frozen=True, slots=True)
class KnownGeometry:
    """Copied lawful known cells. Missing cells are unknown, including support."""
    empty_cells: frozenset[Cell]
    blocked_cells: frozenset[Cell]

    def __post_init__(self):
        object.__setattr__(self, "empty_cells", frozenset(self.empty_cells))
        object.__setattr__(self, "blocked_cells", frozenset(self.blocked_cells))
        if self.empty_cells & self.blocked_cells:
            raise ValueError("geometry cells cannot be both empty and blocked")

    @classmethod
    def from_observation(cls, observation: ObservationSnapshotV3) -> KnownGeometry:
        perception = observation.perception.value
        if perception is None:
            return cls(frozenset(), frozenset())
        return cls(
            frozenset(b.position for b in perception.blocks
                      if b.collision.kind == "empty" and b.fluid_id is None),
            frozenset(b.position for b in perception.blocks
                      if b.collision.kind in ("full_cube", "boxes")),
        )


@dataclass(frozen=True, slots=True)
class MobSpecies:
    entity_type: str
    adult_min_height_blocks: float
    movement_speed_blocks_per_tick: float
    melee_box_expansion_blocks: float
    ranged: bool
    explodes: bool
    aggro_range_blocks: float


@dataclass(frozen=True, slots=True)
class ExplosionProfile:
    ignition_distance: float
    defuse_distance: float
    fuse_ticks: int
    power: int
    charged_power: int

    def radius(self, charged: bool) -> float:
        return 2.0 * (self.charged_power if charged else self.power)

    def remaining_ticks(self, progress: float | None, age_ticks: float = 0.0) -> int:
        # Rendering advances the animation locally. Allow three ticks for
        # synchronization/animation lag in addition to the sample's measured age.
        if progress is None:
            return 0
        return max(0, math.floor((1.0 - progress) * self.fuse_ticks - 3 - age_ticks))


def explosion_damage(distance: float, radius: float) -> float:
    """Raw Minecraft damage at full exposure."""
    if distance > radius:
        return 0.0
    exposure = 1.0 - distance / radius
    return (exposure * exposure + exposure) * 3.5 * radius + 1.0


@dataclass(frozen=True, slots=True)
class RangedProfile:
    draw_ticks: int
    cooldown_ticks: int
    projectile_speed: float
    spread: float
    shot_sound: str
    back_away_distance: float
    stop_backing_distance: float
    strafe_distance: float
    cancel_after_lost_ticks: int
    response_window_ticks: int
    reaction_margin_ticks: int
    projectile_horizon_ticks: int


@dataclass(frozen=True, slots=True)
class SpeciesProfile:
    entity_type: str
    engagement: str
    max_health_points: float
    adult_min_height_blocks: float | None = None
    movement_speed_blocks_per_tick: float | None = None
    movement_speed_attribute: float | None = None
    melee_box_expansion_blocks: float | None = None
    attack_interval_ticks: int | None = None
    natural_armor_points: float = 0.0
    ranged: bool = False
    explodes: bool = False
    aggro_range_blocks: float | None = None
    panic_window_ticks: int | None = None
    panic_destination_radius_blocks: int | None = None
    panic_speed_multiplier: float | None = None
    explosion: ExplosionProfile | None = None
    ranged_attack: RangedProfile | None = None
    attack_damage_points: float = 0.0

    @property
    def damage_interval_ticks(self) -> int | None:
        if self.ranged_attack is not None:
            return self.ranged_attack.draw_ticks + self.ranged_attack.cooldown_ticks
        if self.explosion is not None:
            return self.explosion.fuse_ticks
        return self.attack_interval_ticks


def _read_species_config(path: Path = _CONFIG) -> dict:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data["schema_version"] != "mc2p.species.v1":
        raise ValueError("unsupported species configuration")
    return data


def load_species(path: Path = _CONFIG) -> tuple[MobSpecies, ...]:
    data = _read_species_config(path)
    return tuple(MobSpecies(name, **{key: value[key] for key in (
        "adult_min_height_blocks", "movement_speed_blocks_per_tick",
        "melee_box_expansion_blocks", "ranged", "explodes", "aggro_range_blocks")})
                 for name, value in sorted(data["species"].items())
                 if value.get("engagement") == "melee")


def load_species_profiles(path: Path = _CONFIG) -> tuple[SpeciesProfile, ...]:
    data = _read_species_config(path)
    profiles = tuple(
        SpeciesProfile(
            entity_type=name,
            engagement=value["engagement"],
            max_health_points=float(value["max_health_points"]),
            adult_min_height_blocks=value.get("adult_min_height_blocks"),
            movement_speed_blocks_per_tick=value.get("movement_speed_blocks_per_tick"),
            movement_speed_attribute=value.get("movement_speed_attribute"),
            melee_box_expansion_blocks=value.get("melee_box_expansion_blocks"),
            attack_interval_ticks=value.get("attack_interval_ticks"),
            attack_damage_points=float(value.get("attack_damage_points", 0.0)),
            natural_armor_points=float(value.get("natural_armor_points", 0.0)),
            ranged=bool(value.get("ranged", False)),
            explodes=bool(value.get("explodes", False)),
            aggro_range_blocks=value.get("aggro_range_blocks"),
            panic_window_ticks=value.get("panic_window_ticks"),
            panic_destination_radius_blocks=value.get("panic_destination_radius_blocks"),
            panic_speed_multiplier=value.get("panic_speed_multiplier"),
            explosion=ExplosionProfile(**value["explosion"]) if "explosion" in value else None,
            ranged_attack=RangedProfile(**value["ranged_attack"]) if "ranged_attack" in value else None,
        )
        for name, value in sorted(data["species"].items())
    )
    variants = tuple(
        replace(profile, entity_type=name,
                max_health_points=variant.get("max_health_points", profile.max_health_points),
                ranged_attack=replace(profile.ranged_attack, cooldown_ticks=variant.get(
                    "cooldown_ticks", profile.ranged_attack.cooldown_ticks)))
        for profile in profiles if profile.ranged_attack is not None
        for name, variant in data["species"][profile.entity_type].get("variants", {}).items()
    )
    return profiles + variants


@dataclass(frozen=True, slots=True)
class PredictedPosition:
    after_ticks: int
    position: Point
    reachability: Reachability


@dataclass(frozen=True, slots=True)
class Threat:
    entity_id: str
    entity_type: str
    source: str
    has_aggro: bool
    position: Point
    velocity: Point
    bounding_box_size: Point
    predictions: tuple[PredictedPosition, ...]
    contact_ticks: int | None
    contact_basis: str
    reachability: Reachability
    blocks_route: bool | None
    visual_track_id: str | None
    sample_server_tick: int | None
    sample_age_upper_ns: int | None
    prediction_origin: PredictedPosition


@dataclass(frozen=True, slots=True)
class DangerCost:
    """None value means insufficient geometry, never a safe zero cost.

    Reachability describes routes from relevant threats to the query position,
    not permission to traverse a navigation tile. No relevant zone (including
    an empty set or threats outside the horizon) returns zero/clear. Zero/blocked
    means every relevant zone has a known blocked path to the queried position.
    """
    value: float | None
    reachability: Reachability


@dataclass(frozen=True, slots=True)
class _DangerZone:
    position: Point
    size: Point
    expansion: float
    travel_distance: float


@dataclass(frozen=True, slots=True)
class DangerCostSnapshot:
    """Immutable, nonnegative soft cost field indexed by x/y/z feet position.

    A zone allows up to horizon_ticks of nominal mob travel. This is potential
    exposure, not an assertion that a merely visible zombie is chasing us.
    """
    sample_tick: int
    horizon_ticks: int
    geometry: KnownGeometry
    zones: tuple[_DangerZone, ...]

    def cost_at(self, position: Point) -> DangerCost:
        cost, unknown, relevant_zone = 0., False, False
        for zone in self.zones:
            dx, dz = abs(position[0] - zone.position[0]), abs(position[2] - zone.position[2])
            rx = (zone.size[0] + _PLAYER_SIZE[0]) / 2 + zone.expansion
            rz = (zone.size[2] + _PLAYER_SIZE[2]) / 2 + zone.expansion
            distance = math.hypot(max(0., dx-rx), max(0., dz-rz))
            if distance > zone.travel_distance + 1e-9:
                continue
            relevant_zone = True
            reachable = _reachability(self.geometry, zone.position, position, zone.size)
            if reachable == "unknown":
                unknown = True
            elif reachable == "clear":
                cost += 1. - distance / (zone.travel_distance + 1.)
        if unknown:
            return DangerCost(None, "unknown")
        return DangerCost(cost, "clear" if cost > 0 or not relevant_zone else "blocked")


@dataclass(frozen=True, slots=True)
class ThreatAssessment:
    threats: tuple[Threat, ...]
    cost_snapshot: DangerCostSnapshot
    aggro_available: bool
    perception_complete: bool
    unsupported_entities: tuple[str, ...]
    server_aggro: ServerAggroObservationV1


def _point(vector) -> Point:
    return vector.x, vector.y, vector.z


def _server_entity_id(entity) -> str:
    key = entity.key
    return f"{key.server_session_id}/{key.dimension}/{key.entity_uuid}"


def _supported_velocity(velocity: Point, on_ground: bool) -> Point:
    # Ground support cancels downward displacement even when raw Java/calculator
    # velocity retains the gravity term. Keep raw velocities in returned facts.
    return (velocity[0], 0., velocity[2]) if on_ground and velocity[1] <= 0. else velocity


def _at(a: Point, b: Point, fraction: float) -> Point:
    return tuple(a[i] + fraction * (b[i]-a[i]) for i in range(3))


def _body_cells(position: Point, size: Point):
    x, y, z = position
    for cx in range(math.floor(x-size[0]/2+1e-8), math.floor(x+size[0]/2-1e-8)+1):
        for cy in range(math.floor(y+1e-8), math.floor(y+size[1]-1e-8)+1):
            for cz in range(math.floor(z-size[2]/2+1e-8), math.floor(z+size[2]/2-1e-8)+1):
                yield cx, cy, cz


def _reachability(geometry: KnownGeometry, start: Point, end: Point, size: Point) -> Reachability:
    # No stairs, jumping, falling or multi-floor propagation in this first model.
    if abs(start[1]-end[1]) > .05:
        return "blocked"
    unknown = False
    steps = max(1, math.ceil(math.dist(start, end)/.1))
    for index in range(steps+1):
        point = _at(start, end, index/steps)
        cells = tuple(_body_cells(point, size))
        if any(cell in geometry.blocked_cells for cell in cells):
            return "blocked"
        if any(cell not in geometry.empty_cells for cell in cells):
            unknown = True
        # Requiring known solid support prevents the model walking over a gap.
        support = (math.floor(point[0]), math.floor(point[1]-1e-8), math.floor(point[2]))
        if support in geometry.empty_cells:
            return "blocked"
        if support not in geometry.blocked_cells:
            unknown = True
    return "unknown" if unknown else "clear"


def _predict(geometry: KnownGeometry, position: Point, velocity: Point, size: Point,
             ticks: int, *, elapsed_ticks: float = 0.) -> PredictedPosition:
    # elapsed_ticks advances a raw sample to the decision. Ordinary prediction
    # calls start from that estimate and leave elapsed_ticks at zero.
    destination = tuple(position[i]+velocity[i]*(elapsed_ticks+ticks) for i in range(3))
    status = _reachability(geometry, position, destination, size)
    if status == "clear":
        return PredictedPosition(ticks, tuple(round(v, 12) for v in destination), status)
    # Keep the last supported, known-free point. An unknown route is not a
    # license to extrapolate into unseen space.
    steps = max(1, math.ceil(math.dist(position, destination)/.05))
    last = position
    for index in range(1, steps+1):
        point = _at(position, destination, index/steps)
        if _reachability(geometry, last, point, size) != "clear":
            break
        last = point
    return PredictedPosition(ticks, tuple(round(v, 12) for v in last), status)


def _contact_ticks(relative: Point, velocity: Point, size: Point) -> int | None:
    # Swept horizontal AABBs, including oblique approaches and bodies already touching.
    entry, exit_ = 0., math.inf
    for axis in (0, 2):
        radius = (size[axis]+_PLAYER_SIZE[axis])/2
        p, speed = relative[axis], velocity[axis]
        if abs(speed) < 1e-12:
            if abs(p) > radius:
                return None
            continue
        a, b = sorted(((-radius-p)/speed, (radius-p)/speed))
        entry, exit_ = max(entry, a), min(exit_, b)
    if entry > exit_ or exit_ < 0:
        return None
    return max(0, math.ceil(entry-1e-9))


def _route_points(route: tuple[Point, ...], distance_limit: float):
    if not route:
        return
    yield route[0]
    remaining = distance_limit
    for start, end in zip(route, route[1:]):
        distance = math.dist(start, end)
        fraction = 1. if distance == 0 else min(1., remaining/distance)
        finish = _at(start, end, fraction)
        steps = max(1, math.ceil(math.dist(start, finish)/.1))
        for index in range(1, steps+1):
            yield _at(start, finish, index/steps)
        remaining -= distance
        if remaining <= 0:
            break


def evaluate_threats(observation: ObservationSnapshotV3, *,
                     now_ns: int, route: tuple[Point, ...] = (),
                     geometry: KnownGeometry | None = None, horizon_ticks: int = 20,
                     prediction_ticks: tuple[int, ...] = (1, 5, 10),
                     route_distance_blocks: float = 8.,
                     species: tuple[MobSpecies, ...] | None = None) -> ThreatAssessment:
    """Evaluate one V3 frame without changing it or retaining any task state.

    blocks_route scans the first route_distance_blocks of the supplied polyline,
    including segment interiors. None means its risk is unknown. No route timing
    is inferred, so this is a spatial near-route check rather than collision
    scheduling. geometry may contain accumulated *lawful* world knowledge.
    """
    if type(observation) is not ObservationSnapshotV3:
        raise TypeError("threat assessment requires a formal V3 observation")
    if horizon_ticks < 0 or any(type(t) is not int or t < 0 for t in prediction_ticks):
        raise ValueError("prediction times must be nonnegative ticks")
    if route_distance_blocks < 0:
        raise ValueError("route distance must be nonnegative")
    own = observation.self_state.value
    if own is None:
        raise ValueError("self state is required for absolute positions and velocities")
    origin, own_velocity = _point(own.position), _point(own.velocity)
    geometry = geometry if geometry is not None else KnownGeometry.from_observation(observation)
    by_type = {s.entity_type: s for s in (load_species() if species is None else species)}
    perception = observation.perception.value
    visible = () if perception is None else perception.visible_entities
    aggro_group = usable_server_aggro(observation, now_ns)
    aggro = aggro_group.value
    server_age = None if aggro is None else server_aggro_age_upper_ns(observation, now_ns)
    linked = {} if aggro is None else {e.visual_track_id: e for e in aggro.entities
                                     if e.visual_track_id is not None}
    inputs, used_server_ids = [], set()
    for entity in visible:
        relative, relative_velocity = _point(entity.relative_position), _point(entity.relative_velocity)
        position = tuple(origin[i]+relative[i] for i in range(3))
        velocity = tuple(own_velocity[i]+relative_velocity[i] for i in range(3))
        fact = linked.get(entity.track_id)
        if fact is not None:
            if fact.entity_type != entity.entity_type:
                raise ValueError("linked visual and server species disagree")
            used_server_ids.add(fact.key)
        inputs.append((entity.track_id if fact is None else _server_entity_id(fact),
                       entity.entity_type, position, velocity,
                       _point(entity.bounding_box_size), fact is not None,
                       "visible_and_server_aggro" if fact is not None else "visible",
                       entity.is_on_ground, entity.track_id, None, None))
    if aggro is not None:
        inputs.extend((_server_entity_id(e),
                       e.entity_type, _point(e.position), _point(e.velocity_blocks_per_tick),
                       e.bounding_box.size, True, "server_aggro", False,
                       e.visual_track_id, aggro.server_tick, server_age) for e in aggro.entities
                      if e.key not in used_server_ids)
    threats, zones, unsupported = [], [], []
    for (ref, kind, position, velocity, size, has_aggro, source, on_ground,
         visual_track_id, sample_tick, sample_age) in inputs:
        descriptor = by_type.get(kind)
        if descriptor is None or (not has_aggro and size[1] < descriptor.adult_min_height_blocks):
            unsupported.append(ref)
            continue
        motion_velocity = _supported_velocity(velocity, on_ground)
        elapsed_ticks = 0. if sample_age is None else sample_age/NOMINAL_GAME_TICK_NS
        prediction_origin = (PredictedPosition(0, position, _reachability(geometry, position, position, size))
                             if sample_age is None else
                             _predict(geometry, position, motion_velocity, size, 0, elapsed_ticks=elapsed_ticks))
        current_position = prediction_origin.position
        reachability = _reachability(geometry, current_position, origin, size)
        if (sample_age is not None and reachability != "blocked"
                and prediction_origin.reachability != "clear"):
            reachability = prediction_origin.reachability
        relative = tuple(current_position[i]-origin[i] for i in range(3))
        relative_velocity = tuple(velocity[i]-own_velocity[i] for i in range(3))
        contact = (_contact_ticks(relative, relative_velocity, size)
                   if reachability == "clear" else None)
        if contact is not None:
            mob_end = tuple(current_position[i]+motion_velocity[i]*contact for i in range(3))
            player_velocity = _supported_velocity(own_velocity, own.is_on_ground)
            player_end = tuple(origin[i]+player_velocity[i]*contact for i in range(3))
            if (_reachability(geometry, current_position, mob_end, size) != "clear"
                    or _reachability(geometry, origin, player_end, _PLAYER_SIZE) != "clear"):
                contact = None
        predictions = tuple(_predict(geometry, current_position, motion_velocity, size, ticks)
                            for ticks in prediction_ticks)
        if sample_age is not None and prediction_origin.reachability != "clear":
            predictions = tuple(PredictedPosition(p.after_ticks, p.position, prediction_origin.reachability)
                                for p in predictions)
        zone = _DangerZone(current_position, size, descriptor.melee_box_expansion_blocks,
                           descriptor.movement_speed_blocks_per_tick*horizon_ticks)
        zones.append(zone)
        snapshot = DangerCostSnapshot(observation.world_time_ticks.value, horizon_ticks,
                                      geometry, (zone,))
        costs = tuple(snapshot.cost_at(point).value
                      for point in _route_points(tuple(route), route_distance_blocks))
        blocks_route = True if any(v is not None and v > 0 for v in costs) else (
            None if any(v is None for v in costs) else False)
        threats.append(Threat(ref, kind, source, has_aggro, position, velocity, size,
                              predictions, contact, "constant_relative_velocity",
                              reachability, blocks_route, visual_track_id, sample_tick,
                              sample_age, prediction_origin))
    return ThreatAssessment(tuple(threats), DangerCostSnapshot(
        observation.world_time_ticks.value, horizon_ticks, geometry, tuple(zones)),
        aggro is not None,
        observation.perception.status is FieldStatusV0.VALID and not perception.entities_truncated,
        tuple(unsupported), aggro_group)
