"""Entity lookup and relative-to-world conversion without skill policy."""
from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum

from mc2p.contracts.common import FieldStatusV0
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v2 import VisibleEntityV2
from mc2p.contracts.observation_v3 import ObservationSnapshotV3, TrackedEntityStateV3


class ObservedEntitySource(StrEnum):
    VISION = "vision"
    TRACKED = "tracked"


@dataclass(frozen=True, slots=True)
class ObservedEntityV1:
    track_id: str
    entity_type: str
    source: ObservedEntitySource
    relative_position: Vec3V0
    relative_velocity: Vec3V0
    # World values are None when the observation carries no self state.
    position: Vec3V0 | None
    velocity: Vec3V0 | None
    size: Vec3V0
    on_ground: bool | None
    health_points: float | None
    max_health_points: float | None
    is_dead: bool | None
    is_loaded: bool | None
    observation_sequence_id: int
    received_at_monotonic_ns: int


def world_vector(origin: Vec3V0, relative: Vec3V0) -> Vec3V0:
    return Vec3V0(origin.x + relative.x, origin.y + relative.y, origin.z + relative.z)


def _entity_fact(observation: ObservationSnapshotV3,
                 entity: VisibleEntityV2 | TrackedEntityStateV3,
                 source: ObservedEntitySource) -> ObservedEntityV1:
    own = observation.self_state.value
    tracked = source is ObservedEntitySource.TRACKED
    return ObservedEntityV1(
        entity.track_id, entity.entity_type, source,
        entity.relative_position, entity.relative_velocity,
        None if own is None else world_vector(own.position, entity.relative_position),
        None if own is None else world_vector(own.velocity, entity.relative_velocity),
        entity.bounding_box_size, None if tracked else entity.is_on_ground,
        entity.health_points if tracked else None,
        entity.max_health_points if tracked else None,
        entity.is_dead if tracked else None,
        entity.is_loaded if tracked else None,
        observation.sequence_id, observation.received_at_monotonic_ns,
    )


def visible_entity(observation: ObservationSnapshotV3,
                   track_id: str) -> ObservedEntityV1 | None:
    group = observation.perception
    if group.status is not FieldStatusV0.VALID or group.value is None:
        return None
    entity = next((item for item in group.value.visible_entities
                   if item.track_id == track_id), None)
    return (None if entity is None else
            _entity_fact(observation, entity, ObservedEntitySource.VISION))


def tracked_entity(observation: ObservationSnapshotV3,
                   track_id: str) -> ObservedEntityV1 | None:
    entity = observation.tracked_entity.value
    if entity is None or entity.track_id != track_id:
        return None
    return _entity_fact(observation, entity, ObservedEntitySource.TRACKED)


def visible_entities(observation: ObservationSnapshotV3) -> tuple[ObservedEntityV1, ...]:
    group = observation.perception
    if group.status is not FieldStatusV0.VALID or group.value is None:
        return ()
    return tuple(_entity_fact(observation, entity, ObservedEntitySource.VISION)
                 for entity in group.value.visible_entities)
