"""Revision-1 fixtures; historical observation fixtures deliberately stay old."""
from dataclasses import astuple, replace
from uuid import NAMESPACE_OID, uuid5

from mc2p.backends.client_observation_payload_v3 import (
    decode_client_observation_payload_v3, snapshot_v3_from_payload,
)
from mc2p.contracts.common import FieldStatusV0
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.server_aggro import (
    AggroAvailabilityV1, AggroCompletenessV1, ClientEntityPresenceV1,
    SERVER_AGGRO_SCOPE, SERVER_AGGRO_SOURCE, ServerAggroAabbV1, ServerAggroEntityV1,
    ServerAggroMetadataV1, ServerAggroObservationV1, ServerAggroSnapshotV1, ServerEntityKeyV1,
)
from tests.observation_v3_fixtures import encoded, valid_payload_value
from tests.sim.server_aggro import SIM_OBSERVER_UUID, SIM_SERVER_SESSION

SUBSCRIPTION = "d1a64657-8b41-4595-a245-71bfc59ec061"


def entity_fact(label="zombie", kind="minecraft:zombie", position=(.5, 64., 3.5),
                velocity=(0., 0., -.1), size=(.6, 1.95, .6), track=None, network_id=67):
    x, y, z = position
    return ServerAggroEntityV1(
        ServerEntityKeyV1(SIM_SERVER_SESSION, "minecraft:overworld", str(uuid5(NAMESPACE_OID, label))),
        network_id, kind, Vec3V0(*position), Vec3V0(*velocity),
        ServerAggroAabbV1(x-size[0]/2, y, z-size[2]/2, x+size[0]/2, y+size[1], z+size[2]/2),
        track, ClientEntityPresenceV1.LOADED if track else ClientEntityPresenceV1.NOT_LOADED,
    )


def group_for(observation, entities=()):
    entities = tuple(sorted(entities, key=lambda e: e.key.entity_uuid))
    tick, sequence = 320, 291
    meta = ServerAggroMetadataV1(1, SIM_SERVER_SESSION, SUBSCRIPTION, SIM_OBSERVER_UUID,
        "minecraft:overworld", tick, sequence, SERVER_AGGRO_SCOPE, AggroAvailabilityV1.AVAILABLE,
        AggroCompletenessV1.COMPLETE, len(entities), observation.client_sample.clock_id,
        9000, 16, 8900)
    return ServerAggroObservationV1(FieldStatusV0.VALID, SERVER_AGGRO_SOURCE, None, meta,
        ServerAggroSnapshotV1(SIM_OBSERVER_UUID, SERVER_AGGRO_SCOPE, tick, sequence, entities))


def with_aggro(observation, entities=()):
    return replace(observation, observation_revision=1, server_aggro=group_for(observation, entities))


def entity_wire(entity, *, association=True):
    result = dict(entity_uuid=entity.key.entity_uuid, network_entity_id=entity.network_entity_id,
        entity_type=entity.entity_type, position=list(astuple(entity.position)),
        velocity_blocks_per_tick=list(astuple(entity.velocity_blocks_per_tick)),
        bounding_box=list(astuple(entity.bounding_box)))
    if entity.path is not None:
        from mc2p.runtime.trace import trace_projection
        result["path"] = trace_projection(entity.path)
    if association:
        result.update(visual_track_id=entity.visual_track_id, client_presence=entity.client_presence.value)
    return result


def revision_one_payload(entities=()):
    from tests.observation_v3_fixtures import valid_snapshot_v3
    group = group_for(valid_snapshot_v3(), entities)
    meta = {name: getattr(group.metadata, name) for name in group.metadata.__dataclass_fields__}
    value = dict(observer_uuid=SIM_OBSERVER_UUID, scope_id=SERVER_AGGRO_SCOPE,
                 server_tick=320, sequence=291,
                 entities=[entity_wire(e) for e in group.value.entities])
    result = valid_payload_value()
    # Keep the JVM clock independent of Python's deliberately distant clock.
    result["client_sample"].update(started_at_monotonic_ns=9000, completed_at_monotonic_ns=9010)
    result.update(observation_revision=1, server_aggro=dict(status="valid", source_kind=SERVER_AGGRO_SOURCE,
                  reason_code=None, metadata=meta, value=value))
    return result


def decode_snapshot(value, *, causal=True, received=101_000_000, started=100_000_000):
    return snapshot_v3_from_payload(decode_client_observation_payload_v3(encoded(value)),
        episode_id="aggro-test", request_sequence_id=None, request_started_at_monotonic_ns=started,
        received_at_monotonic_ns=received, controller_clock_id="python-test", source_backend="sim",
        client_sample_after_request=causal)
