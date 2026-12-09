"""Closed revision-1 JSON grammar for the independent server-aggro group."""
from __future__ import annotations

from mc2p.backends import client_observation_payload as wire
from mc2p.contracts.common import FieldStatusV0
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.server_aggro import (
    AggroAvailabilityV1, AggroCompletenessV1, ClientEntityPresenceV1,
    SERVER_AGGRO_MAX_ENTITIES,
    ServerAggroAabbV1, ServerAggroEntityV1, ServerAggroMetadataV1, ServerAggroPathV1,
    ServerAggroObservationV1, ServerAggroReasonV1, ServerAggroSnapshotV1,
    ServerEntityKeyV1,
)

METADATA_FIELDS = frozenset(ServerAggroMetadataV1.__dataclass_fields__)
ENTITY_FIELDS = frozenset({
    "entity_uuid", "network_entity_id", "entity_type", "position",
    "velocity_blocks_per_tick", "bounding_box", "visual_track_id", "client_presence",
})


def _vector(raw, name):
    if type(raw) is not list or len(raw) != 3:
        raise wire.ClientObservationPayloadError(name + " must be a three-element array")
    return Vec3V0(*(wire._number(v, name) for v in raw))


def _path(raw):
    if raw is None:
        return None
    item = wire._object(raw, {"target_block", "end_node", "reaches_target",
                              "first_seen_server_tick"}, "server aggro path")
    triples = []
    for name in ("target_block", "end_node"):
        value = wire._array(item[name], "path " + name)
        if len(value) != 3:
            raise wire.ClientObservationPayloadError("path " + name + " needs three coordinates")
        triples.append(tuple(wire._integer(v, "path " + name) for v in value))
    return ServerAggroPathV1(*triples, wire._boolean(item["reaches_target"], "path reaches target"),
        wire._integer(item["first_seen_server_tick"], "path first seen server tick"))


def decode_server_aggro_group(raw) -> ServerAggroObservationV1:
    item = wire._object(raw, {"status", "source_kind", "reason_code", "metadata", "value"}, "server aggro")
    meta = None
    if item["metadata"] is not None:
        data = wire._object(item["metadata"], METADATA_FIELDS, "server aggro metadata")
        meta = ServerAggroMetadataV1(**{
            **data,
            "availability": AggroAvailabilityV1(data["availability"]),
            "completeness": AggroCompletenessV1(data["completeness"]),
        })
    value = None
    if item["value"] is not None:
        data = wire._object(item["value"], {"observer_uuid", "scope_id", "server_tick", "sequence", "entities"}, "server aggro snapshot")
        entities = wire._array(data["entities"], "server aggro entities")
        if meta is None or len(entities) > SERVER_AGGRO_MAX_ENTITIES:
            raise wire.ClientObservationPayloadError("server aggro entities lack header or exceed budget")
        decoded = []
        for raw_entity in entities:
            fields = ENTITY_FIELDS | ({"path"} if type(raw_entity) is dict and "path" in raw_entity else set())
            e = wire._object(raw_entity, fields, "server aggro entity")
            box = wire._array(e["bounding_box"], "server aggro bounding box")
            if len(box) != 6:
                raise wire.ClientObservationPayloadError("server aggro bounding box needs six coordinates")
            decoded.append(ServerAggroEntityV1(
                ServerEntityKeyV1(meta.server_session_id, meta.dimension, e["entity_uuid"]),
                wire._integer(e["network_entity_id"], "network entity id"),
                wire._string(e["entity_type"], "entity type"),
                _vector(e["position"], "server position"),
                _vector(e["velocity_blocks_per_tick"], "server velocity"),
                ServerAggroAabbV1(*(wire._number(v, "bounding box coordinate") for v in box)),
                wire._optional_string(e["visual_track_id"], "visual track id"),
                ClientEntityPresenceV1(e["client_presence"]), _path(e.get("path")),
            ))
        value = ServerAggroSnapshotV1(data["observer_uuid"], data["scope_id"],
                                      data["server_tick"], data["sequence"], tuple(decoded))
    return ServerAggroObservationV1(
        FieldStatusV0(item["status"]), wire._string(item["source_kind"], "aggro source"),
        None if item["reason_code"] is None else ServerAggroReasonV1(item["reason_code"]), meta, value,
    )
