"""Test-only client cache and injectable queue; actors receive only typed facts.

Server tick, probe send, client receive, client collection and Python receive
are independent inputs. This models the Java cache; it is not a second actor
cache and never exports the simulator's entity table.
"""
from __future__ import annotations

from collections import OrderedDict
from copy import deepcopy
from dataclasses import replace
import json
from uuid import uuid4

from mc2p.backends import client_observation_payload as wire
from mc2p.backends.server_aggro_payload import decode_server_aggro_group, ENTITY_FIELDS
from mc2p.contracts.common import ContractViolation, FieldStatusV0
from mc2p.contracts.server_aggro import (
    SERVER_AGGRO_ENTITY_TYPES,
    SERVER_AGGRO_MAX_AGE_NS, SERVER_AGGRO_MAX_ENTITIES, SERVER_AGGRO_MAX_MESSAGE_BYTES,
    SERVER_AGGRO_SCOPE, SERVER_AGGRO_SOURCE, ServerAggroObservationV1,
    ServerAggroReasonV1, usable_server_aggro,
)

SIM_OBSERVER_UUID = "830b0a00-e003-4d80-89aa-c14106b58670"
SIM_SERVER_SESSION = "8cfe55d5-a7bc-4c35-8df4-4c5381d55f01"
_MESSAGE_FIELDS = {
    "protocol_revision", "server_session_id", "subscription_id", "observer_uuid", "dimension",
    "server_tick", "sequence", "probe_sequence", "scope_id", "availability",
    "completeness", "reason_code", "total_matching_count", "entities",
}


def encode(value):
    return json.dumps(value, separators=(",", ":"), allow_nan=False).encode("utf-8")


class ServerAggroMessageQueue:
    def __init__(self, *, observer_uuid=SIM_OBSERVER_UUID, dimension="minecraft:overworld",
                 server_session_id=SIM_SERVER_SESSION):
        self.server_session_id = server_session_id
        self.reset(observer_uuid=observer_uuid, dimension=dimension)

    def reset(self, *, observer_uuid=SIM_OBSERVER_UUID, dimension="minecraft:overworld"):
        self.observer_uuid, self.dimension = observer_uuid, dimension
        self.subscription_id = str(uuid4())
        self.probes = OrderedDict()
        self.pending = []
        self.cached = None
        self.received_at_client_ns = None
        self.echoed_probe_sent_ns = None
        self.accepted_session = None
        self.last_sequence = None
        self.last_tick = None
        self.invalid = False
        self.server_tick = 0
        self.server_sequence = 0
        self.streaming = True

    def send_probe(self, sequence: int, sent_at_client_ns: int):
        if type(sequence) is not int or sequence < 0 or (self.probes and sequence <= next(reversed(self.probes))):
            raise ContractViolation("probe sequence must increase")
        if type(sent_at_client_ns) is not int or sent_at_client_ns < 0:
            raise ContractViolation("probe time must be nonnegative")
        self.probes[sequence] = sent_at_client_ns
        while len(self.probes) > 16:
            self.probes.popitem(last=False)

    def make_message(self, entities=(), *, server_tick=None, sequence=None,
                     probe_sequence=None, completeness="complete", availability="available",
                     reason_code=None, total_matching_count=None):
        entities = sorted(deepcopy(list(entities)), key=lambda e: e["entity_uuid"])
        total = len(entities) if total_matching_count is None else total_matching_count
        if len(entities) > SERVER_AGGRO_MAX_ENTITIES:
            completeness, entities = "truncated", []
        return dict(protocol_revision=1, server_session_id=self.server_session_id,
                    subscription_id=self.subscription_id, observer_uuid=self.observer_uuid,
                    dimension=self.dimension, server_tick=self.server_tick if server_tick is None else server_tick,
                    sequence=self.server_sequence if sequence is None else sequence,
                    probe_sequence=(next(reversed(self.probes), 0) if probe_sequence is None else probe_sequence),
                    scope_id=SERVER_AGGRO_SCOPE, availability=availability, completeness=completeness,
                    reason_code=reason_code, total_matching_count=total, entities=entities)

    def enqueue(self, message, *, received_at_client_ns: int):
        # Own bytes immediately: callers cannot modify an in-flight message.
        self.pending.append((received_at_client_ns, encode(message)))

    def deliver(self, *, client_now_ns: int):
        ready = [m for m in self.pending if m[0] <= client_now_ns]
        self.pending = [m for m in self.pending if m[0] > client_now_ns]
        for received, payload in sorted(ready, key=lambda m: m[0]):
            if len(payload) > SERVER_AGGRO_MAX_MESSAGE_BYTES:
                raise ContractViolation("server message exceeds budget")
            message = json.loads(payload, object_pairs_hook=wire._pairs_without_duplicates)
            wire._object(message, _MESSAGE_FIELDS, "server message")
            if (message["subscription_id"] != self.subscription_id or message["dimension"] != self.dimension
                    or message["observer_uuid"] != self.observer_uuid):
                continue
            if self.accepted_session is not None and message["server_session_id"] != self.accepted_session:
                continue
            if self.last_sequence is not None and message["sequence"] <= self.last_sequence:
                continue
            if self.last_tick is not None and message["server_tick"] < self.last_tick:
                self.invalid = True
                continue
            # Validate even discarded/unavailable samples, not just valid ones.
            if type(message["entities"]) is not list or len(message["entities"]) > SERVER_AGGRO_MAX_ENTITIES:
                raise ContractViolation("server entity budget exceeded")
            for entity in message["entities"]:
                fields = ENTITY_FIELDS - {"visual_track_id", "client_presence"}
                if type(entity) is dict and "path" in entity:
                    fields = fields | {"path"}
                wire._object(entity, fields, "server entity")
                entity_type = wire._string(entity["entity_type"], "entity type")
                if entity_type not in SERVER_AGGRO_ENTITY_TYPES:
                    raise ContractViolation("unsupported simulated server aggro entity type")
            if message["completeness"] != "complete" and message["entities"]:
                raise ContractViolation("non-complete server message cannot carry entities")
            self.cached = message
            self.received_at_client_ns = received
            self.echoed_probe_sent_ns = self.probes.get(message["probe_sequence"])
            self.last_sequence, self.last_tick = message["sequence"], message["server_tick"]
            self.accepted_session = message["server_session_id"]
            self.invalid = False

    def collect_group(self, client_sample, *, local_entities=None):
        """local_entities: network ID -> (UUID, previously registered visual ID)."""
        if self.cached is None:
            return ServerAggroObservationV1.missing()
        message = self.cached
        metadata = {k: message[k] for k in (
            "protocol_revision", "server_session_id", "subscription_id", "observer_uuid", "dimension",
            "server_tick", "sequence", "scope_id", "availability", "completeness", "total_matching_count")}
        metadata.update(client_clock_id=client_sample.clock_id,
                        received_at_client_monotonic_ns=self.received_at_client_ns,
                        echoed_probe_sequence=message["probe_sequence"],
                        probe_sent_at_client_monotonic_ns=self.echoed_probe_sent_ns)
        status, reason = "valid", None
        if self.invalid:
            status, reason = "invalid", "protocol_error"
        elif message["availability"] == "unavailable":
            status, reason = "missing", message["reason_code"] or "server_sample_unavailable"
            if reason == "observer_not_authorized":
                status = "unsupported"
        elif message["completeness"] == "truncated":
            status, reason = "missing", "snapshot_truncated"
        elif self.echoed_probe_sent_ns is None:
            status, reason = "missing", "sample_age_unbounded"
        elif client_sample.completed_at_monotonic_ns - self.echoed_probe_sent_ns > SERVER_AGGRO_MAX_AGE_NS:
            status, reason = "stale", "server_aggro_stale"
        entries = []
        for raw in message["entities"]:
            entity = deepcopy(raw)
            found = (local_entities or {}).get(raw["network_entity_id"])
            presence, track = "not_loaded", None
            if found is not None:
                presence = "loaded" if found[0] == raw["entity_uuid"] else "identity_conflict"
                track = found[1] if presence == "loaded" else None
            entity.update(visual_track_id=track, client_presence=presence)
            entries.append(entity)
        value = {k: message[k] for k in ("observer_uuid", "scope_id", "server_tick", "sequence")}
        value["entities"] = entries
        return decode_server_aggro_group(dict(status=status, source_kind=SERVER_AGGRO_SOURCE,
            reason_code=reason, metadata=metadata, value=value if status == "valid" else None))

    def project(self, observation, *, client_sample=None, python_request_started_ns=None,
                python_received_ns=None, local_entities=None):
        timing = client_sample or observation.client_sample
        group = self.collect_group(timing, local_entities=local_entities)
        result = replace(observation, observation_revision=1, server_aggro=group, client_sample=timing,
            request_started_at_monotonic_ns=(observation.request_started_at_monotonic_ns
                if python_request_started_ns is None else python_request_started_ns),
            received_at_monotonic_ns=(observation.received_at_monotonic_ns
                if python_received_ns is None else python_received_ns))
        return replace(result, server_aggro=usable_server_aggro(result, result.received_at_monotonic_ns))
