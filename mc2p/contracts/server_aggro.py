"""Immutable server attack-target facts; never an attack permission."""
from __future__ import annotations

from dataclasses import dataclass, replace
from enum import StrEnum
import re
from uuid import UUID

from mc2p.contracts.common import (
    ContractViolation, FieldStatusV0, require_finite, require_identifier,
    require_nonnegative_int,
)
from mc2p.contracts.observation import Vec3V0

# Initial values, pending Fabric calibration（待 Fabric 校准）.
SERVER_AGGRO_PROBE_INTERVAL_NS = 100_000_000
SERVER_AGGRO_MAX_AGE_NS = 500_000_000
SERVER_AGGRO_MAX_ENTITIES = 256
SERVER_AGGRO_MAX_MESSAGE_BYTES = 65_536
SERVER_AGGRO_SCOPE = "adult_zombie_current_dimension_server_lookup_v1"
SERVER_AGGRO_ENTITY_TYPES = frozenset({"minecraft:zombie", "minecraft:creeper", "minecraft:skeleton"})
SERVER_AGGRO_SOURCE = "server_attack_target"


class AggroCompletenessV1(StrEnum):
    COMPLETE = "complete"
    TRUNCATED = "truncated"
    UNKNOWN = "unknown"


class AggroAvailabilityV1(StrEnum):
    AVAILABLE = "available"
    UNAVAILABLE = "unavailable"


class ClientEntityPresenceV1(StrEnum):
    LOADED = "loaded"
    NOT_LOADED = "not_loaded"
    IDENTITY_CONFLICT = "identity_conflict"


class ServerAggroReasonV1(StrEnum):
    OLD_REVISION = "observation_revision_without_server_aggro"
    COMPONENT_ABSENT = "component_absent"
    NOT_AUTHORIZED = "observer_not_authorized"
    PROTOCOL_UNSUPPORTED = "protocol_unsupported"
    NOT_RECEIVED = "not_received"
    AGE_UNBOUNDED = "sample_age_unbounded"
    TRUNCATED = "snapshot_truncated"
    SAMPLE_UNAVAILABLE = "server_sample_unavailable"
    POPULATION_CHANGED = "server_population_changed"
    STREAM_TIMEOUT = "stream_timeout"
    STALE = "server_aggro_stale"
    PROTOCOL_ERROR = "protocol_error"


def _uuid(value: str, name: str) -> None:
    if type(value) is not str:
        raise ContractViolation(name + " must be a canonical UUID string")
    try:
        canonical = str(UUID(value))
    except ValueError as error:
        raise ContractViolation(name + " must be a canonical UUID string") from error
    if value != canonical:
        raise ContractViolation(name + " must be a canonical UUID string")


def _long(value: int, name: str) -> None:
    require_nonnegative_int(value, name)
    if value > 2**63 - 1:
        raise ContractViolation(name + " exceeds signed long")


@dataclass(frozen=True, slots=True)
class ServerEntityKeyV1:
    server_session_id: str
    dimension: str
    entity_uuid: str

    def __post_init__(self):
        _uuid(self.server_session_id, "server session")
        _uuid(self.entity_uuid, "entity UUID")
        if type(self.dimension) is not str or not re.fullmatch(r"[a-z0-9_.-]+:[a-z0-9_./-]+", self.dimension):
            raise ContractViolation("invalid dimension identifier")


@dataclass(frozen=True, slots=True)
class ServerAggroAabbV1:
    """World coordinates; separate from V3 to avoid an import cycle."""
    min_x: float
    min_y: float
    min_z: float
    max_x: float
    max_y: float
    max_z: float

    def __post_init__(self):
        for name in self.__dataclass_fields__:
            try:
                require_finite(getattr(self, name), name)
            except OverflowError as error:
                raise ContractViolation("aggro box coordinate exceeds finite range") from error
        if not (self.min_x < self.max_x and self.min_y < self.max_y and self.min_z < self.max_z):
            raise ContractViolation("aggro box must have positive volume")

    @property
    def size(self) -> tuple[float, float, float]:
        return self.max_x-self.min_x, self.max_y-self.min_y, self.max_z-self.min_z


@dataclass(frozen=True, slots=True)
class ServerAggroPathV1:
    """Experimental Python-only summary of the mob's own navigation path.

    first_seen_server_tick is the sampler's first observation of this path,
    never its computation time. Block and node coordinates are exact integers.
    """
    target_block: tuple[int, int, int]
    end_node: tuple[int, int, int]
    reaches_target: bool
    first_seen_server_tick: int

    def __post_init__(self):
        for name in ("target_block", "end_node"):
            value = getattr(self, name)
            if type(value) is not tuple or len(value) != 3 or any(type(v) is not int for v in value):
                raise ContractViolation(name + " must be an integer triple")
        if type(self.reaches_target) is not bool:
            raise ContractViolation("path reaches_target must be a bool")
        require_nonnegative_int(self.first_seen_server_tick, "path first seen server tick")


@dataclass(frozen=True, slots=True)
class ServerAggroEntityV1:
    key: ServerEntityKeyV1
    network_entity_id: int
    entity_type: str
    position: Vec3V0
    velocity_blocks_per_tick: Vec3V0
    bounding_box: ServerAggroAabbV1
    visual_track_id: str | None
    client_presence: ClientEntityPresenceV1
    path: ServerAggroPathV1 | None = None

    def __post_init__(self):
        if type(self.key) is not ServerEntityKeyV1:
            raise ContractViolation("aggro entity requires a server identity")
        if type(self.network_entity_id) is not int or not -(2**31) <= self.network_entity_id < 2**31:
            raise ContractViolation("network entity id must be a signed int")
        if type(self.entity_type) is not str or self.entity_type not in SERVER_AGGRO_ENTITY_TYPES:
            raise ContractViolation("unsupported server aggro entity type")
        if (type(self.position) is not Vec3V0 or type(self.velocity_blocks_per_tick) is not Vec3V0
                or type(self.bounding_box) is not ServerAggroAabbV1):
            raise ContractViolation("aggro geometry requires immutable typed values")
        if self.path is not None and type(self.path) is not ServerAggroPathV1:
            raise ContractViolation("aggro path must be an immutable typed summary")
        if type(self.client_presence) is not ClientEntityPresenceV1:
            raise ContractViolation("invalid client entity presence")
        if self.visual_track_id is not None:
            require_identifier(self.visual_track_id, "visual track id")
            if self.client_presence is not ClientEntityPresenceV1.LOADED:
                raise ContractViolation("only UUID-verified loaded entities may have visual links")


@dataclass(frozen=True, slots=True)
class ServerAggroSnapshotV1:
    observer_uuid: str
    scope_id: str
    server_tick: int
    sequence: int
    entities: tuple[ServerAggroEntityV1, ...]

    def __post_init__(self):
        _uuid(self.observer_uuid, "observer UUID")
        if self.scope_id != SERVER_AGGRO_SCOPE:
            raise ContractViolation("unsupported aggro scope")
        _long(self.server_tick, "server tick")
        _long(self.sequence, "server sequence")
        if (type(self.entities) is not tuple or len(self.entities) > SERVER_AGGRO_MAX_ENTITIES
                or any(type(e) is not ServerAggroEntityV1 for e in self.entities)):
            raise ContractViolation("aggro entities must be a bounded typed tuple")
        if any(e.path is not None and e.path.first_seen_server_tick > self.server_tick
               for e in self.entities):
            raise ContractViolation("path first seen server tick must not exceed snapshot server tick")
        ids = tuple(e.key.entity_uuid for e in self.entities)
        network_ids = tuple(e.network_entity_id for e in self.entities)
        links = tuple(e.visual_track_id for e in self.entities if e.visual_track_id is not None)
        if (ids != tuple(sorted(set(ids))) or len(set(network_ids)) != len(network_ids)
                or len(set(links)) != len(links)):
            raise ContractViolation("aggro identities must be unique and UUID sorted")


@dataclass(frozen=True, slots=True)
class ServerAggroMetadataV1:
    protocol_revision: int
    server_session_id: str
    subscription_id: str
    observer_uuid: str
    dimension: str
    server_tick: int
    sequence: int
    scope_id: str
    availability: AggroAvailabilityV1
    completeness: AggroCompletenessV1
    total_matching_count: int | None
    client_clock_id: str
    received_at_client_monotonic_ns: int
    echoed_probe_sequence: int
    probe_sent_at_client_monotonic_ns: int | None

    def __post_init__(self):
        if type(self.protocol_revision) is not int or self.protocol_revision != 1:
            raise ContractViolation("invalid aggro protocol revision")
        ServerEntityKeyV1(self.server_session_id, self.dimension, self.observer_uuid)
        _uuid(self.subscription_id, "subscription UUID")
        for name in ("server_tick", "sequence", "received_at_client_monotonic_ns", "echoed_probe_sequence"):
            _long(getattr(self, name), name)
        require_identifier(self.client_clock_id, "client clock")
        if self.scope_id != SERVER_AGGRO_SCOPE:
            raise ContractViolation("unsupported aggro scope")
        if (type(self.availability) is not AggroAvailabilityV1
                or type(self.completeness) is not AggroCompletenessV1):
            raise ContractViolation("invalid aggro availability/completeness")
        if self.total_matching_count is not None:
            _long(self.total_matching_count, "total matching count")
        if self.availability is AggroAvailabilityV1.AVAILABLE:
            if self.completeness is AggroCompletenessV1.UNKNOWN or self.total_matching_count is None:
                raise ContractViolation("available sample needs explicit completeness and count")
            if self.completeness is AggroCompletenessV1.COMPLETE and self.total_matching_count > SERVER_AGGRO_MAX_ENTITIES:
                raise ContractViolation("complete sample exceeds entity budget")
        elif self.completeness is not AggroCompletenessV1.UNKNOWN:
            raise ContractViolation("unavailable sample must have unknown completeness")
        if self.probe_sent_at_client_monotonic_ns is not None:
            _long(self.probe_sent_at_client_monotonic_ns, "probe send time")
            if self.probe_sent_at_client_monotonic_ns > self.received_at_client_monotonic_ns:
                raise ContractViolation("probe send must precede client receive")


@dataclass(frozen=True, slots=True)
class ServerAggroObservationV1:
    status: FieldStatusV0
    source_kind: str
    reason_code: ServerAggroReasonV1 | None
    metadata: ServerAggroMetadataV1 | None
    value: ServerAggroSnapshotV1 | None

    def __post_init__(self):
        if type(self.status) is not FieldStatusV0 or self.source_kind != SERVER_AGGRO_SOURCE:
            raise ContractViolation("invalid aggro status/source")
        if self.metadata is not None and type(self.metadata) is not ServerAggroMetadataV1:
            raise ContractViolation("invalid aggro metadata")
        if self.status is not FieldStatusV0.VALID:
            if self.value is not None or type(self.reason_code) is not ServerAggroReasonV1:
                raise ContractViolation("unusable aggro needs a typed reason and no coordinates")
            expected = FieldStatusV0.MISSING
            if self.reason_code in (ServerAggroReasonV1.OLD_REVISION, ServerAggroReasonV1.COMPONENT_ABSENT,
                                    ServerAggroReasonV1.NOT_AUTHORIZED, ServerAggroReasonV1.PROTOCOL_UNSUPPORTED):
                expected = FieldStatusV0.UNSUPPORTED
            elif self.reason_code is ServerAggroReasonV1.STALE:
                expected = FieldStatusV0.STALE
            elif self.reason_code is ServerAggroReasonV1.STREAM_TIMEOUT and self.status is FieldStatusV0.STALE:
                expected = FieldStatusV0.STALE
            elif self.reason_code is ServerAggroReasonV1.PROTOCOL_ERROR:
                expected = FieldStatusV0.INVALID
            if self.status is not expected:
                raise ContractViolation("aggro status and typed reason disagree")
            return
        if (self.reason_code is not None or type(self.value) is not ServerAggroSnapshotV1
                or self.metadata is None):
            raise ContractViolation("valid aggro needs metadata and a complete set")
        meta, value = self.metadata, self.value
        if (meta.availability is not AggroAvailabilityV1.AVAILABLE
                or meta.completeness is not AggroCompletenessV1.COMPLETE
                or meta.probe_sent_at_client_monotonic_ns is None
                or meta.total_matching_count != len(value.entities)
                or (meta.observer_uuid, meta.scope_id, meta.server_tick, meta.sequence)
                != (value.observer_uuid, value.scope_id, value.server_tick, value.sequence)
                or any((e.key.server_session_id, e.key.dimension) != (meta.server_session_id, meta.dimension)
                       for e in value.entities)):
            raise ContractViolation("aggro value disagrees with complete server header")

    @classmethod
    def unsupported(cls, reason=ServerAggroReasonV1.OLD_REVISION):
        return cls(FieldStatusV0.UNSUPPORTED, SERVER_AGGRO_SOURCE, reason, None, None)

    @classmethod
    def missing(cls, reason=ServerAggroReasonV1.NOT_RECEIVED, metadata=None):
        return cls(FieldStatusV0.MISSING, SERVER_AGGRO_SOURCE, reason, metadata, None)


def validate_server_aggro_group(revision, group, client_sample) -> None:
    if type(revision) is not int or revision not in (0, 1) or type(group) is not ServerAggroObservationV1:
        raise ContractViolation("invalid observation revision/server aggro group")
    if revision == 0 and group != ServerAggroObservationV1.unsupported():
        raise ContractViolation("old revision cannot authorize server aggro")
    meta = group.metadata
    if meta is not None:
        if (meta.client_clock_id != client_sample.clock_id
                or meta.received_at_client_monotonic_ns > client_sample.completed_at_monotonic_ns):
            raise ContractViolation("aggro timing must use the current client clock and precede collection")
    if group.status is FieldStatusV0.VALID:
        age = client_sample.completed_at_monotonic_ns - meta.probe_sent_at_client_monotonic_ns
        if age > SERVER_AGGRO_MAX_AGE_NS:
            raise ContractViolation("client marked an expired aggro sample valid")


def server_aggro_age_upper_ns(observation, now_ns: int) -> int | None:
    """Probe-based age bound; None if the group is not marked valid.

    Valid snapshots have been projected by a request-bound backend. Background
    samplers must project as missing unless they can establish that causality.
    """
    require_nonnegative_int(now_ns, "decision time")
    if now_ns < observation.received_at_monotonic_ns:
        raise ContractViolation("decision time precedes Python receive")
    group = observation.server_aggro
    if group.status is not FieldStatusV0.VALID:
        return None
    meta = group.metadata
    return (observation.client_sample.completed_at_monotonic_ns
            - meta.probe_sent_at_client_monotonic_ns
            + now_ns - observation.request_started_at_monotonic_ns)


def usable_server_aggro(observation, now_ns: int) -> ServerAggroObservationV1:
    """Recheck the same contract age bound before using a position."""
    age = server_aggro_age_upper_ns(observation, now_ns)
    group = observation.server_aggro
    if age is not None and age > SERVER_AGGRO_MAX_AGE_NS:
        return replace(group, status=FieldStatusV0.STALE,
                       reason_code=ServerAggroReasonV1.STALE, value=None)
    return group
