"""Strict V3 wire decoding, independent of transport and the old ray envelope.

The V2 module supplies only the shared self/inventory/GUI/entity grammars and
JSON primitives. Neither its V2 envelope decoder nor ray parser is called here.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
import json
from typing import Any

from mc2p.backends import client_observation_payload as _v2
from mc2p.backends.client_observation_payload import ClientObservationPayloadError
from mc2p.contracts.common import ContractViolation, FieldValueV0, require_nonnegative_int
from mc2p.backends.server_aggro_payload import decode_server_aggro_group
from mc2p.contracts.server_aggro import (
    ServerAggroObservationV1, ServerAggroReasonV1, usable_server_aggro,
    validate_server_aggro_group,
)
from mc2p.contracts.observation_v2 import (
    ClientSampleTimingV2, GuiStateV2, InventoryStateV2, ObservationGroupV2, SelfStateV2,
)
from mc2p.contracts.observation_v3 import (
    MAX_BLOCKS_V3, AabbV3, AirQueryResultV3, CollisionShapeV3, DamageEventV3, HeardSoundV3,
    VisibleAirCellsV3,
    ObservedBlockV3, ObservationSnapshotV3,
    PerceptionStateV3, PlayerNameplateV3, SelfBlockEventV3, TargetingStateV3, TrackedEntityStateV3,
    validate_heard_sounds, validate_self_block_events, validate_v3_groups,
)


MAX_CLIENT_OBSERVATION_BYTES_V3 = 1_048_576
MAX_CACHED_BLOCK_FACTS_V3 = 4096
_BLOCK_WIRE_FIELDS = frozenset({
    "position", "block_id", "collision", "fluid_id", "sources",
})
_COLLISION_WIRE_FIELDS = frozenset({"kind", "boxes", "reason"})


@dataclass(frozen=True, slots=True)
class ClientObservationPayloadV3:
    generation_id: int
    sample_world_tick: int
    client_sample: ClientSampleTimingV2
    self_state: ObservationGroupV2[SelfStateV2]
    inventory: ObservationGroupV2[InventoryStateV2]
    gui: ObservationGroupV2[GuiStateV2]
    perception: ObservationGroupV2[PerceptionStateV3]
    field_profile: str
    targeting: ObservationGroupV2[TargetingStateV3]
    tracked_entity: ObservationGroupV2[TrackedEntityStateV3]
    damage_events: tuple[DamageEventV3, ...]
    damage_events_dropped: int
    observation_revision: int = 0
    server_aggro: ServerAggroObservationV1 = field(default_factory=ServerAggroObservationV1.unsupported)
    self_block_events: tuple[SelfBlockEventV3, ...] = field(
        default=(), metadata={"omit_trace_default": True},
    )
    heard_sounds: tuple[HeardSoundV3, ...] = field(
        default=(), metadata={"omit_trace_default": True},
    )
    heard_sounds_dropped: int = field(
        default=0, metadata={"omit_trace_default": True},
    )
    schema_version: str = field(default="mc2p.client_observation.v3", init=False)

    def __post_init__(self) -> None:
        require_nonnegative_int(self.generation_id, "generation id")
        if type(self.client_sample) is not ClientSampleTimingV2:
            raise ContractViolation("client sample must carry typed JVM-local timing")
        validate_server_aggro_group(self.observation_revision, self.server_aggro, self.client_sample)
        validate_v3_groups(self.sample_world_tick, self.field_profile, self.self_state,
                           self.inventory, self.gui, self.perception, self.targeting,
                           self.tracked_entity)
        if (type(self.damage_events) is not tuple
                or len(self.damage_events) > 64
                or any(type(event) is not DamageEventV3
                       for event in self.damage_events)):
            raise ContractViolation("damage events must be a bounded typed tuple")
        event_ids = tuple(event.event_sequence_id for event in self.damage_events)
        if event_ids != tuple(sorted(set(event_ids))):
            raise ContractViolation("damage events must be ordered and unique")
        require_nonnegative_int(
            self.damage_events_dropped, "dropped damage event count",
        )
        validate_self_block_events(self.self_block_events)
        validate_heard_sounds(self.heard_sounds, self.heard_sounds_dropped)


def require_formal_surface_perception(
        decoded: ClientObservationPayloadV3) -> None:
    """Reject legacy ray observations at a live actor boundary.

    The generic V3 decoder still accepts profile 3 so frozen historical traces
    remain readable.  A live backend must call this after decoding and before
    constructing an actor snapshot; otherwise an old client can silently put
    sparse first-hit rays back into the current navigation system.
    """
    if type(decoded) is not ClientObservationPayloadV3:
        raise ContractViolation("formal perception gate requires a V3 payload")
    perception = decoded.perception.value
    if perception is None:
        raise ContractViolation("formal surface perception is unavailable")
    if (perception.sensor_profile_revision != 4
            or perception.ray_columns != 0
            or perception.ray_rows != 0
            or any("first_hit_ray" in block.sources
                   for block in perception.blocks)):
        raise ContractViolation("legacy_block_sensor_profile")


def _grid(value: Any) -> tuple[int, int, int]:
    if type(value) is not list or len(value) != 3:
        raise ClientObservationPayloadError("block position must be an integer triple")
    return tuple(_v2._integer(n, "block grid coordinate") for n in value)


def _collision(value: Any) -> CollisionShapeV3:
    item = _v2._object(value, {"kind", "boxes", "reason"}, "collision")
    boxes = []
    for raw in _v2._array(item["boxes"], "collision boxes"):
        if type(raw) is not list or len(raw) != 6:
            raise ClientObservationPayloadError("collision box must contain six coordinates")
        boxes.append(AabbV3(*(_v2._number(n, "collision coordinate") for n in raw)))
    return CollisionShapeV3(_v2._string(item["kind"], "collision kind"), tuple(boxes),
                            _v2._optional_string(item["reason"], "collision reason"))


def _block(value: Any) -> ObservedBlockV3:
    item = _v2._object(value, {"position", "block_id", "collision", "fluid_id", "sources"}, "block")
    return ObservedBlockV3(_grid(item["position"]), _v2._string(item["block_id"], "block id"),
        _collision(item["collision"]), _v2._optional_string(item["fluid_id"], "fluid id"),
        tuple(_v2._string(s, "block source") for s in _v2._array(item["sources"], "block sources")))


def _block_wire_key(value: Any) -> object:
    """Build the fixed block-wire key without a recursive generic walk."""
    if type(value) is not dict or value.keys() != _BLOCK_WIRE_FIELDS:
        raise TypeError("block wire shape is not cacheable")
    position = value["position"]
    collision = value["collision"]
    sources = value["sources"]
    if (type(position) is not list or len(position) != 3
            or type(collision) is not dict
            or collision.keys() != _COLLISION_WIRE_FIELDS
            or type(collision["boxes"]) is not list
            or type(sources) is not list):
        raise TypeError("block wire shape is not cacheable")
    boxes = collision["boxes"]
    if any(type(box) is not list or len(box) != 6 for box in boxes):
        raise TypeError("block wire shape is not cacheable")
    typed = lambda item: (type(item), item)
    return (
        tuple(typed(axis) for axis in position),
        typed(value["block_id"]),
        typed(collision["kind"]),
        tuple(tuple(typed(axis) for axis in box) for box in boxes),
        typed(collision["reason"]),
        typed(value["fluid_id"]),
        tuple(typed(source) for source in sources),
    )


def _cached_block(
    value: Any,
    cache: dict[object, ObservedBlockV3] | None,
) -> ObservedBlockV3:
    if cache is None:
        return _block(value)
    try:
        key = _block_wire_key(value)
        cached = cache.get(key)
    except (TypeError, ValueError):
        return _block(value)
    if cached is not None:
        # Plain dictionaries preserve insertion order. Reinsert a hit so the
        # bounded cache behaves as LRU without imposing a special cache type
        # on transport callers.
        cache.pop(key)
        cache[key] = cached
        return cached
    decoded = _block(value)
    if len(cache) >= MAX_CACHED_BLOCK_FACTS_V3:
        cache.pop(next(iter(cache)))
    cache[key] = decoded
    return decoded


def _targeting(value: Any) -> TargetingStateV3:
    item = _v2._object(value, {"hit_kind", "block_position", "entity_ref", "face", "hit_position", "distance_blocks"}, "targeting")
    return TargetingStateV3(_v2._string(item["hit_kind"], "targeting hit kind"),
        None if item["block_position"] is None else _grid(item["block_position"]),
        _v2._optional_string(item["entity_ref"], "target entity reference"),
        _v2._optional_string(item["face"], "target face"),
        None if item["hit_position"] is None else _v2._vec(item["hit_position"], "target hit position"),
        None if item["distance_blocks"] is None else _v2._number(item["distance_blocks"], "target distance"))


def _tracked_entity(value: Any) -> TrackedEntityStateV3:
    item = _v2._object(value, {"track_id", "entity_type", "relative_position", "relative_velocity",
        "relative_yaw_degrees", "pitch_degrees", "bounding_box_size", "pose", "is_on_ground",
        "is_loaded", "is_dead", "health_points", "max_health_points"}, "tracked entity",
        optional=_v2._ENTITY_USE_AND_SWELL_FIELDS)
    return TrackedEntityStateV3(
        track_id=_v2._string(item["track_id"], "tracked entity id"),
        entity_type=_v2._string(item["entity_type"], "tracked entity type"),
        relative_position=_v2._vec(item["relative_position"], "tracked entity relative position"),
        relative_velocity=_v2._vec(item["relative_velocity"], "tracked entity relative velocity"),
        relative_yaw_degrees=_v2._number(item["relative_yaw_degrees"], "tracked entity relative yaw"),
        pitch_degrees=_v2._number(item["pitch_degrees"], "tracked entity pitch"),
        bounding_box_size=_v2._vec(item["bounding_box_size"], "tracked entity bounding box"),
        pose=_v2._string(item["pose"], "tracked entity pose"),
        is_on_ground=_v2._boolean(item["is_on_ground"], "tracked entity on ground"),
        is_loaded=_v2._boolean(item["is_loaded"], "tracked entity loaded"),
        is_dead=_v2._boolean(item["is_dead"], "tracked entity dead"),
        health_points=_v2._number(item["health_points"], "tracked entity health"),
        max_health_points=_v2._number(item["max_health_points"], "tracked entity max health"),
        **_v2._entity_use_and_swell(item),
    )


def _self_block_event(value: Any) -> SelfBlockEventV3:
    item = _v2._object(value, {"event_sequence_id", "movement_tick_id"}, "self block event")
    movement_tick = item["movement_tick_id"]
    return SelfBlockEventV3(
        event_sequence_id=_v2._integer(item["event_sequence_id"], "self block event sequence"),
        movement_tick_id=None if movement_tick is None else _v2._integer(
            movement_tick, "self block event movement tick"),
    )


def _heard_sound(value: Any) -> HeardSoundV3:
    event = _v2._object(value, {
        "subtitle_key", "direction", "loudness", "heard_movement_tick",
        "listener_yaw", "count",
    }, "heard sound")
    return HeardSoundV3(
        subtitle_key=_v2._string(event["subtitle_key"], "sound subtitle key"),
        direction=_v2._string(event["direction"], "sound direction"),
        loudness=_v2._string(event["loudness"], "sound loudness"),
        heard_movement_tick=_v2._integer(event["heard_movement_tick"], "heard movement tick"),
        listener_yaw=_v2._number(event["listener_yaw"], "sound listener yaw"),
        count=_v2._integer(event["count"], "sound count"),
    )


def _damage_event(value: Any) -> DamageEventV3:
    item = _v2._object(value, {
        "event_sequence_id", "world_tick", "target_is_self",
        "target_entity_ref", "damage_type", "source_entity_present",
        "source_is_self", "source_entity_ref", "direct_entity_present",
        "direct_source_is_self", "direct_source_entity_ref",
    }, "damage event")
    return DamageEventV3(
        _v2._integer(item["event_sequence_id"], "damage event sequence"),
        _v2._integer(item["world_tick"], "damage event world tick"),
        _v2._boolean(item["target_is_self"], "damage target is self"),
        _v2._optional_string(item["target_entity_ref"], "damage target reference"),
        _v2._string(item["damage_type"], "damage type"),
        _v2._boolean(item["source_entity_present"], "damage source present"),
        _v2._boolean(item["source_is_self"], "damage source is self"),
        _v2._optional_string(item["source_entity_ref"], "damage source reference"),
        _v2._boolean(item["direct_entity_present"], "direct damage source present"),
        _v2._boolean(item["direct_source_is_self"], "direct damage source is self"),
        _v2._optional_string(
            item["direct_source_entity_ref"], "direct damage source reference",
        ),
    )


def _player_nameplate(value: Any) -> PlayerNameplateV3:
    item = _v2._object(value, {
        "track_id", "entity_type", "display_name", "relative_position",
    }, "player nameplate")
    return PlayerNameplateV3(
        _v2._string(item["track_id"], "nameplate track id"),
        _v2._string(item["entity_type"], "nameplate entity type"),
        _v2._string(item["display_name"], "nameplate display name"),
        _v2._vec(item["relative_position"], "nameplate relative position"),
    )


def _perception(
    value: Any,
    block_cache: dict[object, ObservedBlockV3] | None = None,
) -> PerceptionStateV3:
    keys = {"horizontal_fov_degrees", "vertical_fov_degrees", "ray_columns", "ray_rows",
        "max_block_distance", "body_expansion_blocks", "block_epsilon_blocks", "entity_max_distance",
        "entity_occlusion_epsilon_blocks", "blocks", "visible_entities", "entities_truncated",
        "truncated_entity_count", "sensor_profile_revision", "knowledge_model"}
    optional = {"visibility_rules_id", "entity_visibility_near_model",
        "entity_visibility_far_model", "air_query_results"}
    capability = {"full_view_air", "visible_air_cells", "visible_player_nameplates"}
    if not isinstance(value, dict):
        item = _v2._object(value, keys, "perception")
    else:
        item = _v2._object(value, keys | ((optional | capability) & value.keys()), "perception")
    revision = _v2._integer(item["sensor_profile_revision"], "sensor profile")
    if revision == 4 and not optional.issubset(item):
        raise ClientObservationPayloadError("surface profile requires visibility metadata")
    visibility_rules_id = (
        _v2._string(item["visibility_rules_id"], "visibility rules")
        if "visibility_rules_id" in item else "legacy_ray_visibility_v3"
    )
    entity_visibility_near_model = (
        _v2._string(item["entity_visibility_near_model"], "near entity visibility model")
        if "entity_visibility_near_model" in item else "legacy_five_point_raycast_0_32"
    )
    entity_visibility_far_model = (
        _v2._string(item["entity_visibility_far_model"], "far entity visibility model")
        if "entity_visibility_far_model" in item else "legacy_five_point_raycast_0_32"
    )
    raw_blocks = _v2._array(item["blocks"], "blocks")
    raw_air_results = _v2._array(item.get("air_query_results", []), "air query results")
    raw_entities = _v2._array(item["visible_entities"], "visible entities")
    raw_nameplates = _v2._array(item.get("visible_player_nameplates", []), "visible player nameplates")
    if len(raw_blocks) > MAX_BLOCKS_V3 or len(raw_entities) > 64 or len(raw_nameplates) > 64:
        raise ClientObservationPayloadError("observation collection budget exceeded")
    numbers = {key: _v2._number(item[key], key) for key in ("horizontal_fov_degrees", "vertical_fov_degrees",
        "max_block_distance", "body_expansion_blocks", "block_epsilon_blocks", "entity_max_distance",
        "entity_occlusion_epsilon_blocks")}
    return PerceptionStateV3(**numbers,
        full_view_air=_v2._boolean(item.get("full_view_air", False), "full view air"),
        visible_air_cells=_visible_air_cells(item.get("visible_air_cells")),
        ray_columns=_v2._integer(item["ray_columns"], "ray columns"),
        ray_rows=_v2._integer(item["ray_rows"], "ray rows"),
        sensor_profile_revision=revision,
        knowledge_model=_v2._string(item["knowledge_model"], "knowledge model"),
        visibility_rules_id=visibility_rules_id,
        entity_visibility_near_model=entity_visibility_near_model,
        entity_visibility_far_model=entity_visibility_far_model,
        blocks=tuple(_cached_block(b, block_cache) for b in raw_blocks),
        air_query_results=tuple(_air_query_result(raw) for raw in raw_air_results),
        visible_entities=tuple(_v2._visible_entity(e, i) for i, e in enumerate(raw_entities)),
        visible_player_nameplates=tuple(_player_nameplate(plate) for plate in raw_nameplates),
        entities_truncated=_v2._boolean(item["entities_truncated"], "entities truncated"),
        truncated_entity_count=_v2._integer(item["truncated_entity_count"], "truncated entity count"))


def _visible_air_cells(raw: Any) -> VisibleAirCellsV3 | None:
    if raw is None:
        return None
    value = _v2._object(raw, {"origin", "offsets"}, "compact visible air")
    return VisibleAirCellsV3(_grid(value["origin"]),
        tuple(_grid(offset) for offset in _v2._array(value["offsets"], "compact air offsets")))


def _air_query_result(raw: Any) -> AirQueryResultV3:
    if not isinstance(raw, dict):
        raise ClientObservationPayloadError("air query result must be an object")
    status = _v2._string(raw.get("status"), "air query status")
    fields = (
        {"position", "status", "observer_distance_blocks", "lower_region_visible"}
        if status == "visible_air" else {"position", "status"}
    )
    value = _v2._object(raw, fields, "air query result")
    return AirQueryResultV3(
        _grid(value["position"]), status,
        (_v2._number(value["observer_distance_blocks"], "visual-air observer distance")
         if status == "visible_air" else None),
        (_v2._boolean(value["lower_region_visible"], "visual-air lower-region evidence")
         if status == "visible_air" else None),
    )


def decode_client_observation_value_v3(
    value: dict,
    *,
    block_cache: dict[object, ObservedBlockV3] | None = None,
) -> ClientObservationPayloadV3:
    """Validate an already strictly parsed JSON object without re-encoding it.

The enclosing transport MUST enforce its byte budget and reject duplicate JSON
keys/nonstandard constants before calling this entry. Lost wire syntax cannot
be recovered from a dict. Every field is still checked and copied to typed values.
"""
    try:
        revision_fields = {"observation_revision", "server_aggro"} if isinstance(value, dict) and (
            "observation_revision" in value or "server_aggro" in value) else set()
        item = _v2._object(value, {"schema_version", "generation_id", "sample_world_tick", "client_sample",
            "self_state", "inventory", "gui", "perception", "field_profile", "targeting",
            "tracked_entity", "damage_events", "damage_events_dropped"} | revision_fields,
            "V3 client payload", optional=frozenset({
                "self_block_events", "heard_sounds", "heard_sounds_dropped",
            }))
        if revision_fields and (type(item["observation_revision"]) is not int or item["observation_revision"] != 1):
            raise ClientObservationPayloadError("unsupported observation revision")
        if item["schema_version"] != "mc2p.client_observation.v3":
            raise ClientObservationPayloadError("invalid V3 client schema")
        timing = _v2._object(item["client_sample"], {"clock_id", "started_at_monotonic_ns", "completed_at_monotonic_ns"}, "client timing")
        return ClientObservationPayloadV3(
            observation_revision=1 if revision_fields else 0,
            server_aggro=decode_server_aggro_group(item["server_aggro"]) if revision_fields else ServerAggroObservationV1.unsupported(),
            generation_id=_v2._integer(item["generation_id"], "generation id"),
            sample_world_tick=_v2._integer(item["sample_world_tick"], "sample world tick"),
            client_sample=ClientSampleTimingV2(**timing),
            self_state=_v2._group(item["self_state"], "self_state", "client_player", _v2._self_state),
            inventory=_v2._group(item["inventory"], "inventory", "client_inventory", _v2._inventory),
            gui=_v2._group(item["gui"], "gui", "client_screen_handler", _v2._gui),
            perception=_v2._group(
                item["perception"], "perception", "client_perception_filtered",
                lambda raw: _perception(raw, block_cache),
            ),
            field_profile=_v2._string(item["field_profile"], "field profile"),
            targeting=_v2._group(item["targeting"], "targeting", "client_perception_filtered", _targeting),
            tracked_entity=_v2._group(item["tracked_entity"], "tracked_entity",
                                      "client_registered_entity", _tracked_entity),
            damage_events=tuple(
                _damage_event(event)
                for event in _v2._array(item["damage_events"], "damage events")
            ),
            damage_events_dropped=_v2._integer(
                item["damage_events_dropped"], "dropped damage events",
            ),
            self_block_events=tuple(
                _self_block_event(event)
                for event in _v2._array(item.get("self_block_events", []), "self block events")
            ),
            heard_sounds=tuple(
                _heard_sound(event)
                for event in _v2._array(item.get("heard_sounds", []), "heard sounds")
            ),
            heard_sounds_dropped=_v2._integer(
                item.get("heard_sounds_dropped", 0), "dropped heard sounds",
            ),
        )
    except ClientObservationPayloadError:
        raise
    except (ContractViolation, ValueError, TypeError, OverflowError, RecursionError) as error:
        raise ClientObservationPayloadError("invalid V3 observation values") from error


def _reject_constant(value: str) -> None:
    raise ClientObservationPayloadError("non-finite JSON constant")


def decode_client_observation_payload_v3(payload: bytes) -> ClientObservationPayloadV3:
    """Decode one bounded UTF-8 JSON value; no coercion, fallback or field removal."""
    if type(payload) is not bytes or not 0 < len(payload) <= MAX_CLIENT_OBSERVATION_BYTES_V3:
        raise ClientObservationPayloadError("V3 payload must be nonempty bytes within budget")
    try:
        value = json.loads(payload.decode("utf-8", errors="strict"),
                           object_pairs_hook=_v2._pairs_without_duplicates, parse_constant=_reject_constant)
    except ClientObservationPayloadError:
        raise
    except (UnicodeError, ValueError, RecursionError, OverflowError) as error:
        raise ClientObservationPayloadError("invalid V3 UTF-8 JSON") from error
    return decode_client_observation_value_v3(value)


def snapshot_v3_from_payload(decoded: ClientObservationPayloadV3, *, episode_id: str,
        request_sequence_id: int | None, request_started_at_monotonic_ns: int,
        received_at_monotonic_ns: int, controller_clock_id: str, source_backend: str,
        privileged_fields_present: tuple[str, ...] = (),
        client_sample_after_request: bool = False) -> ObservationSnapshotV3:
    """Bind a validated client sample to controller-owned identity and time."""
    if type(decoded) is not ClientObservationPayloadV3:
        raise ContractViolation("V3 projection requires exact ClientObservationPayloadV3")
    own = decoded.self_state.value
    projected = {}
    for name in ("position", "yaw_degrees", "pitch_degrees", "is_on_ground", "is_dead", "health_points", "food_points"):
        if own is None:
            projected[name] = FieldValueV0(decoded.self_state.status, None, decoded.self_state.reason_code)
        else:
            value = getattr(own, name)
            projected[name] = FieldValueV0.valid(float(value) if name == "food_points" else value)
    group = decoded.server_aggro
    if type(client_sample_after_request) is not bool:
        raise ContractViolation("sample causality must be explicit")
    if group.value is not None and not client_sample_after_request:
        group = ServerAggroObservationV1.missing(ServerAggroReasonV1.AGE_UNBOUNDED, group.metadata)
    snapshot = ObservationSnapshotV3(**projected, episode_id=episode_id, sequence_id=decoded.generation_id,
        observation_revision=decoded.observation_revision, server_aggro=group,
        request_sequence_id=request_sequence_id, request_started_at_monotonic_ns=request_started_at_monotonic_ns,
        received_at_monotonic_ns=received_at_monotonic_ns, controller_clock_id=controller_clock_id,
        client_sample=decoded.client_sample, world_time_ticks=FieldValueV0.valid(decoded.sample_world_tick),
        self_state=decoded.self_state, inventory=decoded.inventory, gui=decoded.gui, perception=decoded.perception,
        targeting=decoded.targeting, tracked_entity=decoded.tracked_entity,
        damage_events=decoded.damage_events,
        damage_events_dropped=decoded.damage_events_dropped,
        self_block_events=decoded.self_block_events,
        heard_sounds=decoded.heard_sounds,
        heard_sounds_dropped=decoded.heard_sounds_dropped,
        field_profile=decoded.field_profile, source_backend=source_backend,
        privileged_fields_present=privileged_fields_present)
    checked = usable_server_aggro(snapshot, received_at_monotonic_ns)
    return snapshot if checked is group else replace(snapshot, server_aggro=checked)
