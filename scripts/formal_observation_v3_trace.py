"""Restore current formal Observation V3 traces without legacy V2 dependencies."""
from __future__ import annotations

import json

from mc2p.backends.client_observation_payload_v3 import (
    decode_client_observation_payload_v3,
    require_formal_surface_perception,
    snapshot_v3_from_payload,
)
from mc2p.runtime.trace import retain_explicit_trace_defaults, trace_projection


def retain_explicit_observation_defaults(observation, projected: dict, raw: dict) -> None:
    retain_explicit_trace_defaults(observation, projected, raw)
    inventory = observation.inventory.value
    if inventory is not None:
        result = projected["inventory"]["value"]
        original = raw["inventory"]["value"]
        for stack, projected_stack, raw_stack in zip(
            inventory.main, result["main"], original["main"], strict=True,
        ):
            retain_explicit_trace_defaults(stack, projected_stack, raw_stack)
        for name in ("head", "chest", "legs", "feet", "offhand", "main_hand"):
            retain_explicit_trace_defaults(getattr(inventory, name), result[name], original[name])
    gui = observation.gui.value
    if gui is not None:
        result = projected["gui"]["value"]
        original = raw["gui"]["value"]
        retain_explicit_trace_defaults(gui.cursor_stack, result["cursor_stack"], original["cursor_stack"])
        for slot, projected_slot, raw_slot in zip(gui.slots, result["slots"], original["slots"], strict=True):
            retain_explicit_trace_defaults(slot.item, projected_slot["item"], raw_slot["item"])
    if observation.perception.value is not None:
        for entity, result, original in zip(
            observation.perception.value.visible_entities,
            projected["perception"]["value"]["visible_entities"],
            raw["perception"]["value"]["visible_entities"],
            strict=True,
        ):
            retain_explicit_trace_defaults(entity, result, original)
    if "tracked_entity" in projected and observation.tracked_entity.value is not None:
        retain_explicit_trace_defaults(observation.tracked_entity.value,
            projected["tracked_entity"]["value"], raw["tracked_entity"]["value"])


def _same_trace_value(actual: object, expected: object) -> bool:
    if type(actual) is not type(expected):
        return (
            type(actual) in (int, float)
            and type(expected) in (int, float)
            and actual == expected
        )
    if type(actual) is dict:
        return actual.keys() == expected.keys() and all(
            _same_trace_value(actual[key], expected[key]) for key in actual
        )
    if type(actual) is list:
        return len(actual) == len(expected) and all(
            _same_trace_value(left, right)
            for left, right in zip(actual, expected)
        )
    return actual == expected


def _restore(raw: dict, *, require_surface: bool):
    if type(raw) is not dict or raw.get("schema_version") != "mc2p.observation.v3":
        raise ValueError("observation trace must use mc2p.observation.v3")
    try:
        payload = {
            key: raw[key]
            for key in (
                "client_sample", "self_state", "inventory", "gui", "perception",
                "field_profile", "targeting", "tracked_entity", "damage_events",
                "damage_events_dropped",
            )
        }
        for key in ("self_block_events", "heard_sounds", "heard_sounds_dropped"):
            if key in raw:
                payload[key] = raw[key]
        payload = json.loads(json.dumps(payload, allow_nan=False))
        payload.update(
            schema_version="mc2p.client_observation.v3",
            generation_id=raw["sequence_id"],
            sample_world_tick=raw["world_time_ticks"]["value"],
        )
        if raw.get("observation_revision", 0) == 1:
            # Rebuild the revision 1 wire group from its trace projection.
            payload["observation_revision"] = 1
            group = json.loads(json.dumps(raw["server_aggro"], allow_nan=False))
            if group["value"] is not None:
                for entity in group["value"]["entities"]:
                    key = entity.pop("key")
                    if (key["server_session_id"], key["dimension"]) != (
                            group["metadata"]["server_session_id"],
                            group["metadata"]["dimension"]):
                        raise ValueError("trace server identity disagrees with header")
                    entity["entity_uuid"] = key["entity_uuid"]
                    for name in ("position", "velocity_blocks_per_tick"):
                        entity[name] = [entity[name][axis] for axis in ("x", "y", "z")]
                    entity["bounding_box"] = [entity["bounding_box"][name] for name in (
                        "min_x", "min_y", "min_z", "max_x", "max_y", "max_z")]
            payload["server_aggro"] = group
        if payload["gui"]["value"] is not None:
            payload["gui"]["value"]["properties"] = [
                {"property_id": index, "value": value}
                for index, value in payload["gui"]["value"]["properties"]
            ]
        if payload["perception"]["value"] is not None:
            for block in payload["perception"]["value"]["blocks"]:
                block["collision"]["boxes"] = [
                    [
                        box[key]
                        for key in (
                            "min_x", "min_y", "min_z", "max_x", "max_y", "max_z",
                        )
                    ]
                    for box in block["collision"]["boxes"]
                ]
            # Dataclass trace projection keeps optional fields as explicit
            # nulls.  The client wire contract omits them for non-success
            # query results, so restore that wire shape before strict decode.
            for result in payload["perception"]["value"].get(
                    "air_query_results", []):
                if result.get("status") != "visible_air":
                    result.pop("observer_distance_blocks", None)
                    result.pop("lower_region_visible", None)
            for entity in payload["perception"]["value"]["visible_entities"]:
                entity["equipment"] = [
                    {"slot": slot, "item": item}
                    for slot, item in entity["equipment"]
                ]
        decoded = decode_client_observation_payload_v3(
            json.dumps(payload, allow_nan=False).encode()
        )
        if require_surface:
            require_formal_surface_perception(decoded)
        observation = snapshot_v3_from_payload(
            decoded,
            **{
                key: raw[key]
                for key in (
                    "episode_id", "request_sequence_id",
                    "request_started_at_monotonic_ns", "received_at_monotonic_ns",
                    "controller_clock_id", "source_backend",
                )
            },
            privileged_fields_present=tuple(raw["privileged_fields_present"]),
            client_sample_after_request=True,
        )
    except (KeyError, TypeError, IndexError) as error:
        raise ValueError("malformed formal V3 snapshot") from error
    projected = trace_projection(observation)
    retain_explicit_observation_defaults(observation, projected, raw)
    # Historical traces predate both fields and still mean unsupported.
    if "observation_revision" not in raw and "server_aggro" not in raw:
        projected.pop("observation_revision")
        projected.pop("server_aggro")
    perception = raw["perception"]["value"]
    if perception is not None and "visible_player_nameplates" not in perception:
        projected["perception"]["value"].pop("visible_player_nameplates", None)
    if not _same_trace_value(projected, raw):
        raise ValueError("formal V3 snapshot changed during trace restoration")
    return observation


def restore_observation_v3_trace(raw: dict):
    """Restore historical or current V3 data without granting actor eligibility."""
    return _restore(raw, require_surface=False)


def restore_formal_surface_observation_v3(raw: dict):
    """Restore V3 data and require the current profile-4 surface contract."""
    return _restore(raw, require_surface=True)
