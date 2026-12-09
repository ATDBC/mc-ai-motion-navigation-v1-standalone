"""Formal Player Runtime backend for one independent, parent-supervised Fabric client."""
from __future__ import annotations

from copy import deepcopy
from dataclasses import asdict, replace
import json
import re
import time
from typing import Callable
import uuid

from mc2p.backends.client_behavior_payload import (
    encode_behavior_action, ActionCapabilityUnsupported,
    ACTION_SCHEMA_V1, ACTION_SCHEMA_V2, ACTION_SCHEMA_V3,
)
from mc2p.backends.client_observation_payload import (
    ClientObservationPayloadError, decode_client_observation_payload, snapshot_v2_from_payload,
)
from mc2p.backends.deployment_transport import ClientProcessIdentity, DeploymentTransport
from mc2p.backends.client_observation_payload_v3 import (
    decode_client_observation_value_v3,
    require_formal_surface_perception,
    snapshot_v3_from_payload,
)
from mc2p.contracts.observation_request_v3 import (
    OBSERVATION_V2, OBSERVATION_V3, ObservationRequestV3, validate_observation_schema, resolve_observation_request,
)
from mc2p.contracts.action_v1 import ActionSnapshotV1
from mc2p.contracts.action_receipt import behavior_receipt_from_mapping
from mc2p.contracts.common import ContractViolation, require_finite, require_nonnegative_int
from mc2p.contracts.report import FailureCodeV0, FailureV0
from mc2p.contracts.reset import ResetRequestV0, ResetResultV0
from mc2p.runtime.backend_v1 import BackendStepResultV1
from mc2p.runtime.backend_v1 import BackendDeliveryUnknown, BackendChannelLost
from mc2p.runtime.transport_lifecycle import (
    TransportDispatchStage, TransportLifecycleKind, classify_transport_failure,
)


_DIAGNOSTIC_COUNTERS = {"client_tick", "world_render_attempts", "world_render_completions",
    "gui_render_attempts", "gui_render_completions", "framebuffer_capture_attempts", "image_encode_attempts"}
_DIAGNOSTIC_FLAGS = {"has_integrated_server", "window_recorded", "window_visible_at_creation", "window_visible"}
_JVM_PIPELINE_COUNTERS = {
    "observation_state_build_ns", "json_build_ns", "observation_payload_bytes",
    "block_read_ns", "surface_pack_ns", "surface_compute_ns", "air_query_ns",
    "block_read_count", "store_record_count", "packed_block_count",
    "packed_box_count", "culled_block_count", "halo_read_count",
}
_JVM_PIPELINE_V2_COUNTERS = {
    "air_candidate_count", "visible_air_count", "delta_air_count", "visibility_compute_ns",
    "air_deferred_count", "air_preoccluded_count", "air_exact_count",
    "air_real_surface_excluded_count", "air_precheck_build_ns", "air_precheck_query_ns",
    "air_exact_auto_ns", "air_explicit_ns",
    "air_a1_java_ns", "air_a1_native_ns", "air_work_ns", "air_a1_input_count",
    "air_a1_removed_count", "air_a1_reachable_count",
}
_JVM_PIPELINE_V2_FLAGS = {"cache_rebuilt", "visibility_reused", "air_limit_hit", "air_first_frame_unlimited",
                          "air_a1_reused"}
_JVM_PIPELINE_V2_ANGLES = {
    "skipped_yaw_min_degrees", "skipped_yaw_max_degrees",
    "skipped_abs_yaw_min_degrees", "skipped_abs_yaw_max_degrees",
}


def _validate_air_budget_diagnostics(pipeline):
    if (pipeline["air_a1_input_count"] != pipeline["air_a1_removed_count"] + pipeline["air_a1_reachable_count"]
            or pipeline["air_a1_native_ns"] != 0
            or pipeline["air_work_ns"] != pipeline["air_a1_java_ns"] + pipeline["air_query_ns"]):
        raise ContractViolation("invalid A1 air-work diagnostics")
    budget = pipeline["air_automatic_budget"]
    deferred = pipeline["air_deferred_count"]
    if (type(budget) is not int or budget < -1
            or pipeline["air_limit_hit"] is not (deferred > 0)
            or (pipeline["air_first_frame_unlimited"] and budget != -1)
            or (budget >= 0 and pipeline["air_exact_count"] > budget)):
        raise ContractViolation("invalid automatic air budget diagnostics")
    if not deferred:
        if any(pipeline[key] is not None for key in _JVM_PIPELINE_V2_ANGLES):
            raise ContractViolation("completed air frame carries skipped angles")
        return
    for key in _JVM_PIPELINE_V2_ANGLES:
        require_finite(pipeline[key], key)
        minimum = 0 if "abs" in key else -180
        if not minimum <= pipeline[key] <= 180:
            raise ContractViolation("skipped air angle outside range")
    if (pipeline["skipped_yaw_min_degrees"] > pipeline["skipped_yaw_max_degrees"]
            or pipeline["skipped_abs_yaw_min_degrees"] > pipeline["skipped_abs_yaw_max_degrees"]):
        raise ContractViolation("skipped air angle range regressed")


def _validate_frame_telemetry(value):
    keys = {"clock_id", "sample_started_at_jvm_ns", "sample_completed_at_jvm_ns",
            "dispatch_started_at_jvm_ns", "movement_samples"}
    if (type(value) is not dict or set(value) != keys
            or type(value["clock_id"]) is not str or not value["clock_id"]
            or type(value["movement_samples"]) is not list):
        raise ContractViolation("invalid deployment frame telemetry")
    for key in keys - {"clock_id", "movement_samples"}:
        require_nonnegative_int(value[key], key)
    if not (value["sample_started_at_jvm_ns"] <= value["sample_completed_at_jvm_ns"]
            <= value["dispatch_started_at_jvm_ns"]):
        raise ContractViolation("deployment frame telemetry clock regressed")
    for row in value["movement_samples"]:
        base = {"movement_tick", "sampled_at_jvm_ns", "request_sequence"}
        if type(row) is not dict or set(row) not in (base, base | {"interval_ns", "tick_delta"}):
            raise ContractViolation("invalid deployment movement telemetry")
        for key in set(row) - {"request_sequence"}:
            require_nonnegative_int(row[key], key)
        if type(row["request_sequence"]) is not int or row["request_sequence"] < -1:
            raise ContractViolation("invalid telemetry input request")


class _PostReceiveDeadline(TimeoutError):
    """The response arrived; local validation/projection exceeded its bound."""


def _json_bytes(value: object) -> bytes:
    return json.dumps(value, allow_nan=False, separators=(",", ":")).encode("utf-8")


def _strict_sample(payload: bytes, *, schema="mc2p.deployment_sample.v1") -> dict:
    def pairs(items):
        result = {}
        for key, value in items:
            if key in result:
                raise ContractViolation("duplicate deployment JSON key")
            result[key] = value
        return result
    try:
        value = json.loads(payload.decode("utf-8", errors="strict"), object_pairs_hook=pairs,
            parse_constant=lambda _: (_ for _ in ()).throw(ValueError("nonfinite JSON")))
    except (UnicodeError, ValueError, RecursionError) as error:
        raise ContractViolation("invalid deployment JSON") from error
    if (type(value) is not dict or set(value) != {"schema_version", "episode_id", "observation", "receipt", "diagnostics"}
            or value["schema_version"] != schema):
        raise ContractViolation("invalid deployment sample schema/fields")
    return value


class FabricBehaviorBackendV1:
    """Never launches/resets a server world. Parent owns exact client-process termination."""

    action_schema_version = "mc2p.action-snapshot.v1"

    def __init__(self, *, transport: DeploymentTransport, client_identity: ClientProcessIdentity,
                 token: str, server_port: int, clock_ns: Callable[[], int] = time.perf_counter_ns,
                 observation_schema_version: str = OBSERVATION_V3,
                 requested_action_schema: str = ACTION_SCHEMA_V1):
        self._observation_schema_version = validate_observation_schema(observation_schema_version)
        if (type(requested_action_schema) is not str
                or requested_action_schema not in {
                    ACTION_SCHEMA_V1, ACTION_SCHEMA_V2, ACTION_SCHEMA_V3,
                }):
            raise ContractViolation("unsupported requested action schema")
        self._requested_action_schema = requested_action_schema
        self._negotiated_action_schema = None
        if (type(transport) is not DeploymentTransport or type(client_identity) is not ClientProcessIdentity
                or type(token) is not str or re.fullmatch("[0-9a-f]{64}", token) is None
                or type(server_port) is not int or not 1 <= server_port <= 65535):
            raise ContractViolation("invalid independent client backend configuration")
        self._transport, self._identity, self._token = transport, client_identity, token
        self._server_port, self._clock_ns = server_port, clock_ns
        self._controller_clock_id = "controller-" + uuid.uuid4().hex
        self._closed = self._used = False
        self._episode = None
        self._sequence = 0
        self._last_request = -1
        self._observation = None
        self._diagnostics = self._receipt = self._peer_proof = None
        self._last_observation_timing = None
        self._block_decode_cache = {}

    @property
    def negotiated_action_schema(self) -> str | None:
        return self._negotiated_action_schema

    @property
    def observation_schema_version(self) -> str:
        return self._observation_schema_version

    @property
    def last_diagnostics(self) -> dict | None:
        return deepcopy(self._diagnostics)

    @property
    def last_observation_timing(self) -> dict | None:
        return deepcopy(self._last_observation_timing)

    @property
    def last_behavior_receipt(self) -> dict | None:
        return deepcopy(self._receipt)

    @property
    def peer_identity_proof(self) -> dict | None:
        return deepcopy(self._peer_proof)

    @property
    def blocking_io_ns_total(self) -> int:
        """Cumulative socket-blocking time for precise controller attribution."""
        return self._transport.blocking_io_ns_total

    def _open(self) -> None:
        if self._closed or self._transport.closed:
            raise ContractViolation("Fabric backend is closed; recreate the client and backend")

    def _seal(self, error: BaseException) -> None:
        try:
            self.close()
        except BaseException as cleanup:
            error.add_note(f"Fabric cleanup failed: {type(cleanup).__name__}")

    def _reset_failure(self, request, code, message) -> ResetResultV0:
        cleanup_failures = []
        try:
            self.close()
        except Exception as cleanup:
            # Keep the primary classification; never echo credentials or remote data.
            cleanup_failures.append(type(cleanup).__name__)
        return ResetResultV0(request.request_id, request.episode_id, False,
            failure=FailureV0(code, message, False, "fabric_backend",
                json.dumps({"cleanup_failures": cleanup_failures})))

    def reset(self, request: ResetRequestV0) -> ResetResultV0:
        self._open()
        if type(request) is not ResetRequestV0:
            raise ContractViolation("Fabric reset requires ResetRequestV0")
        if self._used:
            return self._reset_failure(request, FailureCodeV0.CONFIGURATION,
                "remote session cannot reset a live world; recreate the client and backend")
        if (request.scenario_id != "remote-session" or request.seed != 0
                or json.loads(request.backend_options_json) != {}
                or re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._:/-]{0,127}", request.episode_id) is None):
            return self._reset_failure(request, FailureCodeV0.CONFIGURATION,
                "only remote-session seed=0 without world options is supported")
        self._used = True
        started = self._clock_ns()
        try:
            self._peer_proof = self._transport.accept(self._identity, request.deadline_monotonic_ns)
            session_value = dict(schema_version="mc2p.deployment_session.v1",
                                 episode_id=request.episode_id, token=self._token)
            if self.observation_schema_version == OBSERVATION_V3:
                session_value.update(schema_version="mc2p.deployment_session.v2",
                                     observation_schema_version=self.observation_schema_version)
            if self._requested_action_schema in {ACTION_SCHEMA_V2, ACTION_SCHEMA_V3}:
                session_value.update(schema_version="mc2p.deployment_session.v3",
                                     observation_schema_version=self.observation_schema_version,
                                     action_schema_version=self._requested_action_schema)
            session = _json_bytes(session_value)
            self._token = None
            self._transport.send(session, request.deadline_monotonic_ns)
            observation, _ = self._read_sample(request.episode_id, 0, None, started, request.deadline_monotonic_ns,
                resolve_observation_request(self.observation_schema_version, None))
            self._negotiated_action_schema = self._requested_action_schema
            self._episode, self._observation = request.episode_id, observation
            return ResetResultV0(request.request_id, request.episode_id, True, observation=observation)
        except TimeoutError:
            return self._reset_failure(request, FailureCodeV0.DEADLINE_EXCEEDED, "Fabric session reset deadline exceeded")
        except (ContractViolation, ValueError, RecursionError):
            return self._reset_failure(request, FailureCodeV0.OBSERVATION_INVARIANT, "Fabric reset sample was rejected")
        except (OSError, EOFError):
            return self._reset_failure(request, FailureCodeV0.BACKEND_IO, "Fabric session connection failed")
        except BaseException as error:
            self._seal(error)
            raise

    def _read_sample(self, episode, sequence, request_sequence, started, deadline_ns, observation_request=None):
        v3 = self.observation_schema_version == OBSERVATION_V3
        frame = self._transport.receive(deadline_ns)
        json_started = time.perf_counter_ns()
        envelope = _strict_sample(frame,
                                 schema="mc2p.deployment_sample.v2" if v3 else "mc2p.deployment_sample.v1")
        json_finished = time.perf_counter_ns()
        if envelope["episode_id"] != episode:
            raise ContractViolation("deployment episode mismatch")
        # The transport bounds the complete envelope to 1 MiB, which is
        # stricter than separately serializing and bounding its observation
        # member. Avoid a second encoding of every V3 observation here.
        payload = None if v3 else _json_bytes(envelope["observation"])
        typed_started = time.perf_counter_ns()
        try:
            decoded = (decode_client_observation_value_v3(
                envelope["observation"], block_cache=self._block_decode_cache,
            )
                       if v3 else decode_client_observation_payload(payload, expected_generation_id=sequence))
        except ClientObservationPayloadError as error:
            raise ContractViolation("deployment observation violated the declared contract") from error
        typed_finished = time.perf_counter_ns()
        if decoded.generation_id != sequence:
            raise ContractViolation("deployment observation generation mismatch")
        if v3:
            require_formal_surface_perception(decoded)
        if v3 and decoded.field_profile != observation_request.field_profile:
            raise ContractViolation("observation_profile_mismatch")
        if v3:
            requested_entity = observation_request.entity_track_id
            tracked_entity = decoded.tracked_entity
            if requested_entity is None:
                if tracked_entity.value is not None or tracked_entity.reason_code != "not_requested":
                    raise ContractViolation("observation_entity_query_mismatch")
            elif tracked_entity.value is not None:
                if tracked_entity.value.track_id != requested_entity:
                    raise ContractViolation("observation_entity_query_mismatch")
            elif tracked_entity.reason_code == "not_requested":
                raise ContractViolation("observation_entity_query_mismatch")
        receipt = envelope["receipt"]
        immutable_receipt = behavior_receipt_from_mapping(receipt)
        if (self._requested_action_schema == ACTION_SCHEMA_V2
                and receipt["schema_version"] != "mc2p.client_action_receipt.v4"):
            raise ContractViolation("client action schema confirmation missing or downgraded")
        if (self._requested_action_schema == ACTION_SCHEMA_V3
                and receipt["schema_version"] != "mc2p.client_action_receipt.v5"):
            raise ContractViolation("client action stream schema confirmation missing or downgraded")
        self._validate_diagnostics(envelope["diagnostics"])
        if (receipt["generation_id"] != sequence or receipt["world_tick"] != decoded.sample_world_tick
                or receipt["request_sequence_id"] != request_sequence
                or receipt["episode_id"] != (episode if sequence else None)
                or receipt["action_keyboard_callbacks"] != 0 or receipt["action_mouse_callbacks"] != 0
                or receipt["handled_screen_render_completions"] != 0):
            raise ContractViolation("deployment receipt does not match observation/request")
        if sequence == 0:
            if receipt["status"] != "idle" or receipt["input_samples"] != 0:
                raise ContractViolation("deployment reset has stale action state")
        elif receipt["on_client_thread"] is not True or receipt["status"] == "idle":
            raise ContractViolation("deployment action lacks client-thread receipt")
        if self._observation is not None:
            previous = self._observation.client_sample
            if (decoded.client_sample.clock_id != previous.clock_id
                    or decoded.client_sample.started_at_monotonic_ns < previous.completed_at_monotonic_ns):
                raise ContractViolation("deployment client clock changed or regressed")
        received = self._clock_ns()
        if received >= deadline_ns:
            raise _PostReceiveDeadline(
                "deployment sample validation exceeded deadline"
            )
        projector = snapshot_v3_from_payload if v3 else snapshot_v2_from_payload
        snapshot_started = time.perf_counter_ns()
        # Generation/request/receipt checks above bind this synchronous END_TICK
        # collection to the command (or initial session) sent after `started`.
        causality = {"client_sample_after_request": True} if v3 else {}
        observation = projector(decoded, episode_id=episode, request_sequence_id=request_sequence,
            request_started_at_monotonic_ns=started, received_at_monotonic_ns=received,
            controller_clock_id=self._controller_clock_id, source_backend="fabric", **causality)
        snapshot_finished = time.perf_counter_ns()
        if self._clock_ns() >= deadline_ns:
            raise _PostReceiveDeadline(
                "deployment snapshot construction exceeded deadline"
            )
        self._diagnostics, self._receipt = envelope["diagnostics"], receipt
        self._last_observation_timing = {
            "clock_id": "python-perf_counter_ns",
            "transport_payload_bytes": len(frame),
            "json_decode_started_at_perf_counter_ns": json_started,
            "json_decode_completed_at_perf_counter_ns": json_finished,
            "typed_decode_started_at_perf_counter_ns": typed_started,
            "typed_decode_completed_at_perf_counter_ns": typed_finished,
            "snapshot_completed_at_perf_counter_ns": snapshot_finished,
            "json_decode_ns": max(0, json_finished - json_started),
            "typed_decode_ns": max(0, typed_finished - typed_started),
            "snapshot_build_ns": max(0, snapshot_finished - snapshot_started),
        }
        return observation, immutable_receipt

    def _validate_diagnostics(self, value):
        base = _DIAGNOSTIC_COUNTERS | _DIAGNOSTIC_FLAGS | {"schema_version", "remote_address"}
        schema = value.get("schema_version") if type(value) is dict else None
        expected = base if schema == "mc2p.deployment_diagnostics.v1" else base | {"observation_pipeline"}
        if (type(value) is not dict or set(value) != expected
                or schema not in {"mc2p.deployment_diagnostics.v1", "mc2p.deployment_diagnostics.v2"}
                or value["remote_address"] != f"127.0.0.1:{self._server_port}"):
            raise ContractViolation("invalid deployment diagnostics")
        for key in _DIAGNOSTIC_COUNTERS:
            require_nonnegative_int(value[key], key)
        for key in _DIAGNOSTIC_FLAGS:
            if type(value[key]) is not bool:
                raise ContractViolation("non-boolean deployment flag")
        if schema == "mc2p.deployment_diagnostics.v2":
            pipeline = value["observation_pipeline"]
            v2 = type(pipeline) is dict and pipeline.get("schema_version") == "mc2p.jvm-observation-pipeline.v2"
            counters = _JVM_PIPELINE_COUNTERS | (_JVM_PIPELINE_V2_COUNTERS if v2 else set())
            flags = _JVM_PIPELINE_V2_FLAGS if v2 else {"cache_rebuilt"}
            budget_fields = _JVM_PIPELINE_V2_ANGLES | {"air_automatic_budget"} if v2 else set()
            optional = {"frame_telemetry"} & pipeline.keys() if v2 else set()
            if (type(pipeline) is not dict
                    or set(pipeline) != counters | flags | budget_fields | {"schema_version"} | optional
                    or pipeline["schema_version"] not in {"mc2p.jvm-observation-pipeline.v1", "mc2p.jvm-observation-pipeline.v2"}
                    or any(type(pipeline[key]) is not bool for key in flags)):
                raise ContractViolation("invalid JVM observation diagnostics")
            for key in counters:
                require_nonnegative_int(pipeline[key], key)
            if v2:
                _validate_air_budget_diagnostics(pipeline)
            if optional:
                _validate_frame_telemetry(pipeline["frame_telemetry"])
        if (value["window_recorded"] is not True or value["has_integrated_server"]
                or value["window_visible_at_creation"] or value["window_visible"]
                or any(value[name] != 0 for name in ("framebuffer_capture_attempts", "image_encode_attempts",
                                                    "world_render_completions", "gui_render_completions"))):
            raise ContractViolation("deployment zero-image/independent-client guard failed")
        if self._diagnostics is not None:
            if (value["client_tick"] <= self._diagnostics["client_tick"]
                    or any(value[name] < self._diagnostics[name] for name in _DIAGNOSTIC_COUNTERS)):
                raise ContractViolation("deployment diagnostic counters regressed")

    def step(self, action: ActionSnapshotV1, deadline_monotonic_ns: int, *,
             observation_request: ObservationRequestV3 | None = None) -> BackendStepResultV1:
        self._open()
        request = resolve_observation_request(self.observation_schema_version, observation_request)
        if (type(action) is ActionSnapshotV1
                and (action.first_effect_window is not None or action.safe_default is not None)
                and self._negotiated_action_schema not in {
                    ACTION_SCHEMA_V2, ACTION_SCHEMA_V3,
                }):
            raise ActionCapabilityUnsupported("client action timing v2 was not negotiated")
        if (type(action) is not ActionSnapshotV1 or self._observation is None
                or action.episode_id != self._episode or action.observation_sequence_id != self._sequence
                or action.request_sequence_id <= self._last_request):
            raise ContractViolation("formal Fabric request is invalid, stale or duplicated")
        require_nonnegative_int(deadline_monotonic_ns, "step deadline")
        limit = min(deadline_monotonic_ns, action.deadline_monotonic_ns)
        started = self._clock_ns()
        self._receipt = None
        outbound_started = False
        outbound_completed = False
        try:
            payload = encode_behavior_action(replace(action, deadline_monotonic_ns=limit), now_ns=started,
                observation_received_at_ns=self._observation.received_at_monotonic_ns,
                negotiated_action_schema=self._negotiated_action_schema or ACTION_SCHEMA_V1)
            if request is not None:
                payload = _json_bytes(dict(schema_version="mc2p.client_step.v3", action=json.loads(payload),
                                           observation_request=asdict(request)))
                if len(payload) > 16384:
                    raise ContractViolation("deployment step exceeds size bound")
            try:
                outbound_started = True
                send_started_ns = time.perf_counter_ns()
                self._transport.send(payload, limit)
                send_completed_ns = time.perf_counter_ns()
                outbound_completed = True
            except (TimeoutError, OSError, EOFError, RuntimeError) as error:
                raise self._typed_transport_failure(
                    error, outbound_started=outbound_started,
                    outbound_completed=outbound_completed,
                ) from error
            try:
                observation, receipt = self._read_sample(
                    self._episode, self._sequence + 1,
                    action.request_sequence_id, started, deadline_monotonic_ns, request,
                )
            except _PostReceiveDeadline:
                raise
            except (TimeoutError, OSError, EOFError, RuntimeError) as error:
                raise self._typed_transport_failure(
                    error, outbound_started=outbound_started,
                    outbound_completed=outbound_completed,
                ) from error
            self._sequence += 1
            self._last_observation_timing.update(
                action_request_sequence=action.request_sequence_id,
                action_basis_observation_sequence=action.observation_sequence_id,
                action_send_started_at_perf_counter_ns=send_started_ns,
                action_send_completed_at_perf_counter_ns=send_completed_ns,
                action_send_ns=max(0, send_completed_ns - send_started_ns),
            )
            self._last_request = action.request_sequence_id
            self._observation = observation
            return BackendStepResultV1(observation, 0.0, False, False, receipt)
        except (BackendDeliveryUnknown, BackendChannelLost):
            raise
        except BaseException as error:
            self._seal(error)
            raise

    def _typed_transport_failure(
        self, error: BaseException, *, outbound_started: bool,
        outbound_completed: bool,
    ) -> BackendDeliveryUnknown | BackendChannelLost:
        kind, stage = classify_transport_failure(
            channel_sealed=self._transport.closed,
            outbound_started=outbound_started,
            outbound_completed=outbound_completed,
            response_correlated=False,
        )
        if kind is TransportLifecycleKind.CHANNEL_LOST:
            return BackendChannelLost(
                "Fabric action channel is sealed without a correlated response",
                dispatch_stage=stage,
            )
        return BackendDeliveryUnknown(
            "Fabric action delivery ended without a correlated response",
            dispatch_stage=stage,
        )

    def close(self) -> None:
        self._closed = True
        self._negotiated_action_schema = None
        self._token = None
        self._receipt = self._diagnostics = None
        self._block_decode_cache.clear()
        self._transport.close()
