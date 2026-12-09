"""D145 melee gates based on actual movement input application evidence."""
from __future__ import annotations

from collections.abc import Iterable, Mapping
import math
from pathlib import Path

from mc2p.runtime.segmented_trace import iter_segmented_jsonl


_FIXTURE_TASK_TYPES = {"c1b_fixture_observation", "b12b_fixture_observation"}
_ACTIVE_STATES = {"leased", "neutral", "default_active"}


def _finite_number(value: object) -> bool:
    return type(value) in {int, float} and math.isfinite(value) and value >= 0


def control_frame_tail_passed(stats: Mapping) -> bool:
    """P95 is a monitoring target; hard limits apply to P99 and the maximum."""
    p99, maximum = stats.get("p99"), stats.get("max")
    return bool(_finite_number(p99) and p99 <= 15.0
                and _finite_number(maximum) and maximum < 30.0)


def control_frame_monitoring(stats: Mapping) -> dict:
    p95 = stats.get("p95")
    return {"control_frame_p95_target_ms": 8.0,
            "control_frame_p95_target_met": bool(_finite_number(p95) and p95 <= 8.0)}


def input_timing_window(trial_id: str, start, end, report: Mapping) -> dict:
    """Record held observations after the fixture has finished releasing control."""
    start_own, end_own = start.self_state.value, end.self_state.value
    start_tick = None if start_own is None else start_own.movement_tick_id
    end_tick = None if end_own is None else end_own.movement_tick_id
    complete = (report["terminal"] is True and start.episode_id == end.episode_id
                and type(start_tick) is int and type(end_tick) is int
                and 0 <= start_tick <= end_tick)
    return {
        "trial_id": trial_id, "episode_id": start.episode_id,
        "start_observation_sequence_id": start.sequence_id,
        "start_movement_tick": start_tick,
        "end_observation_sequence_id": end.sequence_id,
        "end_movement_tick": end_tick,
        "terminal_state": report["state"], "terminal": report["terminal"],
        "status": "complete" if complete else "incomplete_evidence",
    }


def _identity(episode: object, sequence: object) -> tuple[str, int] | None:
    if type(episode) is str and episode and type(sequence) is int and sequence >= 0:
        return episode, sequence
    return None


def evaluate_input_application_timing(
    records: Iterable[dict], *, fixture_waits: Iterable[dict] = (),
    trial_windows: Iterable[dict] | None = None,
) -> dict:
    """Join dispatches to source observations and native input samples.

    Every dispatch except an explicitly named fixture observation is business
    input, including neutral refreshes and navigation requests. The primary
    counts (on time, fixture wait, late, early, missing sample or missing basis)
    partition requests.
    The first business request of the trace is the process cold start: when it
    is late beyond the 50 ms Python deadline it is counted apart and not judged.
    Expiration and dropped samples are additional dimensions: a request can apply
    on time and later expire. Only an explicit wait can explain expiration of the
    *previous* request which produced its basis observation. No tick-gap heuristic
    is used to identify fixture waits.

    Explicit trial windows restrict requests by their basis observation and
    samples by their real movement tick, both including endpoints. Missing basis
    observations still fail. ``None`` preserves the unwindowed diagnostic mode;
    an explicit empty or incomplete window list cannot pass. Drop counters have
    no movement tick, so they remain a global hard gate in either mode.
    """
    observations: dict[tuple[str, int], tuple[int | None, tuple[str, int] | None]] = {}
    observation_received: dict[tuple[str, int], int] = {}
    dispatch_times: dict[tuple[str, int], int] = {}
    requests: dict[tuple[str, int], dict] = {}
    first_active: dict[tuple[str, int], int] = {}
    expired: dict[tuple[str, int], set[int]] = {}
    disallowed: set[tuple[str, int]] = set()
    dropped_by_episode: dict[str, int] = {}
    waits: dict[tuple[str, int], dict] = {}
    windows: list[dict] = []
    outside_samples: set[tuple[str | None, int]] = set()
    outside_expired: set[tuple[str | None, int]] = set()
    errors: list[str] = []

    def invalid(reason: str) -> None:
        if reason not in errors and len(errors) < 20:
            errors.append(reason)

    if trial_windows is not None:
        try:
            supplied_windows = tuple(trial_windows)
        except TypeError:
            supplied_windows = ()
            invalid("invalid_trial_windows")
        if not supplied_windows:
            invalid("missing_trial_windows")
        trial_ids: set[str] = set()
        for window in supplied_windows:
            if type(window) is not dict:
                invalid("invalid_trial_window")
                continue
            episode = window.get("episode_id")
            start = _identity(episode, window.get("start_observation_sequence_id"))
            end = _identity(episode, window.get("end_observation_sequence_id"))
            start_tick, end_tick = window.get("start_movement_tick"), window.get("end_movement_tick")
            trial_id = window.get("trial_id")
            if (type(trial_id) is not str or not trial_id or start is None or end is None
                    or type(start_tick) is not int or type(end_tick) is not int
                    or start_tick < 0 or end_tick < start_tick or end[1] < start[1]
                    or window.get("terminal") is not True
                    or type(window.get("terminal_state")) is not str
                    or window.get("terminal_state") not in {
                        "complete", "cancelled", "failed", "needs_task_decision",
                    }):
                invalid("invalid_trial_window")
                continue
            if trial_id in trial_ids:
                invalid("duplicate_trial_window")
            trial_ids.add(trial_id)
            windows.append(dict(window))

    def tick_inside(episode: object, tick: int) -> bool:
        return trial_windows is None or any(
            episode == window["episode_id"]
            and window["start_movement_tick"] <= tick <= window["end_movement_tick"]
            for window in windows
        )

    for wait in fixture_waits:
        if type(wait) is not dict:
            invalid("invalid_fixture_wait")
            continue
        key = _identity(wait.get("episode_id"), wait.get("observation_sequence_id"))
        if key is None or type(wait.get("reason")) is not str or not wait["reason"]:
            invalid("invalid_fixture_wait")
        elif key in waits:
            invalid("duplicate_fixture_wait")
        else:
            waits[key] = wait

    try:
        for row in records:
            if (type(row) is not dict
                    or row.get("schema_version") != "mc2p.trace-record.v0"
                    or type(row.get("payload")) is not dict):
                invalid("invalid_trace_record")
                continue
            kind, payload = row.get("record_type"), row["payload"]
            if kind == "trace_delivery_summary":
                if (payload.get("dropped_records", 0) != 0
                        or payload.get("accepted_indeterminate_records", 0) != 0
                        or payload.get("worker_failed", False)):
                    invalid("trace_delivery_gap")
            if kind == "dispatch":
                task = payload.get("task")
                if type(task) is not dict or type(task.get("task_type")) is not str:
                    invalid("missing_dispatch_task")
                    continue
                if task["task_type"] in _FIXTURE_TASK_TYPES:
                    continue
                decision = payload.get("decision")
                action = decision.get("action") if type(decision) is dict else None
                if type(action) is not dict:
                    invalid("missing_dispatch_action")
                    continue
                key = _identity(action.get("episode_id"), action.get("request_sequence_id"))
                source = _identity(action.get("episode_id"), action.get("observation_sequence_id"))
                if key is None or source is None:
                    invalid("missing_dispatch_identity")
                    continue
                request = {"source": source, "task_id": task.get("task_id")}
                if key in requests:
                    invalid("duplicate_business_dispatch")
                else:
                    requests[key] = request
            if kind not in {"reset", "step", "close_release"}:
                continue
            if kind == "step":
                action = (payload.get("decision") or {}).get("action") or {}
                dispatch_key = _identity(action.get("episode_id"), action.get("request_sequence_id"))
                dispatched = payload.get("dispatched_monotonic_ns")
                if dispatch_key is not None and type(dispatched) is int and dispatched >= 0:
                    dispatch_times[dispatch_key] = dispatched
            result = payload.get("result" if kind == "reset" else "backend_result")
            if type(result) is not dict:
                invalid("missing_backend_result")
                continue
            observation = result.get("observation")
            if type(observation) is dict:
                key = _identity(observation.get("episode_id"), observation.get("sequence_id"))
                state_field = observation.get("self_state")
                state_field = state_field if type(state_field) is dict else {}
                state = state_field.get("value")
                tick = state.get("movement_tick_id") if type(state) is dict else None
                if state_field.get("status") != "valid" or type(tick) is not int or tick < 0:
                    tick = None
                producer = _identity(observation.get("episode_id"), observation.get("request_sequence_id"))
                if key is not None:
                    received = observation.get("received_at_monotonic_ns")
                    if type(received) is int and received >= 0:
                        observation_received[key] = received
                    value = tick, producer
                    if key in observations and observations[key] != value:
                        invalid("conflicting_observation_ticks")
                    observations[key] = value
            receipt = result.get("receipt")
            if receipt is None and kind == "reset":
                continue
            if type(receipt) is not dict:
                invalid("missing_input_receipt")
                continue
            episode, dropped = receipt.get("episode_id"), receipt.get("dropped_input_samples")
            if type(episode) is not str or type(dropped) is not int or dropped < 0:
                invalid("missing_dropped_input_samples")
            else:
                dropped_by_episode[episode] = max(dropped_by_episode.get(episode, 0), dropped)
            applications = receipt.get("input_applications")
            if type(applications) is not list:
                invalid("missing_input_applications")
                continue
            for sample in applications:
                if type(sample) is not dict:
                    invalid("invalid_input_sample")
                    continue
                state, tick = sample.get("state"), sample.get("movement_tick_id")
                if (state not in _ACTIVE_STATES | {"expired", "lease_exhausted", "disallowed"}
                        or type(tick) is not int or tick < 0):
                    invalid("invalid_input_sample")
                    continue
                sample_episode = sample.get("episode_id")
                inside = tick_inside(sample_episode, tick)
                if not inside:
                    sample_key = sample_episode, tick
                    outside_samples.add(sample_key)
                    if state == "expired":
                        outside_expired.add(sample_key)
                key = _identity(sample_episode, sample.get("request_sequence_id"))
                if key is None:
                    if state in _ACTIVE_STATES:
                        invalid("missing_input_sample_owner")
                    continue
                if state in _ACTIVE_STATES and inside:
                    first_active[key] = min(first_active.get(key, tick), tick)
                elif state == "expired":
                    expired.setdefault(key, set()).add(tick)
                elif state == "disallowed" and inside:
                    disallowed.add(key)
    except (OSError, ValueError, TypeError) as error:
        invalid("trace_read_failed: " + str(error))

    for window in windows:
        for endpoint in ("start", "end"):
            key = window["episode_id"], window[endpoint + "_observation_sequence_id"]
            tick, _ = observations.get(key, (None, None))
            if tick is None or tick != window[endpoint + "_movement_tick"]:
                invalid("trial_window_endpoint_mismatch")

    wait_previous: dict[tuple[str, int], int] = {}
    for source in waits:
        tick, producer = observations.get(source, (None, None))
        if tick is None or producer is None:
            invalid("fixture_wait_basis_missing")
        else:
            wait_previous[producer] = tick

    on_time = fixture_wait = late = early = missing = missing_basis = 0
    expired_count = fixture_expired = raw_expired = raw_expired_samples = 0
    request_count = outside_requests = 0
    late_requests = []
    client_tick_jitter_requests = []
    client_tick_jitter = 0
    # The first business request of the trace is the process cold start (user
    # 11-16/11-23, D145 addendum): it is reported apart and is not judged.
    first_request = next(iter(requests), None)
    cold_start_requests = []
    cold_start = 0
    used_waits: set[tuple[str, int]] = set()
    for key, request in requests.items():
        source = request["source"]
        basis, _ = observations.get(source, (None, None))
        applied = first_active.get(key)
        raw_expiration_ticks = expired.get(key, set())
        if raw_expiration_ticks:
            raw_expired += 1
            raw_expired_samples += len(raw_expiration_ticks)
        expiration_ticks = {tick for tick in raw_expiration_ticks if tick_inside(key[0], tick)}
        if expiration_ticks:
            wait_tick = wait_previous.get(key)
            unexplained = {tick for tick in expiration_ticks if wait_tick is None or tick <= wait_tick}
            expired_count += bool(unexplained)
            fixture_expired += bool(expiration_ticks - unexplained)
        if (basis is not None and trial_windows is not None and not any(
                source[0] == window["episode_id"]
                and window["start_observation_sequence_id"] <= source[1] <= window["end_observation_sequence_id"]
                and window["start_movement_tick"] <= basis <= window["end_movement_tick"]
                for window in windows)):
            outside_requests += 1
            continue
        request_count += 1
        has_wait = source in waits and source not in used_waits
        if has_wait:
            used_waits.add(source)
        if basis is None:
            missing_basis += 1
            continue
        if applied is None:
            missing += 1
        elif applied == basis + 1:
            on_time += 1
        elif applied > basis + 1 and has_wait:
            fixture_wait += 1
        else:
            timing_detail = {}
            if applied > basis + 1:
                late += 1
                received, dispatched = observation_received.get(source), dispatch_times.get(key)
                elapsed = (dispatched - received if received is not None
                           and dispatched is not None and dispatched >= received else None)
                jitter = elapsed is not None and elapsed <= 50_000_000
                first = not jitter and elapsed is not None and key == first_request
                client_tick_jitter += jitter
                cold_start += first
                timing_detail = {
                    "python_elapsed_ms": None if elapsed is None else elapsed / 1_000_000,
                    "python_timing_source": "dispatched_monotonic_ns",
                    "received_at_monotonic_ns": received,
                    "dispatched_monotonic_ns": dispatched,
                    "attribution": ("client_tick_jitter" if jitter else
                        "missing_python_timing_evidence" if elapsed is None else
                        "process_cold_start" if first else "python_deadline_exceeded"),
                }
            else:
                early += 1
            detail = {"episode_id": key[0], "request_sequence_id": key[1],
                "observation_sequence_id": source[1], "task_id": request["task_id"],
                "basis_movement_tick": basis, "expected_movement_tick": basis + 1,
                "applied_movement_tick": applied, "tick_delta": applied - basis,
                **timing_detail}
            if timing_detail.get("attribution") == "client_tick_jitter":
                client_tick_jitter_requests.append(detail)
            if timing_detail.get("attribution") == "process_cold_start":
                cold_start_requests.append(detail)
            if len(late_requests) < 20:
                late_requests.append(detail)
    if not request_count:
        invalid("no_business_requests")
    if missing_basis:
        invalid("missing_basis_movement_tick")
    disallowed_count = len(disallowed & requests.keys())
    dropped = sum(dropped_by_episode.values())
    return {
        "schema_version": "mc2p.combat-input-application-timing.v1",
        "status": "incomplete_evidence" if errors else "available",
        "passed": not any((errors, late - client_tick_jitter - cold_start, early, missing,
                           missing_basis, expired_count, dropped, disallowed_count)),
        "request_count": request_count, "on_time_count": on_time,
        "fixture_wait_count": fixture_wait, "late_count": late, "early_count": early,
        "client_tick_jitter_count": client_tick_jitter,
        "client_tick_jitter_requests": client_tick_jitter_requests,
        "process_cold_start_count": cold_start,
        "process_cold_start_requests": cold_start_requests,
        "expired_count": expired_count, "dropped_input_samples": dropped,
        "missing_sample_count": missing, "missing_basis_count": missing_basis,
        "disallowed_count": disallowed_count,
        "raw_expired_count": raw_expired, "raw_expired_sample_count": raw_expired_samples,
        "fixture_wait_expired_count": fixture_expired,
        "trial_window_count": len(windows),
        "outside_trial_request_count": outside_requests,
        "outside_trial_samples": len(outside_samples),
        "outside_trial_expired_samples": len(outside_expired),
        "late_requests": late_requests, "evidence_errors": errors,
    }


def summarize_input_application_timing(
    evidence: Path, *, fixture_waits: Iterable[dict] = (),
    trial_windows: Iterable[dict] | None = None,
) -> dict:
    """Read a sealed, hash-checked trace through the existing segmented reader."""
    return evaluate_input_application_timing(
        iter_segmented_jsonl(Path(evidence)), fixture_waits=fixture_waits,
        trial_windows=trial_windows,
    )
