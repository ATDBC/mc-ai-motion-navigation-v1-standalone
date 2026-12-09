"""Bounded background isolation for B10 command search."""
from __future__ import annotations

from dataclasses import dataclass
from collections import deque
from enum import StrEnum
import errno
import multiprocessing
from queue import Empty, Full
import sys
import threading
import time
from typing import Protocol, runtime_checkable
import weakref

from mc2p.contracts.common import (
    ContractViolation, require_finite, require_identifier, require_nonnegative_int,
)
from mc2p.motion_nav.async_work import AsyncWorkIdentity
from mc2p.motion_nav.motion_solver import (
    AirTransitionSolveRequest, SolveResult, SolveStatus,
    MotionCommandTick, VerifiedMotionResult, revalidate_air_transition,
    solve_air_transition,
)
from mc2p.motion_nav.online_motion import StateAnchor
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.prepared_motion import MotionCloseReport


class MotionJobOperation(StrEnum):
    SOLVE = "solve"
    REVALIDATE = "revalidate"


@dataclass(frozen=True, slots=True)
class GapMotionSolveJob:
    connection_id: str
    candidate_revision: int
    anchor: StateAnchor
    world: PhysicsWorldView
    request: AirTransitionSolveRequest
    work_identity: AsyncWorkIdentity | None = None
    operation: MotionJobOperation = MotionJobOperation.SOLVE
    proof: VerifiedMotionResult | None = None
    entry_prefix: tuple[MotionCommandTick, ...] = ()

    def __post_init__(self) -> None:
        require_identifier(self.connection_id, "motion connection id")
        require_nonnegative_int(self.candidate_revision, "candidate revision")
        if (type(self.anchor) is not StateAnchor
                or type(self.world) is not PhysicsWorldView
                or type(self.request) is not AirTransitionSolveRequest):
            raise ContractViolation("motion job requires typed solve inputs")
        if (self.work_identity is not None
                and type(self.work_identity) is not AsyncWorkIdentity):
            raise ContractViolation("motion job work identity must be typed")
        if type(self.operation) is not MotionJobOperation:
            raise ContractViolation("motion job operation must be typed")
        if (self.operation is MotionJobOperation.REVALIDATE) != (
                type(self.proof) is VerifiedMotionResult):
            raise ContractViolation("revalidation requires exactly one old proof")
        if (type(self.entry_prefix) is not tuple or len(self.entry_prefix) > 5
                or any(type(command) is not MotionCommandTick for command in self.entry_prefix)):
            raise ContractViolation("motion preparation prefix must be bounded")


@dataclass(frozen=True, slots=True)
class GapMotionSolveResult:
    connection_id: str
    candidate_revision: int
    solve_result: SolveResult
    elapsed_ns: int
    work_identity: AsyncWorkIdentity | None = None
    completed_monotonic_ns: int = 0

    def __post_init__(self) -> None:
        require_identifier(self.connection_id, "motion connection id")
        require_nonnegative_int(self.candidate_revision, "candidate revision")
        if type(self.solve_result) is not SolveResult:
            raise ContractViolation("motion worker result requires a solve result")
        if type(self.elapsed_ns) is not int or self.elapsed_ns < 0:
            raise ContractViolation("motion worker elapsed time must be nonnegative")
        if (self.work_identity is not None
                and type(self.work_identity) is not AsyncWorkIdentity):
            raise ContractViolation("motion result work identity must be typed")
        require_nonnegative_int(
            self.completed_monotonic_ns,
            "motion worker completion time",
        )


@runtime_checkable
class MotionWorkerPort(Protocol):
    """Non-blocking motion worker contract shared by process and inline tests."""

    def submit(self, job: GapMotionSolveJob) -> bool: ...
    def poll_available(self) -> tuple[GapMotionSolveResult, ...]: ...
    def close(self) -> None: ...
    def is_alive(self) -> bool: ...


def _execute_job(job: GapMotionSolveJob) -> GapMotionSolveResult:
    """Turn solver exceptions into a typed result without killing the worker."""
    if type(job) is not GapMotionSolveJob:
        raise ContractViolation("motion worker requires a typed job")
    started = time.perf_counter_ns()
    try:
        if job.operation is MotionJobOperation.REVALIDATE:
            solved = revalidate_air_transition(
                job.proof, job.anchor, job.world, job.request.execution_window,
                entry_prefix=job.entry_prefix,
            )
        elif job.entry_prefix:
            from mc2p.motion_nav.motion_solver import solve_prepared_air_transition
            solved = solve_prepared_air_transition(
                job.anchor, job.world, job.request, job.entry_prefix,
            )
        else:
            solved = solve_air_transition(job.anchor, job.world, job.request)
    except Exception as error:
        solved = SolveResult(
            SolveStatus.INTERNAL_ERROR,
            reasons=(type(error).__name__,),
        )
    completed = time.perf_counter_ns()
    return GapMotionSolveResult(
        job.connection_id, job.candidate_revision, solved,
        completed - started,
        job.work_identity,
        completed,
    )


def _worker(requests, results) -> None:
    while True:
        job = requests.get()
        if job is None:
            return
        result = _execute_job(job)
        # Backpressure stays in the worker.  The control thread only uses
        # non-blocking submit and poll operations.
        results.put(result)


class MotionSolverWorker:
    """One process and two fixed-capacity FIFO queues for motion solving."""

    def __init__(self, *, max_pending: int = 2) -> None:
        if type(max_pending) is not int or not 1 <= max_pending <= 64:
            raise ContractViolation("motion worker capacity must be within 1..64")
        self._closed = False
        self._slot_lock = threading.Lock()
        self._unfinished_count = 0
        self._expected_close_feeder_errors = deque(maxlen=64)
        self._unexpected_feeder_errors = deque(maxlen=64)
        self._request_feeder_error_original = None
        self._request_feeder_error_handler = None
        self._requests = self._results = self._process = None
        context = multiprocessing.get_context("spawn")
        try:
            self._requests = context.Queue(maxsize=min(max_pending, 2))
            original_error_handler = self._requests._on_queue_feeder_error
            owner_ref = weakref.ref(self)
            def feeder_error(error, value):
                owner = owner_ref()
                if owner is None:
                    original_error_handler(error, value)
                    return
                diagnostic = (type(error).__name__, getattr(error, "errno", None), getattr(error, "winerror", None))
                if (owner._closed and isinstance(error, OSError)
                        and (getattr(error, "errno", None) == errno.EPIPE
                             or getattr(error, "winerror", None) == 109)):
                    owner._expected_close_feeder_errors.append(diagnostic)
                    return  # Closing a dead worker's read end intentionally wakes this feeder.
                owner._unexpected_feeder_errors.append(diagnostic)
                original_error_handler(error, value)
            self._request_feeder_error_original = original_error_handler
            self._request_feeder_error_handler = feeder_error
            self._requests._on_queue_feeder_error = feeder_error
            self._results = context.Queue(maxsize=min(max_pending, 2))
            self._process = context.Process(
                target=_worker,
                args=(self._requests, self._results),
                name="mc2p-motion-solver",
                daemon=True,
            )
            self._process.start()
        except BaseException:
            # A partially started child still belongs to this constructor.
            self.close(timeout_seconds=5.)
            raise

    @property
    def pid(self) -> int | None:
        return self._process.pid

    def is_alive(self) -> bool:
        return bool(self._process is not None and self._process.is_alive())

    @property
    def exit_code(self) -> int | None:
        code = None if self._process is None else self._process.exitcode
        return code if type(code) is int else None

    @property
    def live_queue_feeders(self) -> int:
        return sum(thread is not None and thread.is_alive()
                   for channel in (self._requests, self._results) if channel is not None
                   for thread in (getattr(channel, "_thread", None),)
                   if isinstance(thread, threading.Thread))

    def submit(self, job: GapMotionSolveJob) -> bool:
        if self._closed:
            raise ContractViolation("motion solver worker is closed")
        if type(job) is not GapMotionSolveJob:
            raise ContractViolation("motion worker requires a typed job")
        if not self._slot_lock.acquire(False):
            return False
        try:
            if self._unfinished_count >= 2:
                return False
            try:
                self._requests.put_nowait(job)
            except Full:
                return False
            self._unfinished_count += 1
        finally:
            self._slot_lock.release()
        return True

    def poll_available(self) -> tuple[GapMotionSolveResult, ...]:
        if self._closed:
            return ()
        available: list[GapMotionSolveResult] = []
        while True:
            try:
                available.append(self._results.get_nowait())
            except Empty:
                with self._slot_lock:
                    self._unfinished_count -= len(available)
                return tuple(available)

    def close(self, *, timeout_seconds: float = 5.) -> MotionCloseReport:
        deadline = _close_deadline(timeout_seconds)
        first_close = not self._closed
        self._closed = True
        process = self._process
        if process is not None and process.pid is not None:
            if process.is_alive() and first_close:
                try:
                    self._requests.put(None, timeout=min(.25, _remaining(deadline)))
                except (Full, ValueError, OSError):
                    pass
                process.join(min(2., _remaining(deadline) / 2))
            if process.is_alive():
                process.terminate()
                process.join(_remaining(deadline))
            else:
                process.join(0)
        for channel in (self._requests, self._results):
            if channel is None:
                continue
            no_child = process is None or process.pid is None or not process.is_alive()
            feeder = getattr(channel, "_thread", None)
            has_feeder = isinstance(feeder, threading.Thread)
            posix_feeder_owns_ends = sys.platform != "win32" and no_child and has_feeder
            channel.cancel_join_thread()
            if first_close and posix_feeder_owns_ends:
                # A dead child cannot drain queued bytes. Close only the read
                # end before publishing Queue's sentinel so a blocked POSIX
                # feeder wakes with the expected EPIPE. The feeder remains
                # the sole owner of the writer while it is alive.
                reader = getattr(channel, "_reader", None)
                if reader is not None:
                    reader.close()
            channel.close()
            feeder_owns_ends = sys.platform == "win32" and no_child and has_feeder
            if no_child and not has_feeder:
                # No child can consume queued bytes now. Closing the parent
                # endpoints is safe because no feeder can race their handles.
                for name in ("_reader", "_writer"):
                    endpoint = getattr(channel, name, None)
                    if endpoint is not None:
                        endpoint.close()
            if has_feeder and feeder is not threading.current_thread():
                _join_queue_feeder(feeder, getattr(channel, "_writer", None), deadline)
            if posix_feeder_owns_ends and not feeder.is_alive():
                # Connection.close() is idempotent. The feeder normally
                # closed both ends in its finally block; this only completes
                # a partially initialized or exceptionally exited feeder.
                for name in ("_reader", "_writer"):
                    endpoint = getattr(channel, name, None)
                    if endpoint is not None:
                        endpoint.close()
            if feeder_owns_ends and feeder.is_alive():
                # The original deadline is exhausted. Retain actual liveness
                # in the report; pipe close is only best-effort cleanup now.
                for name in ("_reader", "_writer"):
                    endpoint = getattr(channel, name, None)
                    if endpoint is not None:
                        try:
                            endpoint.close()
                        except OSError:
                            pass
            self._restore_request_feeder_error_handler(channel, feeder)
        alive, feeders = int(self.is_alive()), self.live_queue_feeders
        return MotionCloseReport(worker_exit_code=self.exit_code, live_workers=alive,
            live_queue_feeders=feeders, timed_out=bool(alive or feeders),
            expected_close_feeder_errors=len(getattr(self, "_expected_close_feeder_errors", ())),
            unexpected_feeder_errors=len(getattr(self, "_unexpected_feeder_errors", ())))

    def _restore_request_feeder_error_handler(self, channel, feeder) -> None:
        if channel is not self._requests:
            return
        installed = getattr(self, "_request_feeder_error_handler", None)
        original = getattr(self, "_request_feeder_error_original", None)
        if installed is None or original is None:
            return
        if isinstance(feeder, threading.Thread) and feeder.is_alive():
            return
        if getattr(channel, "_on_queue_feeder_error", None) is installed:
            channel._on_queue_feeder_error = original
        self._request_feeder_error_handler = None

    def __enter__(self) -> MotionSolverWorker:
        return self

    def __exit__(self, *_args) -> None:
        self.close()


def _close_deadline(timeout_seconds: float) -> float:
    require_finite(timeout_seconds, "motion close timeout")
    if type(timeout_seconds) not in (int, float) or timeout_seconds < 0:
        raise ContractViolation("motion close timeout must be nonnegative")
    return time.monotonic() + min(timeout_seconds, 5.)


def _remaining(deadline: float) -> float:
    return max(0., deadline - time.monotonic())


def _join_queue_feeder(feeder: threading.Thread, writer, deadline: float) -> None:
    if sys.platform != "win32":
        feeder.join(_remaining(deadline))
        return
    # PipeConnection.close() can run between WriteFile and publication of
    # _send_ov. Its first cancellation then misses the new overlapped write.
    # Re-read that existing operation after each short bounded join; cancel
    # the operation, never the Python thread or its reported liveness.
    while feeder.is_alive():
        feeder.join(min(.01, _remaining(deadline)))
        if not feeder.is_alive():
            return
        pending = None if writer is None else getattr(writer, "_send_ov", None)
        if pending is not None:
            try:
                pending.cancel()
            except (OSError, ValueError):
                pass  # Keep the feeder live in the report if it cannot exit.
        if not _remaining(deadline):
            return


@dataclass(slots=True)
class _MotionAdmissionRecord:
    """One ordinary computation's submission and result lifetime."""
    identity: AsyncWorkIdentity
    submitted: bool = False
    finished: bool = False
    retired: bool = False


class MotionInboxRegistration(StrEnum):
    """An accepted registration or the specific resource/identity refusal."""

    REGISTERED = "registered"
    ALREADY_REGISTERED = "already_registered"
    CLOSED = "closed"
    RETIRED_IDENTITY = "retired_identity"
    RESULTS_FULL = "results_full"
    UNFINISHED_FULL = "unfinished_full"

    def __bool__(self) -> bool:
        return self in {self.REGISTERED, self.ALREADY_REGISTERED}


class MotionResultInbox:
    """One receiver sorts ordinary results into bounded computation records."""

    MAX_UNFINISHED = 2
    MAX_HISTORY = 64
    _consumer_lock = threading.Lock()
    _consumers = weakref.WeakKeyDictionary()

    def __init__(self, *, max_results: int = 64, worker: MotionWorkerPort | None = None) -> None:
        if type(max_results) is not int or not 1 <= max_results <= 512:
            raise ContractViolation("motion result inbox capacity is invalid")
        self._max_results = max_results
        self._lock = threading.Lock()
        self._cycle_condition = threading.Condition(self._lock)
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._receiver: threading.Thread | None = None
        self._worker: MotionWorkerPort | None = None
        self._closed = False
        self._close_worker_requested = False
        self._shutdown_deadline = 0.
        self._worker_close_report: MotionCloseReport | None = None
        self._worker_close_attempted = False
        self._cycle = 0
        self._requested_cycle = 0
        self._active: dict[AsyncWorkIdentity, _MotionAdmissionRecord] = {}
        self._results: dict[AsyncWorkIdentity, GapMotionSolveResult] = {}
        self._discarded = deque(maxlen=self.MAX_HISTORY)
        self._history: dict[AsyncWorkIdentity, _MotionAdmissionRecord] = {}
        self._last_drain_sequence: int | None = None
        # Read-only timing evidence stays bounded and never changes control decisions.
        self._receiver_diagnostics = deque(maxlen=4096)
        self._diagnostic_consumed = deque(maxlen=self.MAX_HISTORY)
        self._diagnostic_visible = deque(maxlen=self.MAX_HISTORY)
        self._diagnostic_taken = deque(maxlen=self.MAX_HISTORY)
        self._receiver_diagnostics_enabled = False
        self._diagnostic_cycle = 0
        self._diagnostic_movement_tick: int | None = None
        self.discarded_results = 0
        if worker is not None:
            try:
                self.attach_worker(worker)
            except BaseException:
                self.close(close_worker=False)
                raise

    @property
    def receiver_thread_id(self) -> int | None:
        return None if self._receiver is None else self._receiver.ident

    def publish_diagnostic_movement_tick(self, movement_tick: int) -> None:
        """Publish a read-only clock label for receiver evidence.

        The label is never read by admission or execution decisions.  Formal
        probes call this before a control decision so background publication
        can be related to Minecraft movement ticks without adding a barrier.
        """
        require_nonnegative_int(movement_tick, "receiver diagnostic movement tick")
        with self._lock:
            self._receiver_diagnostics_enabled = True
            self._diagnostic_movement_tick = movement_tick

    def _diagnostic_tick_locked(self) -> int | None:
        return self._diagnostic_movement_tick

    def _mark_diagnostic_consumed_locked(self, identity: AsyncWorkIdentity) -> bool:
        """Remember one first-consume row without retaining identities forever."""
        if identity in self._diagnostic_consumed:
            return False
        self._diagnostic_consumed.append(identity)
        return True

    def _record_control_read_locked(self, identity: AsyncWorkIdentity, *, tick: int | None,
                                    access_kind: str, consumed: bool = False) -> None:
        if not self._receiver_diagnostics_enabled:
            return
        visible = identity not in self._diagnostic_visible
        consume = consumed and self._mark_diagnostic_consumed_locked(identity)
        take = access_kind == "legacy_take" and identity not in self._diagnostic_taken
        if not (visible or consume or take):
            return
        row = dict(schema_version="mc2p.motion-receiver-diagnostic.v4",
                   identity=repr(identity.key), movement_tick=tick,
                   monotonic_ns=time.perf_counter_ns(), access_kind=access_kind,
                   removes_result=access_kind == "legacy_take")
        if visible:
            self._diagnostic_visible.append(identity)
            self._receiver_diagnostics.append(dict(row, event="first_control_visible"))
        if consume:
            # Record the first consumption separately from visibility.
            self._receiver_diagnostics.append(dict(row, event="first_control_consume"))
        if take:
            self._diagnostic_taken.append(identity)
            self._receiver_diagnostics.append(dict(row, event="result_take"))

    def attach_worker(self, worker: MotionWorkerPort) -> None:
        if not isinstance(worker, MotionWorkerPort):
            raise ContractViolation("motion inbox requires a worker")
        with self._lock:
            if self._closed:
                return
            if self._worker is worker:
                return
            if self._worker is not None:
                raise ContractViolation("one motion service cannot change its result source")
        with self._consumer_lock:
            existing = self._consumers.get(worker)
            owner = None if existing is None else existing()
            if owner is not None and owner is not self:
                raise ContractViolation("a shared motion worker has exactly one result receiver")
            self._consumers[worker] = weakref.ref(self)
        with self._lock:
            self._worker = worker
        self._start_receiver()

    def _start_receiver(self) -> None:
        with self._lock:
            if self._receiver is not None or self._closed:
                return
            self._receiver = threading.Thread(target=self._receive, name="mc2p-motion-receiver", daemon=True)
            self._receiver.start()
        self._wake.set()


    def _unfinished_locked(self) -> int:
        # Retired computations still in the worker retain their service slot.
        return sum(not record.finished for record in self._active.values())


    def register(self, identity: AsyncWorkIdentity) -> MotionInboxRegistration:
        if type(identity) is not AsyncWorkIdentity:
            raise ContractViolation("motion inbox registration requires typed identity")
        with self._lock:
            old = self._active.get(identity)
            if old is not None:
                return (MotionInboxRegistration.RETIRED_IDENTITY if old.retired
                        else MotionInboxRegistration.ALREADY_REGISTERED)
            if self._closed:
                return MotionInboxRegistration.CLOSED
            if identity in self._history:
                return MotionInboxRegistration.RETIRED_IDENTITY
            if len(self._active) >= self._max_results:
                return MotionInboxRegistration.RESULTS_FULL
            if self._unfinished_locked() >= self.MAX_UNFINISHED:
                return MotionInboxRegistration.UNFINISHED_FULL
            self._active[identity] = _MotionAdmissionRecord(identity)
        self._wake.set()
        return MotionInboxRegistration.REGISTERED

    def mark_submitted(self, identity: AsyncWorkIdentity, *,
                       job_anchor_movement_tick: int | None = None) -> None:
        """Record the legacy owner's existing nonblocking submission fact."""
        if type(identity) is not AsyncWorkIdentity:
            raise ContractViolation("motion submission requires the existing typed computation identity")
        submitted = False
        with self._lock:
            record = self._active.get(identity)
            if record is not None and not record.finished:
                record.submitted = True
                submitted = True
                self._record_worker_submit_locked(identity, job_anchor_movement_tick)
        if submitted:
            self._wake.set()

    def _record_worker_submit_locked(self, identity, job_anchor_movement_tick=None) -> None:
        if self._receiver_diagnostics_enabled:
            tick = self._diagnostic_tick_locked()
            self._receiver_diagnostics.append(dict(
                schema_version="mc2p.motion-receiver-diagnostic.v4", event="worker_submit",
                identity=repr(identity.key), movement_tick=tick, worker_submit_tick=tick,
                job_anchor_movement_tick=job_anchor_movement_tick,
                monotonic_ns=time.perf_counter_ns()))


    @property
    def active_identities(self) -> tuple[AsyncWorkIdentity, ...]:
        with self._lock:
            return tuple(sorted((identity for identity, record in self._active.items() if not record.retired),
                                key=lambda identity: identity.key))


    def job_active(self, identity: AsyncWorkIdentity) -> bool:
        if type(identity) is not AsyncWorkIdentity:
            raise ContractViolation("motion job query requires a complete computation identity")
        with self._lock:
            record = self._active.get(identity)
            return record is not None and not record.retired


    def drain_once(self, worker: MotionWorkerPort, observation_sequence: int) -> tuple[GapMotionSolveResult, ...]:
        """Compatibility read of already sorted legacy results; never polls."""
        require_nonnegative_int(observation_sequence, "motion inbox sequence")
        self.attach_worker(worker)
        self._wake.set()
        with self._lock:
            if self._last_drain_sequence == observation_sequence:
                return ()
            self._last_drain_sequence = observation_sequence
            result = tuple(self._discarded)
            self._discarded.clear()
            return result

    def take(self, identity: AsyncWorkIdentity) -> tuple[GapMotionSolveResult, ...]:
        if type(identity) is not AsyncWorkIdentity:
            raise ContractViolation("motion inbox take requires typed identity")
        with self._lock:
            result = self._results.pop(identity, None)
            if result is not None:
                self._record_control_read_locked(identity, tick=self._diagnostic_tick_locked(),
                    access_kind="legacy_take", consumed=True)
        return () if result is None else (result,)

    def drain_receiver_diagnostics(self) -> tuple[dict, ...]:
        """Return bounded read-only timing rows without changing control state."""
        with self._lock:
            rows = tuple(self._receiver_diagnostics)
            self._receiver_diagnostics.clear()
            return rows

    def record_solve_admission(self, identity: AsyncWorkIdentity, *,
                               movement_tick: int | None, disposition: str,
                               reason: str, request=None,
                               entry_prefix_length: int | None = None) -> None:
        """Append coordinator evidence only; never participate in admission."""
        observed_ns = time.perf_counter_ns()
        with self._lock:
            if not self._receiver_diagnostics_enabled:
                return
            window = None if request is None else request.execution_window
            self._receiver_diagnostics.append(dict(
                schema_version="mc2p.motion-solve-timing.v1", event="coordinator_processed_result",
                identity=repr(identity.key), monotonic_ns=observed_ns,
                movement_tick=movement_tick, disposition=disposition, reason=reason,
                earliest_start_tick=None if window is None else window.earliest_start_tick,
                latest_start_tick=None if window is None else window.latest_start_tick,
                entry_prefix_length=entry_prefix_length))

    def record_solve_request_context(self, job: GapMotionSolveJob) -> None:
        """Retain small request facts before its owner releases the job, including expiry."""
        with self._lock:
            if not self._receiver_diagnostics_enabled:
                return
            window = job.request.execution_window
            self._receiver_diagnostics.append(dict(
                schema_version="mc2p.motion-solve-timing.v1", event="solve_request_context",
                identity=repr(job.work_identity.key),
                earliest_start_tick=window.earliest_start_tick,
                latest_start_tick=window.latest_start_tick,
                entry_prefix_length=len(job.entry_prefix)))

    def peek(self, identity: AsyncWorkIdentity) -> GapMotionSolveResult | None:
        if type(identity) is not AsyncWorkIdentity:
            raise ContractViolation("motion inbox peek requires typed identity")
        with self._lock:
            result = self._results.get(identity)
            if result is not None:
                self._record_control_read_locked(identity, tick=self._diagnostic_tick_locked(),
                    access_kind="legacy_peek")
            return result

    def _remember_locked(self, record: _MotionAdmissionRecord) -> None:
        history = _MotionAdmissionRecord(record.identity, finished=True, retired=record.retired)
        self._history[record.identity] = history
        while len(self._history) > self.MAX_HISTORY:
            del self._history[next(iter(self._history))]

    def _finish_locked(self, record: _MotionAdmissionRecord) -> None:
        record.finished = True
        self._remember_locked(record)
        if record.retired:
            self._remove_active_locked(record)

    def _remove_active_locked(self, record: _MotionAdmissionRecord) -> None:
        self._active.pop(record.identity, None)

    def retire(self, identity: AsyncWorkIdentity) -> None:
        if type(identity) is not AsyncWorkIdentity:
            raise ContractViolation("motion inbox retirement requires typed identity")
        with self._lock:
            record = self._active.get(identity)
            queued = self._results.pop(identity, None)
            self.discarded_results += queued is not None
            if record is None:
                return
            record.retired = True
            self._remember_locked(record)
            # Submitted work retains its service slot until its result arrives.
            if record.finished or not record.submitted:
                self._finish_locked(record)
        self._wake.set()

    def wake_receiver(self) -> None:
        self._wake.set()

    def wait_for_receiver(self, *, timeout: float = 5.) -> bool:
        """Explicit test/tool barrier. Production control methods never call it."""
        with self._cycle_condition:
            if self._receiver is None:
                return False
            self._requested_cycle += 1
            requested = self._requested_cycle
            self._wake.set()
            return self._cycle_condition.wait_for(lambda: self._cycle >= requested or self._stop.is_set(), timeout)


    def _process_legacy(self, result: GapMotionSolveResult) -> None:
        with self._lock:
            record = self._active.get(result.work_identity)
            if (record is None or record.retired or record.finished
                    or result.work_identity in self._results):
                self.discarded_results += 1
                self._discarded.append(result)
                if record is not None and record.retired:
                    self._finish_locked(record)
                return
            self._results[result.work_identity] = result
            if self._receiver_diagnostics_enabled:
                self._receiver_diagnostics.append({
                    "schema_version": "mc2p.motion-receiver-diagnostic.v2",
                    "event": "registry_publish",
                    "identity": repr(result.work_identity.key),
                    "movement_tick": self._diagnostic_tick_locked(),
                    "monotonic_ns": time.perf_counter_ns(),
                })
            self._finish_locked(record)


    def _receive(self) -> None:
        try:
            while not self._stop.is_set():
                self._wake.wait(.01)
                self._wake.clear()
                result_count = 0
                with self._lock:
                    diagnostics_enabled = self._receiver_diagnostics_enabled
                    cycle_started_ns = (
                        time.perf_counter_ns() if diagnostics_enabled else None
                    )
                    requested = self._requested_cycle
                    worker = self._worker
                if worker is not None and not self._closed:
                    try:
                        results = worker.poll_available()
                        received_ns = time.perf_counter_ns() if diagnostics_enabled else None
                    except Exception:
                        results = ()
                    result_count = len(results)
                    for result in results:
                        identity = getattr(result, "work_identity", None)
                        if diagnostics_enabled and type(identity) is AsyncWorkIdentity:
                            with self._lock:
                                self._receiver_diagnostics.append({
                                    "schema_version": "mc2p.motion-receiver-diagnostic.v3",
                                    "event": "receiver_observed_result",
                                    "identity": repr(identity.key),
                                    "movement_tick": self._diagnostic_tick_locked(),
                                    "monotonic_ns": received_ns,
                                    "worker_elapsed_ns": getattr(
                                        result, "elapsed_ns", None,
                                    ),
                                    "worker_completed_monotonic_ns": getattr(
                                        result, "completed_monotonic_ns", None,
                                    ),
                                    "worker_started_monotonic_ns": (
                                        result.completed_monotonic_ns - result.elapsed_ns
                                        if type(result) is GapMotionSolveResult
                                        and result.completed_monotonic_ns > 0 else None),
                                    "solve_status": (result.solve_result.status.value
                                        if type(result) is GapMotionSolveResult else None),
                                    "candidates_evaluated": (result.solve_result.candidates_evaluated
                                        if type(result) is GapMotionSolveResult else None),
                                })
                        if type(result) is GapMotionSolveResult:
                            self._process_legacy(result)
                        else:
                            with self._lock:
                                self.discarded_results += 1
                with self._cycle_condition:
                    if diagnostics_enabled:
                        cycle_finished_ns = time.perf_counter_ns()
                        self._diagnostic_cycle += 1
                        self._receiver_diagnostics.append({
                            "schema_version": "mc2p.motion-receiver-diagnostic.v2",
                            "event": "receiver_cycle",
                            "cycle": self._diagnostic_cycle,
                            "movement_tick": self._diagnostic_tick_locked(),
                            "started_monotonic_ns": cycle_started_ns,
                            "finished_monotonic_ns": cycle_finished_ns,
                            "duration_ns": cycle_finished_ns - cycle_started_ns,
                            "result_count": result_count,
                        })
                    self._cycle = max(self._cycle, requested)
                    self._cycle_condition.notify_all()
        finally:
            # close() may have exhausted its bounded join. This thread still
            # owns all polling rights until its actual exit cleanup completes.
            try:
                with self._lock:
                    if self._closed:
                        for record in tuple(self._active.values()):
                            self._finish_locked(record)
                self._close_worker_until(self._shutdown_deadline)
            finally:
                with self._cycle_condition:
                    self._cycle_condition.notify_all()
                self._return_consumer_claim()

    def _return_consumer_claim(self) -> None:
        if self._worker is None:
            return
        with self._consumer_lock:
            claim = self._consumers.get(self._worker)
            if claim is not None and claim() is self:
                self._consumers.pop(self._worker, None)


    def _close_worker_until(self, deadline: float) -> None:
        if not self._closed or not self._close_worker_requested or self._worker is None:
            return
        if type(self._worker) is MotionSolverWorker:
            self._worker_close_report = self._worker.close(timeout_seconds=_remaining(deadline))
        elif not self._worker_close_attempted and threading.current_thread() is self._receiver:
            # Non-process ports close on this existing receiver, so a faulty
            # port cannot create an unbounded wait in the calling thread.
            self._worker_close_attempted = True
            try:
                self._worker.close()
            except Exception:
                pass  # Actual liveness in the report records the incomplete close.

    def _close_report(self) -> MotionCloseReport:
        worker, receiver = self._worker, self._receiver
        alive = int(worker is not None and worker.is_alive())
        code = None if worker is None else getattr(worker, "exit_code", None)
        code = code if type(code) is int else None
        feeders = 0 if type(worker) is not MotionSolverWorker else worker.live_queue_feeders
        expected_errors = 0 if type(worker) is not MotionSolverWorker else len(worker._expected_close_feeder_errors)
        unexpected_errors = 0 if type(worker) is not MotionSolverWorker else len(worker._unexpected_feeder_errors)
        with self._lock:
            live_receiver = int(receiver is not None and receiver.is_alive())
            return MotionCloseReport(worker_exit_code=code, live_workers=alive, live_receivers=live_receiver,
                live_queue_feeders=feeders, unfinished_computations=self._unfinished_locked(),
                expected_close_feeder_errors=expected_errors, unexpected_feeder_errors=unexpected_errors,
                timed_out=bool(live_receiver or feeders or (alive and self._close_worker_requested)))

    def close(self, *, timeout_seconds: float = 5., close_worker: bool = True) -> MotionCloseReport:
        deadline = _close_deadline(timeout_seconds)
        if type(close_worker) is not bool:
            raise ContractViolation("motion worker close ownership must be a boolean")
        with self._lock:
            self._closed = True
            self._close_worker_requested |= close_worker
            self._shutdown_deadline = deadline
            identities = tuple(self._active)
        for identity in identities:
            self.retire(identity)
        self._stop.set()
        self._wake.set()
        receiver = self._receiver
        if receiver is not None and receiver.ident is not None and receiver is not threading.current_thread():
            receiver.join(_remaining(deadline))
        with self._lock:
            if receiver is None or not receiver.is_alive():
                for record in tuple(self._active.values()):
                    self._finish_locked(record)
        if receiver is None or not receiver.is_alive():
            self._close_worker_until(deadline)
        if self._worker is not None and (receiver is None or not receiver.is_alive()):
            self._return_consumer_claim()
        return self._close_report()
