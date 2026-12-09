"""One bounded background process for B04 global route search."""
from __future__ import annotations

from mc2p.motion_nav.actions.profiles import ActionProfiles

from dataclasses import dataclass, replace
from enum import StrEnum
from queue import Empty, Full
import math
import multiprocessing
import time
from typing import Protocol, runtime_checkable

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.known_map_planner import (
    KnownMapSnapshot, SurfacePlanningRequest, SurfacePlanningStatus,
    SurfaceRouteCandidate, SurfaceWalkEdge, _surface_edge_cost_ticks,
    plan_known_surface_snapshot,
)
from mc2p.motion_nav.ground_motion import GroundMotionProfile
from mc2p.motion_nav.ground_modes import GroundModeProfile
from mc2p.motion_nav.route_costs import RouteCostTimings, candidate_costs_match, recipe_costs_match
from mc2p.motion_nav.standing_regions import StandingRegions


@dataclass(frozen=True, slots=True)
class _PlanningJob:
    snapshot: KnownMapSnapshot | None
    profile: GroundMotionProfile | None
    ground_mode_profile: GroundModeProfile | None
    action_profiles: ActionProfiles
    request: SurfacePlanningRequest
    submitted_ns: int = 0

    def __post_init__(self) -> None:
        if self.snapshot is not None and type(self.profile) is not GroundMotionProfile:
            raise ContractViolation("snapshot planning requires a motion profile")
        if type(self.action_profiles) is not ActionProfiles:
            raise ContractViolation("planning job requires immutable capability profiles")
        if self.snapshot is not None and type(self.request) is not SurfacePlanningRequest:
            raise ContractViolation("surface snapshot requires a surface request")



def _replace(queue, value) -> bool:
    try:
        queue.put_nowait(value);return True
    except Full:
        try:queue.get_nowait()
        except Empty:return False
        try:
            queue.put_nowait(value);return True
        except Full:return False


def _publish(queue, value) -> None:
    """Wait only in the worker process; never overwrite an accepted result."""
    while True:
        try:
            queue.put(value, timeout=.01)
            return
        except Full:
            continue


class PlanningSubmissionStatus(StrEnum):
    ACCEPTED = "accepted"
    BUSY = "busy"

    def __bool__(self) -> bool:
        return self is PlanningSubmissionStatus.ACCEPTED


def _failure_candidate(job: _PlanningJob, reason: str, *, costs=None,
                       build_status=None, timings=None, status=SurfacePlanningStatus.INTERNAL_ERROR):
    request = job.request
    costs = request.route_costs if costs is None else costs
    geometry_revision = job.snapshot.world.geometry_revision
    return SurfaceRouteCandidate(
        request.sequence, request.request_id, request.goal_id,
        request.goal_revision, request.world_session, geometry_revision,
        request.start, request.goal, status,
        (), (), None, (), 0, goal_state=request.goal_state,
        initial_resources=request.initial_resources,
        minimum_resources=request.minimum_resources,
        reasons=(reason,),
        work_identity=request.work_identity,
        cost_snapshot_id=(None if costs is None else costs.snapshot_id),
        cost_snapshot_version=(None if costs is None else costs.version),
        route_costs=costs,
        cost_recipe_identity=(None if request.cost_recipe is None else request.cost_recipe.identity),
        cost_build_status=(build_status or ("worker_died" if reason == "planner_worker_died"
            else "build_failed")) if request.cost_recipe is not None else "not_requested",
        cost_timings=timings,
    )


def _estimate_approach(candidate, costs):
    if not candidate.segments or not all(type(edge) is SurfaceWalkEdge for edge in candidate.segments):
        return None
    ticks = tuple(_surface_edge_cost_ticks(edge) for edge in candidate.segments)
    loss = sum(costs.exposure_loss(a.position, b.position, duration)
               for a, b, duration in zip(candidate.path, candidate.path[1:], ticks))
    return sum(ticks), loss


def _execute_job(job: _PlanningJob, geometry_cache=None):
    request = job.request
    if request.cost_recipe is not None:
        started = time.monotonic_ns()
        origin = request.preparation_started_ns or job.submitted_ns or started
        deadline = origin + int(request.maximum_planning_seconds * 1e9)
        costs = None
        built = started
        def timings():
            return RouteCostTimings(origin, job.submitted_ns or started, started, built,
                                    time.monotonic_ns())
        try:
            if started >= deadline:
                return _failure_candidate(job, "planning_timeout", build_status="deadline_exceeded",
                    timings=timings(), status=SurfacePlanningStatus.TIMEOUT)
            recipe = request.cost_recipe
            cached_build = getattr(recipe, "build_cached", None)
            prepared = (recipe.build(job.snapshot.world) if cached_build is None else
                     cached_build(job.snapshot.world, {} if geometry_cache is None else geometry_cache))
            built = time.monotonic_ns()
            if not recipe_costs_match(prepared, recipe, world_session=request.world_session,
                                      geometry_version=job.snapshot.world.geometry_revision):
                raise ContractViolation("recipe returned a different cost basis")
            costs = prepared
            if built >= deadline:
                return _failure_candidate(job, "planning_timeout", costs=costs, build_status="complete",
                    timings=timings(), status=SurfacePlanningStatus.TIMEOUT)
            if request.build_costs_only:
                return replace(_failure_candidate(job, "costs_built", costs=costs,
                    build_status="complete", timings=timings(), status=SurfacePlanningStatus.COSTS_READY), reasons=())
            search_request = replace(request, cost_recipe=None, build_costs_only=False,
                route_costs=costs, maximum_planning_seconds=(deadline-built)/1e9)
            options = {}
            if costs.exposure_rate:
                from mc2p.motion_nav.actions.walk import WALK_SPEC
                options = {"enabled_action_specs": (WALK_SPEC,)}
            candidate = plan_known_surface_snapshot(job.snapshot, job.profile, job.action_profiles,
                search_request, ground_mode_profile=job.ground_mode_profile, **options)
            if costs.exposure_rate and candidate.path:
                from mc2p.motion_nav.route_straightening import straighten_candidate
                direct_request = replace(search_request, costs_enabled=False, route_costs=None,
                    maximum_planning_seconds=max(1e-6, (deadline-time.monotonic_ns())/1e9))
                direct = plan_known_surface_snapshot(job.snapshot, job.profile, job.action_profiles,
                    direct_request, ground_mode_profile=job.ground_mode_profile, **options)
                direct = straighten_candidate(direct, direct_request, job.snapshot.world)
                candidate = replace(candidate, exposed_approach=_estimate_approach(candidate, costs),
                                    direct_approach=_estimate_approach(direct, costs))
            completed = timings()
            if completed.search_finished_ns >= deadline:
                return _failure_candidate(job, "planning_timeout", costs=costs, build_status="complete",
                    timings=completed, status=SurfacePlanningStatus.TIMEOUT)
            return replace(candidate, route_costs=costs, cost_recipe_identity=recipe.identity,
                           cost_build_status="complete", cost_timings=completed)
        except Exception as error:
            if costs is None:
                built = time.monotonic_ns()
            return _failure_candidate(job, type(error).__name__, costs=costs,
                build_status="complete" if costs is not None else "build_failed", timings=timings())
    if request.costs_enabled and request.route_costs is None:
        return _failure_candidate(job, "route_costs_not_ready", status=SurfacePlanningStatus.UNSUPPORTED)
    try:
        from mc2p.motion_nav.route_straightening import straighten_candidate
        deadline = None
        search_request = request
        if job.submitted_ns > 0:
            deadline = job.submitted_ns + int(request.maximum_planning_seconds * 1e9)
            remaining = deadline - time.monotonic_ns()
            if remaining <= 0:
                return _failure_candidate(job, "planning_timeout", status=SurfacePlanningStatus.TIMEOUT)
            search_request = replace(request, maximum_planning_seconds=remaining / 1e9)
        world = job.snapshot.world
        standing_query = StandingRegions().bind_real(world, job.snapshot.bounds)
        candidate = plan_known_surface_snapshot(job.snapshot, job.profile, job.action_profiles,
            search_request, ground_mode_profile=job.ground_mode_profile,
            standing_query=standing_query,
            shape_candidate=lambda candidate: straighten_candidate(
                candidate, search_request, world, standing_query=standing_query))
        if deadline is not None and time.monotonic_ns() >= deadline:
            return _failure_candidate(job, "planning_timeout", status=SurfacePlanningStatus.TIMEOUT)
        return candidate
    except Exception as error:
        return _failure_candidate(job, type(error).__name__)


def _worker(requests, results, delay_seconds: float) -> None:
    geometry_cache = {}
    while True:
        job=requests.get()
        if job is None:return
        if delay_seconds:time.sleep(delay_seconds)
        candidate = _execute_job(job, geometry_cache)
        _publish(results,candidate)


@runtime_checkable
class PlannerWorkerPort(Protocol):
    """Formal surface-planning interface used by process and inline workers."""

    def submit_surface_snapshot(
        self, snapshot: KnownMapSnapshot, ground_profile: GroundMotionProfile,
        action_profiles: ActionProfiles, request: SurfacePlanningRequest, *,
        ground_mode_profile: GroundModeProfile | None = None,
    ) -> PlanningSubmissionStatus: ...
    def poll_available(self) -> tuple[SurfaceRouteCandidate, ...]: ...
    def poll_latest(self) -> SurfaceRouteCandidate | None: ...
    def close(self) -> None: ...
    def is_alive(self) -> bool: ...


class PlannerWorker:
    """Own a real process; control-side methods never wait for planning."""

    def __init__(self, *, debug_delay_seconds: float = 0.0) -> None:
        if (type(debug_delay_seconds) not in (int,float)
                or not math.isfinite(float(debug_delay_seconds))
                or not 0<=debug_delay_seconds<=2):
            raise ContractViolation("planner debug delay must be within 0..2 seconds")
        self._context=multiprocessing.get_context("spawn")
        self._requests=self._context.Queue(maxsize=2)
        self._results=self._context.Queue(maxsize=2)
        self._process=self._context.Process(
            target=_worker,args=(self._requests,self._results,float(debug_delay_seconds)),
            name="mc2p-route-planner",daemon=True,
        )
        self._process.start();self._closed=False
        self._submitted: list[_PlanningJob] = []
        self._diagnostic_deliveries = []

    @property
    def pid(self) -> int | None:
        return self._process.pid

    def is_alive(self) -> bool:
        return self._process.is_alive()


    def submit_surface_snapshot(
        self,
        snapshot: KnownMapSnapshot,
        ground_profile: GroundMotionProfile,
        action_profiles: ActionProfiles,
        request: SurfacePlanningRequest,
        *,
        ground_mode_profile: GroundModeProfile | None = None,
    ) -> PlanningSubmissionStatus:
        if self._closed:
            raise ContractViolation("planner worker is closed")
        if (type(snapshot) is not KnownMapSnapshot
                or type(ground_profile) is not GroundMotionProfile
                or type(action_profiles) is not ActionProfiles
                or type(request) is not SurfacePlanningRequest):
            raise ContractViolation(
                "surface snapshot submission requires snapshot, profiles and request"
            )
        if (ground_mode_profile is not None
                and type(ground_mode_profile) is not GroundModeProfile):
            raise ContractViolation(
                "surface snapshot submission requires a typed ground mode profile"
            )
        return self._enqueue(_PlanningJob(
            snapshot, ground_profile, ground_mode_profile,
            action_profiles, request,
        ))

    def _enqueue(self, job: _PlanningJob) -> PlanningSubmissionStatus:
        if len(self._submitted) >= 2:
            return PlanningSubmissionStatus.BUSY
        job = replace(job, submitted_ns=time.monotonic_ns())
        try:
            self._requests.put_nowait(job)
        except Full:
            return PlanningSubmissionStatus.BUSY
        self._submitted.append(job)
        return PlanningSubmissionStatus.ACCEPTED

    @property
    def outstanding_identities(self):
        return tuple(job.request.work_identity for job in self._submitted)

    def poll_latest(self) -> SurfaceRouteCandidate | None:
        """Compatibility read for diagnostics; formal owners use poll_available."""
        if not self._diagnostic_deliveries:
            self._diagnostic_deliveries.extend(self.poll_available())
        if not self._diagnostic_deliveries:
            return None
        return self._diagnostic_deliveries.pop(0)

    def poll_available(self) -> tuple[SurfaceRouteCandidate, ...]:
        delivered = []
        for _ in range(2):
            try:candidate=self._results.get_nowait()
            except Empty:
                break
            delivered.append(candidate)
            matched = next((job for job in self._submitted
                if self._matches_submission(candidate, job)), None)
            if matched is not None:
                self._submitted.remove(matched)
        if not self._closed and not self._process.is_alive():
            for job in tuple(self._submitted)[:2 - len(delivered)]:
                delivered.append(_failure_candidate(job, "planner_worker_died"))
                self._submitted.remove(job)
        return tuple(delivered)

    @staticmethod
    def _matches_submission(candidate, job: _PlanningJob) -> bool:
        request = job.request
        if not candidate_costs_match(candidate, request):
            return False
        if request.work_identity is not None:
            return candidate.work_identity == request.work_identity
        # Diagnostic jobs have no computation scope. Match their explicit
        # producer fields; never manufacture a generation for them.
        return (candidate.work_identity is None
                and (candidate.world_session, candidate.request_id,
                     candidate.request_sequence, candidate.goal_id, candidate.goal_revision)
                == (request.world_session, request.request_id,
                    request.sequence, request.goal_id, request.goal_revision))

    def terminate(self) -> None:
        if self._process.is_alive():self._process.terminate()

    def join(self, timeout: float | None = None) -> None:
        self._process.join(timeout)

    def close(self) -> None:
        if self._closed:return
        self._closed=True
        self._submitted.clear()
        self._diagnostic_deliveries.clear()
        if self._process.is_alive():
            _replace(self._requests,None)
            self._process.join(2)
        if self._process.is_alive():
            self._process.terminate();self._process.join(2)
        for queue in (self._requests,self._results):
            queue.close();queue.cancel_join_thread()

    def __enter__(self):return self

    def __exit__(self,*_):self.close()
