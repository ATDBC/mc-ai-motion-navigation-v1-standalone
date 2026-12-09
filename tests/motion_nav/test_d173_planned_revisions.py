"""D173 T380 tests: coalesce revisions to one in-flight request for background-planned goals."""
from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from uuid import UUID

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav import planner_worker
from mc2p.motion_nav.goal_motion import GoalMotion
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
from mc2p.motion_nav.navigation_session import (
    ActionRouteState,
    NavigationSession,
    NavigationSessionProfiles,
    NavigationSessionState,
)
from mc2p.motion_nav.world_model import Aabb
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1, RuntimeStateV1
from mc2p.skills.gaze_arbiter import GazeArbiter
from mc2p.skills.navigation_session_driver import (
    RuntimeNavigationDriver,
    RuntimeNavigationDriverState,
)
from mc2p.skills.reach import Destination, Reach, ReachStatus, ReachUpdate
from tests.sim.backend import CalculatorBackend, ISOLATED_OAK_FENCE, Scene
from tests.sim.runner import (
    CONFIG,
    InlineMotionWorker,
    InlinePlannerWorker,
    deterministic_planning_clock,
    seed_memory,
)
from tests.test_player_runtime import _RecordingTrace


def _goal_box(x: float, y: float, z: float, half: float = 0.5) -> GoalState:
    return GoalState(
        Aabb(x - half, y - 0.1, z - half, x + half, y + 0.1, z + half),
        GoalSupport.SOLID,
        frozenset({MovementMode.WALK}),
        frozenset({"standing"}),
        0.6,
    )


def _step_down_scene() -> Scene:
    solids: dict[tuple[int, int, int], str] = {}
    for x in range(-2, 5):
        for z in range(-1, 3):
            solids[(x, 63, z)] = "minecraft:stone"
            solids[(x, 62, z)] = "minecraft:stone"
        for z in range(3, 11):
            solids[(x, 62, z)] = "minecraft:stone"
    return Scene(solids, ((-3, 6), (61, 68), (-2, 12)))


def _flat_scene() -> Scene:
    solids = {(x, 63, z): "minecraft:stone" for x in range(-3, 6) for z in range(-2, 14)}
    return Scene(solids, ((-4, 7), (62, 68), (-3, 15)))


class _GatedPlannerWorker(InlinePlannerWorker):
    """Inline planner whose queued jobs only release when ``release_one`` is called."""

    def __init__(self) -> None:
        super().__init__()
        self.held_jobs: list[object] = []
        self.submitted_revisions: list[int] = []
        self._released: list[object] = []

    def submit_surface_snapshot(
        self, snapshot, ground_profile, action_profiles, request,
        *, ground_mode_profile=None,
    ):
        job = planner_worker._PlanningJob(
            snapshot, ground_profile, ground_mode_profile, action_profiles, request,
        )
        self.held_jobs.append(job)
        self.submitted_revisions.append(request.goal_revision)
        return True

    def release_all(self) -> int:
        count = len(self.held_jobs)
        self._released.extend(self.held_jobs)
        self.held_jobs.clear()
        return count

    def poll_latest(self):
        if not self._released:
            return None
        job = self._released.pop(0)
        with deterministic_planning_clock():
            return planner_worker._execute_job(job)


class _StubNavigation(RuntimeNavigationDriver):
    """Minimal RuntimeNavigationDriver stub for deterministic Reach unit tests."""

    def __init__(self) -> None:
        self.uses_background = True
        self.in_flight = False
        self.holding_landing = False
        self.submitted_surface = "available"
        self.replace_calls: list[tuple[int, GoalState, GoalMotion | None]] = []
        self.start_calls: list[tuple[int, GoalState]] = []
        self._goal = None
        self.source = None
        self._state = RuntimeNavigationDriverState.READY
        self._prepared_deadline_ns = None
        self._prepared_proposal = None
        self._local_not_dispatched = None
        self._observation_request = None
        self.runtime = SimpleNamespace(
            state=RuntimeStateV1.READY,
            observation=SimpleNamespace(
                episode_id="ep",
                sequence_id=1,
                self_state=SimpleNamespace(
                    value=SimpleNamespace(movement_tick_id=1, is_on_ground=True, eye_height_blocks=None),
                ),
            ),
            cancel_source=lambda _sid: None,
        )
        self.session = SimpleNamespace(
            report=SimpleNamespace(
                session_id="t380-stub",
                terminal=False,
                state=NavigationSessionState.EXECUTING,
                reason="tracking_fixed_route",
                observed_goal_status=None,
                planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND,
                missing_cells=(),
            ),
            goal_surface_status=lambda _goal: self.submitted_surface,
            current_action_requires_route_look=lambda: False,
            flat_knockback_active=False,
            current_goal_uses_background_planning=lambda: self.uses_background,
            background_replacement_in_flight=lambda: self.in_flight,
            holds_landing_responsibility=lambda: self.holding_landing,
        )

    def start(self, goal_id, revision, goal, now_ns, **kwargs):
        self._goal = goal
        self.source = SimpleNamespace(source_id="src-1")
        self._state = RuntimeNavigationDriverState.RUNNING
        self.start_calls.append((revision, goal))

    def replace_goal(self, goal_id, revision, goal, now_ns, **kwargs):
        self._goal = goal
        self.replace_calls.append((revision, goal, kwargs.get("motion")))
        return True

    def goal_motion_route_status(self):
        return (1, None, self.in_flight)

    def update_goal_motion(self, motion):
        return None

    def prepare_proposals(self, owner_deadline_ns, *, conditioned_look=None, conditioned_look_priority="required"):
        self._prepared_deadline_ns = owner_deadline_ns
        self._prepared_proposal = SimpleNamespace(caller_look_accepted=True)
        return ()

    def release(self, reason: str) -> bool:
        self.source = None
        self._state = RuntimeNavigationDriverState.STOPPED
        return True


def _make_real_reach(scene: Scene, *, start=(0.5, 64.0, 0.5), planner=None):
    clock = [100_000_000]
    backend = CalculatorBackend(clock, scene, start, 0.0)
    trace = _RecordingTrace()
    with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=380)):
        runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
        assert runtime.reset(
            ResetRequestV0("reset-t380", backend.episode, "test", 1, 10_000_000_000)
        ).succeeded
    seed_memory(runtime, scene)
    profiles = NavigationSessionProfiles.load(CONFIG)
    worker = planner or InlinePlannerWorker()
    motion = InlineMotionWorker()
    motion.observe_simulated_movement_tick(backend.movement_tick)
    session = NavigationSession(
        "t380-session",
        profiles,
        planner_worker=worker,
        motion_worker=motion,
        observation_adapter=runtime.navigation_observation_adapter,
        clock_ns=lambda: clock[0],
    )
    inbox = session._motion_result_inbox
    orig_drain = inbox.drain_once

    def _drain(w, seq):
        inbox.attach_worker(w)
        assert inbox.wait_for_receiver(timeout=10.0)
        return orig_drain(w, seq)

    inbox.drain_once = _drain
    session.ingest(runtime.observation)
    nav = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
    reach = Reach(nav, task_id="t380", goal_id="g380", clock_ns=lambda: clock[0])
    return clock, backend, runtime, worker, session, nav, reach


class PlannedRevisionCoalescingTests(unittest.TestCase):
    def test_in_flight_coalesces_to_latest_and_flushes_after_resolution_and_interval(self):
        now = [100_000_000]
        nav = _StubNavigation()
        reach = Reach(nav, task_id="t", goal_id="g", clock_ns=lambda: now[0])

        d0 = Destination(_goal_box(0.5, 63.0, 5.5), Vec3V0(0.5, 63.0, 7.5), "stand_line", "target_selected", urgent=True)
        self.assertIs(reach.set_destination(d0, now[0]), ReachUpdate.STARTED)
        nav.in_flight = True

        # Three rapid revisions arrive while the background plan is in flight.
        d1 = Destination(_goal_box(1.5, 63.0, 5.5), Vec3V0(1.5, 63.0, 7.5), "stand_line", "stand_out_of_reach", urgent=True)
        d2 = Destination(_goal_box(2.5, 63.0, 5.5), Vec3V0(2.5, 63.0, 7.5), "stand_line", "target_airborne", urgent=True)
        d3 = Destination(_goal_box(3.5, 63.0, 5.5), Vec3V0(3.5, 63.0, 7.5), "stand_line", "stand_out_of_reach", urgent=True)

        now[0] = 150_000_000
        self.assertIs(reach.set_destination(d1, now[0]), ReachUpdate.THROTTLED)
        now[0] = 200_000_000
        self.assertIs(reach.set_destination(d2, now[0]), ReachUpdate.THROTTLED)
        now[0] = 400_000_000  # > 250 ms elapsed, still in flight -> must NOT cancel in-flight work.
        self.assertIs(reach.set_destination(d3, now[0]), ReachUpdate.THROTTLED)
        self.assertEqual(len(nav.replace_calls), 0)

        # In-flight request resolves; even without another set_destination call, prepare() flushes ONLY latest (d3).
        nav.in_flight = False
        reach.prepare(BehaviorProfileV0(), now[0] + 1_000_000_000, GazeArbiter())
        self.assertEqual(len(nav.replace_calls), 1)
        self.assertEqual(nav.replace_calls[0][1], d3.goal)
        self.assertEqual(reach.submitted, d3)

    def test_minimum_interval_throttles_consecutive_planned_submissions(self):
        now = [100_000_000]
        nav = _StubNavigation()
        reach = Reach(nav, task_id="t", goal_id="g", clock_ns=lambda: now[0])

        d0 = Destination(_goal_box(0.5, 63.0, 5.5), Vec3V0(0.5, 63.0, 7.5), "stand_line", "target_selected", urgent=True)
        self.assertIs(reach.set_destination(d0, now[0]), ReachUpdate.STARTED)
        # In-flight already finished, but < 250 ms elapsed -> coalesced until 250 ms.
        nav.in_flight = False

        d1 = Destination(_goal_box(1.5, 63.0, 5.5), Vec3V0(1.5, 63.0, 7.5), "stand_line", "stand_out_of_reach", urgent=True)
        d2 = Destination(_goal_box(2.5, 63.0, 5.5), Vec3V0(2.5, 63.0, 7.5), "stand_line", "stand_out_of_reach", urgent=True)

        now[0] = 150_000_000
        self.assertIs(reach.set_destination(d1, now[0]), ReachUpdate.THROTTLED)
        now[0] = 300_000_000  # 200 ms < 250 ms
        self.assertIs(reach.set_destination(d2, now[0]), ReachUpdate.THROTTLED)
        self.assertEqual(len(nav.replace_calls), 0)

        # At 350 ms (250 ms after 100 ms), latest destination is submitted once.
        now[0] = 350_000_000
        self.assertIs(reach.set_destination(d2, now[0]), ReachUpdate.REVISED)
        self.assertEqual(len(nav.replace_calls), 1)
        self.assertEqual(nav.replace_calls[0][1], d2.goal)

    def test_reverting_to_submitted_destination_clears_pending_coalesced_revision(self):
        now = [100_000_000]
        nav = _StubNavigation()
        reach = Reach(nav, task_id="t", goal_id="g", clock_ns=lambda: now[0])

        d0 = Destination(_goal_box(0.5, 63.0, 5.5), Vec3V0(0.5, 63.0, 7.5), "stand_line", "target_selected", urgent=True)
        self.assertIs(reach.set_destination(d0, now[0]), ReachUpdate.STARTED)
        nav.in_flight = True

        d1 = Destination(_goal_box(2.5, 63.0, 5.5), Vec3V0(2.5, 63.0, 7.5), "stand_line", "stand_out_of_reach", urgent=True)
        now[0] = 150_000_000
        self.assertIs(reach.set_destination(d1, now[0]), ReachUpdate.THROTTLED)
        # Target returns to the original stand before in-flight completes.
        now[0] = 200_000_000
        self.assertIs(reach.set_destination(d0, now[0]), ReachUpdate.UNCHANGED)

        nav.in_flight = False
        now[0] = 500_000_000
        reach.prepare(BehaviorProfileV0(), now[0] + 1_000_000_000, GazeArbiter())
        self.assertEqual(len(nav.replace_calls), 0)

    def test_continuous_knockback_recovery_landing_bypasses_planned_coalescing(self):
        now = [100_000_000]
        nav = _StubNavigation()
        reach = Reach(nav, task_id="t", goal_id="g", clock_ns=lambda: now[0])

        d0 = Destination(_goal_box(0.5, 63.0, 5.5), Vec3V0(0.5, 63.0, 7.5), "stand_line", "target_selected", urgent=True)
        self.assertIs(reach.set_destination(d0, now[0]), ReachUpdate.STARTED)
        nav.in_flight = True
        nav.session.flat_knockback_active = True
        reach._continuous_event = object()

        now[0] = 150_000_000  # < 250 ms and in_flight, but grounded continuous recovery replaces immediately.
        d1 = Destination(_goal_box(2.5, 63.0, 5.5), Vec3V0(2.5, 63.0, 7.5), "stand_line", "stand_out_of_reach", urgent=True)
        self.assertIs(reach.set_destination(d1, now[0]), ReachUpdate.REVISED)
        self.assertEqual(len(nav.replace_calls), 1)
        self.assertEqual(nav.replace_calls[0][1], d1.goal)

    def test_exceptions_submit_immediately_even_while_in_flight(self):
        now = [100_000_000]
        nav = _StubNavigation()
        reach = Reach(nav, task_id="t", goal_id="g", clock_ns=lambda: now[0])

        d0 = Destination(_goal_box(0.5, 63.0, 5.5), Vec3V0(0.5, 63.0, 7.5), "stand_line", "target_selected", urgent=True)
        self.assertIs(reach.set_destination(d0, now[0]), ReachUpdate.STARTED)
        nav.in_flight = True

        # 1. Stand invalid -> immediate.
        now[0] = 150_000_000
        d_invalid = Destination(_goal_box(1.5, 63.0, 5.5), Vec3V0(1.5, 63.0, 7.5), "stand_line", "stand_invalid", urgent=True)
        self.assertIs(reach.set_destination(d_invalid, now[0]), ReachUpdate.REVISED)
        self.assertEqual(len(nav.replace_calls), 1)

        # 2. Submitted stand surface became unavailable -> immediate even for non-urgent revision.
        now[0] = 200_000_000
        nav.submitted_surface = "unavailable"
        d_replace = Destination(_goal_box(1.8, 63.0, 5.5), Vec3V0(1.8, 63.0, 7.5), "stand_line", "target_moved", urgent=False)
        self.assertIs(reach.set_destination(d_replace, now[0]), ReachUpdate.REVISED)
        self.assertEqual(len(nav.replace_calls), 2)
        nav.submitted_surface = "available"

        # 3. Target lost -> point_destination (search_last_seen) -> immediate.
        now[0] = 250_000_000
        d_search = reach.point_destination(Vec3V0(4.0, 63.0, 8.0), Vec3V0(0.5, 64.0, 0.5), "search_last_seen")
        self.assertIs(reach.set_destination(d_search, now[0]), ReachUpdate.REVISED)
        self.assertEqual(len(nav.replace_calls), 3)

        # 4. Target reacquired -> immediate.
        now[0] = 300_000_000
        d_reacq = Destination(_goal_box(2.0, 63.0, 6.0), Vec3V0(2.0, 63.0, 8.0), "stand_line", "target_reacquired", urgent=True)
        self.assertIs(reach.set_destination(d_reacq, now[0]), ReachUpdate.REVISED)
        self.assertEqual(len(nav.replace_calls), 4)

        # 5. Hold (lost waiting / in-band stop) -> immediate.
        now[0] = 350_000_000
        d_hold = reach.hold_destination(Vec3V0(0.5, 64.0, 0.5), "target_lost_waiting")
        self.assertIs(reach.set_destination(d_hold, now[0]), ReachUpdate.REVISED)
        self.assertEqual(len(nav.replace_calls), 5)

        # 6. Cancellation -> bypasses coalescing immediately.
        reach.end("cancelled")
        self.assertIs(reach.status, ReachStatus.RELEASING)
        self.assertTrue(reach.try_finish_end())
        self.assertIs(reach.status, ReachStatus.ENDED)

    def test_real_downhill_session_coalesces_during_background_planning_and_submits_latest(self):
        planner = _GatedPlannerWorker()
        clock, backend, runtime, _, session, nav, reach = _make_real_reach(
            _step_down_scene(), start=(0.5, 64.0, 0.5), planner=planner,
        )
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)

        d1 = Destination(_goal_box(0.5, 63.0, 5.5), Vec3V0(0.5, 63.0, 7.5), "stand_line", "target_selected", urgent=True)
        self.assertIs(reach.set_destination(d1, clock[0]), ReachUpdate.STARTED)
        self.assertTrue(session.current_goal_uses_background_planning())
        self.assertTrue(session.background_replacement_in_flight())

        gaze = GazeArbiter()
        # Tick once so the planner job is actually submitted and held in flight.
        prepared = reach.prepare(BehaviorProfileV0(), clock[0] + 3_000_000_000, gaze)
        result = runtime.control_frame(reach.task(prepared.deadline_ns), BehaviorProfileV0(), prepared.deadline_ns, proposals=prepared.proposals)
        reach.adopt(result)
        self.assertEqual(planner.submitted_revisions, [1])
        self.assertTrue(session.background_replacement_in_flight())

        # Send two rapid revisions while rev 1 is in flight -> both coalesced, rev 1 not cancelled.
        d2 = Destination(_goal_box(1.5, 63.0, 6.5), Vec3V0(1.5, 63.0, 8.5), "stand_line", "stand_out_of_reach", urgent=True)
        d3 = Destination(_goal_box(2.5, 63.0, 7.5), Vec3V0(2.5, 63.0, 9.5), "stand_line", "stand_out_of_reach", urgent=True)
        self.assertIs(reach.set_destination(d2, clock[0]), ReachUpdate.THROTTLED)
        clock[0] += 50_000_000
        self.assertIs(reach.set_destination(d3, clock[0]), ReachUpdate.THROTTLED)
        self.assertEqual(reach.revision, 1)
        self.assertEqual(planner.submitted_revisions, [1])

        # Release rev 1's plan and tick so rev 1 is admitted; in-flight clears.
        planner.release_all()
        prepared = reach.prepare(BehaviorProfileV0(), clock[0] + 3_000_000_000, gaze)
        result = runtime.control_frame(reach.task(prepared.deadline_ns), BehaviorProfileV0(), prepared.deadline_ns, proposals=prepared.proposals)
        reach.adopt(result)
        self.assertFalse(session.background_replacement_in_flight())
        self.assertTrue(session.current_goal_uses_background_planning())
        self.assertEqual(reach.revision, 1)

        # Advance past 250 ms since rev 1 -> next prepare flushes ONLY latest (d3) as rev 2.
        clock[0] += reach.max_revision_interval_ns
        prepared = reach.prepare(BehaviorProfileV0(), clock[0] + 3_000_000_000, gaze)
        result = runtime.control_frame(reach.task(prepared.deadline_ns), BehaviorProfileV0(), prepared.deadline_ns, proposals=prepared.proposals)
        reach.adopt(result)
        self.assertEqual(reach.revision, 2)
        self.assertEqual(reach.submitted, d3)
        self.assertEqual(planner.submitted_revisions, [1, 2])

    def test_flat_direct_walk_is_unaffected(self):
        clock, backend, runtime, _, session, nav, reach = _make_real_reach(
            _flat_scene(), start=(0.5, 64.0, 0.5),
        )
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)

        m0 = GoalMotion((0.5, 64.0, 5.5), (0.0, 0.0, 0.05), backend.movement_tick, 1)
        d0 = Destination(_goal_box(0.5, 64.0, 5.5), Vec3V0(0.5, 64.0, 7.5), "stand_line", "target_selected", urgent=True, motion=m0, target_still=False)
        self.assertIs(reach.set_destination(d0, clock[0]), ReachUpdate.STARTED)
        self.assertFalse(session.current_goal_uses_background_planning())
        self.assertFalse(session.background_replacement_in_flight())

        gaze = GazeArbiter()
        prepared = reach.prepare(BehaviorProfileV0(), clock[0] + 3_000_000_000, gaze)
        result = runtime.control_frame(reach.task(prepared.deadline_ns), BehaviorProfileV0(), prepared.deadline_ns, proposals=prepared.proposals)
        reach.adopt(result)
        self.assertFalse(session.current_goal_uses_background_planning())

        # Rapid urgent revision only 50 ms later on flat direct ground must submit immediately.
        clock[0] += 50_000_000
        m1 = GoalMotion((0.5, 64.0, 6.5), (0.0, 0.0, 0.15), backend.movement_tick, 2)
        d1 = Destination(_goal_box(0.5, 64.0, 6.5), Vec3V0(0.5, 64.0, 8.5), "stand_line", "stand_out_of_reach", urgent=True, motion=m1, target_still=False)
        self.assertIs(reach.set_destination(d1, clock[0]), ReachUpdate.REVISED)
        self.assertEqual(reach.revision, 2)
        self.assertFalse(session.current_goal_uses_background_planning())

    def test_stale_failed_background_plan_submits_pending_destination_same_frame_without_stopping(self):
        base = _step_down_scene()
        solids = dict(base.solids)
        solids[(-2, 63, 6)] = ISOLATED_OAK_FENCE
        scene = Scene(solids, base.volume)
        planner = _GatedPlannerWorker()
        clock, backend, runtime, _, session, nav, reach = _make_real_reach(
            scene, start=(0.5, 64.0, 0.5), planner=planner,
        )
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)

        gaze = GazeArbiter()
        d1 = Destination(_goal_box(0.5, 63.0, 5.5), Vec3V0(0.5, 63.0, 7.5), "stand_line", "target_selected", urgent=True)
        self.assertIs(reach.set_destination(d1, clock[0]), ReachUpdate.STARTED)
        # Submit and admit rev 1 so an active incumbent route owns the body.
        for _ in range(2):
            if planner.held_jobs:
                planner.release_all()
            prepared = reach.prepare(BehaviorProfileV0(), clock[0] + 3_000_000_000, gaze)
            result = runtime.control_frame(
                reach.task(prepared.deadline_ns), BehaviorProfileV0(), prepared.deadline_ns,
                proposals=prepared.proposals,
            )
            reach.adopt(result)
        self.assertIs(session.report.state, NavigationSessionState.EXECUTING)
        self.assertIsNotNone(session._active_route)

        # Submit rev 2 after 250 ms: fence-edge box whose surface is available
        # (column -1) but whose standing point fails admission with
        # goal_standing_point_unavailable, matching the live grove failure.
        clock[0] += reach.max_revision_interval_ns
        d2 = Destination(
            GoalState(
                Aabb(-1.85, 62.9, 6.0, -0.85, 63.1, 7.0),
                GoalSupport.SOLID,
                frozenset({MovementMode.WALK}),
                frozenset({"standing"}),
                0.6,
            ),
            Vec3V0(-1.35, 63.0, 6.5),
            "stand_line",
            "stand_out_of_reach",
            urgent=True,
        )
        self.assertIs(reach.set_destination(d2, clock[0]), ReachUpdate.REVISED)
        prepared = reach.prepare(BehaviorProfileV0(), clock[0] + 3_000_000_000, gaze)
        result = runtime.control_frame(
            reach.task(prepared.deadline_ns), BehaviorProfileV0(), prepared.deadline_ns,
            proposals=prepared.proposals,
        )
        reach.adopt(result)
        self.assertEqual(planner.submitted_revisions, [1, 2])
        self.assertTrue(session.background_replacement_in_flight())

        # Newer destination arrives only 50 ms later -> held in Reach while rev 2 is in flight.
        clock[0] += 50_000_000
        d3 = Destination(_goal_box(2.5, 63.0, 7.5), Vec3V0(2.5, 63.0, 9.5), "stand_line", "stand_out_of_reach", urgent=True)
        self.assertIs(reach.set_destination(d3, clock[0]), ReachUpdate.THROTTLED)
        self.assertEqual(reach.revision, 2)

        # Release rev 2: RouteAdmitter rejects it with goal_standing_point_unavailable.
        # In the same frame: pending d3 replaces stale rev 2 and the incumbent never brakes/stops.
        planner.release_all()
        prepared = reach.prepare(BehaviorProfileV0(), clock[0] + 3_000_000_000, gaze)
        self.assertEqual(reach.revision, 3, f"state={session.report.state} reason={session.report.reason}")
        self.assertEqual(reach.submitted, d3)
        self.assertIsNot(session.report.state, NavigationSessionState.STOPPING)
        self.assertFalse(session.report.terminal)
        proposal = nav.prepared_proposal
        self.assertIsNotNone(proposal)
        self.assertIsNotNone(proposal.route_decision)
        self.assertIsNot(proposal.route_decision.state, ActionRouteState.CANCELLING)
        self.assertNotEqual(proposal.route_decision.reason_code, "cancel_braking")
        result = runtime.control_frame(
            reach.task(prepared.deadline_ns), BehaviorProfileV0(), prepared.deadline_ns,
            proposals=prepared.proposals,
        )
        reach.adopt(result)
        self.assertIsNot(session.report.state, NavigationSessionState.STOPPING)

    def test_stale_unoffered_background_route_submits_pending_destination_same_frame_without_stopping(self):
        planner = _GatedPlannerWorker()
        clock, backend, runtime, _, session, nav, reach = _make_real_reach(
            _step_down_scene(), start=(0.5, 64.0, 0.5), planner=planner,
        )
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)

        gaze = GazeArbiter()
        d1 = Destination(_goal_box(0.5, 63.0, 5.5), Vec3V0(0.5, 63.0, 7.5), "stand_line", "target_selected", urgent=True)
        self.assertIs(reach.set_destination(d1, clock[0]), ReachUpdate.STARTED)
        for _ in range(2):
            if planner.held_jobs:
                planner.release_all()
            prepared = reach.prepare(BehaviorProfileV0(), clock[0] + 3_000_000_000, gaze)
            result = runtime.control_frame(
                reach.task(prepared.deadline_ns), BehaviorProfileV0(), prepared.deadline_ns,
                proposals=prepared.proposals,
            )
            reach.adopt(result)
        self.assertIs(session.report.state, NavigationSessionState.EXECUTING)

        clock[0] += reach.max_revision_interval_ns
        d2 = Destination(_goal_box(1.5, 63.0, 6.5), Vec3V0(1.5, 63.0, 8.5), "stand_line", "stand_out_of_reach", urgent=True)
        self.assertIs(reach.set_destination(d2, clock[0]), ReachUpdate.REVISED)
        prepared = reach.prepare(BehaviorProfileV0(), clock[0] + 3_000_000_000, gaze)
        result = runtime.control_frame(
            reach.task(prepared.deadline_ns), BehaviorProfileV0(), prepared.deadline_ns,
            proposals=prepared.proposals,
        )
        reach.adopt(result)

        clock[0] += 50_000_000
        d3 = Destination(_goal_box(2.5, 63.0, 7.5), Vec3V0(2.5, 63.0, 9.5), "stand_line", "stand_out_of_reach", urgent=True)
        self.assertIs(reach.set_destination(d3, clock[0]), ReachUpdate.THROTTLED)

        # Simulate rev 2 finishing with a route that cannot be offered to the body yet.
        orig_offer = session._supervisor.offer_route
        refused_once = [False]

        def _refuse_first_offer(candidate, frame, ledger=None, anchor=None):
            if not refused_once[0]:
                refused_once[0] = True
                return False
            return orig_offer(candidate, frame, ledger, anchor)

        session._supervisor.offer_route = _refuse_first_offer
        planner.release_all()

        prepared = reach.prepare(BehaviorProfileV0(), clock[0] + 3_000_000_000, gaze)
        self.assertTrue(refused_once[0])
        self.assertEqual(reach.revision, 3)
        self.assertEqual(reach.submitted, d3)
        self.assertIsNot(session.report.state, NavigationSessionState.STOPPING)
        self.assertIsNone(session._handoff.stop_request)
        proposal = nav.prepared_proposal
        self.assertIsNotNone(proposal)
        self.assertIsNotNone(proposal.route_decision)
        self.assertIsNot(proposal.route_decision.state, ActionRouteState.CANCELLING)
        result = runtime.control_frame(
            reach.task(prepared.deadline_ns), BehaviorProfileV0(), prepared.deadline_ns,
            proposals=prepared.proposals,
        )
        reach.adopt(result)
        self.assertIsNot(session.report.state, NavigationSessionState.STOPPING)

    def test_same_height_background_plan_does_not_coalesce_revisions(self):
        solids = {(x, 63, z): "minecraft:stone" for x in range(-3, 6) for z in range(-2, 12)}
        # Trunk/wall blocking the straight line on the same height (y=64).
        for y in (64, 65):
            solids[(0, y, 3)] = "minecraft:oak_log"
        scene = Scene(solids, ((-4, 7), (62, 68), (-3, 13)))
        planner = _GatedPlannerWorker()
        clock, backend, runtime, _, session, nav, reach = _make_real_reach(
            scene, start=(0.5, 64.0, 0.5), planner=planner,
        )
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)

        gaze = GazeArbiter()
        d1 = Destination(_goal_box(0.5, 64.0, 6.5), Vec3V0(0.5, 64.0, 8.5), "stand_line", "target_selected", urgent=True)
        self.assertIs(reach.set_destination(d1, clock[0]), ReachUpdate.STARTED)
        # First tick attempts ground_direct -> blocked by trunk -> submits same-height background plan.
        prepared = reach.prepare(BehaviorProfileV0(), clock[0] + 3_000_000_000, gaze)
        result = runtime.control_frame(
            reach.task(prepared.deadline_ns), BehaviorProfileV0(), prepared.deadline_ns,
            proposals=prepared.proposals,
        )
        reach.adopt(result)
        self.assertTrue(session.current_goal_uses_background_planning())
        self.assertFalse(session.current_goal_is_cross_height())

        # Only 50 ms later while rev 1 is still in flight: same-height background plan replaces immediately.
        clock[0] += 50_000_000
        d2 = Destination(_goal_box(2.5, 64.0, 6.5), Vec3V0(2.5, 64.0, 8.5), "stand_line", "stand_out_of_reach", urgent=True)
        self.assertIs(reach.set_destination(d2, clock[0]), ReachUpdate.REVISED)
        self.assertEqual(reach.revision, 2)
        self.assertEqual(reach.submitted, d2)


if __name__ == "__main__":
    unittest.main()
