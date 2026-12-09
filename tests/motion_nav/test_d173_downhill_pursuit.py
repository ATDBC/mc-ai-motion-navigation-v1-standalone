"""D173 T379 tests: airborne target stand heights (A) and departing drop-traversal revision deferral (B)."""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from uuid import UUID

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.goal_motion import GoalMotion
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
from mc2p.motion_nav.navigation_session import (
    NavigationSession,
    NavigationSessionProfiles,
    NavigationSessionState,
)
from mc2p.motion_nav.runtime_adapter import TEST_ORACLE
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, CellKnowledge, ObservationStamp
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.moving_melee_driver import COMBAT_DISTANCE_SPEC
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.reach import Destination, Reach, ReachUpdate
from mc2p.skills.stand_policy import Body, StandPolicy, StandStatus
from mc2p.skills.target_track import TargetSample, TargetTrack
from tests.sim.backend import CalculatorBackend, Scene
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
from tests.test_player_runtime import _RecordingTrace


def _clear(_stand: Vec3V0, _target: Vec3V0, _height: float) -> bool:
    return True


def _goal_box(x: float, y: float, z: float, half: float = 0.5) -> GoalState:
    return GoalState(
        Aabb(x - half, y - 0.1, z - half, x + half, y + 0.1, z + half),
        GoalSupport.SOLID,
        frozenset({MovementMode.WALK}),
        frozenset({"standing"}),
        0.6,
    )


def _step_down_scene() -> Scene:
    """Two-tier scene: upper platform y=64 at z=0..2, lower platform y=63 at z=3..9."""
    solids: dict[tuple[int, int, int], str] = {}
    for x in range(-2, 4):
        for z in range(-1, 3):
            solids[(x, 63, z)] = "minecraft:stone"
            solids[(x, 62, z)] = "minecraft:stone"
        for z in range(3, 10):
            solids[(x, 62, z)] = "minecraft:stone"
    return Scene(solids, ((-3, 5), (61, 68), (-2, 11)))


def _make_runtime_session(scene: Scene, *, start=(0.5, 64.0, 0.5), preload: bool = True):
    clock = [100_000_000]
    backend = CalculatorBackend(clock, scene, start, 0.0)
    trace = _RecordingTrace()
    with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=379)):
        runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
        assert runtime.reset(
            ResetRequestV0("reset-t379", backend.episode, "test", 1, 10_000_000_000)
        ).succeeded
    if preload:
        seed_memory(runtime, scene)
    profiles = NavigationSessionProfiles.load(CONFIG)
    planner = InlinePlannerWorker()
    motion = InlineMotionWorker()
    motion.observe_simulated_movement_tick(backend.movement_tick)
    session = NavigationSession(
        "t379-session",
        profiles,
        planner_worker=planner,
        motion_worker=motion,
        observation_adapter=runtime.navigation_observation_adapter,
        clock_ns=lambda: clock[0],
    )
    inbox = session._motion_result_inbox
    orig_drain = inbox.drain_once

    def _drain(worker, seq):
        inbox.attach_worker(worker)
        assert inbox.wait_for_receiver(timeout=10.0)
        return orig_drain(worker, seq)

    inbox.drain_once = _drain
    session.ingest(runtime.observation)
    return clock, backend, runtime, planner, session


class AirborneStandHeightTests(unittest.TestCase):
    def test_airborne_target_over_lower_tier_resolves_candidate_onto_known_support(self):
        _, _, runtime, _, session = _make_runtime_session(_step_down_scene(), preload=True)
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)

        track = TargetTrack()
        world = session.ingest(runtime.observation).world
        # Target stood on upper tier y=64, then got knocked airborne over lower tier y=63
        # far enough past z=3.0 that the line stand (z=4.0, [3.5, 4.5]) has no upper-tier floor.
        track.observe(TargetSample(Vec3V0(0.5, 64.0, 2.5), "vision", 1, 1, True), world, 100_000_000)
        track.observe(TargetSample(Vec3V0(0.5, 63.94, 6.2), "vision", 2, 2, False), world, 150_000_000)

        policy = StandPolicy(COMBAT_DISTANCE_SPEC)
        body = Body(Vec3V0(0.5, 64.0, 2.2), yaw=0.0, on_ground=True)
        decision = policy.decide(
            track.estimate,
            track,
            body,
            None,
            satisfied=False,
            direct=True,
            surface_status=session.goal_surface_status,
            sight=_clear,
            allow_moving_extrapolation=True,
            goal_surface=session.goal_surface,
        )

        self.assertIs(decision.status, StandStatus.NEW)
        self.assertIsNotNone(decision.destination)
        goal = decision.destination.goal
        # Stand must land on the known lower tier y=63.0, not float at 63.94 or 64.0.
        self.assertEqual(session.goal_surface_status(goal), "available")
        self.assertAlmostEqual(goal.region.min_y, 62.9, places=6)
        self.assertAlmostEqual(goal.region.max_y, 63.1, places=6)
        pos = session.goal_surface(goal)
        self.assertIsNotNone(pos)
        self.assertAlmostEqual(pos[1], 63.0, places=6)

    def test_airborne_target_over_unknown_ground_yields_needs_information_without_floating_point(self):
        # Observe upper tier y=64 at z=10..12 and air at y=63..65 over z=13..18 (outside initial
        # backend observation radius around z=0.5), leaving y=62 strictly UNKNOWN.
        _, _, runtime, _, session = _make_runtime_session(_step_down_scene(), preload=False)
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)

        frame = session.ingest(runtime.observation)
        knowledge = frame.world._owner
        stamp = ObservationStamp(frame.session, 2, 2, "test", 200_000_000)
        blocks = {(x, 63, z): BlockGeometry.full_cube("minecraft:stone") for x in range(-1, 3) for z in range(10, 13)}
        air = tuple(
            [(x, y, z) for x in range(-2, 4) for z in range(10, 19) for y in (64, 65)]
            + [(x, 63, z) for x in range(-2, 4) for z in range(13, 19)]
        )
        knowledge.observe_blocks(stamp, blocks)
        knowledge.confirm_air(stamp, air)
        frame2 = replace(frame, world=knowledge.view())
        session.observe(frame2, tuple(blocks) + air)
        self.assertIs(frame2.world.cell((0, 62, 14)).knowledge, CellKnowledge.UNKNOWN)

        track = TargetTrack()
        track.observe(TargetSample(Vec3V0(0.5, 64.0, 12.5), "vision", 1, 1, True), frame2.world, 100_000_000)
        track.observe(TargetSample(Vec3V0(0.5, 63.94, 16.2), "vision", 2, 2, False), frame2.world, 150_000_000)

        policy = StandPolicy(COMBAT_DISTANCE_SPEC)
        body = Body(Vec3V0(0.5, 64.0, 12.2), yaw=0.0, on_ground=True)
        decision = policy.decide(
            track.estimate,
            track,
            body,
            None,
            satisfied=False,
            direct=True,
            surface_status=session.goal_surface_status,
            sight=_clear,
            allow_moving_extrapolation=True,
            goal_surface=session.goal_surface,
        )

        self.assertIs(decision.status, StandStatus.NEW)
        self.assertIsNotNone(decision.destination)
        goal = decision.destination.goal
        # Must NOT emit a floating stand at y=64; instead hands the unknown-ground region to exploration.
        self.assertEqual(session.goal_surface_status(goal), "needs_information")
        self.assertLess(goal.region.max_y, 64.0)

    def test_grounded_target_anchor_uses_target_track_ground_y(self):
        _, _, runtime, _, session = _make_runtime_session(_step_down_scene(), preload=True)
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)
        world = session.ingest(runtime.observation).world

        track = TargetTrack()
        # Sample with slight vertical offset (-0.02) and on_ground=None; support_under snaps ground_y to 64.0.
        track.observe(TargetSample(Vec3V0(0.5, 63.98, 2.2), "vision", 1, 1, None), world, 100_000_000)
        self.assertAlmostEqual(track.estimate.ground_y, 64.0, places=6)

        policy = StandPolicy(COMBAT_DISTANCE_SPEC)
        body = Body(Vec3V0(0.5, 64.0, 0.5), yaw=0.0, on_ground=True)
        decision = policy.decide(
            track.estimate,
            track,
            body,
            None,
            satisfied=False,
            direct=True,
            surface_status=session.goal_surface_status,
            sight=_clear,
            goal_surface=session.goal_surface,
        )
        self.assertIsNotNone(decision.destination)
        self.assertAlmostEqual(decision.destination.anchor.y, 64.0, places=6)

    def test_airborne_target_within_half_block_keeps_valid_stand(self):
        _, _, runtime, _, session = _make_runtime_session(_step_down_scene(), preload=True)
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)
        world = session.ingest(runtime.observation).world

        track = TargetTrack()
        track.observe(TargetSample(Vec3V0(0.5, 64.0, 2.2), "vision", 1, 1, True), world, 100_000_000)
        policy = StandPolicy(COMBAT_DISTANCE_SPEC)
        body = Body(Vec3V0(0.5, 64.0, 0.5), yaw=0.0, on_ground=True)
        first = policy.decide(
            track.estimate,
            track,
            body,
            None,
            satisfied=False,
            direct=True,
            surface_status=session.goal_surface_status,
            sight=_clear,
            allow_moving_extrapolation=True,
            goal_surface=session.goal_surface,
        )
        self.assertIs(first.status, StandStatus.NEW)

        track.observe(TargetSample(Vec3V0(0.5, 64.42, 2.4), "vision", 2, 2, False), world, 150_000_000)
        kept = policy.decide(
            track.estimate,
            track,
            body,
            first.destination,
            satisfied=False,
            direct=True,
            surface_status=session.goal_surface_status,
            sight=_clear,
            allow_moving_extrapolation=True,
            goal_surface=session.goal_surface,
        )
        self.assertIs(kept.status, StandStatus.KEEP)
        self.assertEqual(kept.reason, "target_airborne")
        self.assertIs(kept.destination, first.destination)


class DepartingDropTraversalRevisionTests(unittest.TestCase):
    def test_departing_drop_traversal_defers_revisions_until_landing_and_uses_latest(self):
        scene = _step_down_scene()
        clock, backend, runtime, planner, session = _make_runtime_session(scene, preload=True)
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)

        driver = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        goal_1 = _goal_box(0.5, 63.0, 6.5)
        goal_2 = _goal_box(1.5, 63.0, 7.5)
        goal_3 = _goal_box(-0.5, 63.0, 7.5)

        driver.start(
            "t379-drop",
            1,
            goal_1,
            clock[0],
            reach_policy=GoalReachPolicy.COMPLETE_ON_REACH,
            planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND,
        )

        saw_grounded_departure = False
        deferred_submits_before = None
        deferred_submits_after_air = None
        sent_rev2 = False
        sent_rev3 = False
        saw_stopping = False
        replan_rev_after_landing = None

        for _ in range(80):
            if session.report.terminal:
                break
            own = runtime.observation.self_state.value
            if session.report.state is NavigationSessionState.STOPPING:
                saw_stopping = True

            # Trigger revision 2 on the exact departing ledge frame where on_ground is STILL True
            # (body footprint has crossed the z=3.0 ledge edge).
            if not sent_rev2 and own.is_on_ground and session.holds_landing_responsibility():
                saw_grounded_departure = True
                deferred_submits_before = len(planner.activity)
                accepted = driver.replace_goal("t379-drop", 2, goal_2, clock[0])
                self.assertTrue(accepted)
                self.assertEqual(session.report.reason, "goal_revision_waits_for_landing")
                self.assertEqual(len(planner.activity), deferred_submits_before)
                sent_rev2 = True

            # Trigger revision 3 while airborne during the drop; still must NOT replan yet.
            if sent_rev2 and not sent_rev3 and not own.is_on_ground:
                self.assertTrue(session.holds_landing_responsibility())
                accepted = driver.replace_goal("t379-drop", 3, goal_3, clock[0])
                self.assertTrue(accepted)
                self.assertEqual(session.report.reason, "goal_revision_waits_for_landing")
                self.assertEqual(len(planner.activity), deferred_submits_before)
                deferred_submits_after_air = len(planner.activity)
                sent_rev3 = True

            driver.tick(BehaviorProfileV0(), clock[0] + 3_000_000_000)

            own_after = runtime.observation.self_state.value
            if session.report.state is NavigationSessionState.STOPPING:
                saw_stopping = True
            if (sent_rev3 and replan_rev_after_landing is None
                    and own_after.is_on_ground and own_after.position.y <= 63.1):
                # Once landed, responsibility is released and the latest revision (3) is planned.
                self.assertFalse(session.holds_landing_responsibility())
                if session._request is not None:
                    replan_rev_after_landing = session._request.goal_revision

        self.assertTrue(saw_grounded_departure, "expected grounded ledge-departure frame with landing responsibility")
        self.assertTrue(sent_rev2 and sent_rev3)
        self.assertEqual(deferred_submits_after_air, deferred_submits_before)
        self.assertFalse(saw_stopping, "departing drop traversal must not enter STOPPING on deferred revisions")
        self.assertEqual(replan_rev_after_landing, 3)
        self.assertIs(session.report.state, NavigationSessionState.COMPLETE)
        # Final resting position must be inside goal_3 (around x=-0.5, z=7.5), not goal_1 or goal_2.
        final_pos = runtime.observation.self_state.value.position
        region = goal_3.region
        self.assertTrue(
            region.min_x <= final_pos.x <= region.max_x
            and region.min_y <= final_pos.y <= region.max_y
            and region.min_z <= final_pos.z <= region.max_z,
            f"final_pos={final_pos} outside goal_3={region}",
        )

    def test_departing_drop_traversal_invalidated_proof_is_handled_immediately(self):
        scene = _step_down_scene()
        clock, backend, runtime, _, session = _make_runtime_session(scene, preload=True)
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)

        driver = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        driver.start(
            "t379-invalidate",
            1,
            _goal_box(0.5, 63.0, 6.5),
            clock[0],
            reach_policy=GoalReachPolicy.COMPLETE_ON_REACH,
            planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND,
        )

        # Advance until the drop traversal has begun leaving the ledge.
        reached_departure = False
        for _ in range(40):
            if session.holds_landing_responsibility():
                reached_departure = True
                break
            driver.tick(BehaviorProfileV0(), clock[0] + 3_000_000_000)
        self.assertTrue(reached_departure)

        # Invalidate the landing support cell under the drop landing (0, 62, 3) and observe the change.
        frame = session.ingest(runtime.observation)
        knowledge = frame.world._owner
        stamp = ObservationStamp(frame.session, frame.body.sequence_id + 1, frame.body.movement_tick_id + 1, "test", clock[0])
        removed = (0, 62, 3)
        knowledge.confirm_air(stamp, (removed,))
        invalidated_frame = replace(frame, world=knowledge.view(), changed_cells=(removed,))
        session.observe(invalidated_frame, (removed,))

        # Proof invalidation must immediately drop landing-deferral protection.
        self.assertFalse(session._action_owns_landing(invalidated_frame))
        self.assertFalse(session.holds_landing_responsibility())


class ReachMotionCoalescingTests(unittest.TestCase):
    def test_reach_coalesces_same_target_motion_revisions_during_landing(self):
        class _FakeNav(RuntimeNavigationDriver):
            def __init__(self) -> None:
                self.holding_landing = True
                self.replace_calls: list[tuple[int, GoalState, GoalMotion | None]] = []
                self._goal = None
                self.source = None
                self._prepared_deadline_ns = None
                self.runtime = SimpleNamespace(
                    observation=SimpleNamespace(
                        episode_id="ep",
                        sequence_id=1,
                        self_state=SimpleNamespace(value=SimpleNamespace(movement_tick_id=1)),
                    ),
                )
                self.session = SimpleNamespace(
                    report=SimpleNamespace(
                        session_id="reach-coalesce",
                        terminal=False,
                        state=NavigationSessionState.EXECUTING,
                        reason="tracking_verified_ground_traversal",
                        observed_goal_status=None,
                        planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND,
                    ),
                )

            def start(self, goal_id, revision, goal, now_ns, **kwargs):
                self._goal = goal
                self.source = object()

            def replace_goal(self, goal_id, revision, goal, now_ns, **kwargs):
                self._goal = goal
                self.replace_calls.append((revision, goal, kwargs.get("motion")))
                return True

            def goal_motion_route_status(self):
                return (1, None, False)

            def update_goal_motion(self, motion):
                return None

            def holds_landing_responsibility(self) -> bool:
                return self.holding_landing

        nav = _FakeNav()
        reach = Reach(nav, task_id="t", goal_id="g", clock_ns=lambda: 100_000_000)

        g0 = _goal_box(0.5, 63.0, 6.5)
        m0 = GoalMotion((0.5, 63.0, 6.5), (0.0, 0.0, 0.05), 1, 0)
        d0 = Destination(g0, Vec3V0(0.5, 63.0, 8.7), "stand_line", "target_selected", motion=m0, target_still=False)
        self.assertIs(reach.set_destination(d0, 100_000_000), ReachUpdate.STARTED)

        # While navigation holds landing responsibility, velocity_change & motion_state (even urgent
        # target_airborne on the same goal key) are coalesced without calling replace_goal.
        g1 = _goal_box(0.5, 63.0, 6.6)
        m1 = GoalMotion((0.5, 63.0, 6.6), (0.0, 0.0, 0.15), 2, 0)  # speed jump > 0.5 b/s -> velocity_change
        d1 = Destination(g1, Vec3V0(0.5, 63.0, 8.8), "stand_line", "target_moved", motion=m1, target_still=False)
        self.assertIs(reach.set_destination(d1, 150_000_000), ReachUpdate.THROTTLED)
        self.assertEqual(len(nav.replace_calls), 0)

        d2 = Destination(g0, Vec3V0(0.5, 63.0, 8.7), "stand_line", "target_airborne", urgent=True, motion=None, target_still=True)
        self.assertIs(reach.set_destination(d2, 200_000_000), ReachUpdate.THROTTLED)
        self.assertEqual(len(nav.replace_calls), 0)
        self.assertEqual(reach.destination, d2)

        # Once landed (responsibility released), the latest revision is dispatched once.
        nav.holding_landing = False
        self.assertIs(reach.set_destination(d2, 250_000_000), ReachUpdate.REVISED)
        self.assertEqual(len(nav.replace_calls), 1)
        self.assertIsNone(nav.replace_calls[0][2])


if __name__ == "__main__":
    unittest.main()
