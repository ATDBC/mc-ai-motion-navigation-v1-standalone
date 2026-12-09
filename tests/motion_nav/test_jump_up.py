from __future__ import annotations

from mc2p.motion_nav.actions.profiles import ActionProfiles

import json
from dataclasses import replace
from pathlib import Path
import time
import unittest

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.jump_up import JumpUpProfile, load_jump_up_profile, query_jump_up
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, KnownMapSnapshotBuilder, SurfacePlanningRequest, SurfacePlanningStatus,
    SurfaceJumpUpEdge, SnapshotBuildStatus, astar_surface_plan, build_surface_graph,
    dijkstra_surface_reference, plan_known_surface_snapshot,
)
from mc2p.motion_nav.action_route import JumpUpSegment, WalkSegment
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor, ActionRouteState
from mc2p.motion_nav.route_admission import AdmissionStatus, RouteAdmitter
from mc2p.motion_nav.planner_worker import PlannerWorker
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from tests.motion_nav.test_b07_step_transition import profile as step_profile
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp
from tests.motion_nav.test_fixed_route_walk import FlatFixture, profile as ground_profile


ROOT = Path(__file__).resolve().parents[2]


def jump_profile() -> JumpUpProfile:
    return load_jump_up_profile(ROOT / "config/motion-navigation/jump-up-v1.json")


class JumpUpTests(unittest.TestCase):
    def raised_fixture(self) -> FlatFixture:
        fixture = FlatFixture()
        stamp = ObservationStamp(fixture.session, 1, 1, "test-clock", 50_000_000)
        fixture.world.observe_blocks(stamp, {
            (0, 1, 1): BlockGeometry.full_cube("minecraft:grass_block"),
        })
        fixture.world.confirm_air(stamp, tuple(
            (0, y, z) for y in (1, 2, 3, 4) for z in (0, 1)
            if (0, y, z) != (0, 1, 1)
        ))
        return fixture

    def test_profile_has_explicit_scope_and_observed_reference(self) -> None:
        profile = jump_profile()
        self.assertEqual(profile.minecraft_version, "1.21")
        self.assertEqual(profile.support_materials, frozenset({"minecraft:grass_block"}))
        self.assertEqual(profile.reference_positions[0], (0.0, 0.0, 0.0))
        self.assertAlmostEqual(profile.reference_positions[-1][1], 1.0)
        self.assertGreater(profile.cost_seconds, 0)
        document = json.loads((ROOT / "config/motion-navigation/jump-up-v1.json").read_text("utf-8"))
        self.assertIn("source_run", document["validation"])

    def test_geometry_distinguishes_feasible_unknown_blocked_and_unsupported(self) -> None:
        profile = jump_profile()
        fixture = self.raised_fixture()
        feasible = query_jump_up(fixture.world.view(), (0, 1, 0), (0, 2, 1), profile)
        self.assertIs(feasible.status, QueryStatus.FEASIBLE)
        self.assertTrue(feasible.dependencies)

        stamp = ObservationStamp(fixture.session, 2, 2, "test-clock", 100_000_000)
        fixture.world.invalidate(stamp, ((0, 3, 1),))
        missing = query_jump_up(fixture.world.view(), (0, 1, 0), (0, 2, 1), profile)
        self.assertIs(missing.status, QueryStatus.NEEDS_INFORMATION)
        self.assertIn((0, 3, 1), missing.missing_cells)

        fixture = self.raised_fixture()
        stamp = ObservationStamp(fixture.session, 2, 2, "test-clock", 100_000_000)
        fixture.world.observe_blocks(stamp, {
            (0, 3, 1): BlockGeometry.full_cube("minecraft:stone"),
        })
        self.assertIs(query_jump_up(
            fixture.world.view(), (0, 1, 0), (0, 2, 1), profile,
        ).status, QueryStatus.BLOCKED)

        fixture = self.raised_fixture()
        fixture.world.observe_blocks(stamp, {
            (0, 1, 1): BlockGeometry.full_cube("minecraft:ice"),
        })
        self.assertIs(query_jump_up(
            fixture.world.view(), (0, 1, 0), (0, 2, 1), profile,
        ).status, QueryStatus.UNSUPPORTED)

    def test_query_rejects_any_relation_outside_adjacent_one_block_up(self) -> None:
        fixture, profile = self.raised_fixture(), jump_profile()
        for end in ((0, 1, 1), (0, 3, 1), (1, 2, 1), (0, 2, 2)):
            with self.subTest(end=end):
                self.assertIs(query_jump_up(
                    fixture.world.view(), (0, 1, 0), end, profile,
                ).status, QueryStatus.UNSUPPORTED)











    def test_multilevel_graph_and_snapshot_plan_walk_jump_walk(self) -> None:
        fixture, jump = self.raised_fixture(), jump_profile()
        stamp = ObservationStamp(fixture.session, 2, 2, "test-clock", 100_000_000)
        fixture.world.observe_blocks(stamp, {
            (0, 1, z): BlockGeometry.full_cube("minecraft:grass_block")
            for z in (1, 2, 3)
        })
        fixture.world.confirm_air(stamp, tuple(
            (0, y, z) for y in (2, 3, 4) for z in (1, 2, 3)
        ))
        bounds = KnownMapBounds(0, 0, 1, 2, -2, 3, True, 1)
        graph = build_surface_graph(fixture.world.view(), bounds, ground_profile=ground_profile(), action_profiles=ActionProfiles({'jump_up': jump, 'step': step_profile()}))
        request = SurfacePlanningRequest(
            1, "b05-multilevel", "upper-goal", 1, fixture.session.value,
            SurfaceNodeId(0, -2, 1, 0), SurfaceNodeId(0, 3, 2, 0),
        )
        candidate = astar_surface_plan(graph, request)
        self.assertIs(candidate.status, SurfacePlanningStatus.COMPLETE)
        self.assertEqual(sum(type(edge) is SurfaceJumpUpEdge for edge in candidate.segments), 1)
        reference = dijkstra_surface_reference(graph, request.start, request.goal)
        self.assertIsNotNone(reference)
        self.assertAlmostEqual(candidate.total_cost_seconds, reference)

        builder = KnownMapSnapshotBuilder(fixture.world.view(), bounds)
        built = builder.advance(fixture.world.view(), 10_000)
        self.assertIs(built.status, SnapshotBuildStatus.COMPLETE)
        lazy = plan_known_surface_snapshot(built.snapshot, ground_profile(), ActionProfiles({'jump_up': jump, 'step': step_profile()}), request)
        self.assertIs(lazy.status, SurfacePlanningStatus.COMPLETE)
        self.assertEqual(tuple(type(edge) for edge in lazy.segments),
                         tuple(type(edge) for edge in candidate.segments))
        self.assertAlmostEqual(lazy.total_cost_seconds, candidate.total_cost_seconds)

        admitted = RouteAdmitter(maximum_corridor_blocks=10).admit_surface(
            candidate,
            fixture.frame(0, PlanarBodyState(.5, -1.5, 0, 0, 0)),
            expected_request_id=request.request_id,
            goal_id=request.goal_id,
            goal_revision=request.goal_revision,
            changed_cells=(),
        )
        self.assertIs(admitted.status, AdmissionStatus.ACCEPTED)
        self.assertEqual(
            tuple(type(action) for action in admitted.route.action_route.actions),
            (WalkSegment, JumpUpSegment, WalkSegment),
        )
        self.assertIsNone(admitted.route.fixed_route,
                          "跨高度路线不能伪装成 B03 的同高 FixedRoute")


    def test_disabling_jump_profile_preserves_walk_only_graph(self) -> None:
        fixture = self.raised_fixture()
        bounds = KnownMapBounds(0, 0, 1, 2, 0, 1, True)
        graph = build_surface_graph(fixture.world.view(), bounds, ground_profile(), ActionProfiles({'step': step_profile()}))
        self.assertFalse(any(type(edge) is SurfaceJumpUpEdge for edge in graph.edges))
        request = SurfacePlanningRequest(
            1, "without-jump", "upper-goal", 1, fixture.session.value,
            SurfaceNodeId(0, 0, 1, 0), SurfaceNodeId(0, 1, 2, 0),
        )
        self.assertIsNot(astar_surface_plan(graph, request).status, SurfacePlanningStatus.COMPLETE)

    def test_action_route_cannot_replace_an_active_airborne_jump(self) -> None:
        from mc2p.motion_nav.motion_coordination import prepare_planned_air_transition
        from mc2p.motion_nav.motion_solver import solve_air_transition
        from mc2p.motion_nav.online_motion import InputApplicationLedger
        from tests.motion_nav.test_air_transition_solver import AirTransitionSolverTests, fixture
        from tests.motion_nav.test_b10_motion_candidate import VerifiedMotionExecutorTests, VerifiedMotionRouteIntegrationTests

        helper = AirTransitionSolverTests()
        helper.setUpClass()
        kind = 'jump_up'
        anchor, world, target = fixture(kind, speed=1.5)
        route = helper.active_route(kind)
        solved = solve_air_transition(anchor, world, helper.request(kind, target))
        prepared = prepare_planned_air_transition(route, 0, anchor, world,
            candidate_revision=1, intended_start_tick=11,
            precomputed=solved, policies=helper.policies)
        executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile()}))
        initial = VerifiedMotionRouteIntegrationTests.frame(world._world, anchor.physics_state, 1)
        executor.start(route.action_route, initial,
            verified_motion=(prepared.candidate,))
        ledger = InputApplicationLedger(max_records=64)
        decision = executor.decide(initial, state_anchor=anchor, input_ledger=ledger)
        for index in range(2):
            executor.register_verified_submission(decision.verified_command_index,
                control_sequence=20 + index,
                requested_movement_tick=decision.expected_movement_tick,
                requested_latest_movement_tick=decision.latest_movement_tick)
            VerifiedMotionExecutorTests.applied(ledger, anchor, 20 + index,
                11 + index, decision.movement,
                requested_tick=decision.expected_movement_tick,
                requested_latest_tick=decision.latest_movement_tick)
            state = prepared.candidate.proof.trajectory[index + 1]
            anchor = replace(anchor, observation_sequence_id=anchor.observation_sequence_id + 1,
                movement_tick_id=11 + index, physics_state=state)
            airborne = VerifiedMotionRouteIntegrationTests.frame(world._world, state, 2 + index)
            self.assertFalse(airborne.body.is_on_ground)
            decision = executor.decide(airborne, state_anchor=anchor, input_ledger=ledger)
            self.assertIs(decision.state, ActionRouteState.RUNNING)
            if index == 0:
                with self.assertRaisesRegex(ContractViolation, "already active"):
                    executor.start(route.action_route, airborne)

    def test_background_worker_accepts_calibrated_jump_profile(self) -> None:
        fixture, jump = self.raised_fixture(), jump_profile()
        stamp = ObservationStamp(fixture.session, 2, 2, "test-clock", 100_000_000)
        fixture.world.observe_blocks(stamp, {
            (0, 1, z): BlockGeometry.full_cube("minecraft:grass_block")
            for z in (1, 2)
        })
        fixture.world.confirm_air(stamp, tuple(
            (0, y, z) for y in (2, 3, 4) for z in (1, 2)
        ))
        bounds = KnownMapBounds(0, 0, 1, 2, 0, 2, True, 1)
        builder = KnownMapSnapshotBuilder(fixture.world.view(), bounds)
        snapshot = builder.advance(fixture.world.view(), 10_000).snapshot
        request = SurfacePlanningRequest(
            1, "worker-jump", "upper-goal", 1, fixture.session.value,
            SurfaceNodeId(0, 0, 1, 0), SurfaceNodeId(0, 2, 2, 0),
        )
        worker = PlannerWorker()
        try:
            worker.submit_surface_snapshot(snapshot, ground_profile(), ActionProfiles({'jump_up': jump, 'step': step_profile()}), request)
            deadline = time.perf_counter() + 3
            result = None
            while result is None and time.perf_counter() < deadline:
                result = worker.poll_latest()
                time.sleep(.01)
            self.assertIsNotNone(result)
            self.assertIs(result.status, SurfacePlanningStatus.COMPLETE)
            self.assertTrue(any(type(edge) is SurfaceJumpUpEdge for edge in result.segments))
        finally:
            worker.close()


if __name__ == "__main__":
    unittest.main()
