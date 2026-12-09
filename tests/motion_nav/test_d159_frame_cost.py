from contextlib import nullcontext
from dataclasses import asdict, replace
from functools import partial
import json
import time
import unittest
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.observation import Vec3V0
from mc2p.motion_nav import support_surfaces
from mc2p.motion_nav.geometry import query_support
from mc2p.motion_nav.goal_motion import GoalMotion
from mc2p.motion_nav.goal_observation import evaluate_observed_goal
from mc2p.motion_nav.navigation_session import NavigationSession
from mc2p.motion_nav.support_surfaces import (
    HorizontalRegion, StandableRegionDiagnostics, SupportSurface, SurfaceNodeId,
    standable_region_in_goal,
)
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, CellFact, CellKnowledge, WorldQueryCache, WorldSessionId, WorldView,
)
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.moving_melee_driver import MovingMeleeFrameTiming
from mc2p.skills.stand_policy import extend_moving_goal
from mc2p.skills.standoff import StandoffHeight
from scripts.c1_moving_melee_runtime import summarize_c1b_trials
from tests.motion_nav import test_d157_follow_gaze as follow_fixture
from tests.motion_nav.test_navigation_session import _gap_session, _goal
from tests.motion_nav.test_world_knowledge_geometry import stamp
from tests.sim.melee_gauge import build_case
from tests.sim.runtime_faults import TRACK


class D159FrameCostTests(unittest.TestCase):
    def test_flat_standable_region_matches_the_grid_field_for_field(self):
        session = WorldSessionId("standable-region")
        observed = stamp(session, 1, 1)
        air = CellFact(CellKnowledge.AIR, observed)
        stone = BlockGeometry.full_cube("minecraft:stone")
        floor = CellFact(CellKnowledge.BLOCK, observed, stone)
        facts = {(x, y, z): floor if y == 63 else air
                 for x in range(-2, 4) for y in range(60, 67) for z in range(-2, 4)}
        face = SupportSurface(
            SurfaceNodeId(0, 0, 64, 0), (.5, 64., .5),
            HorizontalRegion(-.45, -.45, 1.45, 1.45), 1.,
            ("minecraft:stone",), ((-2, 63, -2), (0, 63, 0)),
        )
        goal = Aabb(-.4, 63.95, -.35, 1.4, 64.05, 1.35)
        slab = BlockGeometry("minecraft:stone_slab", "boxes", (Aabb(0, 0, 0, 1, .5, 1),))
        carpet = BlockGeometry("minecraft:white_carpet", "boxes", (Aabb(0, 0, 0, 1, .0625, 1),))
        snow = BlockGeometry("minecraft:snow", "boxes", (Aabb(0, 0, 0, 1, .125, 1),))
        for name, changed, options in (
            ("flat", {}, {}),
            ("incoming", {}, {"connection_from": (-2., 64., .85)}),
            ("hole", {(1, 63, 1): air}, {}),
            ("slab", {(1, 63, 1): slab}, {}),
            ("carpet", {(1, 64, 1): carpet}, {}),
            ("thin_snow", {(1, 64, 1): snow}, {}),
            ("wall", {(1, 64, 1): stone}, {}),
            ("unknown", {(1, 64, 1): CellFact(CellKnowledge.UNKNOWN)}, {}),
            ("disallowed", {}, {"allowed_materials": frozenset({"minecraft:dirt"})}),
            ("full_fraction", {}, {"minimum_support_fraction": 1.}),
        ):
            with self.subTest(name=name):
                view = WorldView.detached(session, 0, 0, facts | {
                    cell: CellFact(CellKnowledge.BLOCK, observed, value)
                    if isinstance(value, BlockGeometry) else value
                    for cell, value in changed.items()
                })
                diagnostics = StandableRegionDiagnostics()
                expected = standable_region_in_goal(view, face, goal, diagnostics=diagnostics, **options)
                with patch.object(support_surfaces, "_largest_valid_subrectangle",
                                  wraps=support_surfaces._largest_valid_subrectangle) as grid:
                    actual = standable_region_in_goal(view, face, goal, **options)
                    if name in ("flat", "incoming"):
                        grid.assert_not_called()
                self.assertEqual(actual, expected)
                self.assertEqual(json.dumps(asdict(actual)), json.dumps(asdict(expected)))
                self.assertGreater(diagnostics.cell_count, 1)
                if name in ("flat", "incoming"):
                    self.assertEqual(diagnostics.valid_cell_count, diagnostics.cell_count)

    def test_proposal_cache_is_limited_to_its_frame_and_world(self):
        session, frame, _ = _gap_session()
        self.addCleanup(session.close)
        world = frame.world
        sequence = frame.body.sequence_id

        def check(*args, **kwargs):
            cache = WorldQueryCache.for_proposal(world, sequence)
            self.assertIs(cache, session._query_cache_for(frame))
            self.assertIsNone(WorldQueryCache.for_proposal(world, sequence + 1))
            projected = WorldView.detached(frame.session, 0, 0, {})
            self.assertIsNone(WorldQueryCache.for_proposal(projected, sequence))
            return cache

        with patch.object(session, "_propose", side_effect=check):
            cache = session.propose(frame, None, 1)
        self.assertIsNone(WorldQueryCache.for_proposal(world, sequence))
        self.assertIsNot(session._query_cache_for(replace(frame)), cache)

    def test_moving_goal_extension_uses_supplied_surface_status(self):
        session, frame, _ = _gap_session()
        self.addCleanup(session.close)
        goal = _goal((.5, 64., .5))
        motion = GoalMotion((.5, 64., .5), (.1, 0., 0.), 1, 2)
        original = frame.world.cell((0, 63, 0))
        calls = []

        def stand_status(candidate):
            self.assertEqual(frame.world.cell((0, 63, 0)), original)
            calls.append(candidate)
            return "available"

        coverage = extend_moving_goal(
            goal, Vec3V0(.5, 64., .5), motion,
            target_x=5., target_z=.5, speed=.1, tangent=(1., 0.), trail=None,
            stand_distance=2.5, height=StandoffHeight.AT_STAND,
            surface_status=stand_status,
        )
        self.assertEqual((coverage.region.min_x + coverage.region.max_x) / 2, 2.5)
        self.assertEqual(len(calls), 1)

    def test_aabb_translation_preserves_coordinate_and_volume_validation(self):
        body = Aabb(-.5, 1., 0., .5, 2., 1.)
        self.assertEqual(body.moved(1, -.5, -2), Aabb(.5, .5, -2., 1.5, 1.5, -1.))
        for invalid in (float("inf"), float("nan"), True, "1"):
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ContractViolation, "displacement"):
                body.moved(invalid, 0, 0)
        with self.assertRaisesRegex(ContractViolation, "positive volume"):
            body.moved(1.e30, 0, 0)
        with self.assertRaisesRegex(ContractViolation, "coordinate"):
            Aabb(1., 1., 0., 1.7e308, 2., 1.).moved(1.7e308, 0, 0)

    def test_cached_geometry_keeps_section_and_evidence_expiration(self):
        session, frame, _ = _gap_session()
        self.addCleanup(session.close)
        view = frame.world
        owner = view._owner
        query = WorldQueryCache(view)
        result = query_support(frame.body.body_box, view, query_cache=query)
        query.store_point_result("support", result)
        with patch.object(type(view), "_validate_section", autospec=True) as validate:
            self.assertIs(query.point_result("support"), result)
            query.validate_for(view)
            validate.assert_not_called()
        with self.assertRaises(ContractViolation):
            view.validate_sections(((0, 3, 0.0),))
        owner.confirm_air(stamp(view.session, 2, 2), ((64, 64, 64),))
        self.assertIs(query.point_result("support"), result)
        position = (0, 63, 0)
        owner.observe_blocks(stamp(view.session, 3, 3), {position: owner.view().cell(position).block})
        with self.assertRaisesRegex(ContractViolation, "world view expired after section changed"):
            query.point_result("support")
        with self.assertRaisesRegex(ContractViolation, "world view expired after section changed"):
            view.cell(position)

    def test_observed_goal_reuses_exact_value_by_frame_goal_and_risk(self):
        session, frame, _ = _gap_session()
        self.addCleanup(session.close)
        goal = _goal(frame.body.position)
        with patch("mc2p.motion_nav.navigation_session.evaluate_observed_goal",
                   wraps=evaluate_observed_goal) as observed:
            first = session._evaluate_observed_goal(frame, goal)
            self.assertEqual(session._evaluate_observed_goal(frame, replace(goal)), first)
            self.assertEqual(observed.call_count, 1)
            session._evaluate_observed_goal(replace(frame), goal)
            session._evaluate_observed_goal(frame, _goal((0.5, 64., 2.5)))
            session._evaluate_observed_goal(frame, goal)
            session._task_damage_budget = replace(session._task_damage_budget, risk_policy_id="trial")
            session._evaluate_observed_goal(frame, goal)
            self.assertEqual(observed.call_count, 5)

    def test_surface_memo_reuses_facts_and_preserves_diagnostics(self):
        session, frame, _ = _gap_session()
        self.addCleanup(session.close)
        # Use a new frame identity so prior fixture setup leaves the memo cold.
        frame = replace(frame)
        goal = _goal(frame.body.position)
        other_goal = _goal((0.5, 64., 1.5))
        expected_details, first_details, replayed_details = {}, {}, {}
        expected = session._surface_for_goal(frame, goal, diagnostics=expected_details)
        with patch.object(session, "_surface_for_goal", wraps=session._surface_for_goal) as surface:
            self.assertEqual(session._cached_surface_for_goal(
                frame, goal, diagnostics=first_details), expected)
            session._cached_surface_for_goal(frame, other_goal)
            self.assertEqual(session._cached_surface_for_goal(
                frame, replace(goal), diagnostics=replayed_details), expected)
            self.assertEqual(surface.call_count, 2)
            cache = surface.call_args_list[0].kwargs["query_cache"]
            self.assertIs(surface.call_args_list[1].kwargs["query_cache"], cache)
            session._cached_surface_for_goal(replace(frame), goal)
            self.assertIsNot(surface.call_args.kwargs["query_cache"], cache)
        self.assertEqual(first_details, expected_details)
        self.assertEqual(replayed_details, expected_details)
        frame.world._owner.invalidate(
            stamp(frame.session, 3, 3), ((0, 63, 0),))
        with self.assertRaisesRegex(ContractViolation, "world view expired after section changed"):
            session._cached_surface_for_goal(frame, goal)

    def test_follow_inputs_are_equivalent_with_frame_memos(self):
        def run():
            case = follow_fixture.FollowGazeTests()
            setup = case.case
            runtimes = []

            def capture_runtime(*args, **kwargs):
                fixture = setup(*args, **kwargs)
                runtimes.append(fixture[1])
                return fixture

            try:
                with patch.object(case, "case", side_effect=capture_runtime):
                    frames, driver = case.run_scene(follow_fixture.flat_visible_turn())
                actions = [payload["decision"].action
                           for kind, payload in runtimes[0]._trace.records
                           if kind == "step" and payload.get("decision") is not None]
                self.assertTrue(actions)
                return frames, actions, driver.navigation.session.report.state
            finally:
                case.doCleanups()

        def uncached_surface(session, frame, goal, *, diagnostics=None):
            return session._surface_for_goal(frame, goal, diagnostics=diagnostics)

        def uncached_observed(session, frame, goal):
            return evaluate_observed_goal(frame, goal, session._task_damage_budget.risk_policy_id)

        with patch.object(NavigationSession, "_cached_surface_for_goal", uncached_surface), \
             patch.object(NavigationSession, "_evaluate_observed_goal", uncached_observed):
            expected = run()
        self.assertEqual(run(), expected)

    def test_melee_timing_partitions_real_frames_without_changing_inputs(self):
        def run(measured):
            case = build_case("walk_2_0")
            self.addCleanup(case.close)
            driver, runtime = case.driver, case.runtime
            driver.start(CombatTargetV1("task", "goal", 1, case.backend.episode, TRACK), case.clock[0])
            timing = MovingMeleeFrameTiming()
            rows, decisions = [], []
            with timing.track_driver(driver) if measured else nullcontext():
                for _ in range(80):
                    if driver.report.terminal:
                        break
                    phase = driver.report.state
                    timing.reset()
                    before_backend = runtime.backend_elapsed_ns_total
                    started = time.perf_counter_ns()
                    result = driver.tick(BehaviorProfileV0(), case.clock[0] + 3_000_000_000)
                    elapsed = time.perf_counter_ns() - started
                    backend = runtime.backend_elapsed_ns_total - before_backend
                    if measured:
                        parts = timing.components_ms(elapsed - backend, backend)
                        self.assertTrue(all(value >= 0 for value in parts.values()), parts)
                        self.assertAlmostEqual(sum(parts.values()), (elapsed - backend) / 1e6)
                        rows.append({"phase_before": phase, **parts})
                    action = None if result is None or result.decision is None else result.decision.action
                    decisions.append((driver.report, action))
            return decisions, rows

        expected, _ = run(False)
        actual, frames = run(True)
        self.assertEqual(actual, expected)
        self.assertTrue(any(row["strike_ms"] > 0 for row in frames))
        self.assertTrue(any(row["reach_prepare_ms"] > 0 for row in frames))
        phases = summarize_c1b_trials([{"control_frame_diagnostics": frames}])[
            "control_frame_diagnostics"]
        self.assertEqual(phases["all"]["observe_ms"]["count"], len(frames))
        self.assertGreater(phases["striking"]["observe_ms"]["count"], 0)
        self.assertGreater(phases["pursuing"]["observe_ms"]["count"], 0)

    def test_nested_timers_assign_each_interval_once(self):
        now = 0
        timing = MovingMeleeFrameTiming(clock_ns=lambda: now)

        def spend(ms):
            nonlocal now
            now += ms * 1_000_000

        def prepare():
            spend(3)
            timing.measure("runtime_outside_backend_ms", spend, 5)
            spend(1)

        def strike():
            spend(2)
            timing.measure("reach_prepare_ms", prepare)
            spend(4)

        def observe():
            spend(1)
            timing.measure("stand_update_ms", spend, 2)

        timing.measure("observe_ms", observe)
        timing.measure("strike_ms", strike)
        spend(2)
        self.assertEqual(timing.components_ms(now - 3_000_000, 3_000_000), {
            "observe_ms": 1.0, "stand_update_ms": 2.0,
            "reach_prepare_ms": 4.0, "strike_ms": 6.0,
            "runtime_outside_backend_ms": 2.0, "other_driver_ms": 2.0,
        })
