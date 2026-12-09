"""D139：走下边缘时保持前进，窄落点仍须完整证明。"""
from dataclasses import replace
from itertools import pairwise
import math
import unittest
from unittest.mock import patch

from mc2p.motion_nav import motion_solver as solver
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp
from tests.motion_nav import test_continuous_descent as descent_cases


class DropWalkOffTests(unittest.TestCase):
    def test_delayed_five_block_drop_reaches_the_following_walk(self):
        from tests.motion_nav.test_motion_baseline_recovery import MotionBaselineRecoveryTests
        from tests.sim.runner import run

        scenario = MotionBaselineRecoveryTests().scenario(9)
        result = run(scenario)
        self.assertEqual(result.outcome, "success", result.reason)
        self.assertEqual(result.damage, 2.)
        self.assertFalse(result.violations)

        goal_x, landing_y, goal_z = scenario.goal
        landing_index = next((
            index for index, (before, after) in enumerate(pairwise(result.trace), 1)
            if before["action_kind"] == "ControlledDropSegment" and not before["on_ground"]
            and after["on_ground"] and after["position"][1] == landing_y
        ), None)
        self.assertIsNotNone(landing_index, "five-block drop did not land on the lower platform")

        # A lost input can make navigation re-anchor on a new route after landing.
        goal_xz = (goal_x, goal_z)
        self.assertTrue(any(
            after["action_kind"] == "WalkSegment" and after["sampled_input"]["forward"] > 0
            and before["on_ground"] and after["on_ground"]
            and before["position"][1] == after["position"][1] == landing_y
            and math.dist(after["position"][::2], goal_xz) < math.dist(before["position"][::2], goal_xz)
            for before, after in pairwise(result.trace[landing_index:])
        ), "did not walk toward the goal after landing")

    def fixture(self, height=1, boundary=None):
        anchor, world = descent_cases.world_and_anchor(direct_height=height)
        if boundary != "cliff":
            owner = world._world._owner
            blocks = {(0, 63 - height, z): BlockGeometry.full_cube("minecraft:stone")
                      for z in range(1, 7)}
            if boundary == "wall":
                blocks.update({(0, y, 2): BlockGeometry.full_cube("minecraft:stone")
                               for y in range(64 - height, 67)})
            owner.observe_blocks(ObservationStamp(anchor.session, 1, 10, "test", 0), blocks)
            world = solver.PhysicsWorldView(owner.view(), solver.JAVA_1_21_RULESET)
        request = descent_cases.ContinuousDescentTests().request(
            anchor, height, budget=TaskDamageBudget("walk-off", 2. if height > 3 else 0.),
            keep_moving=True)
        request = replace(request, execution_window=solver.CandidateExecutionWindow(11, 13),
                          landing=solver.LandingRegion(
                              .3, .7, 1.3, 1.45 if boundary else 4.7, 64. - height))
        return anchor, world, request

    def solve_pair(self, anchor, world, request):
        old_policy = replace(request.policy, templates=tuple(
            t for t in request.policy.templates if t.post_action_axis != 1))
        old = solver.solve_air_transition(anchor, world, replace(request, policy=old_policy))
        seen = []
        original = solver._rollout_air_template

        def record(*args, **kwargs):
            seen.append(args[3])
            return original(*args, **kwargs)

        with patch.object(solver, "_rollout_air_template", side_effect=record):
            new = solver.solve_air_transition(anchor, world, request)
        return old, new, seen

    def landing_speed(self, proof):
        index = next(i + 1 for i, events in enumerate(proof.step_events) if "landed" in events)
        return math.hypot(*proof.trajectory[index].velocity_blocks_per_tick[::2])

    def test_one_block_drop_keeps_forward_input_and_lands_with_speed(self):
        old, new, seen = self.solve_pair(*self.fixture())
        self.assertIs(old.status, solver.SolveStatus.SOLVED, old.reasons)
        self.assertIs(new.status, solver.SolveStatus.SOLVED, new.reasons)
        self.assertEqual(seen[-1].post_action_axis, 1)
        self.assertGreater(self.landing_speed(new.proof), .1)
        self.assertGreater(self.landing_speed(new.proof), self.landing_speed(old.proof) + .08)
        self.assertEqual(new.proof.maximum_expected_damage_points, 0.)
        departure = next(i + 1 for i, events in enumerate(new.proof.step_events)
                         if "left_ground" in events)
        self.assertTrue(all(command.movement.forward == 1
                            for command in new.proof.commands[:departure]))
        self.assertEqual(new.proof.commands[-1].movement.forward, 1)
        self.assertTrue(all(math.hypot(*state.velocity_blocks_per_tick[::2]) > .03
                            for state in new.proof.trajectory[1:]))

    def test_four_block_drop_proves_every_start_within_budget(self):
        old, new, _ = self.solve_pair(*self.fixture(height=4))
        self.assertIs(old.status, solver.SolveStatus.SOLVED, old.reasons)
        self.assertIs(new.status, solver.SolveStatus.SOLVED, new.reasons)
        self.assertEqual(new.proof.execution_window, solver.CandidateExecutionWindow(11, 13))
        self.assertLessEqual(new.proof.maximum_expected_damage_points, old.proof.maximum_expected_damage_points)
        for tick in (11, 12, 13):
            with self.subTest(start_tick=tick):
                variant = new.proof.start_variant(tick)
                self.assertIsNotNone(variant)
                self.assertLessEqual(solver._trajectory_damage_points(variant.trajectory), 2.)
                self.assertTrue(all(t.expected_damage_points <= 2. for t in variant.fallback_tails))

    def test_four_block_drop_keeps_the_original_stopping_commands(self):
        anchor, world, request = self.fixture(height=4)
        request = replace(request, walk_off_first_all_drop_heights=False)
        old, new, seen = self.solve_pair(anchor, world, request)
        self.assertIs(old.status, solver.SolveStatus.SOLVED, old.reasons)
        self.assertIs(new.status, solver.SolveStatus.SOLVED, new.reasons)
        self.assertNotEqual(seen[-1].post_action_axis, 1)
        self.assertEqual(new.proof.commands, old.proof.commands)
        self.assertEqual(new.proof.trajectory, old.proof.trajectory)
        self.assertEqual(new.proof.maximum_expected_damage_points,
                         old.proof.maximum_expected_damage_points)

    def test_four_block_drop_tries_forward_template_first_by_default(self):
        anchor, world, request = self.fixture(height=4)
        self.assertTrue(request.walk_off_first_all_drop_heights)
        _, result, seen = self.solve_pair(anchor, world, request)
        self.assertIs(result.status, solver.SolveStatus.SOLVED, result.reasons)
        self.assertEqual(seen[0].pre_action_forward_ticks, 0)
        self.assertEqual(seen[0].post_action_axis, 1)
        self.assertLessEqual(result.proof.maximum_expected_damage_points, 2.)

    def test_four_block_drop_preserves_configured_order_when_disabled(self):
        anchor, world, request = self.fixture(height=4)
        request = replace(request, walk_off_first_all_drop_heights=False)
        with patch.object(solver, "_rollout_air_template",
                          side_effect=lambda anchor, world, request, template, **kwargs: template):
            attempted = tuple(solver._ranked_air_rollouts(anchor, world, request))
        self.assertEqual(attempted, request.policy.templates)

    def test_walk_off_option_survives_worker_transport_and_changes_request_digest(self):
        import json
        import pickle
        from mc2p.motion_nav.motion_worker import GapMotionSolveJob
        from mc2p.motion_nav.prepared_motion_proof import canonical_motion_bytes, canonical_motion_digest

        anchor, world, request = self.fixture(height=4)
        digests = set()
        for enabled in (False, True):
            with self.subTest(enabled=enabled):
                selected = replace(request, walk_off_first_all_drop_heights=enabled)
                job = GapMotionSolveJob("walk-off", 1, anchor, world, selected)
                restored = pickle.loads(pickle.dumps(job, protocol=5))
                self.assertEqual(restored.request, selected)
                canonical = canonical_motion_bytes(restored.request)
                self.assertIs(json.loads(canonical)["walk_off_first_all_drop_heights"], enabled)
                digests.add(canonical_motion_digest(restored.request))
        self.assertEqual(len(digests), 2)

    def test_landing_sight_does_not_change_drop_search_order_and_stays_within_budget(self):
        from tests.sim.continuity_courses import all_courses, course_scene
        from tests.sim.runner import LatencyMotionWorker, Scenario, run

        course = next(course for course in all_courses() if course.name == "drop-4-budget")
        submit = LatencyMotionWorker.submit
        for require_sight in (False, True):
            with self.subTest(require_landing_sight=require_sight):
                requests = []

                def capture(worker, job):
                    if type(job.request) is solver.AirTransitionSolveRequest:
                        requests.append(job.request)
                    return submit(worker, job)

                options = {"require_landing_sight": True} if require_sight else {}
                with patch.object(LatencyMotionWorker, "submit", capture):
                    result = run(Scenario(
                        course.name, course_scene(course), course.start, course.goal,
                        yaw_degrees=course.yaw_degrees, max_ticks=600,
                        damage_points=course.damage_budget, **options,
                    ), motion_factory=LatencyMotionWorker)
                self.assertEqual(result.outcome, "success", result.reason)
                self.assertFalse(result.violations)
                self.assertLessEqual(result.damage, course.damage_budget)
                self.assertTrue(requests)
                self.assertTrue(all(request.walk_off_first_all_drop_heights is True
                                    for request in requests))

    def test_wall_and_cliff_keep_the_proved_stopping_behavior(self):
        for boundary in ("wall", "cliff"):
            with self.subTest(boundary=boundary):
                old, new, _ = self.solve_pair(*self.fixture(boundary=boundary))
                self.assertIs(old.status, solver.SolveStatus.SOLVED, old.reasons)
                self.assertIs(new.status, old.status, new.reasons)
                # 短前向模板可生成与旧模板完全相同的停住命令。
                self.assertEqual(new.proof.commands, old.proof.commands)
                self.assertLessEqual(self.landing_speed(new.proof), .01)
                self.assertEqual(new.proof.maximum_expected_damage_points, 0.)
                self.assertFalse(any(s.horizontal_collision for s in new.proof.trajectory))
                for tick in (11, 12, 13):
                    variant = new.proof.start_variant(tick)
                    self.assertIsNotNone(variant)
                    self.assertTrue(new.proof.landing.contains(variant.exit_state))


if __name__ == "__main__":
    unittest.main()
