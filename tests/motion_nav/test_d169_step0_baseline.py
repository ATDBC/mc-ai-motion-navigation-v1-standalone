"""D169 step 0 budget and geometry regressions."""

from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from mc2p.contracts import observation_v3
from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.motion_risk import (
    RiskCommitEvidence, RiskCommitKind, TaskDamageBudget,
)
from mc2p.motion_nav.navigation_session import NavigationSession
from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter
from mc2p.motion_nav.world_model import CellKnowledge
from mc2p.skills.exploration_decisions import ExplorationDecisions
from tests.motion_nav.test_exploration_driver import _corner, _fail_once_with_active_route
from tests.sim import d169_scenes
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.explore_runner import run_exploration
from tests.sim.native_vision import NativeVisionBackend


class ExplorationDamageBudgetTests(unittest.TestCase):
    def test_default_zero_budget_reaches_bind_decide_and_continuation(self):
        self._assert_budget(TaskDamageBudget(), {})

    def test_budget_survives_continuation_with_previously_spent_damage(self):
        self._assert_budget(TaskDamageBudget("sim-budget", 2.0), {"damage_points": 2.0})

    def _assert_budget(self, authorized, runner_kwargs):
        bound, decisions, rebuilds = [], [], []
        worker = DeterministicExplorationSearchWorker()
        bind = ExplorationDecisions.bind
        decide = ExplorationDecisions.decide
        bind_search = worker.bind
        rebuild = NavigationSession.rebuild_same_task
        spent = 1.0 if runner_kwargs else 0.0
        remaining = TaskDamageBudget(authorized.risk_policy_id,
                                     authorized.maximum_expected_damage_points - spent)

        def record_bind(engine, *args, **kwargs):
            bound.append(kwargs.get("damage_budget"))
            return bind(engine, *args, **kwargs)

        def record_search_bind(world, task):
            bound.append(task.request_template.damage_budget)
            self.assertEqual(task.goal_state.risk_policy_id, authorized.risk_policy_id)
            return bind_search(world, task)

        def record_decision(engine, *args, session, **kwargs):
            ledger = session._risk_ledger
            self.assertEqual(ledger.budget, authorized)
            self.assertEqual(ledger.policy_revision, 0)
            decisions.append((session, session.remaining_damage_budget))
            return decide(engine, *args, session=session, **kwargs)

        def spend_before_failure(session):
            if not spent:
                return
            ledger = session._risk_ledger
            action = ledger.next_action_id()
            self.assertIsNotNone(ledger.reserve(action, spent, policy_revision=0).record)
            ledger.commit(action, RiskCommitEvidence(
                RiskCommitKind.OBSERVED_DEPARTURE, observation_sequence=1))
            ledger.settle(action, observed_damage_points=spent)

        def record_rebuild(session, session_id, evidence):
            successor = rebuild(session, session_id, evidence)
            self.assertIs(successor._risk_ledger, session._risk_ledger)
            self.assertEqual(successor.remaining_damage_budget, remaining)
            rebuilds.append(successor)
            return successor

        fail_once, injected = _fail_once_with_active_route(spend_before_failure)
        try:
            with patch.object(ExplorationDecisions, "bind", record_bind), \
                    patch.object(worker, "bind", record_search_bind), \
                    patch.object(ExplorationDecisions, "decide", record_decision), \
                    patch.object(NavigationSession, "rebuild_same_task", record_rebuild), \
                    patch("mc2p.skills.exploration_driver.ExplorationDriver.tick", fail_once):
                result = run_exploration(*_corner(), search_worker=worker, **runner_kwargs)
        finally:
            worker.close()

        self.assertEqual(result.result, "arrived", result.reason)
        self.assertEqual(result.same_task_continuations, 1)
        self.assertEqual(bound[:2], [authorized, authorized])
        self.assertEqual(decisions[0], (injected[0], authorized))
        self.assertIn((rebuilds[0], remaining), decisions)
        self.assertEqual(worker.requests[0].request_template.damage_budget, authorized)
        self.assertIn(remaining, [task.request_template.damage_budget for task in worker.requests[1:]])



class D169SceneTests(unittest.TestCase):
    def _backend(self, fixture, position=None):
        backend = NativeVisionBackend([0], fixture.scene, position or fixture.start,
                                      yaw_degrees=fixture.yaw_degrees)
        self.addCleanup(backend.close)
        return backend

    @staticmethod
    def _overlap(body, shape):
        body, shape = body.as_tuple(), shape.as_tuple()
        return all(body[i] < shape[i + 3] and shape[i] < body[i + 3] for i in range(3))

    def _assert_standable(self, backend, position):
        dx, dy, dz = (target - current for target, current
                      in zip(position, backend.state.position))
        box = backend.state.body_box.moved(dx, dy, dz)
        self.assertEqual(backend.world.support(box).status, QueryStatus.FEASIBLE)
        shapes = backend.world.shapes_for_sweep(box, (0., 0., 0.))
        self.assertFalse(shapes.missing_cells)
        self.assertFalse(any(self._overlap(box, shape) for shape in shapes.boxes), position)

    def test_six_scenes_have_supported_clear_endpoints_and_native_observations(self):
        for make in (d169_scenes.pit_side_slab, d169_scenes.diagonal_stairs_low_ceiling,
                     d169_scenes.consecutive_down_steps_release, d169_scenes.second_floor_same_xz,
                     d169_scenes.ridge_over_start_goal, d169_scenes.three_level_slope_b):
            fixture = make()
            with self.subTest(scene=fixture.name), patch.object(observation_v3, "SIM_FULL_VIEW_AIR", True):
                self.assertFalse(fixture.preload_map)
                backend = self._backend(fixture)
                self._assert_standable(backend, fixture.start)
                self._assert_standable(backend, fixture.goal)
                frame = NavigationObservationAdapter().ingest(backend.observation())
                self.assertEqual(frame.body.position, fixture.start)

    def test_slab_exit_has_lateral_speed_and_a_deep_adjacent_pit(self):
        fixture = d169_scenes.pit_side_slab()
        backend = self._backend(fixture)
        self._assert_standable(backend, (.5, 63.5, 2.5))
        self._assert_standable(backend, (1.5, 59., 2.5))
        self.assertGreaterEqual(63.5 - 59., 4.)
        self.assertTrue(all((1, y, 2) not in fixture.scene.solids for y in range(59, 64)))
        backend.state = replace(backend.state,
                                velocity_blocks_per_tick=fixture.start_velocity_blocks_per_tick)
        for _ in range(8):
            backend.advance(MovementV1(forward=1, sprint=True))
        self.assertGreater(backend.state.position[0], fixture.start[0])
        self.assertGreater(backend.state.position[2], 2.)
        self.assertEqual(backend.state.position[1], fixture.goal[1])

    def test_diagonal_approach_hits_low_ceiling_and_open_tread_can_be_walked(self):
        fixture = d169_scenes.diagonal_stairs_low_ceiling()
        blocked = self._backend(fixture)
        box = blocked.state.body_box.moved(1., .5, .75)
        self.assertTrue(any(self._overlap(box, shape)
                            for shape in blocked.world.collision_boxes((1, 66, 1))))
        for _ in range(12):
            blocked.advance(MovementV1(forward=1))
        self.assertEqual(blocked.state.position[1], fixture.start[1])
        self.assertTrue(blocked.state.horizontal_collision)
        clear = self._backend(fixture, (2.5, 64., .5))
        self._assert_standable(clear, (2.5, 65., 1.85))
        clear.advance(MovementV1(forward=1), look_yaw=45.)
        for _ in range(14):
            clear.advance(MovementV1(forward=1))
        self.assertEqual(clear.state.position[1], fixture.goal[1])
        self.assertGreater(clear.state.position[2], 2.)

    def test_snow_steps_can_be_entered_at_speed_and_released_between_edges(self):
        fixture = d169_scenes.consecutive_down_steps_release()
        backend = self._backend(fixture)
        for y, z in ((64.5, 1.5), (64.375, 2.5), (64.125, 4.5), (64., 6.5)):
            self._assert_standable(backend, (.5, y, z))
        for _ in range(12):
            backend.advance(MovementV1(forward=1, sprint=True))
            if backend.state.position[2] >= 2.35:
                break
        released_at_z = backend.state.position[2]
        self.assertGreaterEqual(released_at_z, 2.35)
        self.assertLess(released_at_z, 4.)
        for _ in range(20):
            backend.free_tick()
        self.assertGreater(backend.state.position[2], released_at_z)
        self.assertLess(backend.state.position[2], 4.)
        self.assertEqual(backend.state.position[1], 64.375)
        self.assertLess(math.hypot(*backend.state.velocity_blocks_per_tick[::2]), .001)

    def test_second_floor_has_blocked_vertical_line_and_step_by_step_access(self):
        fixture = d169_scenes.second_floor_same_xz()
        backend = self._backend(fixture)
        self.assertEqual(fixture.start[::2], fixture.goal[::2])
        self.assertEqual(fixture.goal[1] - fixture.start[1], 4.)
        x, _, z = map(math.floor, fixture.start)
        slab = backend.world.collision_boxes((x, 67, z))
        self.assertEqual([box.as_tuple() for box in slab], [(0., 67., 0., 1., 68., 1.)])
        observed = NavigationObservationAdapter().ingest(backend.observation()).world
        self.assertIs(observed.cell((x, 68, z)).knowledge, CellKnowledge.UNKNOWN)
        path = ([(.5, 64., z + .5) for z in range(9)]
                + [(x + .5, 64., 8.5) for x in range(1, 5)]
                + [(4.5, 68. - z // 2, z + .5) for z in reversed(range(8))]
                + [(x + .5, 68., .5) for x in reversed(range(4))])
        for position in path:
            self._assert_standable(backend, position)
        for a, b in zip(path, path[1:]):
            self.assertEqual(math.dist(a[::2], b[::2]), 1.)
            self.assertLessEqual(abs(a[1] - b[1]), 1.)

    def test_ridge_has_no_lower_crossing_and_a_continuous_step_route(self):
        fixture = d169_scenes.ridge_over_start_goal()
        backend = self._backend(fixture)
        solids = fixture.scene.solids
        start_y = fixture.start[1]
        self.assertEqual(start_y, fixture.goal[1])
        shell = {(x, z) for x in (-2, 2) for z in range(-2, 28)}
        shell.update((x, z) for x in range(-1, 2) for z in (-2, 27))
        self.assertTrue(all((x, y, z) in solids
                            for x, z in shell for y in range(57, 78)))
        for x in (-1, 0, 1):
            self.assertTrue(all((x, y, 14) in solids for y in range(57, 70)))
            self._assert_standable(backend, (x + .5, start_y + 6., 14.5))
        feet = [1 + max(y for x, y, column in solids if x == 0 and column == z)
                for z in range(26)]
        self.assertEqual(max(feet), start_y + 6.)
        self.assertTrue(all(abs(a - b) <= 1 for a, b in zip(feet, feet[1:])))
        for z, y in enumerate(feet):
            self._assert_standable(backend, (.5, y, z + .5))

    def test_slope_b_matches_the_three_t307_drops(self):
        fixture = d169_scenes.three_level_slope_b()
        backend = self._backend(fixture)
        for z, y in ((3, 64.), (4, 63.), (6, 63.), (7, 61.),
                     (9, 61.), (10, 60.), (15, 60.)):
            self._assert_standable(backend, (.5, y, z + .5))
