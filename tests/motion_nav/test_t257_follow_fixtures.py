"""T257 sprint-following scenarios and normal-player Fabric inputs."""
from __future__ import annotations

import math
import unittest

from mc2p.contracts.action_v1 import MovementV1
from tests.sim import known_world_following as following
from tests.sim.runner import lane


class SprintFollowingFixtureTests(unittest.TestCase):
    def scenario(self, name):
        return following.SPRINT_SCENARIO_BY_NAME[name]

    def test_original_catalog_stays_at_twenty_one(self):
        # D170 (T366 §4.3) adds pillar_wait_resume to SCENARIOS (21 -> 22).
        self.assertEqual(len(following.SCENARIOS), 22)
        self.assertFalse(set(following.SPRINT_SCENARIO_BY_NAME)
                         & set(following.SCENARIO_BY_NAME))

    def test_straight_speeds_last_at_least_eight_seconds_and_then_stop(self):
        for name, speed in (("straight_5_0", 5.0), ("sprint_5_6", 5.6)):
            with self.subTest(name=name):
                scenario = self.scenario(name)
                self.assertGreaterEqual(scenario.move_ticks, 160)
                self.assertTrue(scenario.in_scope_speed)
                for tick in range(1, scenario.move_ticks + 1):
                    self.assertAlmostEqual(math.hypot(*scenario.target_velocity(tick)[::2]) * 20,
                                           speed)
                self.assertEqual(scenario.target_velocity(scenario.move_ticks + 1), (0., 0., 0.))
                self.assertLess(scenario.target_position(scenario.move_ticks)[2], 71.)

    def test_lag_starts_eight_blocks_away_and_moves_immediately(self):
        scenario = self.scenario("lag_start_8")
        target = scenario.target_position(0)
        self.assertAlmostEqual(math.hypot(target[0] - .5, target[2] - .5), 8.)
        self.assertAlmostEqual(math.hypot(*scenario.target_velocity(1)[::2]) * 20, 4.3)

    def test_sprint_doorway_reuses_the_original_geometric_path(self):
        scenario = self.scenario("sprint_doorway")
        original = following.SCENARIO_BY_NAME["doorway_turn"]
        for sprint_tick, walk_tick in ((160, 160), (196, 250), (228, 330)):
            self.assertEqual(scenario.target_position(sprint_tick),
                             original.target_position(walk_tick))
        for tick in range(161, scenario.move_ticks + 1):
            self.assertAlmostEqual(math.hypot(*scenario.target_velocity(tick)[::2]) * 20, 5.)

    def test_walk_run_stop_has_fixed_schedule_and_an_abrupt_stop(self):
        scenario = self.scenario("walk_run_stop")
        self.assertEqual(scenario.move_ticks, 267)
        self.assertEqual(scenario.target_velocity(160), (0., 0., 0.))
        for tick, speed in ((161, 2.), (260, 2.), (261, 5.6), (scenario.move_ticks, 5.6)):
            self.assertAlmostEqual(math.hypot(*scenario.target_velocity(tick)[::2]) * 20, speed)
        self.assertEqual(scenario.target_velocity(scenario.move_ticks + 1), (0., 0., 0.))

    def test_food_fixture_changes_physics_and_both_observation_fields(self):
        scenario = self.scenario("straight_5_0")
        backend = following.FollowingBackend(
            [100_000_000], lane([[63]] * 12, width=5).with_floor(),
            (.5, 64., .5), scenario=scenario, robot_food_points=10,
            robot_food_drop_tick=3, robot_food_points_after_drop=9,
        )
        self.assertEqual(backend.state.food_points, 10)
        backend.enable_target_motion()
        for target_tick, expected in ((0, 10), (1, 10), (2, 10), (3, 9), (4, 9)):
            if target_tick:
                backend.advance(MovementV1())
            snapshot = backend.observation()
            self.assertEqual(backend.target_tick, target_tick)
            self.assertEqual(backend.state.food_points, expected)
            self.assertEqual(snapshot.self_state.value.food_points, expected)
            self.assertEqual(snapshot.food_points.value, expected)


class FabricSprintFollowingFixtureTests(unittest.TestCase):
    def api(self):
        from scripts import f1_known_world_following_fabric as api
        return api

    def test_leader_holds_forward_and_sprint_then_releases(self):
        api = self.api()
        scenario = api.SCENARIO_BY_ID["straight_sprint"]
        self.assertEqual(scenario.direction, "forward")
        self.assertEqual(scenario.move_ticks, 30)
        for tick in range(scenario.move_ticks):
            self.assertEqual(api.target_movement(scenario, tick),
                             MovementV1(forward=1, sprint=True))
        for tick in range(scenario.move_ticks, scenario.total_ticks):
            self.assertEqual(api.target_movement(scenario, tick), MovementV1())

    def test_sprint_run_fits_the_fixture_and_has_a_stable_window(self):
        api = self.api()
        scenario = api.SCENARIO_BY_ID["straight_sprint"]
        maximum_z = api.TARGET_START[2] + scenario.move_ticks * 5.7 / 20
        self.assertLess(maximum_z + .3, 16.)
        self.assertFalse(scenario.stable_tick(9))
        self.assertTrue(scenario.stable_tick(10))
        self.assertTrue(scenario.stable_tick(30))
        self.assertFalse(scenario.stable_tick(31))
        plan = scenario.as_plan()
        self.assertTrue(plan["target_sprint"])
        self.assertEqual(plan["stable_warmup_ticks"], 10)
        self.assertEqual(plan["target_speed_blocks_per_second"], 5.6)

    def test_original_fabric_cases_keep_their_declared_plan_fields(self):
        api = self.api()
        for scenario in api.SCENARIOS:
            if scenario.identifier == "straight_sprint":
                continue
            with self.subTest(scenario=scenario.identifier):
                plan = scenario.as_plan()
                self.assertNotIn("target_sprint", plan)
                self.assertNotIn("stable_warmup_ticks", plan)
                self.assertNotIn("target_speed_blocks_per_second", plan)
                self.assertFalse(scenario.stable_tick(39))


if __name__ == "__main__":
    unittest.main()
