"""Behavior checks for the deterministic melee gauge's simulated game."""
import json
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import ActionSnapshotV1, MovementV1
from mc2p.contracts.report import ExecutionReportV0, ExecutionStatusV0, FailureCodeV0, FailureV0
from mc2p.skills.external_motion_recovery_driver import ExternalMotionRecoveryDriver
from tests.sim.melee_gauge import (
    MeleeGaugeBackend, SCENARIOS, START, TARGET, build_case, gauge_scene, run_scenario,
    scenario_definition, script_position,
)
from tests.sim.backend import Perturbations


class MeleeGaugeFixtureTests(unittest.TestCase):
    def test_driver_exception_records_control_state_and_last_timing_frame(self):
        case = build_case("still")
        def failing_tick(*args, **kwargs):
            case.backend.free_tick()
            raise ValueError("driver exception probe")
        case.driver.tick = failing_tick
        with patch("tests.sim.melee_gauge.build_case", return_value=case):
            result = run_scenario("still", measure=True)
        exception = result["exception"]
        self.assertEqual(exception["type"], "ValueError")
        self.assertEqual(exception["message"], "driver exception probe")
        self.assertIn("failing_tick", exception["traceback"])
        self.assertEqual(exception["elapsed_tick"], 1)
        self.assertEqual(exception["movement_tick"], 2)
        self.assertEqual(exception["runtime_state"], "ready")
        self.assertEqual(exception["source_evidence"], result["summary"]["source_evidence"])
        self.assertEqual(set(exception["source_evidence"]), {
            "ordered_source_stats", "navigation_has_owned_body_control", "approach_source",
            "strike_source", "recovery_source", "gaze_source",
        })
        self.assertEqual(result["summary"]["state"], "failed")
        self.assertEqual(result["summary"]["reason"], "driver_exception")
        self.assertFalse(result["summary"]["passed"])
        self.assertFalse(result["summary"]["terminal"])
        self.assertEqual(result["frames"][-1]["elapsed_tick"], 1)
        self.assertEqual(len(result["timings_ns"]), 1)
        timing = result["timings_ns"][0]
        self.assertEqual(timing["elapsed_tick"], 1)
        self.assertGreater(timing["driver_tick_ns"], 0)
        self.assertEqual(timing["driver_preparation_and_bookkeeping_ns"], timing["driver_tick_ns"])
        json.dumps(result, allow_nan=False)

    def test_runtime_failure_records_typed_cause_and_unavailable_stack(self):
        case = build_case("still")
        failure = FailureV0(FailureCodeV0.DEADLINE_EXCEEDED, "deadline probe", True,
                           "runtime", '{"exception_type":"TimeoutError"}')
        report = ExecutionReportV0("report-probe", "task-probe", case.backend.episode,
            1, ExecutionStatusV0.TIMED_OUT, "runtime_failure", 0., (), None, None,
            failure=failure)
        def runtime_failure():
            case.trace.write("step_failure", {"report": report})
        case.runtime.step = runtime_failure
        def tick_with_runtime_failure(*args, **kwargs):
            case.backend.free_tick()
            case.runtime.step()
        case.driver.tick = tick_with_runtime_failure
        with patch("tests.sim.melee_gauge.build_case", return_value=case):
            result = run_scenario("still")
        self.assertEqual(result["exception"]["type"], "RuntimeStepException")
        self.assertEqual(result["exception"]["cause_type"], "TimeoutError")
        self.assertIsNone(result["exception"]["traceback"])
        self.assertEqual(result["exception"]["elapsed_tick"], 1)
        self.assertEqual(result["summary"]["reason"], "driver_exception")
        self.assertFalse(result["summary"]["terminal"])
        self.assertEqual(result["summary"]["report"]["state"], "pursuing")
        json.dumps(result, allow_nan=False)

    def test_robot_recovery_receives_bounded_live_owner_lease(self):
        leases = []
        original_tick = ExternalMotionRecoveryDriver.tick
        def recording_tick(driver, profile, owner_deadline_ns):
            leases.append((driver._clock(), owner_deadline_ns))
            return original_tick(driver, profile, owner_deadline_ns)
        with patch.object(ExternalMotionRecoveryDriver, "tick", recording_tick):
            result = run_scenario("robot_knockback")
        self.assertTrue(leases, result["summary"])
        for now_ns, deadline_ns in leases:
            self.assertGreater(deadline_ns, now_ns)
            self.assertLessEqual(deadline_ns - now_ns, 3_000_000_000)
        self.assertEqual(result["summary"]["robot_damage"], 2.)
        self.assertGreaterEqual(result["summary"]["report"]["external_motion_events"], 1)
        self.assertGreater(result["summary"]["elapsed_tick"], 25)
        if result["exception"] is not None:
            self.assertNotEqual(result["exception"]["message"],
                                "external recovery owner lease is unbounded")

    def test_expired_v3_request_reports_java_deadline_reason(self):
        backend = self.backend()
        action = ActionSnapshotV1(backend.episode, 1, backend.sequence,
                                  backend.clock[0] + 50_000_000)
        response = backend.step(action, backend.clock[0] + 500_000_000)
        self.assertEqual(response.receipt.status, "rejected")
        self.assertEqual(response.receipt.reason, "deadline_exceeded")

    def backend(self, scenario="still"):
        backend = MeleeGaugeBackend(
            [100_000_000], gauge_scene(scenario), START,
            scenario=scenario, action_timing_v3=True,
        )
        self.addCleanup(backend.close)
        return backend

    def near_target(self, backend):
        backend.target = (START[0], START[1], START[2] + 2.)

    def test_cooldown_recovers_in_thirteen_ticks_and_is_observed(self):
        backend = self.backend()
        self.near_target(backend)
        backend.attack_target()
        self.assertEqual(backend.cooldown, 0.)
        for _ in range(12):
            backend.advance(MovementV1())
        self.assertAlmostEqual(backend.cooldown, .96)
        self.assertAlmostEqual(
            backend.observation().self_state.value.attack_cooldown, .96,
        )
        backend.advance(MovementV1())
        self.assertEqual(backend.cooldown, 1.)

    def test_damage_scales_with_current_cooldown(self):
        for cooldown, damage in ((0., 1.), (.5, 2.), (1., 5.)):
            with self.subTest(cooldown=cooldown):
                backend = self.backend()
                self.near_target(backend)
                backend.cooldown = cooldown
                backend.attack_target()
                self.assertAlmostEqual(backend.target_health, 20. - damage)
                self.assertEqual(backend.cooldown, 0.)

    def test_invulnerability_blocks_damage_until_tenth_tick(self):
        backend = self.backend()
        self.near_target(backend)
        backend.attack_target()
        self.assertEqual(backend.target_health, 15.)
        backend.cooldown = 1.
        backend.attack_target()
        self.assertEqual(backend.target_health, 15.)
        for _ in range(9):
            backend.advance(MovementV1())
        self.near_target(backend)
        backend.cooldown = 1.
        backend.attack_target()
        self.assertEqual(backend.target_health, 15.)
        backend.advance(MovementV1())
        self.near_target(backend)
        backend.cooldown = 1.
        backend.attack_target()
        self.assertEqual(backend.target_health, 10.)

    def test_knockback_moves_target_along_attack_direction(self):
        backend = self.backend()
        self.near_target(backend)
        before = backend.target
        backend.attack_target()
        self.assertAlmostEqual(backend.target[0], before[0])
        self.assertAlmostEqual(backend.target[2] - before[2], .4)

    def test_knockback_remains_on_script_on_following_tick(self):
        backend = self.backend()
        self.near_target(backend)
        backend.attack_target()
        backend.advance(MovementV1())
        expected = script_position("still", 1)
        self.assertEqual(backend.target[0], expected[0])
        self.assertAlmostEqual(backend.target[2], expected[2] + .4)

    def test_death_is_reported_after_health_reaches_zero(self):
        backend = self.backend()
        self.near_target(backend)
        backend.target_health = 5.
        backend.attack_target()
        self.assertEqual(backend.target_health, 0.)
        self.assertTrue(backend.observation().tracked_entity.value.is_dead)

    def test_miss_spends_cooldown_without_damage(self):
        backend = self.backend()
        backend.attack_target()
        self.assertEqual(backend.target_health, 20.)
        self.assertEqual(backend.cooldown, 0.)

    def test_scenario_names_are_complete_and_unique(self):
        self.assertEqual(len(SCENARIOS), len(set(SCENARIOS)))
        self.assertEqual(set(SCENARIOS), {
            "still", "walk_1_0", "walk_2_0", "flee_4_3", "circle_3",
            "approach_1_0", "hidden_memory", "start_no_vision",
            "authorization_denied", "lost_for_good", "robot_knockback", "flee_then_stop",
            "unreachable_wait", "lost_search",
        })
        for name in SCENARIOS:
            with self.subTest(name=name):
                self.assertIsInstance(scenario_definition(name), dict)

    def test_linear_scripts_use_declared_blocks_per_second(self):
        for name, speed in (("walk_1_0", 1.), ("walk_2_0", 2.),
                            ("flee_4_3", 4.3), ("approach_1_0", -1.)):
            with self.subTest(name=name):
                start = script_position(name, 0)
                after_one_second = script_position(name, 20)
                self.assertEqual(after_one_second[0], start[0])
                self.assertEqual(after_one_second[1], START[1])
                self.assertAlmostEqual(after_one_second[2] - start[2], speed)

    def test_circle_stays_on_radius_three_around_robot_start(self):
        for tick in (0, 1, 20, 60, 100):
            with self.subTest(tick=tick):
                x, y, z = script_position("circle_3", tick)
                self.assertEqual(y, START[1])
                self.assertAlmostEqual(math.hypot(x - START[0], z - START[2]), 3.)
        self.assertNotEqual(script_position("circle_3", 0),
                            script_position("circle_3", 20))

    def test_nonmoving_scripts_hold_declared_locations(self):
        for name in ("still", "start_no_vision", "lost_for_good", "robot_knockback"):
            with self.subTest(name=name):
                for tick in (0, 5, 30, 600):
                    self.assertEqual(script_position(name, tick), TARGET)
        for tick in (0, 30, 600):
            self.assertEqual(script_position("authorization_denied", tick),
                             (4.5, 64., 4.5))

    def test_hidden_script_reaches_and_holds_behind_wall(self):
        for tick, expected in ((0, (.5, 64., 2.5)), (20, (.5, 64., 2.5)),
                               (30, (2.65, 64., 2.5)), (40, (4.8, 64., 2.5)),
                               (50, (4.8, 64., 4.65)), (60, (4.8, 64., 6.8)),
                               (600, (4.8, 64., 6.8))):
            with self.subTest(tick=tick):
                for actual, wanted in zip(script_position("hidden_memory", tick), expected):
                    self.assertAlmostEqual(actual, wanted)

    def test_approaching_target_stops_at_robot_start(self):
        self.assertEqual(script_position("approach_1_0", 120), START)
        self.assertEqual(script_position("approach_1_0", 600), START)

    def test_missing_start_vision_returns_on_tick_five(self):
        backend = self.backend("start_no_vision")
        initial = backend.observation()
        self.assertEqual(initial.perception.value.visible_entities, ())
        self.assertIsNotNone(initial.tracked_entity.value)
        for _ in range(5):
            backend.advance(MovementV1())
        self.assertEqual(len(backend.observation().perception.value.visible_entities), 1)

    def test_authorization_denied_is_physically_hidden_but_tracked(self):
        backend = self.backend("authorization_denied")
        observation = backend.observation()
        self.assertEqual(observation.perception.value.visible_entities, ())
        self.assertIsNotNone(observation.tracked_entity.value)
        point = (backend.target[0], backend.target[1] + 1., backend.target[2])
        self.assertFalse(backend._visible(backend._eye(), point,
                                         tuple(math.floor(v) for v in point)))

    def test_permanently_lost_target_reports_unavailable_without_death(self):
        backend = self.backend("lost_for_good")
        self.assertIsNotNone(backend.observation().tracked_entity.value)
        for _ in range(30):
            backend.advance(MovementV1())
        observation = backend.observation()
        self.assertEqual(observation.perception.value.visible_entities, ())
        self.assertIsNone(observation.tracked_entity.value)
        self.assertEqual(observation.tracked_entity.reason_code, "entity_unavailable")
        self.assertEqual(backend.target_health, 20.)

    def test_robot_hit_injects_velocity_damage_and_observed_source(self):
        backend = self.backend("robot_knockback")
        control = self.backend()
        backend.perturbations = Perturbations(impulses={26: (0., .4, -.4)})
        for _ in range(25):
            backend.advance(MovementV1())
            control.advance(MovementV1())
        self.assertEqual(backend.health, 18.)
        self.assertEqual(backend.damage_taken, 2.)
        self.assertAlmostEqual(backend.state.velocity_blocks_per_tick[1]
                               - control.state.velocity_blocks_per_tick[1], .4)
        self.assertAlmostEqual(backend.state.velocity_blocks_per_tick[2]
                               - control.state.velocity_blocks_per_tick[2], -.4)
        event = backend.observation().damage_events[-1]
        self.assertTrue(event.target_is_self)
        self.assertEqual(event.damage_type, "minecraft:mob_attack")
        self.assertFalse(event.source_is_self)

    def test_full_still_run_is_deterministic(self):
        first = run_scenario("still")
        second = run_scenario("still")
        self.assertIsNone(first["exception"])
        json.dumps(first, allow_nan=False)
        self.assertEqual(first, second)


if __name__ == "__main__":
    unittest.main()
