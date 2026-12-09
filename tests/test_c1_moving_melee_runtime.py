import unittest
import re
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import patch

from scripts.c1_moving_melee_runtime import (
    C1B_NEGATIVE_INJECTIONS,
    _latency_summary,
    c1b_trial_plan,
    evaluate_c1b_positive,
    release_melee_trial,
    summarize_c1b_trials,
    validate_seed_receipt,
)


class C1MovingMeleeRuntimeTests(unittest.TestCase):
    def test_plan_freezes_twenty_unique_positives_and_ten_negatives(self):
        rows = c1b_trial_plan(21001)
        positives = [row for row in rows if row["classification"] == "positive"]
        negatives = [row for row in rows if row["classification"] == "negative"]
        self.assertEqual(len(positives), 20)
        self.assertEqual(len({(row["direction"], row["ai_seed"])
                              for row in positives}), 20)
        self.assertEqual({row["direction"] for row in positives},
                         {"north", "east", "south", "west"})
        self.assertEqual({row["injection"] for row in negatives},
                         set(C1B_NEGATIVE_INJECTIONS))
        self.assertEqual(len(negatives), 10)
        self.assertTrue(all(re.fullmatch(r"[a-z0-9-]{1,80}", row["trial_id"])
                            for row in rows))

    def test_positive_requires_every_frozen_completion_fact(self):
        trial = next(row for row in c1b_trial_plan(21001)
                     if row["classification"] == "positive"
                     and row["requires_engagement_position"])
        evidence = {
            "fixture_valid": True,
            "target_displacement_before_first_attack": 1.1,
            "target_displacement_during_engagement": 1.1,
            "confirmed_hits": 2,
            "reapproaches": 1,
            "engagement_position_uses": 1,
            "explicit_death": True,
            "attacks_after_death": 0,
            "player_health_delta": 0.0,
            "external_speed_change": 0.0,
            "terminal_state": "complete",
        }
        self.assertEqual(evaluate_c1b_positive(trial, evidence), ())
        for field, bad in (
            ("target_displacement_before_first_attack", .99),
            ("target_displacement_during_engagement", .99),
            ("confirmed_hits", 1),
            ("engagement_position_uses", 0), ("explicit_death", False),
            ("attacks_after_death", 1), ("player_health_delta", -.5),
            ("external_speed_change", .01), ("terminal_state", "failed"),
        ):
            changed = dict(evidence, **{field: bad})
            self.assertTrue(evaluate_c1b_positive(trial, changed), field)

        self.assertEqual(evaluate_c1b_positive(trial, dict(evidence, reapproaches=0)), ())

    def test_cleanup_waits_for_terminal_and_all_sources_to_release(self):
        class Driver:
            report = SimpleNamespace(terminal=False)
            runtime = SimpleNamespace(ordered_source_stats={"active_sources": 1})
            ticks = 0

            def cancel(self, profile, reason):
                self.report = SimpleNamespace(terminal=False)

            def tick(self, profile, deadline):
                self.ticks += 1
                self.report = SimpleNamespace(terminal=self.ticks >= 2)
                if self.ticks >= 2:
                    self.runtime.ordered_source_stats["active_sources"] = 0
                return object()

        driver = Driver()
        self.assertIsNone(release_melee_trial(driver, object(), "trial_end"))
        self.assertEqual(driver.ticks, 2)

    def test_cleanup_timeout_is_a_failure_and_terminal_source_leak_is_reported(self):
        driver = SimpleNamespace(
            report=SimpleNamespace(terminal=False),
            runtime=SimpleNamespace(ordered_source_stats={"active_sources": 1}),
            cancel=lambda *args: None,
            tick=lambda *args: object(),
        )
        self.assertEqual(release_melee_trial(driver, object(), "end", max_frames=2),
                         "melee_release_frame_budget_exhausted")
        driver.report.terminal = True
        self.assertEqual(release_melee_trial(driver, object(), "end"),
                         "terminal_melee_sources_still_registered")

    def test_real_navigation_cancel_releases_before_next_trial_registration(self):
        from mc2p.contracts.behavior import BehaviorProfileV0
        from mc2p.contracts.common import ContractViolation
        from mc2p.motion_nav.body_control import HandoffDisposition
        from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
        from mc2p.skills.moving_melee_driver import MovingMeleeDriver
        from tests.sim.c1_melee_jump import build_jump_case
        from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker

        trial = dict(trial_id="c1-release", start_position=dict(x=.5, y=64., z=.5),
                     target_position=dict(x=.5, y=64., z=5.5))
        case = build_jump_case(trial, (
            "fill -3 63 -3 3 63 16 minecraft:stone",
            "fill -3 64 -3 3 68 16 minecraft:air",
        ))
        self.addCleanup(case.close)
        for _ in range(5):
            case.tick()
        evaluate = case.session._supervisor.evaluate_quiescence
        def retain_body(*args, **kwargs):
            return replace(evaluate(*args, **kwargs), disposition=HandoffDisposition.RETAIN,
                           reason="test_release_pending")
        with patch.object(case.session._supervisor, "evaluate_quiescence", retain_body):
            case.driver.cancel(BehaviorProfileV0(), "first_trial_end")
            self.assertFalse(case.driver.report.terminal)
            self.assertGreater(case.runtime.ordered_source_stats["active_sources"], 0)
            with self.assertRaisesRegex(ContractViolation, "label already registered"):
                case.runtime.register_ordered_source("navigation-session")
        with patch("scripts.c1_moving_melee_runtime.time.perf_counter_ns",
                   side_effect=lambda: case.clock[0]):
            self.assertIsNone(release_melee_trial(case.driver, BehaviorProfileV0(), "end"))
        self.assertTrue(case.driver.report.terminal)
        self.assertEqual(case.runtime.ordered_source_stats["active_sources"], 0)
        session = NavigationSession("c1-next-trial", NavigationSessionProfiles.load(CONFIG),
            planner_worker=InlinePlannerWorker(), motion_worker=InlineMotionWorker(),
            observation_adapter=case.runtime.navigation_observation_adapter,
            clock_ns=lambda: case.clock[0])
        self.addCleanup(session.close)
        second = MovingMeleeDriver(case.runtime, session, clock_ns=lambda: case.clock[0])
        second.start(case.driver._target, case.clock[0])
        self.assertIsNotNone(second.approach_driver.source)
        with patch("scripts.c1_moving_melee_runtime.time.perf_counter_ns",
                   side_effect=lambda: case.clock[0]):
            self.assertIsNone(release_melee_trial(second, BehaviorProfileV0(), "second_end"))

    def test_fixture_invalid_is_separate_but_reachable_timeout_stays_in_denominator(self):
        rows = [
            {"classification": "positive", "fixture_valid": True, "passed": True},
            {"classification": "positive", "fixture_valid": True, "passed": False,
             "terminal_state": "timeout"},
            {"classification": "positive", "fixture_valid": False, "passed": False},
            {"classification": "negative", "fixture_valid": True, "passed": True},
        ]
        summary = summarize_c1b_trials(rows)
        self.assertEqual((summary["positive_passed"], summary["positive_total"]), (1, 2))
        self.assertEqual(summary["fixture_invalid"], 1)
        self.assertEqual((summary["negative_passed"], summary["negative_total"]), (1, 1))

    def test_seed_receipt_must_match_and_precede_first_ai_tick(self):
        trial = next(row for row in c1b_trial_plan(21001)
                     if row["classification"] == "positive")
        receipt = {
            "event": "spawned", "scenario_id": trial["trial_id"],
            "seed": trial["ai_seed"], "spawn_tick": 7, "seed_applied_tick": 7,
            "seed_applied_before_first_ai_tick": True,
        }
        self.assertTrue(validate_seed_receipt(trial, receipt))
        self.assertFalse(validate_seed_receipt(trial, dict(
            receipt, seed_applied_before_first_ai_tick=False)))
        self.assertFalse(validate_seed_receipt(trial, dict(receipt, seed=1)))

    def test_control_latency_uses_nearest_rank_over_all_frames(self):
        summary = _latency_summary(range(1, 101))
        self.assertEqual(summary, {
            "count": 100, "p50": 50.0, "p95": 95.0,
            "p99": 99.0, "max": 100.0,
        })


if __name__ == "__main__":
    unittest.main()
