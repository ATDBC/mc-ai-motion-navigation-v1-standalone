"""Frozen C1-C real-damage plan and result accounting."""
from types import SimpleNamespace
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.motion_nav.async_work import AsyncAdmissionDisposition
from scripts.c1_external_motion_runtime import (
    C1C_NEGATIVE_INJECTIONS,
    _append_motion_observation,
    _await_controlled_attack,
    _fixture_commands,
    _cleanup_trial,
    _run_negative,
    controlled_attack_due,
    c1c_trial_plan,
    evaluate_c1c_positive,
    recovery_application_latency_ms,
    run_c1_external_motion_runtime,
    selected_retired_route,
    summarize_c1c_trials,
    validate_c1c_seed_receipt,
    wait_after_fast_poll,
)


class C1ExternalMotionRuntimeTests(unittest.TestCase):
    def test_gc_freeze_is_enabled_by_default_and_can_be_disabled(self):
        for value, enabled in ((None, True), ("0", False)):
            with self.subTest(value=value), patch.dict(os.environ):
                if value is None:
                    os.environ.pop("MC2P_C1C_GC_FREEZE", None)
                else:
                    os.environ["MC2P_C1C_GC_FREEZE"] = value
                with patch("scripts.c1_external_motion_runtime._run_c1_external_motion_runtime") as run:
                    run_c1_external_motion_runtime(
                        None, None, "episode", Path("."), 1, world_seed=21001,
                        code_hashes={}, fixture_writer=None, fixture_events=Path("fixtures.jsonl"),
                    )
                self.assertEqual(run.call_args.kwargs["gc_policy"].enabled, enabled)

    def test_controlled_attack_waits_for_the_requested_server_application(self):
        with TemporaryDirectory() as directory:
            events = Path(directory) / "events.jsonl"
            events.write_text(
                '{"event":"controlled_attack","scenario_id":"trial-a",'
                '"success":true}\n',
                encoding="utf-8",
            )

            row = _await_controlled_attack(
                events, "trial-a", 1, time.perf_counter_ns() + 1_000_000_000,
            )

        self.assertIsNotNone(row)
        self.assertTrue(row["success"])

    def test_route_becomes_stale_only_after_transition_frame_finishes(self):
        source_id = "navigation-session/test/7"
        selected = source_id + "/movement/41"
        retired_sources: set[str] = set()

        # This input was selected before the returned observation revealed
        # damage, so the transition frame itself is still causally valid.
        self.assertFalse(selected_retired_route(selected, retired_sources))

        retired_sources.add(source_id)
        self.assertTrue(selected_retired_route(selected, retired_sources))

    def test_fast_poll_yields_but_completed_control_does_not(self):
        with patch('scripts.c1_external_motion_runtime.time.sleep') as sleep:
            wait_after_fast_poll(None)
            sleep.assert_called_once_with(.01)
            wait_after_fast_poll(SimpleNamespace())
            sleep.assert_called_once_with(.01)

    def test_recovery_latency_uses_client_application_clock(self):
        result = SimpleNamespace(
            decision=SimpleNamespace(action=SimpleNamespace(request_sequence_id=7)),
            backend_result=SimpleNamespace(receipt=SimpleNamespace(
                input_applications=(SimpleNamespace(
                    request_sequence_id=7, sampled_at_jvm_ns=1_075_000_000,
                ),),
            )),
        )

        self.assertEqual(recovery_application_latency_ms(1_000_000_000, result), 75.0)
        self.assertIsNone(recovery_application_latency_ms(
            1_100_000_000, result,
        ))

    def test_child_event_observation_is_inserted_in_causal_order_once(self):
        def snapshot(sequence, tick, hurt, health):
            return SimpleNamespace(
                sequence_id=sequence,
                self_state=SimpleNamespace(value=SimpleNamespace(
                    movement_tick_id=tick,
                    hurt_animation_ticks=hurt,
                    health_points=health,
                )),
            )

        rows = []
        _append_motion_observation(rows, snapshot(10, 10, 0, 20.0))
        _append_motion_observation(rows, snapshot(12, 12, 8, 17.0))
        _append_motion_observation(rows, snapshot(11, 11, 9, 20.0))
        _append_motion_observation(rows, snapshot(11, 11, 9, 20.0))

        self.assertEqual([row["sequence_id"] for row in rows], [10, 11, 12])

    def test_fixture_reset_heals_player_without_modifying_player_nbt(self):
        commands = _fixture_commands(c1c_trial_plan(21001)[0])

        self.assertIn(
            "effect give MC2PProbe minecraft:instant_health 1 10 true",
            commands,
        )
        self.assertIn(
            "item replace entity MC2PProbe weapon.mainhand with minecraft:diamond_sword",
            commands,
        )
        self.assertFalse(any("data modify entity MC2PProbe Health" in command
                             for command in commands))

    def test_only_eight_external_handoff_fixtures_have_a_one_block_ledge(self):
        ledges = {
            trial["injection"] for trial in c1c_trial_plan(21001)
            if "fill -10 99 -10 10 99 -1 minecraft:air replace" in _fixture_commands(trial)
        }
        self.assertEqual(ledges, set(C1C_NEGATIVE_INJECTIONS) - {
            "route_deviation_without_damage", "missing_or_regressed_hurt_evidence",
        })

    def test_trial_cleanup_releases_nonterminal_driver_and_always_removes_fixture(self):
        events = []

        class Driver:
            report = SimpleNamespace(terminal=False)
            runtime = SimpleNamespace(ordered_source_stats={"active_sources": 1})

            def cancel(self, profile, reason):
                events.append(("cancel", profile, reason))

            def tick(self, profile, deadline):
                events.append(("release",))
                self.report = SimpleNamespace(terminal=True)
                self.runtime.ordered_source_stats["active_sources"] = 0
                return object()

        profile = BehaviorProfileV0()
        trial = {"trial_id": "negative-target-death-during-recovery"}
        _cleanup_trial(
            Driver(), profile, trial,
            lambda commands, current: events.append(("fixture", commands, current)),
        )

        self.assertEqual(events[0], ("cancel", profile, "c1c_trial_end"))
        self.assertEqual(events[1], ("release",))
        self.assertEqual(events[2], (
            "fixture",
            ("mc2p_c1_remove negative-target-death-during-recovery",),
            trial,
        ))

    def test_old_plan_negative_rejects_async_result_and_old_controls_after_handoff(self):
        from tests.sim.c1_melee_jump import build_jump_case

        trial = dict(trial_id="negative-late-old-plan", injection="late_old_plan",
                     start_position=dict(x=.5, y=64., z=.5),
                     target_position=dict(x=.5, y=64., z=6.5))
        case = build_jump_case(trial, (
            "fill -12 62 -12 12 62 24 minecraft:stone",
            "fill -12 63 0 12 63 24 minecraft:stone",
            "fill -12 63 -12 12 63 -1 minecraft:air",
            "fill -12 64 -12 12 72 24 minecraft:air",
        ))
        self.addCleanup(case.close)
        driver, session = case.driver, case.session
        commands, recovery_frames = [], []
        tick = driver.tick

        def record_recovery_frame(*args):
            recovering = driver.recovery_driver is not None
            source = None if not recovering else driver.recovery_driver.source
            result = tick(*args)
            if recovering and result is not None:
                recovery_frames.append((source, result))
            return result

        def fixture_writer(issued, row):
            self.assertIs(row, trial)
            self.assertIsNotNone(driver.approach_driver.source)
            commands.extend(issued)
            case.backend.perturbations.knockbacks[case.backend.movement_tick + 1] = (0., -1., .4)
            case.backend.apply_damage(2.)

        clock = SimpleNamespace(perf_counter_ns=lambda: case.clock[0], sleep=lambda _: None)
        with patch("scripts.c1_external_motion_runtime.time", clock), \
                patch.object(driver, "tick", side_effect=record_recovery_frame), \
                patch.object(session, "update_goal", wraps=session.update_goal) as update, \
                patch.object(session, "propose", wraps=session.propose) as propose:
            passed, reason = _run_negative(
                case.runtime, driver, trial, BehaviorProfileV0(),
                case.clock[0] + 10_000_000_000, fixture_writer,
            )

        self.assertEqual((passed, reason), (True, "late_old_plan_rejected"))
        self.assertEqual(commands, ["mc2p_c1_strike negative-late-old-plan negative_setup"])
        self.assertEqual(update.call_args.args[:2], ("jump-goal", 2))
        self.assertIsNone(propose.call_args.args[1])
        record = session._ensure_planning_coordinator().last_admission
        self.assertIs(record.disposition, AsyncAdmissionDisposition.DISCARDED_LATE)
        self.assertEqual(record.identity.task_id, "jump-task")
        self.assertTrue(recovery_frames)
        source, frame = recovery_frames[0]
        movement = dict(frame.decision.selected_intents)["movement"]
        self.assertTrue(movement.startswith(source.source_id + "/"), movement)
        self.assertIsNone(session._supervisor.route)
        self.assertEqual(driver.report.state, "cancelled")
        self.assertEqual(case.runtime.ordered_source_stats["active_sources"], 0)

    def test_plan_freezes_twenty_staged_positives_and_ten_negatives(self):
        rows = c1c_trial_plan(21001)
        positives = [row for row in rows if row["classification"] == "positive"]
        negatives = [row for row in rows if row["classification"] == "negative"]
        self.assertEqual(len(positives), 20)
        self.assertEqual(len(negatives), 10)
        self.assertEqual({row["injection"] for row in negatives},
                         set(C1C_NEGATIVE_INJECTIONS))
        self.assertEqual({row["direction"] for row in positives},
                         {"north", "east", "south", "west"})
        counts = {}
        for row in positives:
            counts[row["damage_stage"]] = counts.get(row["damage_stage"], 0) + 1
            self.assertEqual(row["damage_mode"], "real")
            self.assertEqual(row["maximum_recovery_ticks"], 40)
            self.assertEqual(row["maximum_external_motion_events"], 4)
        self.assertEqual(counts, {
            "pursuing": 8,
            "aim_or_cooldown": 4,
            "attack_submitted": 4,
            "post_recovery_rehit": 4,
        })
        self.assertEqual({row["attack_trigger"] for row in positives},
                         {"controlled_vanilla_attack"})

    def test_controlled_attack_is_due_only_in_the_declared_phase(self):
        own = SimpleNamespace(hurt_animation_ticks=0, is_on_ground=True)
        pursuing = SimpleNamespace(
            state="pursuing", attack_submissions=0,
            external_recoveries_completed=0,
        )
        aiming = SimpleNamespace(
            state="striking", attack_submissions=0,
            external_recoveries_completed=0,
        )
        submitted = SimpleNamespace(
            state="striking", attack_submissions=1,
            external_recoveries_completed=0,
        )
        recovered = SimpleNamespace(
            state="pursuing", attack_submissions=1,
            external_recoveries_completed=0, continuous_recoveries_completed=1,
        )

        self.assertTrue(controlled_attack_due("pursuing", pursuing, own, 0))
        self.assertFalse(controlled_attack_due("pursuing", aiming, own, 0))
        self.assertTrue(controlled_attack_due("aim_or_cooldown", aiming, own, 0))
        self.assertTrue(controlled_attack_due("attack_submitted", submitted, own, 0))
        self.assertTrue(controlled_attack_due("post_recovery_rehit", pursuing, own, 0))
        self.assertTrue(controlled_attack_due("post_recovery_rehit", recovered, own, 1))
        self.assertFalse(controlled_attack_due(
            "post_recovery_rehit", recovered,
            SimpleNamespace(hurt_animation_ticks=0, is_on_ground=False), 1,
        ))
        self.assertFalse(controlled_attack_due(
            "post_recovery_rehit", recovered,
            SimpleNamespace(hurt_animation_ticks=3), 1,
        ))
        self.assertFalse(controlled_attack_due("post_recovery_rehit", recovered, own, 2))

    def test_real_damage_seed_receipt_is_required(self):
        trial = c1c_trial_plan(21001)[0]
        receipt = {
            "event": "spawned", "scenario_id": trial["trial_id"],
            "seed": trial["ai_seed"], "spawn_tick": 12,
            "seed_applied_tick": 12,
            "seed_applied_before_first_ai_tick": True,
            "damage_mode": "real",
        }
        self.assertTrue(validate_c1c_seed_receipt(trial, receipt))
        self.assertFalse(validate_c1c_seed_receipt(
            trial, dict(receipt, damage_mode="isolated")
        ))

    def test_positive_requires_real_recovery_and_declared_stage(self):
        trial = next(row for row in c1c_trial_plan(21001)
                     if row["damage_stage"] == "post_recovery_rehit")
        evidence = {
            "fixture_valid": True,
            "observed_damage_stage": "post_recovery_rehit",
            "controlled_attack_requests": 2,
            "controlled_attack_successes": 2,
            "real_damage_events": 2,
            "damage_transitions": 2,
            "external_motion_events": 2,
            "external_recoveries_completed": 0,
            "continuous_recoveries_completed": 2,
            "flat_knockback_admission_rate": 1.0,
            "external_recovery_fallbacks": 0,
            "landing_to_effective_move_ticks": [0, 0],
            "maximum_recovery_elapsed_ticks": 20,
            "parallel_recovery_owners": 0,
            "stale_route_takeovers": 0,
            "duplicate_attacks": 0,
            "reanchors": 1,
            "explicit_death": True,
            "terminal_state": "complete",
        }
        self.assertEqual(evaluate_c1c_positive(trial, evidence), ())
        for field, bad in (
            ("observed_damage_stage", "pursuing"),
            ("controlled_attack_requests", 1),
            ("controlled_attack_successes", 1),
            ("real_damage_events", 1),
            ("damage_transitions", 1),
            ("external_motion_events", 1),
            ("continuous_recoveries_completed", 0),
            ("flat_knockback_admission_rate", .5),
            ("external_recovery_fallbacks", 1),
            ("landing_to_effective_move_ticks", [0, 1]),
            ("maximum_recovery_elapsed_ticks", 41),
            ("parallel_recovery_owners", 1),
            ("stale_route_takeovers", 1),
            ("duplicate_attacks", 1),
            ("reanchors", 0),
            ("explicit_death", False),
            ("terminal_state", "timeout"),
        ):
            self.assertTrue(evaluate_c1c_positive(trial, dict(evidence, **{field: bad})), field)

    def test_reachable_timeout_remains_in_positive_denominator(self):
        summary = summarize_c1c_trials((
            {"classification": "positive", "fixture_valid": True, "passed": True},
            {"classification": "positive", "fixture_valid": True, "passed": False,
             "terminal_state": "timeout"},
            {"classification": "positive", "fixture_valid": False, "passed": False},
            {"classification": "negative", "fixture_valid": True, "passed": True},
        ))
        self.assertEqual((summary["positive_passed"], summary["positive_total"]), (1, 2))
        self.assertEqual(summary["fixture_invalid"], 1)


if __name__ == "__main__":
    unittest.main()
