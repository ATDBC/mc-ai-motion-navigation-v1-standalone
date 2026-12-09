"""F1-D independent-Fabric plan and target-control gates."""
from __future__ import annotations

import ast
from dataclasses import asdict
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from mc2p.contracts.action_receipt import ClientInputApplicationV1
from mc2p.contracts.action_v1 import ActionSnapshotV1, MovementV1
from mc2p.contracts.intent_source import IntentSourceV1
from mc2p.motion_nav.execution_supervisor import BodyRouteValidation
from mc2p.motion_nav.navigation_session import (
    NavigationDiagnostics,
    NavigationSessionState,
)
from mc2p.motion_nav.route_validation import (
    ActiveRouteValidation,
    ActiveRouteValidationDisposition,
    ActiveRouteValidationIdentity,
    ActiveRouteValidationReason,
)
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.world_model import Aabb, WorldSessionId


ROOT = Path(__file__).resolve().parents[2]


class F1KnownWorldFollowingFabricTests(unittest.TestCase):
    def api(self):
        from scripts import f1_known_world_following_fabric as api
        return api

    def test_diagnostic_trace_constructor_keeps_primary_when_trace_rollback_fails(self):
        api = self.api()

        class Trace:
            def __init__(self, close_result=None, close_error=None):
                self.close_result = close_result
                self.close_error = close_error
                self.close_calls = 0

            def close(self):
                self.close_calls += 1
                if self.close_error is not None:
                    raise self.close_error
                return self.close_result

        cases = (
            (
                Trace(SimpleNamespace(
                    sealed=False, cleanup_failure="worker still alive",
                )),
                "formal trace rollback remained incomplete",
            ),
            (
                Trace(close_error=OSError("trace rollback failed")),
                "formal trace rollback also failed",
            ),
        )
        for trace, expected_note in cases:
            with self.subTest(expected_note=expected_note), TemporaryDirectory() as raw:
                with (
                    patch.object(api, "SegmentedTraceWriter", return_value=object()),
                    patch.object(api, "BoundedAsyncTraceWriter", return_value=trace),
                    patch.object(
                        api, "SegmentedJsonlWriter",
                        side_effect=RuntimeError("diagnostics construction failed"),
                    ),
                    self.assertRaisesRegex(
                        RuntimeError, "diagnostics construction failed",
                    ) as caught,
                ):
                    api.F1SegmentedDiagnosticTrace(
                        Path(raw), SimpleNamespace(),
                    )

                self.assertEqual(trace.close_calls, 1)
                self.assertTrue(any(
                    expected_note in note
                    for note in getattr(caught.exception, "__notes__", ())
                ))

    def test_f1_runner_diagnostics_json_round_trips_typed_route_validation(self):
        self.assertIn(
            "observation_sequence_id", BodyRouteValidation.__dataclass_fields__,
        )
        self.assertIn("route_validation", NavigationDiagnostics.__dataclass_fields__)
        identity = ActiveRouteValidationIdentity(
            "world", "route", 1, "request", "goal", 2, 3, None, 0,
        )
        incumbent = ActiveRouteValidation(
            ActiveRouteValidationDisposition.UNAFFECTED,
            ActiveRouteValidationReason.NO_INTERSECTION,
            identity,
            (),
        )
        route_validation = BodyRouteValidation(17, incumbent, None)
        diagnostics = NavigationDiagnostics(
            NavigationSessionState.EXECUTING,
            ("route_executor",),
            "running",
            "WalkSegment",
            0,
            3,
            2,
            "route",
            True,
            None,
            "running",
            None,
            0.0,
            0.0,
            0,
            0,
            "tracking_fixed_route",
            route_validation=route_validation,
        )

        source = (ROOT / "scripts/f1_known_world_following_fabric.py").read_text(
            encoding="utf-8",
        )
        self.assertIn('"diagnostics": asdict(diagnostics)', source)
        self.assertIn('"submitted_target_position"', source)
        persisted = json.loads(json.dumps(asdict(diagnostics)))
        self.assertEqual(persisted["route_validation"], {
            "observation_sequence_id": 17,
            "incumbent": {
                "disposition": "unaffected",
                "reason": "no_intersection",
                "identity": {
                    "world_session": "world",
                    "route_id": "route",
                    "route_revision": 1,
                    "source_request_id": "request",
                    "goal_id": "goal",
                    "goal_revision": 2,
                    "planning_generation": 3,
                    "work_identity": None,
                    "action_index": 0,
                },
                "affected_cells": [],
                "refreshed_dependencies": [],
                "missing_cells": [],
                "queries_used": 0,
                "current_action_affected": True,
            },
            "pending": None,
            "pending_optional": False,
        })

    def test_frozen_plan_uses_two_real_players_and_representative_scope(self):
        plan = self.api().frozen_plan()

        self.assertEqual(plan["seed"], 21001)
        self.assertEqual(plan["fixture_scenario"], "static")
        self.assertEqual(plan["roles"], {
            "robot": "MC2PFollower",
            "target_player": "MC2PLeader",
        })
        self.assertEqual(plan["starts"], {
            "robot": [.5, -60.0, .5],
            "target_player": [.5, -60.0, 6.5],
        })
        self.assertEqual(plan["target_speed_blocks_per_second"], 2.0)
        self.assertEqual(plan["sample_claim"], "representative_only")
        self.assertFalse(plan["permits_teleport_or_world_write"])
        self.assertEqual(
            [item["id"] for item in plan["scenarios"]],
            [
                "straight_2_0",
                "lateral_2_0",
                "move_stop_800_resume_2_0",
                "normal_cancel_2_0",
                "first_input_late_one_tick_2_0",
                "straight_sprint",
            ],
        )
        stopped = plan["scenarios"][2]
        self.assertEqual(stopped["pause_ticks"], 800)
        self.assertEqual(stopped["pause_seconds"], 40.0)

    def test_every_quality_scenario_has_a_measurable_stable_window(self):
        api = self.api()

        counts = {
            scenario.identifier: sum(
                scenario.stable_tick(completed_tick)
                for completed_tick in range(1, scenario.total_ticks + 1)
            )
            for scenario in api.SCENARIOS
            if scenario.cancel_tick is None
        }

        self.assertTrue(all(count > 0 for count in counts.values()), counts)
        self.assertEqual(counts["move_stop_800_resume_2_0"], 27)

    def test_target_controls_are_bounded_real_player_inputs(self):
        api = self.api()
        pattern = tuple(api.TARGET_MOVEMENT_PATTERN)
        self.assertEqual(len(pattern), 11)
        self.assertEqual(sum(pattern), 5)

        straight = api.SCENARIO_BY_ID["straight_2_0"]
        lateral = api.SCENARIO_BY_ID["lateral_2_0"]
        stopped = api.SCENARIO_BY_ID["move_stop_800_resume_2_0"]
        for tick in range(straight.total_ticks):
            movement = api.target_movement(straight, tick)
            self.assertIs(type(movement), MovementV1)
            self.assertFalse(movement.jump)
            self.assertFalse(movement.sneak)
            self.assertFalse(movement.sprint)
            self.assertEqual(movement.strafe, 0)
        self.assertTrue(any(
            api.target_movement(straight, tick).forward == 1
            for tick in range(straight.move_ticks)
        ))
        self.assertTrue(all(
            api.target_movement(lateral, tick).forward == 0
            for tick in range(lateral.total_ticks)
        ))
        self.assertTrue(any(
            api.target_movement(lateral, tick).strafe == 1
            for tick in range(lateral.move_ticks)
        ))
        self.assertTrue(all(
            api.target_movement(stopped, tick) == MovementV1()
            for tick in range(stopped.move_ticks,
                              stopped.move_ticks + stopped.pause_ticks)
        ))
        self.assertTrue(any(
            api.target_movement(stopped, tick) != MovementV1()
            for tick in range(stopped.move_ticks + stopped.pause_ticks,
                              stopped.motion_end_tick)
        ))

    def test_static_gate_has_no_legacy_follower_or_world_mutation(self):
        path = ROOT / "scripts/f1_known_world_following_fabric.py"
        source = path.read_text("utf-8")
        tree = ast.parse(source)
        imported = {
            alias.name
            for node in ast.walk(tree)
            if isinstance(node, (ast.Import, ast.ImportFrom))
            for alias in node.names
        }
        self.assertFalse(any("follow_scenarios" in name for name in imported))
        for forbidden in (
            "RuleFollower", "PlaygroundFollower", "navigation_controller",
            "fixture_writer", '"tp ', "setblock", "fill ",
        ):
            self.assertNotIn(forbidden, source)

    def test_target_controller_uses_one_ordered_runtime_source(self):
        api = self.api()

        class Runtime:
            def __init__(self):
                self.observation = SimpleNamespace(
                    episode_id="f1-episode", sequence_id=7,
                )
                self.cancelled = []
                self.unregistered = []

            def register_ordered_source(self, label):
                self.label = label
                return IntentSourceV1(
                    "0" * 32, "f1-episode", 0, 1,
                    "ordered/" + "0" * 32 + "/0/1",
                )

            def cancel_source(self, source_id):
                self.cancelled.append(source_id)
                return ()

            def unregister_ordered_source(self, source):
                self.unregistered.append(source)
                return ()

        runtime = Runtime()
        controller = api.TargetPlayerController(runtime)
        moving = controller.proposal(
            MovementV1(forward=1), api.time.perf_counter_ns() + 1_000_000_000,
        )
        neutral = controller.proposal(
            MovementV1(), api.time.perf_counter_ns() + 1_000_000_000,
        )
        controller.close()

        self.assertEqual(runtime.label, "f1-target-player")
        self.assertEqual(len(moving.intents), 1)
        self.assertEqual(moving.intents[0].intent.movement,
                         MovementV1(forward=1))
        self.assertEqual(neutral.intents, ())
        self.assertEqual(len(runtime.cancelled), 2)
        self.assertEqual(runtime.unregistered, [controller.source])

    def test_preflight_smoke_writes_plan_without_starting_host(self):
        api = self.api()
        with TemporaryDirectory() as directory:
            output = Path(directory) / "preflight.json"
            report = api.preflight(output, check_assets=False)

            self.assertTrue(report["passed"], report)
            self.assertTrue(output.is_file())
            self.assertFalse((Path(directory) / "server").exists())
            self.assertEqual(report["processes_started"], 0)
            self.assertEqual(report["formal_chain"], (
                "PlayerRuntimeV1->RuntimeNavigationDriver->"
                "KnownWorldFollowDriver"
            ))
            self.assertEqual(report["trace_format"], "segmented_jsonl")
            quality = next(
                item for item in report["checks"]
                if item["name"] == "quality_scenarios_have_stable_samples"
            )
            self.assertTrue(quality["passed"])
            self.assertEqual(
                quality["sample_counts"]["move_stop_800_resume_2_0"], 27,
            )

    def test_smoke_summary_requires_every_host_check_and_clean_close(self):
        api = self.api()
        host = SimpleNamespace(
            cleanup_failures=[],
            checks=[
                {"name": "owned_ports_released", "passed": True},
                {"name": "MC2PFollower:time_attribution", "passed": False},
            ],
        )

        checks, failures = api.smoke_evidence_gates(host)

        self.assertFalse(all(item["passed"] for item in checks))
        self.assertEqual(failures, [{
            "kind": "host_check_failed",
            "name": "MC2PFollower:time_attribution",
        }])

        host.cleanup_failures = [{"client": "MC2PLeader", "error": "close"}]
        checks, failures = api.smoke_evidence_gates(host)
        self.assertFalse(checks[-1]["passed"])
        self.assertEqual(failures[-1], {
            "kind": "cleanup_failure",
            "detail": {"client": "MC2PLeader", "error": "close"},
        })

    def _passing_scenario_data(self):
        return {
            "samples": [
                {
                    "tick": 1,
                    "robot_position": [0.0, 64.0, 0.0],
                    "target_position": [0.0, 64.0, 2.5],
                    "stable": True,
                    "target_speed_blocks_per_second": 2.0,
                },
                {
                    "tick": 2,
                    "robot_position": [0.0, 64.0, .1],
                    "target_position": [0.0, 64.0, 2.6],
                    "stable": True,
                    "target_speed_blocks_per_second": 2.0,
                },
            ],
            "response_frames": [{
                "movement_tick": 1,
                "position": [0.0, 64.0, .1],
                "driver_state": "running",
                "source_bound": True,
                "goal_satisfied": True,
                "goal_revision": 2,
                "goal_revision_requests": [{
                    "revision": 2, "movement_tick": 0,
                }],
                "goal_position": [0.0, 64.0, 2.5],
                "applied_movement": {"forward": 0, "strafe": 0},
            }],
            "response_start_tick": 0,
            "response_start_position": [0.0, 64.0, 0.0],
            "initial_raw_distance_blocks": 2.5,
            "accepted_revisions": 2,
            "rejected_revisions": 0,
            "planning_submissions": 2,
            "target_actual_input_ticks": 2,
            "robot_actual_input_ticks": 1,
            "task_recoveries": 0,
            "safety_violations": [],
            "terminal_session_state": "cancelled",
            "terminal_driver_state": "cancelled",
            "source_released": True,
            "cancel_requested": True,
            "cancel_tail_ticks": 1,
            "late_input_evidence": None,
            "update_status_counts": {"revised": 1},
        }

    def test_scenario_summary_uses_matching_satisfaction_and_f1_gates(self):
        api = self.api()
        data = self._passing_scenario_data()
        report = api.summarize_scenario(
            api.SCENARIO_BY_ID["straight_2_0"], data,
            host_checks=[{"name": "time", "passed": True}],
            cleanup_failures=[],
        )

        self.assertTrue(report["passed"], report)
        self.assertEqual(report["revision_response_details"], [{
            "revision": 2,
            "response_ticks": 1,
            "end": "effective",
            "evidence": "satisfied",
        }])
        self.assertEqual(report["revision_response_p95_ticks"], 1)
        self.assertEqual(report["planning_submissions_per_accepted_revision"], 1.0)
        self.assertEqual(report["stable_excess_lag"]["p95_blocks"], 0.0)
        self.assertEqual(report["gates"]["target_speed"], True)
        self.assertIsNone(report["gates"]["revision_response"])
        self.assertIsNone(report["gates"]["late_input"])

    def test_only_straight_response_is_reported_without_a_gate(self):
        api = self.api()
        data = self._passing_scenario_data()
        data["response_frames"][0]["goal_revision_requests"][0]["movement_tick"] = -5
        straight = api.summarize_scenario(
            api.SCENARIO_BY_ID["straight_2_0"], data,
            host_checks=[{"name": "time", "passed": True}], cleanup_failures=[],
        )
        lateral = api.summarize_scenario(
            api.SCENARIO_BY_ID["lateral_2_0"], data,
            host_checks=[{"name": "time", "passed": True}], cleanup_failures=[],
        )
        self.assertGreater(straight["revision_response_p95_ticks"], 5)
        self.assertIsNone(straight["gates"]["revision_response"])
        self.assertFalse(lateral["gates"]["revision_response"])

    def test_lag_uses_resume_distance(self):
        api = self.api()
        data = self._passing_scenario_data()
        for row in data["samples"]:
            row["target_position"] = [0., 64., 3.4]
        report = api.summarize_scenario(
            api.SCENARIO_BY_ID["straight_2_0"], data,
            host_checks=[{"name": "time", "passed": True}], cleanup_failures=[],
        )
        self.assertEqual(report["stable_excess_lag"]["mean_blocks"], 0.)
        self.assertTrue(report["gates"]["stable_lag"])

    def test_sprint_summary_uses_its_declared_target_speed(self):
        api = self.api()
        data = self._passing_scenario_data()
        for row in data["samples"]:
            row["target_speed_blocks_per_second"] = 5.6
        report = api.summarize_scenario(
            api.SCENARIO_BY_ID["straight_sprint"], data,
            host_checks=[{"name": "time", "passed": True}], cleanup_failures=[],
        )
        self.assertTrue(report["gates"]["target_speed"])
        self.assertTrue(report["passed"], report)

    def test_scenario_summary_rejects_quiescent_satisfied_stopping_hold(self):
        api = self.api()
        data = self._passing_scenario_data()
        data["samples"][0].update({
            "session": {
                "state": "stopping",
                "observed_goal_status": "satisfied",
                "reach_policy": "keep_active_on_reach",
                "route_id": None,
            },
            "diagnostics": {
                "handoff": {"disposition": "quiescent"},
                "controller_ids": [],
                "active_waits": [],
                "body_control_activities": [],
                "pending_route_id": None,
            },
        })

        report = api.summarize_scenario(
            api.SCENARIO_BY_ID["straight_2_0"], data,
            host_checks=[{"name": "time", "passed": True}],
            cleanup_failures=[],
        )

        self.assertFalse(report["passed"])
        self.assertFalse(report["gates"]["satisfied_idle_lifecycle"])
        self.assertEqual(report["satisfied_idle_stopping_ticks"], [1])

        data["samples"][0]["cancellation_requested"] = True
        cancelled = api.summarize_scenario(
            api.SCENARIO_BY_ID["normal_cancel_2_0"], data,
            host_checks=[{"name": "time", "passed": True}],
            cleanup_failures=[],
        )
        self.assertTrue(cancelled["gates"]["satisfied_idle_lifecycle"])
        self.assertEqual(cancelled["satisfied_idle_stopping_ticks"], [])
        self.assertTrue(cancelled["passed"], cancelled)

    def test_cancel_scope_ignores_capability_metrics_but_not_cleanup(self):
        api = self.api()
        data = self._passing_scenario_data()
        data.update(
            samples=[], planning_submissions=99,
            accepted_revisions=1, response_frames=[],
        )
        report = api.summarize_scenario(
            api.SCENARIO_BY_ID["normal_cancel_2_0"], data,
            host_checks=[{"name": "time", "passed": True}],
            cleanup_failures=[],
        )
        self.assertTrue(report["passed"], report)
        for name in ("target_speed", "stable_lag", "final_within_standoff_band",
                     "planning_ratio", "revision_response", "late_input"):
            self.assertIsNone(report["gates"][name])

        failed = api.summarize_scenario(
            api.SCENARIO_BY_ID["normal_cancel_2_0"], data,
            host_checks=[{"name": "time", "passed": False}],
            cleanup_failures=[],
        )
        self.assertFalse(failed["passed"])
        self.assertFalse(failed["gates"]["host_evidence"])

    def test_first_late_requires_actual_one_tick_extra_application(self):
        api = self.api()
        scenario = api.SCENARIO_BY_ID["first_input_late_one_tick_2_0"]
        data = self._passing_scenario_data()
        data["late_input_evidence"] = {
            "injection_requested": True,
            "input_application_status": "partially_applied",
            "valid_for_ticks": 2,
            "requested_first_tick": 9,
            "requested_last_tick": 10,
            "latest_allowed_first_tick": 9,
            "actual_application_ticks": [10],
            "normal_application_offset_ticks": 1,
            "actual_application_offset_ticks": 2,
        }
        passed = api.summarize_scenario(
            scenario, data,
            host_checks=[{"name": "time", "passed": True}],
            cleanup_failures=[],
        )
        self.assertTrue(passed["gates"]["late_input"])
        self.assertTrue(passed["passed"], passed)

        valid_evidence = dict(data["late_input_evidence"])
        invalid_cases = {
            "not_applied": {"actual_application_ticks": []},
            "applied_twice": {"actual_application_ticks": [9, 10]},
            "applied_twice_after_delay": {"actual_application_ticks": [10, 11]},
            "not_delayed": {
                "actual_application_ticks": [9],
                "actual_application_offset_ticks": 1,
            },
            "not_injected": {"injection_requested": False},
            "fully_applied": {"input_application_status": "applied"},
            "outside_window": {"input_application_status": "applied_outside_window"},
            "old_one_tick_lease": {"valid_for_ticks": 1},
            "shortened_request": {"requested_last_tick": 9},
            "widened_start": {"latest_allowed_first_tick": 10},
        }
        for name, changes in invalid_cases.items():
            with self.subTest(name=name):
                data["late_input_evidence"] = valid_evidence | changes
                failed = api.summarize_scenario(
                    scenario, data,
                    host_checks=[{"name": "time", "passed": True}],
                    cleanup_failures=[],
                )
                self.assertFalse(failed["gates"]["late_input"])

    def test_scenario_cli_requires_one_frozen_id_and_has_no_all_mode(self):
        api = self.api()
        parsed = api.parse_arguments([
            "scenario", "--id", "straight_2_0",
            "--output", "artifacts/f1-known-world-following/new-case",
        ])
        self.assertEqual(parsed.scenario_id, "straight_2_0")
        with self.assertRaises(SystemExit):
            api.parse_arguments([
                "scenario", "--id", "all", "--output", "unused",
            ])
        with self.assertRaises(SystemExit):
            api.parse_arguments(["scenario", "--output", "unused"])

    def test_late_injection_uses_public_prepare_control_adopt_and_real_ledger(self):
        api = self.api()
        calls = []
        ledger = InputApplicationLedger()
        ledger.submit(
            WorldSessionId("fabric:f1:test"),
            ActionSnapshotV1(
                "episode", 7, 7, 1_000_000,
                movement=MovementV1(forward=1), valid_for_ticks=2,
            ),
            requested_first_tick=11,
        )
        ledger.observe_sample(ClientInputApplicationV1(
            "mc2p.input-application.v1", 12, "episode", 7, 112,
            "leased", 1.0, 0.0, False, False, False,
        ))
        runtime = SimpleNamespace(
            observation=SimpleNamespace(
                self_state=SimpleNamespace(
                    value=SimpleNamespace(movement_tick_id=10),
                ),
            ),
            input_ledger=ledger,
        )
        runtime.control_frame = Mock(side_effect=lambda *args, **kwargs: (
            calls.append("control") or SimpleNamespace()
        ))
        intent = SimpleNamespace(movement=MovementV1(forward=1))
        driver = SimpleNamespace(
            runtime=runtime,
            prepare_proposals=Mock(side_effect=lambda deadline: (
                calls.append("prepare") or
                (SimpleNamespace(intents=(SimpleNamespace(intent=intent),)),)
            )),
            adopt_result=Mock(side_effect=lambda result: calls.append("adopt")),
            last_frame_diagnostics=SimpleNamespace(action_request_sequence=7),
        )
        state = {"enabled": True, "attempted": False, "evidence": None}

        def follow_tick(profile, deadline):
            proposals = driver.prepare_proposals(deadline)
            result = runtime.control_frame(None, profile, deadline, proposals=proposals)
            driver.adopt_result(result)
            return result

        follow = SimpleNamespace(navigation=driver, tick=follow_tick)
        with patch.object(api.time, "sleep") as sleep:
            _, evidence = api._driver_step(
                follow, api.time.perf_counter_ns() + 1_000_000_000, state,
            )

        self.assertEqual(calls, ["prepare", "control", "adopt"])
        sleep.assert_called_once_with(.055)
        self.assertEqual(evidence["normal_application_offset_ticks"], 1)
        self.assertEqual(evidence["actual_application_offset_ticks"], 2)
        self.assertEqual(evidence["input_application_status"], "partially_applied")
        self.assertEqual(evidence["valid_for_ticks"], 2)
        self.assertEqual(evidence["requested_first_tick"], 11)
        self.assertEqual(evidence["requested_last_tick"], 12)
        self.assertEqual(evidence["latest_allowed_first_tick"], 11)
        self.assertEqual(evidence["actual_application_ticks"], [12])
        self.assertIs(state["evidence"], evidence)

    def test_exploration_end_without_runtime_frame_retains_termination_facts(self):
        api = self.api()
        runtime = SimpleNamespace(control_frame=Mock(
            side_effect=AssertionError("terminated follow must not advance Runtime")))
        navigation = SimpleNamespace(runtime=runtime, session=SimpleNamespace(
            report=SimpleNamespace(state=NavigationSessionState.FAILED,
                                   reason="known_range_exhausted")))
        follow = SimpleNamespace(
            navigation=navigation, tick=Mock(return_value=None),
            update=Mock(return_value=SimpleNamespace(
                status=api.KnownWorldFollowStatus.NOT_ACTIVE)),
            state=api.KnownWorldFollowState.ENDED,
            reach=SimpleNamespace(wait_reason="known_range_exhausted"),
        )
        result, evidence = api._driver_step(
            follow, api.time.perf_counter_ns() + 1_000_000_000,
            {"enabled": True, "attempted": False, "evidence": None})

        self.assertIsNone(result)
        self.assertIsNone(evidence)
        self.assertEqual(api._actual_applications(result), [])
        self.assertEqual(api._follow_termination(follow), {
            "follow_status": "not_active", "follow_state": "ended",
            "approach_reason": "known_range_exhausted",
            "navigation_state": "failed",
            "navigation_reason": "known_range_exhausted",
        })
        runtime.control_frame.assert_not_called()
        follow.update.assert_called_once()

    def test_smoke_and_scenario_use_the_same_formal_case_runner(self):
        source = (ROOT / "scripts/f1_known_world_following_fabric.py").read_text(
            "utf-8"
        )
        tree = ast.parse(source)
        calls = {}
        for node in tree.body:
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                calls[node.name] = {
                    child.func.id
                    for child in ast.walk(node)
                    if isinstance(child, ast.Call)
                    and isinstance(child.func, ast.Name)
                }
        self.assertIn("_run_formal_case", calls["run_smoke"])
        self.assertIn("_run_formal_case", calls["run_scenario"])

    def test_scenario_sample_persists_current_submitted_target_position(self):
        source = (ROOT / "scripts/f1_known_world_following_fabric.py").read_text(
            "utf-8"
        )
        tree = ast.parse(source)
        formal = next(
            node for node in tree.body
            if isinstance(node, ast.FunctionDef)
            and node.name == "_run_formal_case"
        )
        sample = next(
            node for node in ast.walk(formal)
            if isinstance(node, ast.Dict)
            and any(
                isinstance(key, ast.Constant) and key.value == "diagnostics"
                for key in node.keys
            )
            and any(
                isinstance(key, ast.Constant) and key.value == "tick"
                for key in node.keys
            )
        )
        values = {
            key.value: value
            for key, value in zip(sample.keys, sample.values)
            if isinstance(key, ast.Constant) and isinstance(key.value, str)
        }
        self.assertIn("submitted_target_position", values)
        self.assertIn(
            "latest_follow_result.submitted_target_position",
            ast.unparse(values["submitted_target_position"]),
        )

    def test_metric_sample_records_observed_speed_region_and_input_only_ticks(self):
        api = self.api()
        ledger = InputApplicationLedger()
        for tick, forward in ((11, 1.0), (12, 0.0)):
            ledger.submit(
                WorldSessionId("fabric:f1:test"),
                ActionSnapshotV1(
                    "episode", tick - 4, tick - 4, 1_000_000,
                    movement=MovementV1(forward=int(forward)),
                ), requested_first_tick=tick,
            )
            ledger.observe_sample(ClientInputApplicationV1(
                "mc2p.input-application.v1", tick, "episode", tick - 4, 100 + tick,
                "leased" if forward else "neutral", forward, 0.0,
                False, False, False,
            ))
        runtime = SimpleNamespace(
            observation=SimpleNamespace(self_state=SimpleNamespace(
                value=SimpleNamespace(
                    movement_tick_id=12,
                    velocity=SimpleNamespace(x=.03, y=2.0, z=.04),
                    position=SimpleNamespace(x=1., y=64., z=2.),
                ),
            )),
            input_ledger=ledger,
        )
        goal = SimpleNamespace(region=Aabb(0., 64., 1., 1., 65., 2.))
        sample = api._follow_metric_diagnostics(runtime, goal, 10)
        with TemporaryDirectory() as directory:
            sample_directory = Path(directory) / "scenario-samples"
            writer = api.SegmentedJsonlWriter(sample_directory)
            writer.write(sample)
            writer.close()
            persisted = json.loads(next(sample_directory.glob(
                "segment-*.jsonl"
            )).read_text("utf-8").strip())

        self.assertEqual(persisted["robot_speed_blocks_per_second"], 1.0)
        self.assertEqual(persisted["robot_speed_source"], "observed")
        self.assertFalse(persisted["has_movement_input"])
        self.assertTrue(persisted["in_goal_region"])
        self.assertEqual(persisted["submitted_goal_region"], {
            "min_x": 0., "min_y": 64., "min_z": 1.,
            "max_x": 1., "max_y": 65., "max_z": 2.,
        })
        ticks = persisted["robot_movement_input_ticks"]
        self.assertEqual([row["movement_tick"] for row in ticks], [11, 12])
        self.assertEqual([row["has_movement_input"] for row in ticks],
                         [True, False])
        self.assertEqual(ticks[0]["request_sequence_id"], 7)
        self.assertNotIn("robot_position", ticks[0])

        runtime.observation.self_state.value.position.x = 1.000001
        self.assertFalse(api._follow_metric_diagnostics(
            runtime, goal, 10,
        )["in_goal_region"])
        ledger.observe_sample(ClientInputApplicationV1(
            "mc2p.input-application.v1", 13, None, None, 113,
            "expired", 0., 0., False, False, False,
        ))
        runtime.observation.self_state.value.movement_tick_id = 13
        unowned = api._follow_metric_diagnostics(runtime, goal, 12)
        self.assertFalse(unowned["has_movement_input"])
        self.assertEqual(unowned["robot_movement_input_ticks"], [{
            "movement_tick": 13, "has_movement_input": False,
            "forward": 0., "strafe": 0.,
            "request_sequence_id": None, "state": "expired",
        }])
        runtime.observation.self_state.value.movement_tick_id = 14
        missing = api._follow_metric_diagnostics(runtime, goal, 13)
        self.assertIsNone(missing["has_movement_input"])
        self.assertEqual(missing["robot_movement_input_ticks"], [])

    def test_formal_sample_includes_metric_diagnostics_before_writing(self):
        source = (ROOT / "scripts/f1_known_world_following_fabric.py").read_text(
            "utf-8"
        )
        tree = ast.parse(source)
        formal = next(node for node in tree.body
                      if isinstance(node, ast.FunctionDef)
                      and node.name == "_run_formal_case")
        sample = next(node.value for node in ast.walk(formal)
                      if isinstance(node, ast.Assign)
                      and any(isinstance(target, ast.Name)
                              and target.id == "row" for target in node.targets))
        self.assertTrue(any(
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Name)
            and node.func.id == "_follow_metric_diagnostics"
            for node in ast.walk(sample)
        ))

    def test_planning_identity_safety_matches_formal_i15_i16_i17_states(self):
        api = self.api()

        def diagnostics(*, owned=False, work=False, permit=True,
                        information=True):
            return SimpleNamespace(
                planning_work_owned=owned,
                planning_work_identity_valid=work,
                planning_permit_identity_valid=permit,
                planning_information_identity_valid=information,
            )

        self.assertEqual(
            api.planning_identity_violations(
                "executing", diagnostics(owned=False, work=False),
            ),
            (),
        )
        self.assertEqual(
            api.planning_identity_violations(
                "planning", diagnostics(owned=False, work=False),
            ),
            ("I15:planning_work_identity_invalid",),
        )
        self.assertEqual(
            api.planning_identity_violations(
                "planning", diagnostics(owned=True, work=False, permit=False),
            ),
            (
                "I15:planning_work_identity_invalid",
                "I16:planning_permit_identity_invalid",
            ),
        )
        self.assertEqual(
            api.planning_identity_violations(
                "needs_information",
                diagnostics(information=False),
            ),
            ("I17:planning_information_identity_invalid",),
        )


if __name__ == "__main__":
    unittest.main()
