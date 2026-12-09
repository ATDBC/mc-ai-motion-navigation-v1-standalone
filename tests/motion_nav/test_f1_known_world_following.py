"""F1-C frozen formal-chain following manifest and gates."""
from __future__ import annotations

from dataclasses import replace
import json
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.fixed_route import FixedRouteController, FixedRouteState
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.skills.known_world_follow_driver import KnownWorldFollowDriver

from tests.sim.known_world_following import (
    REPRESENTATIVE_SCENARIOS, SCENARIOS, SCENARIO_BY_NAME, TARGET_TRACK_ID,
    FollowScenario, FollowingBackend,
    run_manifest, run_scenario, run_scenario_with_trace, _RecordingTrace,
    CONFIG,
)
from tests.sim.product_metrics import RevisionResponseMode, revision_responses
from tests.sim.runner import lane


class F1KnownWorldFollowingTests(unittest.TestCase):
    def test_direct_follow_reaches_standoff_on_known_ground(self):
        report = run_scenario(SCENARIO_BY_NAME["straight_2_0"])

        self.assertTrue(report["passed"])
        self.assertFalse(report["approach_diagnostics"]["mode_transitions"])
        self.assertTrue(any(sample["goal_satisfied"]
                            for sample in report["follow_metric_samples"]))

    def test_continuation_scenarios_are_listed_and_have_twenty_second_walks(self):
        self.assertEqual(len(SCENARIOS), 22)
        slow = SCENARIO_BY_NAME["slow_uniform_0_8"]
        self.assertEqual(slow.speed_blocks_per_second, .8)
        self.assertEqual(slow.move_ticks - 160, 400)
        self.assertEqual(SCENARIO_BY_NAME["wobble_then_leave"].move_ticks - 160, 300)
        self.assertIn("unstandable_wait_recover", SCENARIO_BY_NAME)
        self.assertIn("pillar_wait_resume", SCENARIO_BY_NAME)

    def test_continuation_scenarios_really_exercise_their_premises(self):
        slow = run_scenario(SCENARIO_BY_NAME["slow_uniform_0_8"])["scenario_checks"]
        self.assertTrue(slow["settled_before_event"])
        self.assertTrue(slow["player_walked_20_seconds"])
        self.assertTrue(slow["player_speed_matches_script"])
        wobble = run_scenario(SCENARIO_BY_NAME["wobble_then_leave"])["scenario_checks"]
        self.assertTrue(wobble["settled_before_event"])
        self.assertEqual(wobble["wobble_ticks"], 100)
        self.assertEqual(wobble["leave_ticks"], 200)
        self.assertAlmostEqual(wobble["wobble_span_blocks"], .6)
        self.assertEqual(wobble["wobble_revisions"], 0)
        self.assertTrue(wobble["leave_speed_is_2"])
        waiting = run_scenario(SCENARIO_BY_NAME["unstandable_wait_recover"])["scenario_checks"]
        self.assertTrue(waiting["initial_both_regions_unavailable"])
        self.assertEqual(waiting["initial_follow_status"], "started")
        for name in ("reached_standable_position", "damage_free",
                     "follow_active_until_cancel", "recovered_and_settled"):
            self.assertTrue(waiting[name], name)
        self.assertEqual(waiting["recovery_settled_sample_count"], 20)
        pillar = run_scenario(SCENARIO_BY_NAME["pillar_wait_resume"])
        self.assertTrue(pillar["passed"], pillar["gates"])
        for name in ("wait_all_following", "wait_task_not_ended",
                     "wait_stationary_ge_90pct", "wait_reach_waiting_or_stopped",
                     "resumed_within_200_ticks", "final_within_standoff_band",
                     "damage_free"):
            self.assertTrue(pillar["scenario_checks"][name], name)

    def test_00_representative_scenarios_fail_fast_with_real_safety_monitor(self):
        for name in REPRESENTATIVE_SCENARIOS:
            with self.subTest(name=name):
                result = run_scenario(SCENARIO_BY_NAME[name])
                self.assertEqual(
                    result["formal_chain"],
                    "PlayerRuntimeV1->RuntimeNavigationDriver->KnownWorldFollowDriver",
                )
                self.assertEqual(result["i4_violations"], 0)
                self.assertEqual(result["safety_violations"], [])
                self.assertTrue(result["source_released"])

    def test_01_response_samples_follow_product_metric_semantics(self):
        result = run_scenario(SCENARIO_BY_NAME["straight_2_0"])

        self.assertIn("revision_response_outcomes", result)
        details = result["revision_response_details"]
        self.assertNotIn(1, [item["revision"] for item in details])
        self.assertEqual(
            sum(result["revision_response_outcomes"].values()),
            result["accepted_revisions"] - 1,
        )
        self.assertLessEqual(
            {item["end"] for item in details},
            {"effective", "superseded", "unanswered"},
        )
        self.assertLessEqual(
            {item["evidence"] for item in details},
            {"movement", "satisfied", "superseded", "unanswered"},
        )
        self.assertIn("movement", {item["evidence"] for item in details})
        self.assertTrue(all(
            item["evidence"] in {"movement", "satisfied"}
            for item in details if item["end"] == "effective"
        ))
        self.assertIsNone(result["gates"]["revision_response"])
        effective = sorted(
            item["response_ticks"] for item in details
            if item["end"] == "effective"
        )
        expected_p95 = effective[math.ceil(.95 * len(effective)) - 1]
        self.assertEqual(result["revision_response_p95_ticks"], expected_p95)
        self.assertIsInstance(result["revision_response_p95_ticks"], int)

    def test_04_normal_cancel_reports_distance_without_capability_gates(self):
        result = run_scenario(SCENARIO_BY_NAME["normal_cancel"])

        self.assertGreater(result["stable_raw_distance"]["sample_count"], 0)
        self.assertIsNotNone(result["stable_raw_distance"]["mean_blocks"])
        self.assertIsNotNone(result["stable_excess_lag"]["p95_blocks"])
        self.assertIsNone(result["gates"]["stable_lag"])
        self.assertIsNone(result["gates"]["final_within_standoff_band"])
        self.assertIsNone(result["gates"]["planning_ratio"])
        self.assertIsNone(result["gates"]["revision_response"])
        self.assertTrue(result["gates"]["safety"])
        self.assertTrue(result["gates"]["terminal"])
        self.assertTrue(result["passed"])

    def test_02_entity_velocity_is_relative_blocks_per_tick(self):
        clock = [100_000_000]
        scenario = FollowScenario("relative-velocity-probe", 3.3)
        backend = FollowingBackend(
            clock, lane([[63]] * 8, width=5).with_floor(),
            (.5, 64.0, .5), scenario=scenario,
        )
        backend.target_tick = 10
        backend.requested_track_id = TARGET_TRACK_ID
        backend.state = replace(
            backend.state,
            velocity_blocks_per_tick=(.04, 0.0, .07),
        )

        observation = backend.observation()
        visible = observation.perception.value.visible_entities[0]
        tracked = observation.tracked_entity.value
        self.assertIsNotNone(tracked)
        expected = (-.04, 0.0, .095)
        self.assertEqual(
            tuple(round(value, 12) for value in (
                visible.relative_velocity.x,
                visible.relative_velocity.y,
                visible.relative_velocity.z,
            )),
            expected,
        )
        self.assertEqual(visible.relative_velocity, tracked.relative_velocity)

    def test_03_response_tracker_supersedes_before_using_frozen_target(self):
        def row(tick, x, revision, requests, target):
            return {
                "movement_tick": tick,
                "position": (x, 64.0, 0.0),
                "driver_state": "running",
                "source_bound": True,
                "goal_satisfied": False,
                "goal_revision": revision,
                "goal_revision_requests": requests,
                "goal_position": target,
                "applied_movement": {"forward": 1, "strafe": 0},
            }

        responses = revision_responses([
            row(2, 0.0, 2, [{"revision": 2, "movement_tick": 1}],
                [10.0, 64.0, 0.0]),
            row(3, 1.0, 3, [{"revision": 3, "movement_tick": 2}],
                [-10.0, 64.0, 0.0]),
            row(4, 0.0, 3, [], [-10.0, 64.0, 0.0]),
        ], start_tick=1, start_position=(0.0, 64.0, 0.0))

        self.assertEqual(responses, [
            {"revision": 2, "response_ticks": None, "end": "superseded"},
            {"revision": 3, "response_ticks": 2, "end": "movement"},
        ])

    def test_response_tracker_accepts_matching_satisfaction_without_movement(self):
        row = {
            "movement_tick": 2, "position": (0., 64., 0.),
            "driver_state": "running", "source_bound": True,
            "goal_satisfied": True, "goal_revision": 2,
            "goal_revision_requests": [{"revision": 2, "movement_tick": 1}],
            "goal_position": (0., 64., 0.), "applied_movement": {},
        }
        self.assertEqual(revision_responses(
            [row], start_tick=1, start_position=(0., 64., 0.),
            mode=RevisionResponseMode.MOVEMENT_OR_MATCHING_SATISFACTION,
        ), [{"revision": 2, "response_ticks": 1, "end": "satisfied"}])

    def test_d064_three_revisions_request_facts_without_stopping_walk(self):
        unknown = tuple(
            (x, y, z)
            for x in range(-3, 4)
            for y in (64, 65)
            # Cover the new one-block stand region at three crossings.
            # Leave known rows between bands for uninterrupted old routes.
            for low, high in ((7, 9), (13, 15), (19, 21))
            for z in range(low, high + 1)
        )
        current_decisions, samples = [], []
        original = FixedRouteController.decide

        def record(controller, frame, **kwargs):
            decision = original(controller, frame, **kwargs)
            current_decisions.append((controller._route, frame.body.position, decision))
            return decision

        def sample(row):
            samples.append((row, tuple(current_decisions)))
            current_decisions.clear()

        def direct_follow(*args, **kwargs):
            kwargs['profiles'] = None
            kwargs['track_moving_target'] = False
            return KnownWorldFollowDriver(*args, **kwargs)

        # Keep this navigation information-request fixture in direct mode.
        with patch.object(FixedRouteController, 'decide', new=record), patch(
                'mc2p.skills.interaction_selection.KnownWorldFollowDriver',
                side_effect=direct_follow):
            result = run_scenario_with_trace(FollowScenario(
                "d064_three_revision_information",
                # The 4 blocks/s target crosses each whole unknown band
                # while the old route still owns movement.
                4.0,
                move_ticks=160,
                final_hold_ticks=20,
                initial_unknown_cells=unknown,
            ), _RecordingTrace(), trajectory_sink=sample)

        waits = result["revision_information_waits"]
        self.assertGreaterEqual(len(waits), 3)
        self.assertEqual(
            [item["revision"] for item in waits],
            sorted({item["revision"] for item in waits}),
        )
        self.assertTrue(all(item["missing_cell_count"] > 0 for item in waits))
        self.assertNotIn(
            "stopping",
            {item["state"] for item in result["state_history"]},
        )
        pre_control = {row['tick']: row for row in result['revision_pre_control_states']}
        for wait in waits:
            tick = wait['tick']
            incumbent = pre_control[tick]['incumbent_route_id']
            self.assertIsNotNone(incumbent)
            self.assertTrue(any(route.route_id == incumbent and decision.state in
                {FixedRouteState.RUNNING, FixedRouteState.BRAKING}
                for route, _, decision in samples[tick-1][1]))
        for tick in result['revision_information_movement_gap_ticks']:
            observed, decisions = samples[tick-1]
            incumbent = pre_control[tick]['incumbent_route_id']
            # Region completion may legitimately brake the old effective goal
            # while a newer goal waits for facts. Prove that precise reason.
            braking = [(route, position, decision) for route, position, decision in decisions
                if route.route_id == incumbent and decision.state is FixedRouteState.BRAKING
                and decision.reason == 'goal_braking' and decision.movement == MovementV1()]
            # Unknown forward air filters out advancing candidates. Neutral
            # may coast into the old region on this or the next observed frame.
            coasting_regions = [route.execution_contract.completion_region
                for route, _, decision in decisions
                if route.route_id == incumbent and decision.state is FixedRouteState.RUNNING
                and decision.movement == MovementV1()]
            self.assertTrue(braking or any(
                region is not None and (region.contains(observed['position'])
                    or (tick < len(samples) and region.contains(samples[tick][0]['position'])))
                for region in coasting_regions))
            for route, position, _ in braking:
                region = route.execution_contract.completion_region
                self.assertIsNotNone(region)
                self.assertTrue(region.contains(position))
                self.assertTrue(region.contains(observed['position']))
            self.assertTrue(any(row['tick'] > tick and row['revision'] > pre_control[tick]['revision']
                for row in result['revision_pre_control_states']))
        self.assertEqual(result["task_recoveries"], 0)
        self.assertEqual(result["planning_submissions"], 0)

    def test_d064_resume_after_800_tick_hold_waits_for_new_facts(self):
        unknown = tuple(
            (x, y, z)
            for x in range(-3, 4)
            for y in (64, 65)
            # The resumed stand is 2.5 blocks behind the target; hide its
            # first whole region while the held stand stays on known row 5.
            for z in range(6, 11)
        )
        scenario = FollowScenario(
            "d064_move_stop_800_resume_regression",
            2.0,
            move_ticks=38,
            pause_ticks=800,
            resume_ticks=33,
            final_hold_ticks=20,
            initial_unknown_cells=unknown,
        )
        # Keep the original Walk trajectory across the hold, independently
        # of short-route Sprint, and isolate the direct navigation contract.
        profiles = replace(NavigationSessionProfiles.load(CONFIG), ground_modes=None)

        def direct_follow(*args, **kwargs):
            kwargs['profiles'] = None
            kwargs['track_moving_target'] = False
            kwargs['fallback_arrival_half_extent_blocks'] = (
                kwargs.get('arrival_half_extent_blocks', 0.5)
            )
            return KnownWorldFollowDriver(*args, **kwargs)

        with patch.object(NavigationSessionProfiles, "load", return_value=profiles), patch(
                'mc2p.skills.interaction_selection.KnownWorldFollowDriver',
                side_effect=direct_follow):
            result = run_scenario(scenario)

        pause_end = scenario.move_ticks + scenario.pause_ticks
        pause_states = {
            item["state"]
            for item in result["state_history"]
            if scenario.move_ticks < item["tick"] <= pause_end
        }
        self.assertFalse({"failed", "stopping"} & pause_states)
        self.assertEqual(result["task_recoveries"], 0)
        self.assertGreaterEqual(max(
            max(0, min(end, pause_end) - max(begin, scenario.move_ticks+1) + 1)
            for begin, end in result['zero_displacement_intervals']), 700)

        resume_waits = [
            item for item in result["revision_pre_control_states"]
            if item["tick"] > pause_end
            and item["missing_cell_count"] > 0
            and item["incumbent_route_id"] is None
        ]
        self.assertTrue(resume_waits)
        self.assertTrue(all(
            item["missing_cell_count"] > 0 for item in resume_waits
        ))
        self.assertTrue(all(
            item["missing_cell_count"] <= 128 for item in resume_waits
        ))
        self.assertTrue(all(
            item["state"] == "needs_information" and not item["terminal"]
            for item in resume_waits
        ))
        self.assertTrue(any(
            item['tick'] > resume_waits[0]['tick']
            and item['revision'] > resume_waits[0]['revision']
            and item['missing_cell_count'] == 0
            and item['incumbent_route_id'] is not None
            for item in result['revision_pre_control_states']))
        self.assertTrue(all(
            not item["terminal"] and item["state"] != "stopping"
            for item in result["revision_pre_control_states"]
            if item["tick"] > pause_end
            and item["missing_cell_count"] > 0
        ))
        self.assertEqual(
            result["revision_response_outcomes"]["unanswered"],
            0,
        )
        self.assertEqual(result["terminal_session_state"], "cancelled")
        self.assertTrue(result["source_released"])
        self.assertEqual(result["safety_violations"], [])

    def test_10_full_manifest_records_every_frozen_metric_and_honest_gate(self):
        report = run_manifest()

        self.assertEqual(
            report["scenario_order"],
            [scenario.name for scenario in SCENARIOS],
        )
        self.assertEqual(
            report["f1_c_complete"],
            not report["failed_scenarios"],
        )
        self.assertEqual(report["thresholds"], {
            "stable_mean_lag_blocks_max": .75,
            "stable_p95_lag_blocks_max": 1.5,
            "planning_submissions_per_revision_max": 1.25,
            "revision_response_p95_ticks_max": 5.0,
            "safety_violations_max": 0,
            "stand_distance_blocks": 2.5,
            "arrival_half_extent_blocks": .5,
            "resume_distance_blocks": 3.5,
            "retreat_distance_blocks": 1.5,
            "target_still_displacement_blocks": 1.0,
            "fallback_arrival_half_extent_blocks": 1.0,
        })
        required = {
            "overall_raw_distance", "stable_raw_distance",
            "overall_excess_lag", "stable_excess_lag",
            "distance_sampling_windows", "final_raw_distance_blocks",
            "final_excess_lag_blocks", "revision_response_details",
            "revision_response_outcomes",
            "revision_response_p95_ticks", "accepted_revisions",
            "rejected_revisions", "throttled_revisions",
            "planning_submissions", "planning_submissions_per_accepted_revision",
            "task_recoveries", "controller_switches",
            "zero_displacement_intervals", "zero_displacement_ticks",
            "i4_violations", "safety_violations", "terminal_session_state",
            "gates", "passed",
        }
        by_name = {item["scenario"]: item for item in report["results"]}
        for result in report["results"]:
            self.assertTrue(required <= result.keys(), result["scenario"])
            overall_window = result["distance_sampling_windows"]["overall"]
            stable_window = result["distance_sampling_windows"]["stable"]
            self.assertTrue(overall_window["includes_initial_distance"])
            self.assertFalse(stable_window["includes_initial_distance"])
            for suffix in ("raw_distance", "excess_lag"):
                overall = result[f"overall_{suffix}"]
                stable = result[f"stable_{suffix}"]
                self.assertEqual(
                    overall["sample_count"], overall_window["sample_count"],
                )
                self.assertEqual(
                    stable["sample_count"], stable_window["sample_count"],
                )
                self.assertEqual(overall["final_blocks"],
                                 (result["final_raw_distance_blocks"]
                                  if suffix == "raw_distance" else
                                  result["final_excess_lag_blocks"]))
            self.assertEqual(
                result["passed"],
                all(value for value in result["gates"].values()
                    if value is not None),
            )

        stopped = by_name["move_stop_800_resume"]
        self.assertEqual(stopped["configuration"]["pause_ticks"], 800)
        self.assertGreaterEqual(
            max(end - begin + 1
                for begin, end in stopped["zero_displacement_intervals"]),
            700,
        )
        self.assertEqual(stopped["i4_violations"], 0)
        high_frequency = by_name["high_frequency_throttle"]
        ordinary = by_name["straight_3_3"]
        self.assertEqual(high_frequency["configuration"]["update_calls_per_tick"], 1)
        self.assertNotEqual(
            high_frequency["configuration"]["speed_blocks_per_second"],
            ordinary["configuration"]["speed_blocks_per_second"],
        )
        self.assertGreater(high_frequency["fresh_observation_updates"], 0)
        self.assertGreater(high_frequency["throttled_revisions"], 0)
        self.assertEqual(high_frequency["duplicate_updates"], 0)
        self.assertNotEqual(
            (high_frequency["accepted_revisions"],
             high_frequency["throttled_revisions"]),
            (ordinary["accepted_revisions"], ordinary["throttled_revisions"]),
        )
        self.assertGreaterEqual(
            by_name["one_missing_observation"]["observation_gap_updates"], 1,
        )
        delayed = by_name["first_input_late_one_tick"]
        self.assertIsNotNone(delayed["first_delayed_input_tick"])
        self.assertIn(
            ["late_input", delayed["first_delayed_input_tick"]],
            delayed["applied_perturbations"],
        )
        self.assertEqual(
            by_name["normal_cancel"]["terminal_session_state"], "cancelled",
        )
        self.assertIsNone(by_name["normal_cancel"]["gates"]["stable_lag"])
        self.assertIsNone(by_name["normal_cancel"]["gates"]["planning_ratio"])
        self.assertIsNone(
            by_name["normal_cancel"]["gates"]["revision_response"],
        )
        outside = by_name["straight_5_0_out_of_scope"]
        self.assertIsNone(outside["gates"]["stable_lag"])
        self.assertTrue(outside["gates"]["final_within_standoff_band"])

        # The durable report must remain strict JSON even when gates fail.
        first = json.dumps(report, sort_keys=True, allow_nan=False)
        second = json.dumps(report, sort_keys=True, allow_nan=False)
        self.assertEqual(first, second)

    def test_new_scenarios_really_exercise_their_fixture_premises(self):
        for name in ("approach_robot", "wobble_near", "jump_in_place", "slow_walk_away", "long_run_120s"):
            with self.subTest(name=name):
                if name == "approach_robot":
                    def static_follow(*args, **kwargs):
                        kwargs["track_moving_target"] = False
                        return KnownWorldFollowDriver(*args, **kwargs)

                    with patch('mc2p.skills.interaction_selection.KnownWorldFollowDriver',
                               side_effect=static_follow):
                        checks = run_scenario.__wrapped__(
                            SCENARIO_BY_NAME[name], risk_tiered_tracking="off")["scenario_checks"]
                else:
                    checks = run_scenario(SCENARIO_BY_NAME[name], risk_tiered_tracking="off")["scenario_checks"]
                self.assertTrue(checks["settled_before_event"])
                if name == "approach_robot":
                    self.assertTrue(checks["player_entered_retreat_distance"])
                    self.assertTrue(checks["target_stopped_one_block_from_initial_robot"])
                elif name == "wobble_near":
                    self.assertTrue(checks["player_stayed_in_2_to_3_band"])
                    self.assertAlmostEqual(checks["wobble_span_blocks"], .6)
                    self.assertEqual(checks["event_ticks"], 200)
                elif name == "jump_in_place":
                    self.assertTrue(checks["player_jumped_five_times"])
                    self.assertGreater(checks["player_airborne_ticks"], 0)
                elif name == "slow_walk_away":
                    self.assertTrue(checks["player_walked_20_seconds"])
                    self.assertTrue(checks["player_speed_is_1_point_5"])
                else:
                    self.assertTrue(checks["ran_at_least_120_seconds"])
                    self.assertTrue(checks["straight_legs_and_turns"])
                    self.assertGreater(checks["player_pause_ticks"], 0)


if __name__ == "__main__":
    unittest.main()
