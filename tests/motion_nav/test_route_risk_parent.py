"""The fake parent consumes navigation signals without reentering prepare."""
import unittest

from tests.sim.route_risk_parent import run_parent


class RouteRiskParentTests(unittest.TestCase):
    def test_final_candidate_rejection_keeps_task_and_body_source(self):
        result = run_parent("reject")
        self.assertFalse(result.terminal)
        self.assertTrue(result.retained_source)
        self.assertIsNone(result.first_route_id)
        self.assertTrue(any(row["hook"] == "admission"
                            and row["disposition"] == "retreat_required"
                            for row in result.assessments))
        self.assertTrue(all(abs(row["position"][2] - .5) < 1e-6 for row in result.trace))

    def test_execution_report_does_not_cancel_or_revise_goal(self):
        result = run_parent("report")
        self.assertIsNotNone(result.warning_tick)
        self.assertIsNotNone(result.body_owner_at_warning)
        self.assertFalse(result.terminal)
        self.assertTrue(result.retained_source)
        self.assertIsNone(result.goal_submit_tick)
        self.assertTrue(all(row["goal_revision"] == 1 for row in result.trace))
        warning_row = next(row for row in result.trace
                           if row["movement_tick"] > result.warning_tick)
        self.assertTrue(warning_row["sampled_input"]["forward"]
                        or warning_row["sampled_input"]["strafe"])
        self.assertEqual(len({row["generation"] for row in result.trace}), 1)
        self.assertTrue(all(row["retry_total_failures"] == 0 for row in result.trace))

    def test_prefer_replan_continues_to_arrival_without_extra_stalls(self):
        reference = run_parent("none")
        result = run_parent("prefer")
        self.assertTrue(result.reached)
        self.assertEqual(result.stall_ticks, reference.stall_ticks)
        fields = ("movement_tick", "position", "velocity", "sampled_input", "session_state", "driver_state")
        self.assertEqual([{key: row[key] for key in fields} for row in result.trace],
                         [{key: row[key] for key in fields} for row in reference.trace])

    def test_parent_replaces_goal_on_next_control_frame_and_confirms_selection(self):
        result = run_parent("parent")
        self.assertTrue(result.reached)
        self.assertEqual(result.goal_submit_tick, result.warning_tick + 1)
        self.assertIsNotNone(result.successor_selected_tick)
        self.assertEqual(result.first_effective_tick, result.successor_selected_tick)
        self.assertLessEqual(result.first_effective_tick, result.goal_submit_tick + 1)
        self.assertNotEqual(result.first_route_id, result.successor_route_id)
        candidate = next(row for row in result.assessments if row["hook"] == "admission"
                         and row["route_id"] == result.successor_route_id)
        self.assertLess(candidate["position"][0], 1.5)
        self.assertGreaterEqual(candidate["route_geometry"][-1][-1][0], 3.)
        self.assertEqual(candidate["disposition"], "allow")

    def test_no_table_delayed_worker_does_not_block_main_thread_replacement(self):
        result = run_parent("parent-no-table")
        self.assertTrue(result.reached)
        self.assertGreater(result.delayed_requests, 0)
        self.assertEqual(result.returned_tables, 0)
        self.assertTrue(result.planning_owned_at_submission)
        self.assertTrue(result.planning_owned_after_selection)
        self.assertEqual(result.goal_submit_tick, result.warning_tick + 1)
        self.assertIsNotNone(result.successor_selected_tick)
        self.assertEqual(result.first_effective_tick, result.successor_selected_tick)
        self.assertLessEqual(result.first_effective_tick, result.goal_submit_tick + 1)

    def test_unsupported_initial_input_stays_unstarted_over_multiple_frames(self):
        result = run_parent("unsupported-initial")
        self.assertGreaterEqual(len(result.trace), 5)
        self.assertFalse(result.terminal)
        self.assertTrue(result.retained_source)
        self.assertIsNone(result.first_route_id)
        self.assertIsNotNone(result.body_owner_at_warning)
        self.assertTrue(all(not row["proposed_movements"] for row in result.trace))
        self.assertTrue(all(row["sampled_input"]["forward"] == 0
                            and row["sampled_input"]["strafe"] == 0 for row in result.trace))
        self.assertEqual(len({row["generation"] for row in result.trace}), 1)
        self.assertTrue(all(row["retry_total_failures"] == 0
                            and row["recovery_total_starts"] == 0 for row in result.trace))

    def test_unsupported_running_input_retains_the_real_selected_owner(self):
        reference = run_parent("none")
        result = run_parent("unsupported-running")
        self.assertTrue(result.reached)
        self.assertIsNotNone(result.body_owner_at_warning)
        self.assertEqual(result.warning_tick, 8)
        fields = ("movement_tick", "position", "velocity", "sampled_input", "session_state", "driver_state")
        self.assertEqual([{key: row[key] for key in fields} for row in result.trace],
                         [{key: row[key] for key in fields} for row in reference.trace])
        self.assertEqual(len({row["generation"] for row in result.trace}), 1)
        self.assertTrue(all(row["retry_total_failures"] == 0
                            and row["recovery_total_starts"] == 0 for row in result.trace))

    def test_unsupported_pending_input_keeps_incumbent_without_spending_recovery(self):
        result = run_parent("unsupported-pending")
        self.assertEqual(result.goal_submit_tick, 8)
        self.assertEqual(result.warning_tick, 8)
        self.assertIsNone(result.successor_selected_tick)
        self.assertIsNone(result.first_effective_tick)
        self.assertFalse(result.terminal)
        self.assertTrue(result.retained_source)
        rejected = [row for row in result.trace if row["movement_tick"] > result.warning_tick]
        self.assertGreaterEqual(len(rejected), 5)
        self.assertTrue(all(row["incumbent_route_id"] == result.first_route_id for row in rejected))
        self.assertTrue(all(row["pending_route_id"] is not None for row in rejected))
        self.assertTrue(all(row["route_owner_id"] is None for row in rejected))
        self.assertEqual(len({row["generation"] for row in result.trace}), 1)
        self.assertTrue(all(row["retry_total_failures"] == 0
                            and row["recovery_total_starts"] == 0 for row in result.trace))


if __name__ == "__main__":
    unittest.main()
