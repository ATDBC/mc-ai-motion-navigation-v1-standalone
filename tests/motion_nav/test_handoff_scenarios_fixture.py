"""Behavior checks for the Runtime handoff measurement fixture."""
from __future__ import annotations

from types import SimpleNamespace
import unittest
from unittest.mock import patch

from tests.sim.handoff_scenarios import (
    DelayedPlannerWorker, EXPECTED_ACTION, SCENARIOS, build_tasks, run_one,
)


def _backend(tick=0):
    return SimpleNamespace(movement_tick=tick, state=SimpleNamespace(
        position=(.5, 64., .5), velocity_blocks_per_tick=(0., 0., 0.),
        on_ground=True, pose="standing", yaw_radians=0., sneaking=False, sprinting=False))


def _job(snapshot, profile, mode_profile, actions, request):
    return SimpleNamespace(snapshot=snapshot, request=request)


def _result(job):
    request = job.request
    return SimpleNamespace(work_identity=None, goal_revision=request.goal_revision,
        request_id=request.request_id, status="complete", reasons=(), expanded_nodes=1)


def _request(number):
    return SimpleNamespace(work_identity=None, goal_revision=number,
                           request_id=f"request-{number}", maximum_planning_seconds=1.)


class DelayedPlannerTimingTests(unittest.TestCase):
    def setUp(self):
        self.backend = _backend(7)
        self.worker = DelayedPlannerWorker(lambda: self.backend, 8)
        self.snapshot = SimpleNamespace(bounds=None)
        self.patches = [patch("tests.sim.handoff_scenarios.planner_worker._PlanningJob", _job),
                        patch("tests.sim.handoff_scenarios.planner_worker._execute_job", side_effect=_result)]
        self.executor = None
        for item in self.patches:
            result = item.start()
            if self.executor is None and hasattr(result, "call_args_list"):
                self.executor = result
            self.addCleanup(item.stop)

    def submit(self, number):
        return self.worker.submit_surface_snapshot(self.snapshot, None, None, _request(number))

    def test_initial_result_has_zero_latency(self):
        self.assertTrue(self.submit(1))
        self.assertEqual(self.worker.poll_latest().goal_revision, 1)
        self.assertEqual(self.worker.events[-1]["tick"], 7)

    def test_repeated_polls_do_not_advance_time_and_delay_is_exact(self):
        self.submit(1)
        self.worker.poll_latest()
        self.submit(2)
        for _ in range(20):
            self.assertIsNone(self.worker.poll_latest())
        self.assertEqual(self.backend.movement_tick, 7)
        self.backend.movement_tick = 14
        self.assertIsNone(self.worker.poll_latest())
        self.backend.movement_tick = 15
        self.assertEqual(self.worker.poll_latest().goal_revision, 2)
        self.assertEqual(self.worker.events[-1]["tick"], 15)

    def test_clock_is_read_directly_from_current_backend(self):
        self.submit(1)
        self.worker.poll_latest()
        self.backend = _backend(100)
        self.submit(2)
        self.backend.movement_tick = 107
        self.assertIsNone(self.worker.poll_latest())
        self.backend.movement_tick = 108
        self.assertIsNotNone(self.worker.poll_latest())
        self.assertEqual(self.worker.events[-2]["tick"], 100)
        self.assertEqual(self.worker.events[-1]["tick"], 108)

    def test_planning_uses_submission_snapshot_before_delivery(self):
        self.submit(1)
        self.assertEqual(self.executor.call_count, 1)
        job = self.executor.call_args.args[0]
        self.assertIs(job.snapshot, self.snapshot)
        self.worker.poll_latest()
        self.submit(2)
        self.assertEqual(self.executor.call_count, 2)
        for _ in range(5):
            self.worker.poll_latest()
        self.assertEqual(self.executor.call_count, 2)


class RuntimeScenarioFixtureTests(unittest.TestCase):
    def test_each_reference_reaches_goal_for_both_urgencies(self):
        for task in build_tasks():
            if not task["reference"]:
                continue
            with self.subTest(sample_id=task["sample_id"]):
                row, _ = run_one(task)
                self.assertEqual(row["outcome"], "success", row["terminal_reason"])
                self.assertEqual(row["damage"], 0.)

    def test_each_terrain_revision_is_accepted_and_hits_target(self):
        for name in SCENARIOS:
            if name == "flat":
                continue
            task = next(task for task in build_tasks(False)
                if task["scenario"] == name and task["group"] == "normal"
                and task["setting"] == "full"
                and task["urgency"] == ("unhurried" if name == "wall-backtrack" else "default")
                and task["delay"] == (1 if name == "wall-backtrack" else 14)
                and task["variant"] != "early")
            with self.subTest(sample_id=task["sample_id"]):
                row, trace = run_one(task)
                self.assertNotEqual(row["outcome"], "error", row.get("traceback"))
                self.assertTrue(row["revision_event"].get("accepted"), row["revision_event"])
                revised_nodes = [node for route in row["route_map"].values()
                                 if route["revision"] == 2 for node in route["nodes"]]
                if name.startswith("t-"):
                    self.assertTrue(any(event["revision"] == 2 and event["body"]["position"][2] > 11.
                        for event in row["planner_events"] if event["operation"] == "delivery"))
                elif name == "wall-backtrack":
                    self.assertTrue(any(event.get("revision") == 2
                                        and event["edge_end"][0] >= 2.
                                        and event["edge_end"][2] < 17.
                                        for event in row["connections"]), row["connections"])
                elif name == "wall-forward":
                    self.assertTrue(any(node[2] >= 13. for node in revised_nodes), revised_nodes)
                elif name.startswith("pocket"):
                    self.assertTrue(any(node[2] < 8. for node in revised_nodes), revised_nodes)
                if name.startswith("landing-"):
                    revision = row["revision_event"]
                    self.assertFalse(revision["body"]["on_ground"])
                    self.assertGreater(revision["body"]["velocity"][1], 0.)
                    self.assertTrue(all(frame["on_ground"] for frame in trace
                                        if frame["movement_tick"] < revision["tick"]))
                if name in EXPECTED_ACTION:
                    used = {frame["sampled_route_id"] for frame in trace
                            if any(frame["sampled_input"][field] for field in ("forward", "strafe", "jump", "sneak", "sprint"))}
                    revised_routes = {route_id: route for route_id, route in row["route_map"].items()
                                      if route_id in used and route["revision"] == 2}
                    if name in ("corner-drop-near", "landing-drop"):
                        # D167 executes the one-block descent as ground traversal.
                        walk_routes = {route_id for route_id, route in revised_routes.items()
                                       if any(action["action_type"] == "Walk" for action in route["actions"])}
                        goal_height = row["goal"][1]
                        descending = next((frame for frame in trace
                                           if frame["sampled_route_id"] in walk_routes
                                           and not frame["on_ground"]
                                           and goal_height < frame["position"][1] < goal_height + 1.
                                           and frame["velocity"][1] < 0.
                                           and (frame["sampled_input"]["forward"]
                                                or frame["sampled_input"]["strafe"])), None)
                        self.assertIsNotNone(descending)
                        self.assertFalse(any(frame["sampled_input"]["jump"] for frame in trace
                                             if frame["sampled_route_id"] == descending["sampled_route_id"]))
                        self.assertTrue(any(frame["movement_tick"] > descending["movement_tick"]
                                            and frame["on_ground"] and frame["position"][1] == goal_height
                                            for frame in trace))
                        self.assertEqual(row["outcome"], "success", row["terminal_reason"])
                        self.assertEqual(row["damage"], 0.)
                        self.assertEqual(row["violations"], [])
                    else:
                        actions = [action["action_type"] for route in revised_routes.values()
                                   for action in route["actions"]]
                        self.assertIn(EXPECTED_ACTION[name], actions)

    def test_repeated_run_has_identical_frames(self):
        task = next(task for task in build_tasks(False) if task["scenario"] == "flat"
                    and task["variant"] == "90" and task["urgency"] == "default"
                    and task["delay"] == 8 and task["setting"] == "full")
        first, first_trace = run_one(task)
        second, second_trace = run_one(task)
        self.assertEqual(first_trace, second_trace)
        self.assertEqual(first, second)

    def test_hooks_are_restored_after_each_run(self):
        from mc2p.motion_nav import route_admission, route_docking
        admit, dock, query = (route_admission.RouteAdmitter.admit_surface,
                              route_docking.dock_route_entry, route_docking.query_standable_connection)
        task = next(task for task in build_tasks(False) if task["scenario"] == "flat")
        run_one(task)
        self.assertIs(route_admission.RouteAdmitter.admit_surface, admit)
        self.assertIs(route_docking.dock_route_entry, dock)
        self.assertIs(route_docking.query_standable_connection, query)


if __name__ == "__main__":
    unittest.main()
