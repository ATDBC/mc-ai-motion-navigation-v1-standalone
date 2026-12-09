"""D138 timing evidence uses wall-clock endpoints without changing simulation time."""
from dataclasses import replace
import csv
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.motion_nav.async_work import (
    AsyncComputationScope, AsyncOwnerDiagnostics, AsyncWorkEvent,
    AsyncWorkIdentity, AsyncWorkKind, AsyncWorkWindow,
)
from mc2p.motion_nav import motion_coordination
from scripts import d138_continuity_fabric_runtime as probe
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.runner import InlineMotionWorker, Scenario, run


class SolveTimingDiagnosticsTests(unittest.TestCase):
    def run_course(self, *, reject_first=False):
        course = next(c for c in all_courses() if c.name == "down-then-gap")
        worker = InlineMotionWorker()
        frames = []

        def control(context):
            context.session.publish_motion_solve_diagnostic_tick(context.backend.movement_tick)
            context.driver.tick(BehaviorProfileV0(), context.clock[0] + 500_000_000)
            frames.append(dict(trial=course.name,
                               motion_solve_diagnostics=probe._motion_solve_diagnostics(context.session),
                               motion_solve_timing=context.session.drain_motion_solve_timing()))
            self.assertEqual(context.session.drain_motion_solve_timing(), ())

        original = motion_coordination.prepare_planned_air_transition
        rejected = []

        def prepare(*args, **kwargs):
            value = original(*args, **kwargs)
            if reject_first and not rejected and value.status is motion_coordination.GapPreparationStatus.READY:
                rejected.append(True)
                return replace(value, status=motion_coordination.GapPreparationStatus.REVALIDATION_REQUIRED,
                               candidate=None, reason="execution_window_expired", retryable=True)
            return value

        with patch.object(motion_coordination, "prepare_planned_air_transition", side_effect=prepare):
            result = run(Scenario(course.name, course_scene(course), course.start, course.goal,
                                  yaw_degrees=course.yaw_degrees, max_ticks=600),
                         motion_factory=lambda: worker, control_step=control)
        if not reject_first:
            self.assertEqual(result.outcome, "success", result.reason)
        return worker, frames

    def test_course_has_complete_monotonic_chain_for_every_submission(self):
        worker, frames = self.run_course()
        rows = probe.solve_timing_rows(frames)
        submitted = [a.identity for a in worker.activity if a.operation == "submit"]
        self.assertTrue(submitted)
        self.assertEqual(len(rows), len(submitted))
        for row in rows:
            with self.subTest(identity=row["identity"]):
                chain = [row[key] for key in (
                    "worker_submit_monotonic_ns", "worker_started_monotonic_ns",
                    "worker_completed_monotonic_ns", "receiver_monotonic_ns",
                    "processed_monotonic_ns")]
                self.assertTrue(all(type(value) is int and value > 0 for value in chain), row)
                self.assertEqual(chain, sorted(chain))
                self.assertIsInstance(row["processed_movement_tick"], int)
                self.assertIsInstance(row["candidates_evaluated"], int)
                self.assertIsNotNone(row["solve_status"])
                self.assertLessEqual(row["earliest_start_tick"], row["latest_start_tick"])
                self.assertIsInstance(row["entry_prefix_length"], int)
                self.assertIsInstance(row["begin_monotonic_ns"], int)
                self.assertGreaterEqual(row["compute_ms"], 0)
                self.assertGreaterEqual(row["receive_to_process_ms"], 0)

    def test_rejected_admission_preserves_preparation_reason(self):
        _, frames = self.run_course(reject_first=True)
        rows = probe.solve_timing_rows(frames)
        rejected = [r for r in rows if r["reason"] == "execution_window_expired"]
        self.assertTrue(rejected, rows)
        self.assertEqual(rejected[0]["disposition"], "recompute")
        self.assertIsInstance(rejected[0]["processed_movement_tick"], int)


class SolveTimingReportTests(unittest.TestCase):
    def test_csv_joins_incremental_events_and_preserves_stage_durations_and_ticks(self):
        scope = AsyncComputationScope("world", "task", 1)
        identity = AsyncWorkIdentity(scope, "owner", AsyncWorkKind.MOTION_SOLVE, "request", 1)
        begin = AsyncWorkEvent(identity, AsyncWorkWindow(40, 10_000_000, 500_000_000),
                               "begin", 10_000_000)
        diagnostics = probe._motion_solve_diagnostics(SimpleNamespace(
            async_work_diagnostics=(AsyncOwnerDiagnostics("owner", None, None, (begin,), ()),)))
        key = repr(identity.key)
        frames = [dict(trial="report-course", motion_solve_diagnostics=diagnostics,
                       motion_solve_timing=[dict(event="worker_submit", identity=key,
                           monotonic_ns=20_000_000, worker_submit_tick=40)]),
                  dict(trial="report-course", motion_solve_diagnostics=diagnostics,
                       motion_solve_timing=[dict(event="receiver_observed_result", identity=key,
                           monotonic_ns=100_000_000, movement_tick=41, worker_elapsed_ns=60_000_000,
                           worker_completed_monotonic_ns=90_000_000, solve_status="solved",
                           candidates_evaluated=28)]),
                  dict(trial="report-course", motion_solve_timing=[
                      dict(event="coordinator_processed_result", identity=key,
                           monotonic_ns=120_000_000, movement_tick=44, disposition="recompute",
                           reason="new_motion_grant_has_no_start_slack"),
                      dict(event="solve_request_context", identity=key,
                           earliest_start_tick=42, latest_start_tick=43, entry_prefix_length=1)])]
        root = Path(probe.ROOT) / ".tmp/codex-T24"
        root.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=root) as directory:
            source, target = Path(directory) / "frames.jsonl", Path(directory) / "timing.csv"
            source.write_text("".join(json.dumps(f) + "\n" for f in frames), encoding="utf-8", newline="\n")
            rows = probe.write_solve_timing_report(source, target)
            with target.open(encoding="utf-8", newline="") as stream:
                exported = list(csv.DictReader(stream))
            self.assertNotIn(b"\r", target.read_bytes())
        self.assertEqual(len(rows), 1)
        self.assertEqual(len(exported), 1)
        row = rows[0]
        self.assertEqual([row[name] for name in ("begin_to_submit_ms", "submit_to_start_ms",
            "compute_ms", "complete_to_receive_ms", "receive_to_process_ms", "submit_to_process_ms")],
            [10., 10., 60., 10., 20., 100.])
        self.assertEqual(row["processed_movement_tick"], 44)
        self.assertEqual(row["receiver_observation_tick"], 41)
        self.assertEqual(row["earliest_start_tick"], 42)
        self.assertEqual(row["latest_start_tick"], 43)
        self.assertEqual(row["entry_prefix_length"], 1)
        self.assertEqual(row["reason"], "new_motion_grant_has_no_start_slack")
        self.assertEqual(row["missing_endpoints"], "")

    def test_missing_worker_endpoints_are_not_fabricated_from_frame_ticks(self):
        rows = probe.solve_timing_rows([dict(trial="partial", movement_tick=999,
            motion_solve_timing=[dict(event="receiver_observed_result", identity="legacy",
                monotonic_ns=100_000_000, movement_tick=41, worker_elapsed_ns=10,
                worker_completed_monotonic_ns=0, solve_status="internal_error", candidates_evaluated=0)])])
        row, = rows
        self.assertIsNone(row["worker_started_monotonic_ns"])
        self.assertIsNone(row["worker_completed_monotonic_ns"])
        self.assertIsNone(row["processed_movement_tick"])
        self.assertIsNone(row["compute_ms"])
        self.assertIn("worker_completed_monotonic_ns", row["missing_endpoints"])


if __name__ == "__main__":
    unittest.main()
