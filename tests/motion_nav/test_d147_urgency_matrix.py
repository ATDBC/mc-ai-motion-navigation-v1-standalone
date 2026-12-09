"""The disturbance worker receives the selected task urgency explicitly."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.motion_nav.ground_modes import NavigationUrgency
from scripts import d142_disturbance_matrix as matrix


class UrgencyMatrixTests(unittest.TestCase):
    def test_cli_records_urgency_in_spawn_tasks_and_summary(self):
        for urgency in (None, *NavigationUrgency):
            with self.subTest(urgency=urgency), tempfile.TemporaryDirectory() as tmp:
                captured = []

                class Pool:
                    def __init__(self, **_):
                        pass

                    def __enter__(self):
                        return self

                    def __exit__(self, *_):
                        pass

                    def map(self, _function, tasks):
                        captured.extend(tasks)
                        return [(dict(outcome="failed", reason="mock-stop", ticks=1), [], .1)]

                args = ["--course", "flat", "--workers", "22", "--output", tmp]
                if urgency is not None:
                    args += ["--urgency", urgency.value]
                with patch.object(matrix, "ProcessPoolExecutor", Pool), redirect_stdout(io.StringIO()):
                    self.assertEqual(matrix.main(args), 1)
                expected = NavigationUrgency.DEFAULT if urgency is None else urgency
                self.assertEqual(captured[0]["urgency"], expected.value)
                summary = json.loads((Path(tmp) / "summary.json").read_text(encoding="utf-8"))
                self.assertEqual(summary["urgency"], expected.value)
                self.assertEqual(summary["workers"], 22)

    def test_child_worker_passes_typed_urgency_to_runner(self):
        for urgency in NavigationUrgency:
            task = dict(course="flat", disturbance="none", tick=None, phase="other",
                        t0=None, damage_budget=0., urgency=urgency.value)
            connection = SimpleNamespace(send=lambda _: None, close=lambda: None)
            result = SimpleNamespace(outcome="success", reason="test", ticks=3,
                                     damage=0., violations=[], applied_perturbations=())
            with patch("tests.sim.runner.run", return_value=result) as run:
                matrix._simulate(task, connection)
            self.assertIs(run.call_args.kwargs["urgency"], urgency)

    def test_runner_public_api_sets_task_urgency(self):
        from mc2p.contracts.behavior import BehaviorProfileV0
        from tests.sim.runner import run
        from tests.sim.scenarios import SCENARIOS
        course = next(s for s in SCENARIOS if s.name == "flat_walk")
        for urgency in NavigationUrgency:
            seen = []

            def step(context):
                seen.append(context.session.report.urgency)
                context.driver.tick(BehaviorProfileV0(), context.clock[0] + 500_000_000)

            result = run(course, urgency=urgency, control_step=step)
            self.assertEqual(result.outcome, "success", result.reason)
            self.assertTrue(seen)
            self.assertTrue(all(value is urgency for value in seen))


if __name__ == "__main__":
    unittest.main()
