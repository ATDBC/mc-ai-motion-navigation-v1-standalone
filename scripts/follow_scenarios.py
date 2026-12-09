"""Shared task and neutral preparation for retained local Runtime hosts."""
from __future__ import annotations
import time
from mc2p.contracts.task import ComparisonOperatorV0, SuccessCriterionV0, TaskIntentV0


def follow_task(deadline_ns: int) -> TaskIntentV0:
    return TaskIntentV0("follow-probe", "follow", "{}",
        (SuccessCriterionV0("follow_distance", ComparisonOperatorV0.LESS_THAN_OR_EQUAL, 4, "blocks"),),
        200, deadline_ns, True, 0)


def _neutral(runtime, task, profile, deadline):
    result = runtime.step(task, profile, min(deadline, time.perf_counter_ns()+1_000_000_000))
    if result.observation is None or result.report.failure is not None:
        raise RuntimeError("follow scene neutral failed: "+str(result.report))
    return result
