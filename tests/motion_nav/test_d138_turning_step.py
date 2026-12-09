"""拐弯上台阶时，短暂的入口速度不应结束导航。"""
from dataclasses import replace
import math
import unittest

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.motion_solver import SolveResult, SolveStatus
from mc2p.motion_nav.motion_worker import GapMotionSolveResult
from tests.motion_nav.test_r27_async_admission import DeferredMotionWorker, gap_owner
from tests.motion_nav import test_b10_motion_candidate as motion_fixtures
from tests.sim.backend import CalculatorBackend
from tests.sim.continuity_courses import ContinuityCourse, course_scene
from tests.sim.runner import Scenario, run


def turning_step():
    heights = {(x, z): 63 for x in range(-1, 3) for z in range(-2, 4)}
    heights[1, 1] = 64
    heights[0, 1] = 65
    course = ContinuityCourse(
        "turning-step", heights, (.5, 64., -1.5), (.5, 66., 1.5),
    )
    return Scenario(course.name, course_scene(course), course.start, course.goal)


class HungryBackend(CalculatorBackend):
    def _initial_state(self, position, yaw_degrees):
        return replace(super()._initial_state(position, yaw_degrees), food_points=6)

    def observation(self, **kwargs):
        snapshot = super().observation(**kwargs)
        return replace(
            snapshot, food_points=replace(snapshot.food_points, value=6.),
            self_state=replace(snapshot.self_state,
                               value=replace(snapshot.self_state.value, food_points=6)),
        )


class TurningStepTests(unittest.TestCase):
    def test_turning_jump_up_finishes_without_damage(self):
        result = run(turning_step())
        self.assertEqual(result.outcome, "success", result.reason)
        self.assertEqual(result.damage, 0.)
        self.assertEqual(result.violations, [])
        jumps = [row for row in result.trace if row['sampled_input']['jump']]
        self.assertEqual(len(jumps), 2)
        self.assertAlmostEqual(jumps[0]['yaw_radians'], 0.)
        self.assertAlmostEqual(jumps[1]['yaw_radians'], math.pi / 2)
        # D138 T16: JumpUp no longer checks entry velocity direction, so a
        # turning step does not need to settle first.
        self.assertFalse(any(row['session_reason'] == 'settling_verified_motion_entry'
                             for row in result.trace))

    def test_hungry_jump_up_keeps_existing_failure(self):
        result = run(turning_step(), backend_factory=HungryBackend)
        self.assertEqual(result.outcome, "failed")
        self.assertEqual(result.reason, "task_recovery_budget_exhausted")
        # V3b's accepted cost: repeated replans finish in 69 ticks in the
        # hungry probe (.tmp/codex-T95/v3b-hungry-trace.jsonl); allow 20 more.
        self.assertLessEqual(result.ticks, 89)
        self.assertEqual(result.damage, 0.)
        self.assertEqual(result.violations, [])
        self.assertFalse(any(row['session_reason'] == 'settling_verified_motion_entry'
                             for row in result.trace))
        self.assertFalse(any('settling' in row['session_reason']
                             for row in result.trace))
        final = result.trace[-1]
        self.assertFalse(final['source_bound'])
        self.assertTrue(final['on_ground'])
        self.assertGreater(final['support_fraction'], 0.)
        self.assertEqual(final['sampled_input'],
                         dict(forward=0., strafe=0., jump=False,
                              sneak=False, sprint=False))
        self.assertLess(math.hypot(final['velocity'][0], final['velocity'][2]), .002)
        self.assertEqual(final['body_handoff']['disposition'], 'quiescent')
        self.assertEqual(final['body_handoff']['reason'],
                         'supported_released_input_tail_verified')

    def gap_fixture(self):
        worker = DeferredMotionWorker()
        owner, _, anchor, world, ledger = gap_owner(worker)
        self.addCleanup(owner.result_inbox.close)
        self.addCleanup(owner.cancel_work)

        def decide(tick, velocity=(.04, 0., 0.), *, on_ground=True):
            current = replace(
                anchor, movement_tick_id=tick, observation_sequence_id=tick,
                physics_state=replace(anchor.physics_state,
                                      movement_tick_id=tick,
                                      velocity_blocks_per_tick=velocity,
                                      on_ground=on_ground),
            )
            frame = motion_fixtures.VerifiedMotionRouteIntegrationTests.frame(
                world._world, current.physics_state, tick,
            )
            return owner.decide(frame, current, ledger, world, changed_cells=(),
                                current_scope=owner.computation_scope)

        def reject():
            job = worker.jobs[-1]
            # Classification must depend on the body, even without reasons.
            worker.deliver(GapMotionSolveResult(
                job.connection_id, job.candidate_revision,
                SolveResult(SolveStatus.NEEDS_STATE), 0, job.work_identity,
            ))
            self.assertTrue(owner.result_inbox.wait_for_receiver(timeout=10))

        return owner, worker, anchor.movement_tick_id, decide, reject

    def test_gap_entry_wait_stops_at_twenty_movement_ticks(self):
        owner, worker, tick, decide, reject = self.gap_fixture()
        decide(tick)
        reject()
        waiting = decide(tick + 1)
        self.assertEqual(waiting.movement, MovementV1())
        self.assertTrue(waiting.submit_input)
        self.assertEqual(decide(tick + 18).state.value, 'running')
        self.assertEqual(len(worker.jobs), 1)
        decide(tick + 19, velocity=(0., 0., 0.))
        reject()
        # A second failed solve must not restart the twenty-tick window.
        self.assertEqual(decide(tick + 20).state.value, 'running')
        exhausted = decide(tick + 21)
        self.assertEqual(exhausted.state.value, 'needs_replan')
        self.assertEqual(exhausted.reason_code, 'motion_unsolvable:needs_state')
        self.assertEqual(len(worker.jobs), 2)
        self.assertEqual(owner.retry_ledger.active_waits(), ())

    def test_airborne_result_leaves_settling_for_existing_landing_path(self):
        owner, _, tick, decide, reject = self.gap_fixture()
        decide(tick)
        reject()
        decide(tick + 1)
        decide(tick + 2, velocity=(0., 0., 0.))
        reject()
        airborne = decide(tick + 3, on_ground=False)
        self.assertEqual(airborne.reason_code, 'airborne_entry_waiting_for_landing')
        self.assertEqual(owner.retry_ledger.active_waits(), ())
        landed = decide(tick + 4)
        self.assertEqual(landed.state.value, 'needs_replan')

    def test_gap_entry_repeated_failures_use_existing_attempt_bound(self):
        owner, worker, tick, decide, reject = self.gap_fixture()
        decide(tick)
        for attempt in range(3):
            reject()
            decision = decide(tick + 1 + 2 * attempt)
            if attempt < 2:
                self.assertEqual(decision.state.value, 'running')
                decide(tick + 2 + 2 * attempt, velocity=(0., 0., 0.))
        self.assertEqual(decision.state.value, 'needs_replan')
        self.assertEqual(decision.reason_code,
                         'motion_unsolvable:motion_retry_exhausted:needs_state')
        self.assertEqual(len(worker.jobs), 3)
        self.assertEqual(owner.retry_ledger.active_waits(), ())


if __name__ == "__main__":
    unittest.main()
