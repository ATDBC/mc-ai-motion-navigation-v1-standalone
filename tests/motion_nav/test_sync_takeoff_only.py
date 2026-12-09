"""Capability declarations select the sole takeoff path and bound diagnostics."""
from collections import deque
from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

from mc2p.contracts.common import ContractViolation
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.motion_nav.actions.contracts import SolveTiming
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY, ActionRegistry, solving_action_spec
from mc2p.motion_nav.action_route_executor import ActionRouteState
from mc2p.motion_nav.body_control import BodyControlProgress
from mc2p.motion_nav.motion_solver import SolveResult, SolveStatus, load_air_transition_solver_policies
from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator
from tests.motion_nav import test_b10_motion_candidate as candidates
from tests.motion_nav import test_sync_takeoff_prototype as prototype
from tests.motion_nav.test_r27_async_admission import DeferredMotionWorker, gap_owner
from tests.motion_nav.test_action_continuity_formal import _DeliveryWorker
from tests.sim.backend import Perturbations
from tests.sim.continuous_height_matrix import height_action_scenarios
from tests.sim.runner import run
from tests.sim.continuity_courses import long_jump_courses, course_scene
from tests.sim.runner import Scenario


class SyncTakeoffOnlyTests(unittest.TestCase):
    def owner(self, **kwargs):
        return prototype.SyncTakeoffTests.owner(self, **kwargs)

    def test_all_solving_kinds_keep_strategy_and_geometry(self):
        policies = load_air_transition_solver_policies(Path(
            'config/motion-navigation/verified-height-transitions-v1.json'))
        self.assertEqual(set(policies), {'jump_up', 'long_jump', 'jump_gap', 'controlled_drop'})
        for spec in ACTION_REGISTRY.specs:
            with self.subTest(kind=spec.kind_name):
                expected = (SolveTiming.SYNC_TAKEOFF if spec.kind_name in {'jump_up', 'long_jump'}
                            else SolveTiming.BACKGROUND if spec.kind_name in {'jump_gap', 'controlled_drop'}
                            else None)
                self.assertIs(spec.solve_timing, expected)
                self.assertEqual(spec.needs_solving, expected is not None)
                self.assertEqual(spec.needs_background_solving, expected is SolveTiming.BACKGROUND)
                if spec.needs_solving:
                    self.assertIs(solving_action_spec(spec.kind_name), spec)
                    self.assertTrue(callable(spec.solve_geometry))

    def test_solve_timing_and_sync_templates_are_typed(self):
        spec = solving_action_spec('jump_up')
        for changes in ({'solve_timing': 'sync_takeoff'}, {'solve_timing': None},
                        {'sync_takeoff_templates': []}, {'sync_takeoff_templates': (object(),)}):
            with self.subTest(changes=changes), self.assertRaises(ContractViolation):
                ActionRegistry((replace(spec, **changes),))

    def test_jumpup_uses_same_ranked_three_templates_and_longjump_uses_all(self):
        spec = solving_action_spec('jump_up')
        self.assertEqual(tuple((t.pre_action_forward_ticks, t.post_action_ticks)
                               for t in spec.sync_takeoff_templates), ((0, 8), (1, 8), (0, 1)))
        for template in spec.sync_takeoff_templates:
            self.assertEqual((template.action_forward_axis, template.jump, template.sprint,
                              template.post_action_axis, template.post_action_sprint,
                              template.post_action_until_landing), (1, True, True, 1, None, False))
        self.assertIsNone(solving_action_spec('long_jump').sync_takeoff_templates)

    def test_pure_sync_route_starts_without_worker(self):
        state = self.owner(with_walk=True, worker_factory=lambda: None)
        owner, frame, anchor, world, ledger, worker = state
        self.assertIsNone(worker)
        decision = owner.decide(frame, anchor, ledger, world, changed_cells=(),
                                current_scope=owner.computation_scope)
        self.assertTrue(decision.movement.jump)
        self.assertEqual(decision.verified_command_index, 0)
        self.assertIs(decision.state, ActionRouteState.RUNNING)

    def test_pure_sync_route_ignores_dead_injected_worker(self):
        worker = DeferredMotionWorker()
        worker.is_alive = Mock(return_value=False)
        state = self.owner(with_walk=True, worker_factory=lambda: worker)
        owner, frame, anchor, world, ledger, _ = state
        decision = owner.decide(frame, anchor, ledger, world, changed_cells=(),
                                current_scope=owner.computation_scope)
        self.assertTrue(decision.movement.jump)
        self.assertIs(decision.state, ActionRouteState.RUNNING)
        self.assertEqual(worker.jobs, [])
        self.assertNotEqual(owner.last_failure_reason, 'motion_solver_worker_died')

    def test_common_recovery_submit_does_not_send_sync_action_to_worker(self):
        owner, _, anchor, world, _, worker = self.owner()
        owner._submit_action(0, anchor, world)
        self.assertEqual(worker.jobs, [])
        self.assertIsNone(owner._pending_job)
        self.assertIsNone(owner._pending_connection)

    def test_sync_routes_complete_without_submitting_or_depending_on_worker(self):
        jump_up = next(case for case in height_action_scenarios() if case.name == 'jump_up_1')
        course = next(case for case in long_jump_courses() if case.name == 'lj-gap-2')
        long_jump = Scenario(course.name, course_scene(course), course.start, course.goal,
                             yaw_degrees=course.yaw_degrees, max_ticks=600)
        for scenario, expected_kind in ((jump_up, 'jump_up'), (long_jump, 'long_jump')):
            for availability in ('alive', 'absent', 'dead'):
                with self.subTest(kind=expected_kind, worker=availability):
                    worker = _DeliveryWorker(delivery_polls=0)
                    worker.is_alive = Mock(return_value=availability != 'dead')
                    coordinators = []

                    def coordinator_factory(route, executor, injected_worker, **kwargs):
                        self.assertIs(injected_worker, worker)
                        owner = MotionRouteCoordinator(
                            route, executor, None if availability == 'absent' else worker,
                            **kwargs)
                        coordinators.append(owner)
                        return owner

                    # Replace only the coordinator's transport at construction;
                    # admission, proof, ledger and physical execution stay real.
                    with patch('mc2p.motion_nav.navigation_session.MotionRouteCoordinator',
                               side_effect=coordinator_factory):
                        result = run(scenario, motion_factory=lambda: worker)
                    self.assertEqual(result.outcome, 'success', result.reason)
                    self.assertEqual(result.damage, 0.)
                    self.assertEqual(result.violations, [])
                    self.assertTrue(coordinators)
                    self.assertIn(expected_kind, {check['kind'] for owner in coordinators
                                                 for check in owner.sync_takeoff_checks})
                    self.assertEqual(worker.jobs, [])
                    self.assertTrue(all(owner.worker is (
                        None if availability == 'absent' else worker) for owner in coordinators))

    def test_background_gap_still_submits_a_worker_job(self):
        worker = DeferredMotionWorker()
        owner, frame, anchor, world, ledger = gap_owner(worker)
        self.addCleanup(owner.result_inbox.close)
        owner.decide(frame, anchor, ledger, world, changed_cells=(),
                     current_scope=owner.computation_scope)
        self.assertTrue(worker.jobs)
        self.assertTrue(all(job.request.kind == 'jump_gap' for job in worker.jobs))

    def test_exhausted_sync_takeoff_reports_a_valid_phase_and_keeps_candidate_details(self):
        owner, frame, anchor, world, ledger, _ = self.owner(speed=0.)
        reasons = ('validated_candidates_failed',
                   'candidate_1:landing_recovery_margin',
                   'candidate_2:landing_recovery_margin')
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NO_SOLUTION_WITHIN_SEARCH,
                                            candidates_evaluated=2, reasons=reasons)):
            decision = owner.decide(frame, anchor, ledger, world, changed_cells=(),
                                    current_scope=owner.computation_scope)

        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
        progress = BodyControlProgress('route/verified', decision.reason_code, 0,
                                       decision.action_index, None)
        self.assertEqual(progress.phase_label, 'motion_unsolvable:validated_candidates_failed')
        self.assertEqual(owner.sync_takeoff_checks[-1]['reasons'], reasons)

    def test_check_history_retains_recent_records_and_counts_drops(self):
        owner, frame, anchor, world, ledger, _ = self.owner(with_walk=True)
        self.assertIsInstance(owner.sync_takeoff_checks, deque)
        capacity = owner.sync_takeoff_checks.maxlen
        self.assertEqual(capacity, 256)
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NO_SOLUTION_WITHIN_SEARCH)):
            for offset in range(capacity + 3):
                current = replace(anchor, movement_tick_id=10 + offset,
                    observation_sequence_id=3 + offset,
                    physics_state=replace(anchor.physics_state, movement_tick_id=10 + offset))
                owner._check_sync_takeoff(frame, current, world, (), ledger)
        self.assertEqual(owner.sync_takeoff_check_count, capacity + 3)
        self.assertEqual(owner.sync_takeoff_checks_dropped, 3)
        self.assertEqual(len(owner.sync_takeoff_checks), capacity)
        self.assertEqual(owner.sync_takeoff_checks[0]['movement_tick'], 13)
        self.assertEqual(owner.sync_takeoff_checks[-1]['movement_tick'], 12 + capacity)

    def test_jumpup_command_loss_at_each_release_boundary_recovers(self):
        base = next(case for case in height_action_scenarios() if case.name == 'jump_up_1')
        for boundary in (0, 1, 2):
            with self.subTest(boundary=boundary):
                injection = {}

                def control(context):
                    context.driver.tick(BehaviorProfileV0(), context.clock[0] + 500_000_000)
                    coordinator = context.session._coordinator
                    if injection or coordinator is None:
                        return ()
                    proofs = tuple(candidate.proof for candidate in
                                   coordinator.executor._verified_motion.values())
                    if not proofs:
                        return ()
                    proof = proofs[0]
                    eligible = tuple(index for index in proof.release_safe_command_indices
                                     if index + 1 < len(proof.commands))
                    self.assertGreaterEqual(len(eligible), 3)
                    selected = (eligible[0], eligible[len(eligible) // 2], eligible[-1])[boundary]
                    tick = proof.execution_window.earliest_start_tick + selected + 1
                    self.assertGreater(tick, context.backend.movement_tick)
                    context.backend.perturbations.late_ticks = frozenset({tick})
                    injection['tick'] = tick
                    return ()

                # The explicit worker is only a spy; synchronous proof ownership
                # supplies the fault timing without a background result.
                worker = _DeliveryWorker(delivery_polls=0)
                result = run(replace(base, perturbations=Perturbations(), max_ticks=500),
                             motion_factory=lambda: worker, control_step=control)
                self.assertTrue(injection)
                self.assertEqual(result.outcome, 'success', result.reason)
                self.assertEqual(result.damage, 0.)
                self.assertEqual(result.violations, [])
                self.assertIn(('late_input', injection['tick']), result.applied_perturbations)
                self.assertEqual(worker.jobs, [])


if __name__ == '__main__':
    unittest.main()
