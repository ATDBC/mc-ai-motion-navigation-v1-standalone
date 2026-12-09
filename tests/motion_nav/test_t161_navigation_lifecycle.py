"""T161：准备好后继不会提前结束身体责任，也不会再次消费恢复授权。"""
from dataclasses import replace
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.navigation_lifecycle import NavigationTransitionAction
from mc2p.motion_nav.navigation_handoff import NavigationHandoffCoordinator
from mc2p.motion_nav.body_control import StopCause
from mc2p.motion_nav.navigation_session import NavigationSessionState
from mc2p.motion_nav.planning_coordinator import PlanningCoordinator, PlanningAttemptPermitKind
from mc2p.motion_nav.known_map_planner import (
    PlanningBlocker, PlanningBlockerKind, PlanningFrontierKind, PlanningInformationNeed,
)
from tests.motion_nav.delayed_planner import DelayedPlanner, FlatSessionDriver, flat_goal
from tests.sim import evasion_experiment as experiment
from tests.sim.runner import InlineMotionWorker


class _FramePlanner(DelayedPlanner):
    pid = None


class _InlineMotion(InlineMotionWorker):
    pid = None


class NavigationLifecycleRegressionTests(unittest.TestCase):
    def test_prepared_ground_route_does_not_complete_pending_body_handoff(self):
        driver = FlatSessionDriver(keep_active=True, direct_first=True)
        self.addCleanup(driver.close)
        driver.start(flat_goal((.5, 64., 2.7)))
        driver.session._handoff.stage_reanchor(request_id='body-release',
            cause=StopCause.DEPENDENCY_CHANGED, reason='dependency_changed')
        pending = driver.session._handoff.stop_request
        self.assertNotEqual(driver.session._request.start, driver.session._request.goal)
        driver.session._activate_ground_direct_route(driver.frame, driver.anchor, driver.ledger)
        self.assertIsNotNone(driver.session.active_route)
        self.assertIs(driver.session._handoff.stop_request, pending)

    def test_completing_replanning_with_unreleased_body_is_still_illegal(self):
        handoff = NavigationHandoffCoordinator()
        handoff.stage_reanchor(request_id='body-release', cause=StopCause.DEPENDENCY_CHANGED,
                               reason='dependency_changed')
        with self.assertRaisesRegex(ContractViolation, 'before body handoff'):
            handoff.complete_replanning()

    def test_revision_during_prepared_recovery_then_direct_fallback_spends_once(self):
        self._revision_during_recovery(stopping=True)

    def test_revision_during_prepared_recovery_then_refusal_spends_once(self):
        self._revision_during_recovery(stopping=False)

    def _revision_during_recovery(self, *, stopping):
        driver = FlatSessionDriver(default_delay=5, keep_active=True, direct_first=True)
        self.addCleanup(driver.close)
        attempts = []
        original = PlanningCoordinator.begin

        def begin(coordinator, request, frame, **kwargs):
            attempts.append(kwargs['permit'])
            return original(coordinator, request, frame, **kwargs)

        with patch.object(PlanningCoordinator, 'begin', begin):
            driver.start(flat_goal((.5, 64., 18.5)))
            driver.advance(16)
            driver.impulse((0., 0., .65))
            driver.tick()
            recovery = driver.session._handoff.stop_request
            self.assertIsNotNone(recovery)
            self.assertTrue(any(p.recovery_identity == recovery.recovery_identity for p in attempts))
            # T160 tick 100 has prepared a successor while STOPPING. Deliver
            # that lifecycle event before the newer revision (tick 104).
            if stopping:
                driver.session._transition(NavigationTransitionAction.BEGIN_STOPPING,
                                           'planning_restart_waits_for_handoff_evidence')
            goal = flat_goal((18.5, 64., driver.state.position[2]))
            self.assertTrue(driver.revise(goal))
            self.assertEqual(driver.session._handoff.stop_request.recovery_identity,
                             recovery.recovery_identity)
            driver.advance(160)

        self.assertIsNot(driver.session.report.state, NavigationSessionState.FAILED)
        self.assertEqual(driver.session.report.reason, 'goal_state_satisfied')
        self.assertIsNone(driver.session._handoff.stop_request)
        self.assertEqual(len({p.permit_id for p in attempts}), len(attempts))
        revision_permits = [p for p in attempts if p.goal_revision == 2]
        self.assertTrue(revision_permits)
        self.assertIs(revision_permits[0].kind, PlanningAttemptPermitKind.TASK_UPDATE)
        self.assertEqual(driver.session.diagnostics.recovery_total_starts, 1)

    def test_information_completion_after_body_release_does_not_leave_planning_empty(self):
        # Exact E02: the plan becomes information work before body release;
        # a new observation completes that information after propose returns.
        from tests.sim.event_impulse_matrix import run_one
        row, trace, _ = run_one(dict(course='irregular-field', target_jump=2,
            timing='takeoff', offset=6, disturbance='knock-fwd',
            risk_tiered_tracking='full'))
        self.assertNotIn(row['outcome'], ('exception', 'timeout'), row)
        self.assertEqual(row['status'], 'applied', row)
        self.assertNotIn('I15', row['violation_kinds'], row['violations'])
        planning_frames = [frame for frame in trace if frame['session_state'] == 'planning']
        self.assertTrue(planning_frames)
        for frame in planning_frames:
            self.assertTrue(frame['planning_work_owned'], frame['movement_tick'])
            self.assertTrue(frame['planning_work_identity_valid'], frame['movement_tick'])

    def test_body_release_reissues_after_information_work_completed(self):
        self._prepared_work_at_body_release(complete_information=True)

    def test_body_release_keeps_valid_prepared_work(self):
        self._prepared_work_at_body_release(complete_information=False)

    def _prepared_work_at_body_release(self, *, complete_information):
        driver = FlatSessionDriver(default_delay=100, keep_active=True, direct_first=True)
        self.addCleanup(driver.close)
        driver.start(flat_goal((.5, 64., 18.5)))
        # Let the first real plan arrive, then push the executing body.
        driver.advance(110)
        driver.impulse((0., 0., .65))
        driver.tick()
        session = driver.session
        self.assertIsNotNone(session._handoff.stop_request)
        original_request = session._request
        planning = session._planning_coordinator
        original_identity = planning.work_identity
        self.assertIsNotNone(original_identity)
        released = []
        complete_identity = []
        clear_execution = session._clear_active_execution
        resolve_retry = session._resolve_pending_retry
        release_state = []
        resolving = [False]

        def resolve_with_snapshot(frame):
            resolving[0] = True
            try:
                resolve_retry(frame)
            finally:
                resolving[0] = False
            if released and not release_state:
                release_state.append((session.report.state, session.diagnostics,
                    session._request, planning.work_identity))

        def clear_with_information_event():
            cleared = clear_execution()
            if cleared and resolving[0] and not released:
                released.append(driver.frame.body.movement_tick_id)
                if complete_information:
                    # Replay E02's event boundary: the prepared plan transfers
                    # to information, and a typed fact query completes that work
                    # before the body-release destination is selected. No
                    # diagnostic flag or work-owned boolean is overwritten.
                    blocker = PlanningBlocker((0, 65, 0),
                        PlanningBlockerKind.CLEARANCE, 'clearance',
                        PlanningFrontierKind.SEARCH_EDGE, 'release-frontier')
                    need = PlanningInformationNeed(driver.frame.session.value,
                        'release-information', original_request.request_id,
                        original_request.goal_id, original_request.goal_revision,
                        1, (blocker,), False)
                    # The result receipt arrives at this boundary, as in E02.
                    driver.planner.jobs[:] = [replace(job, ready_tick=driver.planner.tick)
                        for job in driver.planner.jobs]
                    planning._poll_results()
                    planning._information_need = need
                    session._retry_ledger.set_blockers((
                        planning._blocker_id(blocker.blocker_key),))
                    planning._begin_information_work(driver.frame, need)
                    planning._terminal_update = planning._information_update(need)
                    complete_identity.append(planning.work_identity)
                    planning.confirm_information_fact(need.selection_revision,
                        blocker.blocker_key, driver.frame, edge_probe=None)
                    self.assertFalse(planning.has_owned_work)
            return cleared

        with patch.object(session, '_clear_active_execution', clear_with_information_event), \
             patch.object(session, '_resolve_pending_retry', resolve_with_snapshot):
            for _ in range(30):
                driver.tick()
                if released:
                    break
        self.assertTrue(released, 'the physical input tail never released')
        self.assertIsNone(session._handoff.stop_request)
        state, diagnostics, request, identity = release_state[0]
        self.assertIs(state, NavigationSessionState.PLANNING)
        self.assertTrue(diagnostics.planning_work_owned)
        self.assertTrue(diagnostics.planning_work_identity_valid)
        self.assertTrue(diagnostics.planning_permit_identity_valid)
        if complete_information:
            self.assertNotEqual(request.request_id, original_request.request_id)
            self.assertNotEqual(identity, original_identity)
            self.assertTrue(any(event.identity == complete_identity[0]
                and event.operation == 'finish'
                and event.cause == 'information_fact_acquired'
                for event in planning.async_diagnostics.events))
        else:
            self.assertEqual(request.request_id, original_request.request_id)
            self.assertEqual(identity, original_identity)

    def test_fence_center_fixed_push_waits_for_body_handoff(self):
        # Exact T160 fence_center-00-fixed_push geometry and hits. The first
        # result is released after 12 ticks; subsequent results after one.
        planner = _FramePlanner((12,), default_delay=1)
        original = experiment.NavigationSession.propose
        failures = []
        pending_ticks = []
        released_at_goal = []

        def propose(session, frame, *args, **kwargs):
            planner.tick = frame.body.movement_tick_id
            try:
                result = original(session, frame, *args, **kwargs)
            except ContractViolation as error:
                failures.append((planner.tick, str(error)))
                raise
            if session._handoff.stop_request is not None:
                pending_ticks.append(planner.tick)
            if session.report.reason == 'goal_state_satisfied':
                released_at_goal.append((planner.tick, session._handoff.stop_request is None))
            return result

        base = Path('.tmp/codex-T161/test-runs')
        base.mkdir(parents=True, exist_ok=True)
        output = Path(tempfile.mkdtemp(prefix='fence-', dir=base))
        with patch.object(experiment, 'PlannerWorker', lambda: planner), \
             patch.object(experiment, 'MotionSolverWorker', _InlineMotion), \
             patch.object(experiment.NavigationSession, 'propose', propose):
            result = experiment.episode(experiment.scenario_variants('fence_center', count=1)[0],
                                        'fixed_push', output, pace_seconds=0)
        self.assertFalse(failures, failures)
        # The hit at the goal is what opens the pending body handoff; its tick
        # follows the approach timing, so read it from the run.
        goal_hit = result['hit_ticks'][2]
        self.assertIn(goal_hit, pending_ticks)
        released_after_hit = [released for tick, released in released_at_goal if tick > goal_hit]
        self.assertTrue(released_after_hit)
        self.assertTrue(all(released_after_hit))
        self.assertIsNone(result['error'])
        self.assertNotEqual(result['navigation_final']['reason'], 'navigation_internal_contract_failure')

    def test_fixture_prewarm_finishes_planning_without_advancing_physics(self):
        from tests.observation_v3_fixtures import valid_snapshot_v3
        driver = FlatSessionDriver()
        self.addCleanup(driver.close)
        state = driver.state
        result = experiment.prewarm_planner(driver.planner, driver.session,
                                             valid_snapshot_v3(sequence=driver.sequence))
        self.assertEqual(result['status'], 'complete')
        self.assertEqual(driver.state, state)
        self.assertEqual(driver.rows, [])
        self.assertIsNone(driver.session._request)
        self.assertEqual(len(driver.planner.submissions), 1)
        self.assertFalse(driver.planner.jobs)


if __name__ == '__main__':
    unittest.main()
