"""Read-only current-fact route checks retain navigation ownership."""
from dataclasses import FrozenInstanceError, replace
import unittest

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.route_risk import (
    RouteRiskDisposition, RouteRiskHook, RouteRiskVerdict,
)
from tests.motion_nav.test_d064_ground_direct_handoff import _goal, _world, _request
from tests.motion_nav.test_b07_step_transition import frame, profile as step_profile
from tests.motion_nav.test_b07_surface_planning import ordinary_profile
from tests.motion_nav.test_jump_up import jump_profile
from tests.motion_nav.test_navigation_session import _InlinePlanner, _ground_anchor, _source, _gap_session
from tests.motion_nav.test_route_cost_recipe_worker import TestRecipe


class RouteRiskTests(unittest.TestCase):
    def session(self, callback):
        world = _world(146, 16)
        current = frame(world, 146, (.5, -60., 1.5))
        session = NavigationSession("route-risk-test", NavigationSessionProfiles(
            ordinary_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile()})),
            planner_worker=_InlinePlanner(hold_first=True), clock_ns=lambda: 1_000_000_000)
        session.bind_source(_source())
        session.select_route_risk(callback, fact_basis="facts-146")
        session.start_goal("risk-goal", 1, _goal(7.5), current,
            planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)
        self.addCleanup(session.close)
        return session, current

    def propose(self, session, current):
        return session.propose(current, _ground_anchor(current), 2_000_000_000,
            input_ledger=InputApplicationLedger())

    def test_admission_four_dispositions(self):
        for disposition in RouteRiskDisposition:
            calls = []
            def callback(value):
                calls.append(value)
                return RouteRiskVerdict(disposition if value.hook is RouteRiskHook.ADMISSION
                    else RouteRiskDisposition.ALLOW, "diagnostic")
            with self.subTest(disposition=disposition):
                session, current = self.session(callback)
                before = session.current_computation_scope.generation
                proposal = self.propose(session, current)
                admitted = disposition in {RouteRiskDisposition.ALLOW, RouteRiskDisposition.PREFER_REPLAN}
                self.assertEqual(session.body_route_snapshot is not None, admitted)
                self.assertEqual([value.hook for value in calls],
                    [RouteRiskHook.ADMISSION, RouteRiskHook.EXECUTION])
                self.assertEqual(proposal.route_risk_signals[0].disposition, disposition)
                self.assertFalse(proposal.report.terminal)
                self.assertEqual(session.current_computation_scope.generation, before)
                self.assertEqual(session.diagnostics.retry_total_failures, 0)
                value = calls[0]
                self.assertEqual(value.route_geometry[0][0], current.body.position)
                self.assertGreater(value.route_geometry[-1][-1][2], 7.)
                self.assertEqual(value.preview[0], (0, current.body.position))
                self.assertLessEqual(value.preview[-1][0], 40)
                self.assertEqual(value.fact_basis, "facts-146")

    def test_execution_reports_without_extra_stop(self):
        reference, current = self.session(None)
        expected = self.propose(reference, current)
        for disposition in RouteRiskDisposition:
            with self.subTest(disposition=disposition):
                def callback(value):
                    return RouteRiskVerdict(disposition if value.hook is RouteRiskHook.EXECUTION
                        else RouteRiskDisposition.ALLOW, "diagnostic")
                session, current = self.session(callback)
                proposal = self.propose(session, current)
                self.assertIsNotNone(session.body_route_snapshot)
                self.assertFalse(proposal.report.terminal)
                self.assertEqual(proposal.route_risk_signals[-1].disposition, disposition)
                if disposition is not RouteRiskDisposition.UNSUPPORTED:
                    self.assertEqual(proposal.control_frame.intents[0].intent.movement,
                        expected.control_frame.intents[0].intent.movement)
                else:
                    self.assertIsNone(proposal.route_owner_id)
                    self.assertFalse(any(item.intent.movement and item.intent.movement.forward
                        for item in proposal.control_frame.intents))

    def test_callback_reentry_guard_on_four_entries(self):
        for entry in ("ingest", "propose", "update_goal", "cancel"):
            session, current = self.session(None)
            def callback(value):
                with self.assertRaisesRegex(ContractViolation, 'callbacks cannot reenter'):
                    if entry == "ingest": session.ingest(None)
                    elif entry == "propose": session.propose(None, None, 0)
                    elif entry == "update_goal": session.update_goal("risk-goal", 2, _goal(6.5))
                    else: session.cancel("callback")
                return RouteRiskVerdict(RouteRiskDisposition.ALLOW)
            session.select_route_risk(callback, fact_basis="guard")
            self.propose(session, current)

    def test_snapshot_is_frozen_and_execution_future_is_unknown(self):
        seen = []
        def callback(value):
            seen.append(value)
            return RouteRiskVerdict(RouteRiskDisposition.ALLOW)
        session, current = self.session(callback)
        self.propose(session, current)
        execution = seen[-1]
        self.assertIs(execution.hook, RouteRiskHook.EXECUTION)
        self.assertEqual(execution.position, current.body.position)
        self.assertEqual(execution.velocity_blocks_per_tick,
            tuple(value / 20. for value in current.body.velocity_blocks_per_second))
        self.assertEqual(execution.body_box, current.body.body_box.as_tuple())
        self.assertLessEqual(execution.unknown_after_tick, 1)
        with self.assertRaises(FrozenInstanceError): execution.fact_basis = "other"

    def test_admission_rejection_preserves_incumbent_and_quotas(self):
        session, current = self.session(None)
        old = self.propose(session, current)
        session.register_verified_submission(old, control_sequence=1,
            actual_movement=old.route_decision.movement)
        old_owner = session.body_route_snapshot.route_id
        next_frame = replace(current, body=replace(current.body, sequence_id=147))
        session.observe(next_frame, ())
        self.assertTrue(session.update_goal("risk-goal", 2, _goal(5.5)))
        def callback(value):
            return RouteRiskVerdict(RouteRiskDisposition.RETREAT_REQUIRED
                if value.hook is RouteRiskHook.ADMISSION else RouteRiskDisposition.ALLOW)
        session.select_route_risk(callback, fact_basis="changed-facts")
        before = session.current_computation_scope.generation
        proposal = self.propose(session, next_frame)
        self.assertEqual(session.body_route_snapshot.route_id, old_owner)
        self.assertEqual(proposal.route_owner_id, old_owner)
        self.assertEqual(proposal.body_activity.route_id, old_owner)
        self.assertEqual(session.current_computation_scope.generation, before)
        self.assertEqual(session.diagnostics.retry_total_failures, 0)
        self.assertTrue(proposal.route_risk_signals[0].body_owner_id)

    def test_execution_unsupported_keeps_a_real_selected_owner(self):
        session, current = self.session(None)
        old = self.propose(session, current)
        session.register_verified_submission(old, control_sequence=1,
            actual_movement=old.route_decision.movement)
        seen = []
        def callback(value):
            seen.append(value)
            return RouteRiskVerdict(RouteRiskDisposition.UNSUPPORTED
                if value.hook is RouteRiskHook.EXECUTION else RouteRiskDisposition.ALLOW)
        session.select_route_risk(callback)
        current = replace(current, body=replace(current.body, sequence_id=147))
        proposal = self.propose(session, current)
        self.assertEqual(proposal.route_owner_id, old.route_owner_id)
        movement = proposal.control_frame.intents[0].intent.movement
        self.assertEqual((movement.forward, movement.strafe, movement.jump,
            movement.sneak, movement.sprint), seen[-1].proposed_movement)

    def test_active_air_route_is_rejected_even_by_allow_callback(self):
        session, current, anchor = _gap_session(session_id="risk-gap")
        self.addCleanup(session.close)
        session.select_route_risk(lambda value: RouteRiskVerdict(RouteRiskDisposition.ALLOW))
        for sequence in range(current.body.sequence_id, current.body.sequence_id + 8):
            current = replace(current, body=replace(current.body, sequence_id=sequence))
            proposal = session.propose(current, replace(anchor, observation_sequence_id=sequence),
                2_000_000_000, input_ledger=InputApplicationLedger())
            admission = [signal for signal in proposal.route_risk_signals
                if signal.hook is RouteRiskHook.ADMISSION]
            if admission:
                self.assertIs(admission[0].disposition, RouteRiskDisposition.UNSUPPORTED)
                self.assertIsNone(session.body_route_snapshot)
                self.assertFalse(proposal.report.terminal)
                break
        else:
            self.fail("gap planner did not reach final admission")

    def test_ownerless_airborne_recovery_is_report_only(self):
        def callback(value):
            return RouteRiskVerdict(RouteRiskDisposition.RETREAT_REQUIRED)
        session, current = self.session(callback)
        # The target has been accepted, but no route has taken the body yet.
        from mc2p.motion_nav.world_model import Aabb
        current = replace(current, body=replace(current.body, is_on_ground=False,
            position=(.5, -59.5, 1.5), body_box=Aabb(.2, -59.5, 1.2, .8, -57.7, 1.8)))
        proposal = self.propose(session, current)
        self.assertEqual(len([signal for signal in proposal.route_risk_signals
            if signal.hook is RouteRiskHook.EXECUTION]), 1)
        self.assertFalse(proposal.report.terminal)
        self.assertTrue(proposal.route_risk_signals[-1].body_owner_id)

    def test_no_table_direct_keeps_delayed_recipe_work(self):
        session, current = self.session(lambda value: RouteRiskVerdict(RouteRiskDisposition.ALLOW))
        request = replace(_request(current.world), goal_id="risk-goal", goal_revision=1,
            cost_recipe=TestRecipe(geometry_coverage=(-1, 1, -60, -60, 0, 15)))
        session.start(request, current)
        self.propose(session, current)
        owned = session.async_work_diagnostics[0].planning_work
        self.assertTrue(owned)
        current = replace(current, body=replace(current.body, sequence_id=147))
        session.observe(current, ())
        self.assertTrue(session.update_goal("risk-goal", 2, _goal(5.5)))
        proposal = self.propose(session, current)
        self.assertIsNotNone(session.body_route_snapshot)
        self.assertTrue(proposal.route_owner_id.endswith("-direct"))
        self.assertEqual(session.async_work_diagnostics[0].planning_work, owned)
        self.assertIsNone(session.latest_route_costs)

    def test_same_support_submits_table_only_work(self):
        session, current = self.session(lambda value: RouteRiskVerdict(RouteRiskDisposition.ALLOW))
        request = replace(_request(current.world), goal_id="risk-goal", goal_revision=1,
            goal=_request(current.world).start, goal_state=_goal(1.8),
            cost_recipe=TestRecipe(geometry_coverage=(-1, 1, -60, -60, 0, 15)))
        session.start(request, current)
        self.propose(session, current)
        jobs = session._planner.jobs
        self.assertEqual(len(jobs), 1)
        self.assertTrue(jobs[0][3].build_costs_only)
        self.assertTrue(session.async_work_diagnostics[0].planning_work)


if __name__ == '__main__':
    unittest.main()
