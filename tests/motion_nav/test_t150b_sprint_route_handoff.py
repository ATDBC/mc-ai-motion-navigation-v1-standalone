"""Ground route replacement may overlap a known, sampled Sprint lease."""
from dataclasses import replace
import unittest

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.action_route_executor import ActionRouteState
from mc2p.motion_nav.action_route import JumpUpSegment, WalkSegment
from mc2p.motion_nav.ground_traversal import verify_ground_traversal
from mc2p.motion_nav.body_control import BodyControlPhase, StopCause
from mc2p.motion_nav.execution_supervisor import ExecutionSupervisor
from mc2p.motion_nav.online_motion import (
    AnchorBuildStatus, InputApplicationLedger, InputApplicationStatus,
    StateAnchorBuilder, input_application_has_finished,
)
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.route_body_controller import RouteControl
from mc2p.motion_nav.jump_up import JumpUpEdge
from tests.motion_nav.test_b10_online_motion import action, sample
from tests.motion_nav.test_fixed_route_walk import profile
from tests.motion_nav.test_ground_traversal import traversal_fixture
from tests.motion_nav import test_execution_supervisor as supervisor_fixtures


class SprintLeaseHandoffTests(unittest.TestCase):
    def fixture(self):
        fixture = supervisor_fixtures.ExecutionSupervisorTests()
        incumbent, current, anchor = fixture._control()
        incumbent.executor.state = ActionRouteState.RUNNING
        supervisor = ExecutionSupervisor()
        ledger = InputApplicationLedger()
        self.assertTrue(supervisor.offer_route(incumbent, current, ledger, anchor))
        movement = MovementV1(forward=1, sprint=True)
        ledger.submit(current.session, action(1, movement, lease=2), requested_first_tick=6)
        ledger.observe_sample(sample(1, 6, sprint=True))
        built = StateAnchorBuilder(ruleset=JAVA_1_21_RULESET, input_projection_version="test").build(
            session=current.session, observation_sequence_id=current.body.sequence_id,
            movement_tick_id=6, phase=anchor.phase, physics_state=anchor.physics_state, ledger=ledger)
        self.assertIs(built.status, AnchorBuildStatus.READY)
        anchor = built.anchor
        supervisor.record_selected_route_input(incumbent, 0, control_sequence=1,
                                              body_phase=BodyControlPhase.TRACKING)
        route = replace(incumbent.route, source_request_id="successor", goal_revision=2)
        successor = RouteControl(route, fixture._executor(route, ActionRouteState.RUNNING, "tracking"))
        return supervisor, ledger, incumbent, successor, current, anchor, movement

    def test_on_time_successor_never_brakes_or_retires_unsampled_lease(self):
        supervisor, ledger, incumbent, successor, current, anchor, movement = self.fixture()
        before = ledger.record(1)
        self.assertTrue(supervisor.offer_route(successor, current, ledger, anchor))
        self.assertIs(supervisor.incumbent_route, incumbent)
        self.assertIs(incumbent.executor.state, ActionRouteState.RUNNING)
        self.assertEqual(ledger.record(1), before)
        ledger.submit(current.session, action(2, movement, lease=2), requested_first_tick=7)
        self.assertFalse(input_application_has_finished(ledger.record(1)))
        supervisor.adopt_route_selection(current, selected=True, control_sequence=2, movement=movement)
        self.assertFalse(input_application_has_finished(ledger.record(1)))
        ledger.observe_sample(sample(2, 7, sprint=True))
        self.assertIs(ledger.record(1).status, InputApplicationStatus.SUPERSEDED)
        self.assertEqual(ledger.record(1).applied_ticks, (6,))

    def test_grounded_observation_can_transfer_a_sampled_walk_sprint_lease(self):
        supervisor, ledger, incumbent, successor, current, _, _ = self.fixture()
        current = replace(current, body=replace(current.body, movement_tick_id=6))
        previous_input = ledger.record(1)

        self.assertTrue(supervisor.offer_route(successor, current, ledger, None))

        self.assertEqual(supervisor.last_offer_diagnostic["branch"], "sampled_ground_lease")
        self.assertIs(supervisor.incumbent_route, incumbent)
        self.assertIs(supervisor.route, successor)
        self.assertEqual(ledger.record(1), previous_input)

    def test_observation_does_not_transfer_an_unconfirmed_tick_or_strict_route(self):
        for case in ("unconfirmed", "airborne", "safe_handoff", "strict_successor"):
            with self.subTest(case=case):
                supervisor, ledger, incumbent, successor, current, _, _ = self.fixture()
                current = replace(current, body=replace(current.body, movement_tick_id=6))
                if case == "unconfirmed":
                    current = replace(current, body=replace(
                        current.body, sequence_id=7, movement_tick_id=7))
                elif case == "airborne":
                    current = replace(current, body=replace(current.body, is_on_ground=False))
                elif case == "safe_handoff":
                    incumbent.executor.requires_safe_handoff = lambda _: True
                elif case == "strict_successor":
                    jump = JumpUpSegment(
                        JumpUpEdge((0, 1, 0), (1, 2, 0), "jump-test", (1, 0), 1., ()), ())
                    route = replace(successor.route, validation_plan=None, action_route=replace(
                        successor.route.action_route, actions=(*successor.route.action_route.actions, jump)))
                    fixture = supervisor_fixtures.ExecutionSupervisorTests()
                    successor = RouteControl(
                        route, fixture._executor(route, ActionRouteState.RUNNING, "jump"))

                self.assertFalse(supervisor.offer_route(successor, current, ledger, None))
                self.assertIs(supervisor.route, incumbent)
                self.assertIs(ledger.record(1).status, InputApplicationStatus.PARTIALLY_APPLIED)

    def test_observation_cannot_replace_or_start_a_proved_traversal(self):
        state, fixed_route, world = traversal_fixture()
        proof = verify_ground_traversal(state, fixed_route, world, profile(), maximum_ticks=80).plan
        self.assertIsNotNone(proof)
        traversal = WalkSegment(fixed_route, ((0, 1, 0),), proof.dependencies, traversal_plan=proof)
        for strict_incumbent in (False, True):
            with self.subTest(strict_incumbent=strict_incumbent):
                fixture = supervisor_fixtures.ExecutionSupervisorTests()
                ordinary, current, _ = fixture._control()
                route = replace(ordinary.route, validation_plan=None, action_route=replace(
                    ordinary.route.action_route, actions=(traversal,)))
                strict = RouteControl(route, fixture._executor(route, ActionRouteState.RUNNING, "strict"))
                incumbent, successor = (strict, ordinary) if strict_incumbent else (ordinary, strict)
                supervisor = ExecutionSupervisor()
                ledger = InputApplicationLedger()
                current = replace(current, body=replace(current.body, movement_tick_id=6))
                self.assertTrue(supervisor.offer_route(incumbent, current, ledger, None))

                self.assertFalse(supervisor.offer_route(successor, current, ledger, None))
                self.assertEqual(supervisor.last_offer_diagnostic["branch"], "missing_anchor")
                self.assertIs(supervisor.route, incumbent)

    def test_computed_successor_arrives_one_tick_late(self):
        supervisor, ledger, incumbent, successor, current, anchor, movement = self.fixture()
        self.assertTrue(supervisor.offer_route(successor, current, ledger, anchor))
        ledger.submit(current.session, action(2, movement, lease=2), requested_first_tick=7)
        supervisor.adopt_route_selection(current, selected=True, control_sequence=2, movement=movement)
        # The successor is already computed/submitted. Client tick 7 still
        # samples the incumbent, then tick 8 samples the delayed successor.
        self.assertIs(ledger.record(1).status, InputApplicationStatus.PARTIALLY_APPLIED)
        self.assertIs(ledger.record(2).status, InputApplicationStatus.IN_FLIGHT)
        ledger.observe_sample(sample(1, 7, sprint=True))
        self.assertEqual(ledger.record(1).applied_ticks, (6, 7))
        self.assertIs(ledger.record(1).status, InputApplicationStatus.APPLIED)
        self.assertIs(ledger.record(2).status, InputApplicationStatus.IN_FLIGHT)
        ledger.observe_sample(sample(2, 8, sprint=True))
        self.assertEqual(ledger.record(2).applied_ticks, (8,))
        self.assertIs(ledger.record(2).status, InputApplicationStatus.PARTIALLY_APPLIED)
        self.assertTrue(all(s.forward == 1 and s.sprint for s in ledger.samples_between(6, 8)))
        self.assertEqual(incumbent.executor._stop_cause, StopCause.ROUTE_REPLACED)

    def test_unselected_or_rejected_successor_preserves_incumbent_lease(self):
        for rejected in (False, True):
            with self.subTest(rejected=rejected):
                supervisor, ledger, incumbent, successor, current, anchor, movement = self.fixture()
                self.assertTrue(supervisor.offer_route(successor, current, ledger, anchor))
                if rejected:
                    ledger.submit(current.session, action(2, movement), requested_first_tick=7)
                    ledger.reject(2, at_tick=7)
                supervisor.adopt_route_selection(current, selected=False)
                self.assertIs(supervisor.incumbent_route, incumbent)
                self.assertIs(incumbent.executor.state, ActionRouteState.RUNNING)
                self.assertIs(ledger.record(1).status, InputApplicationStatus.PARTIALLY_APPLIED)
                ledger.observe_sample(sample(1, 7, sprint=True))
                self.assertEqual(ledger.record(1).applied_ticks, (6, 7))

    def test_no_replacement_missed_frame_keeps_original_two_tick_lease(self):
        supervisor, ledger, incumbent, _, _, _, _ = self.fixture()
        ledger.observe_sample(sample(1, 7, sprint=True))
        self.assertIs(supervisor.incumbent_route, incumbent)
        self.assertEqual(ledger.record(1).action.valid_for_ticks, 2)
        self.assertEqual(ledger.record(1).applied_ticks, (6, 7))
        self.assertIs(ledger.record(1).status, InputApplicationStatus.APPLIED)

    def test_airborne_recovery_foreign_input_and_missing_samples_still_refuse(self):
        for case in ("airborne", "recovery", "entry_recovery", "landing_protection", "foreign_sequence", "foreign_action", "missing_sample", "stale_anchor", "unknown_sequence"):
            with self.subTest(case=case):
                supervisor, ledger, incumbent, successor, current, anchor, _ = self.fixture()
                if case == "airborne":
                    current = replace(current, body=replace(current.body, is_on_ground=False))
                elif case == "recovery":
                    incumbent.executor.state = ActionRouteState.CANCELLING
                elif case == "entry_recovery":
                    supervisor.record_selected_route_input(incumbent, 0, control_sequence=1,
                                                          body_phase=BodyControlPhase.ENTRY_RECOVERY)
                elif case == "landing_protection":
                    incumbent.executor.requires_safe_handoff = lambda _frame: True
                elif case == "foreign_sequence":
                    supervisor.record_selected_route_input(incumbent, 0, control_sequence=99,
                                                          body_phase=BodyControlPhase.TRACKING)
                elif case == "foreign_action":
                    supervisor.record_selected_route_input(incumbent, 1, control_sequence=1,
                                                          body_phase=BodyControlPhase.TRACKING)
                elif case == "unknown_sequence":
                    supervisor.record_selected_route_input(incumbent, 0,
                                                          body_phase=BodyControlPhase.TRACKING)
                elif case == "missing_sample":
                    anchor = replace(anchor, movement_tick_id=7)
                    current = replace(current, body=replace(current.body, sequence_id=7))
                    anchor = replace(anchor, observation_sequence_id=7)
                elif case == "stale_anchor":
                    anchor = replace(anchor, observation_sequence_id=5)
                self.assertFalse(supervisor.offer_route(successor, current, ledger, anchor))
                self.assertFalse(supervisor.has_pending_route)
                self.assertEqual(ledger.record(1).applied_ticks, (6,))

    def test_successor_starting_with_jump_still_refuses_ground_lease_transfer(self):
        supervisor, ledger, incumbent, successor, current, anchor, _ = self.fixture()
        jump = JumpUpSegment(JumpUpEdge((0, 1, 0), (1, 2, 0), "jump-test", (1, 0), 1., ()), ())
        route = replace(successor.route,
                        action_route=replace(successor.route.action_route, actions=(jump,)),
                        validation_plan=None)
        executor = supervisor_fixtures.ExecutionSupervisorTests()._executor(route, ActionRouteState.RUNNING, "jump")
        successor = RouteControl(route, executor)
        self.assertFalse(supervisor.offer_route(successor, current, ledger, anchor))
        self.assertIs(supervisor.incumbent_route, incumbent)
        diagnostic = supervisor.last_offer_diagnostic
        self.assertEqual(diagnostic["branch"], "input_responsibility_in_flight")
        self.assertEqual(diagnostic["blocking_records"][0], {
            "control_sequence": 1, "status": "partially_applied",
            "applied_ticks": (6,), "remaining_lease_ticks": 1,
        })

    def test_missing_current_tick_cannot_build_transfer_anchor(self):
        supervisor, ledger, incumbent, successor, current, anchor, _ = self.fixture()
        built = StateAnchorBuilder(ruleset=JAVA_1_21_RULESET, input_projection_version="test").build(
            session=current.session, observation_sequence_id=7, movement_tick_id=7,
            phase=anchor.phase, physics_state=anchor.physics_state, ledger=ledger)
        self.assertIs(built.status, AnchorBuildStatus.NEEDS_INPUT_CONFIRMATION)
        self.assertIsNone(built.anchor)
        self.assertFalse(supervisor.offer_route(successor, current, ledger, built.anchor))


if __name__ == "__main__":
    unittest.main()
