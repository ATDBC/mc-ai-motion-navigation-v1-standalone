"""Risk checks consume real admitted geometry and preserve protection inputs."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.action_route import ActionRoute, WalkSegment
from mc2p.motion_nav.action_route_executor import ActionRouteState
from mc2p.motion_nav.body_control import BodyControlPhase
from mc2p.motion_nav.ground_traversal import verify_ground_traversal
from mc2p.motion_nav.route_admission import RouteAdmitter, ActiveRoute, ExecutableCorridor
from mc2p.motion_nav.route_risk import (
    RouteRiskDisposition, RouteRiskHook, RouteRiskVerdict, admission_preview,
)
from tests.motion_nav import test_b07_step_route as jump_fixtures
from tests.motion_nav import test_b09_air_transitions as air_fixtures
from tests.motion_nav import test_d062_direct_walk_validation as forward_fixtures
from tests.motion_nav import test_route_risk as risk_fixtures
from tests.motion_nav import test_navigation_session as session_fixtures
from tests.motion_nav import test_goal_reach_policy as reach_fixtures
from tests.motion_nav.test_d060_terminal_node_exact_proof import _admit_equal_terminal, _CASES
from tests.motion_nav.test_d143_long_jump_solver import long_jump_fixture
from tests.motion_nav.test_ground_traversal import traversal_fixture
from tests.motion_nav.test_fixed_route_walk import profile as grass_profile


def admitted_fixture(test_type, method):
    """Reuse an existing admission scenario while retaining its final geometry."""
    original = RouteAdmitter.admit_surface
    admitted = []
    def capture(admitter, candidate, frame, **kwargs):
        result = original(admitter, candidate, frame, **kwargs)
        if result.route is not None:
            admitted.append((result.route, frame))
        return result
    with patch.object(RouteAdmitter, 'admit_surface', capture):
        getattr(test_type(), method)()
    if not admitted:
        raise AssertionError("fixture produced no admitted route")
    return admitted


class RouteRiskBoundaryTests(unittest.TestCase):
    def session(self, callback):
        fixture = risk_fixtures.RouteRiskTests()
        session, current = fixture.session(callback)
        self.addCleanup(fixture.doCleanups)
        return session, current

    def test_all_four_active_air_kinds_are_explicitly_unsupported(self):
        routes = admitted_fixture(jump_fixtures.B07StepRouteTests,
            'test_surface_route_preserves_existing_jump_up_action')
        routes += admitted_fixture(air_fixtures.B09AirTransitionTests,
            'test_surface_graph_adds_typed_gap_and_drop_edges_and_astar_matches_dijkstra')
        base, current = routes[-1]
        action, anchor, world, _ = long_jump_fixture(2)
        long_route = ActiveRoute('risk-long', 1, 'request', 'goal', 1,
            anchor.session.value, None, 3., 0., (),
            ExecutableCorridor((action.start_surface.node_id, action.end_surface.node_id),
                (), 3., action.end_surface.node_id), ActionRoute('risk-long', (action,)))
        current = replace(current, session=anchor.session, world=world._world,
            body=replace(current.body, session=anchor.session,
                position=anchor.physics_state.position, body_box=anchor.physics_state.body_box,
                stamp=replace(current.body.stamp, session=anchor.session)))
        routes.append((long_route, current))
        session, _ = self.session(lambda value: RouteRiskVerdict(RouteRiskDisposition.ALLOW))
        kinds = set()
        for route, current in routes:
            with self.subTest(route=route.route_id):
                self.assertFalse(session._route_risk_admits(route, current))
                signal = session._route_risk_signals[-1]
                self.assertIs(signal.disposition, RouteRiskDisposition.UNSUPPORTED)
                self.assertFalse(session.report.terminal)
                from mc2p.motion_nav.actions.registry import action_spec
                kinds.update(action_spec(action).kind_name for action in route.action_route.actions)
        self.assertTrue({'jump_up', 'jump_gap', 'controlled_drop', 'long_jump'} <= kinds)

    def test_admission_keeps_body_connection_exact_tail_and_forward_entry(self):
        seen = []
        session, _ = self.session(lambda value: (seen.append(value)
            or RouteRiskVerdict(RouteRiskDisposition.ALLOW)))
        case = _CASES[0]
        world, _, route, _ = _admit_equal_terminal(*case)
        from tests.motion_nav.test_b07_step_transition import frame
        current = frame(world, case[0] + 20, (.5, -60., case[3]))
        self.assertTrue(session._route_risk_admits(route, current))
        self.assertEqual(seen[-1].route_geometry[0][0], current.body.position)
        self.assertEqual(seen[-1].route_geometry[-1][-1],
            (.5, -60., 9.5))
        self.assertNotEqual(seen[-1].route_geometry[0][0], (.5, -60., case[2] + .5))
        routes = admitted_fixture(forward_fixtures.D062DirectWalkValidationTests,
            'test_rev16_forward_entry_reuses_only_initial_connection_owner')
        route, current = routes[0]
        self.assertTrue(session._route_risk_admits(route, current))
        self.assertEqual(seen[-1].route_geometry,
            ((current.body.position, (.5, -60., 12.5)),))

    def test_ground_proof_preview_uses_physical_tick_trajectory(self):
        state, fixed, world = traversal_fixture()
        plan = verify_ground_traversal(state, fixed, world, grass_profile(), maximum_ticks=80).plan
        self.assertIsNotNone(plan)
        session, current = self.session(None)
        initial = fixed.points[0]
        current = replace(current, session=state.session, world=world._world,
            body=replace(current.body, session=state.session,
                stamp=replace(current.body.stamp, session=state.session),
                position=state.position, body_box=state.body_box))
        from mc2p.motion_nav.support_surfaces import SurfaceNodeId
        node = SurfaceNodeId(0, 0, 1, 0)
        route = ActiveRoute('risk-proof', 1, 'request', 'goal', 1, state.session.value,
            fixed, 2., 0., (), ExecutableCorridor((node,), (), 2., node),
            ActionRoute('risk-proof', (WalkSegment(fixed, (node,), (), traversal_plan=plan),)))
        preview, quality, unknown = admission_preview(current, route, grass_profile())
        self.assertEqual(preview, tuple((tick, entry.position)
            for tick, entry in enumerate(plan.trajectory[:41])))
        self.assertEqual(quality, 'estimated')
        self.assertEqual(preview[0][1], state.position)
        self.assertTrue(any(position[1] > initial.y for _, position in preview))

    def test_probe_and_acquisition_reject_before_start(self):
        session, current = self.session(lambda value: RouteRiskVerdict(RouteRiskDisposition.ALLOW))
        session._snapshot_missing = ((0, -61, 30),)
        session._direct_goal_request_id = None
        from mc2p.motion_nav.navigation_lifecycle import NavigationTransitionAction
        session._transition(NavigationTransitionAction.WAIT_FOR_INFORMATION, 'test_missing')
        self.assertIsNone(session._information_look(current))
        self.assertIsNone(session._edge_probe)
        proposal = session.propose(current, None, 2_000_000_000)
        self.assertIs(proposal.route_risk_signals[-1].disposition, RouteRiskDisposition.UNSUPPORTED)
        self.assertIsNone(session._edge_probe)
        self.assertFalse(proposal.report.terminal)

        session, current = self.session(None)
        session.propose(current, session_fixtures._ground_anchor(current), 2_000_000_000)
        route = session.body_route_snapshot
        from mc2p.motion_nav.action_requirements import (
            AcquisitionSpec, ActionPreconditionResult, ActionPreconditionReason,
            ActionPreconditionStatus,
        )
        spec = AcquisitionSpec('test-acquisition', 'risk-goal', 'risk-goal', 1,
            route.route_id, route.route_revision, 0, (0, -61, 30),
            current.session.value, current.world.geometry_revision, ())
        required = ActionPreconditionResult(ActionPreconditionStatus.NEEDS_ACQUISITION,
            ActionPreconditionReason.LANDING_LOWER_EVIDENCE_REQUIRED, spec)
        session.select_route_risk(lambda value: RouteRiskVerdict(RouteRiskDisposition.ALLOW))
        current = replace(current, body=replace(current.body, sequence_id=147))
        with patch.object(session, '_current_action_precondition', return_value=required):
            with patch('mc2p.motion_nav.navigation_session.LandingEdgeProbe') as constructor:
                proposal = session.propose(current, session_fixtures._ground_anchor(current), 2_000_000_000)
                constructor.assert_not_called()
        self.assertIs(proposal.route_risk_signals[-1].disposition, RouteRiskDisposition.UNSUPPORTED)
        self.assertEqual(proposal.route_risk_signals[-1].reason,
            'precondition_acquisition_not_supported')
        self.assertEqual(session.body_route_snapshot.route_id, route.route_id)
        self.assertFalse(proposal.report.terminal)

    def run_scenario_with_callback(self, fixture, method, *, protect_only=False):
        original_init = session_fixtures.NavigationSession.__init__
        original_propose = session_fixtures.NavigationSession._propose
        expected, seen = [], []
        def policy(value):
            if value.hook is RouteRiskHook.EXECUTION:
                seen.append((value.observation_sequence, value.proposed_movement))
            return RouteRiskVerdict(RouteRiskDisposition.UNSUPPORTED
                if protect_only and value.hook is RouteRiskHook.EXECUTION
                else RouteRiskDisposition.ALLOW)
        def initialize(session, *args, **kwargs):
            original_init(session, *args, **kwargs)
            if not protect_only:
                session.select_route_risk(policy)
        def prepare(session, current, *args, **kwargs):
            if protect_only and (session._state.value == 'stopping'
                    or (session._edge_probe is not None and session._edge_probe.owned)):
                session.select_route_risk(policy)
            proposal = original_propose(session, current, *args, **kwargs)
            if session._route_risk_policy is not None:
                control = proposal.control_frame
                command = None if control is None else next((item.intent.movement
                    for item in control.intents if item.intent.movement is not None), None)
                expected.append((current.body.sequence_id, None if command is None else
                    (command.forward, command.strafe, command.jump, command.sneak, command.sprint)))
            return proposal
        case = fixture()
        with patch.object(session_fixtures.NavigationSession, '__init__', initialize):
            with patch.object(session_fixtures.NavigationSession, '_propose', prepare):
                try:
                    getattr(case, method)()
                finally:
                    case.doCleanups()
        self.assertTrue(seen)
        self.assertEqual(seen, expected)

    def test_existing_landing_and_edge_owners_keep_their_protection(self):
        for method in (
            'test_cancel_keeps_executor_until_its_landing_responsibility_finishes',
            'test_goal_revision_releases_edge_probe_before_new_walk',
        ):
            with self.subTest(method=method):
                self.run_scenario_with_callback(session_fixtures.NavigationSessionTests,
                    method, protect_only=True)

    def test_candidate_wait_old_prefix_terminal_and_reached_hold_each_evaluate_once(self):
        for method in (
            'test_quiescent_terminal_predecessor_discards_waiting_successor_and_reanchors',
            'test_goal_revision_keeps_safe_active_route_until_replacement_is_ready',
            'test_cancel_keeps_executor_until_its_landing_responsibility_finishes',
        ):
            with self.subTest(method=method):
                self.run_scenario_with_callback(session_fixtures.NavigationSessionTests, method)
        self.run_scenario_with_callback(reach_fixtures.GoalReachPolicyFormalTests,
            'test_persistent_goal_releases_body_and_waits_then_cancels')


if __name__ == '__main__': unittest.main()
