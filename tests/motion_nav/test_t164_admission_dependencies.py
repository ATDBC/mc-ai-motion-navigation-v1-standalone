"""T164: one configuration and bounded ownership of the initial ground proof."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor, ActionRouteState
from mc2p.motion_nav.execution_supervisor import ExecutionSupervisor
from mc2p.motion_nav.fixed_route import (
    DEFAULT_RISK_TIERED_TRACKING, FULL_RISK_TIERED_TRACKING,
    RiskTieredTrackingConfig,
)
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
from mc2p.motion_nav.navigation_session import NavigationSession
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.route_admission import ActiveRouteTracker, AdmissionStatus, RouteAdmitter
from mc2p.motion_nav.route_body_controller import RouteControl
from mc2p.motion_nav.route_validation import (
    ActiveRouteValidationDisposition, ActiveRouteValidationReason,
    GroundCapabilityIdentity,
)
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, ObservationStamp, WorldQueryCache
from tests.motion_nav.test_action_continuity_formal import observed_walk_view
from tests.motion_nav.test_b07_step_transition import frame
from tests.motion_nav.test_b07_surface_planning import flat_surface_world, ordinary_profile
from tests.motion_nav.test_d060_terminal_node_exact_proof import _world
from tests.motion_nav import test_d062_direct_walk_validation as local_fixture
from tests.motion_nav.test_d064_ground_direct_handoff import _request
from tests.motion_nav import test_t151b_sprint_forward_entry as sprint_fixture
from tests.motion_nav import test_t162b_risk_tiered_tracking as tracking_fixture
from tests.motion_nav import test_navigation_session as session_fixture


class AdmissionDependenciesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sprint_fixture.SprintForwardEntryTests.setUpClass()
        cls.profiles = sprint_fixture.SprintForwardEntryTests.profiles
        cls.reference = sprint_fixture.SprintForwardEntryTests.candidate

    def setUp(self):
        self.world = flat_surface_world(14)
        self.candidate = self.reference
        self.observed = self.observation(2, 2.)

    def observation(self, sequence, x, *, changed=()):
        observed = frame(self.world, sequence, (x, 1., 1.5))
        return replace(observed, changed_cells=changed,
                       body=replace(observed.body, yaw_radians=-math.pi / 2,
                                    food_points=20))

    def admit(self, observed=None, *, candidate=None):
        observed = observed or self.observed
        candidate = candidate or self.candidate
        admitter = RouteAdmitter(risk_tiered_tracking=FULL_RISK_TIERED_TRACKING)
        with patch("mc2p.motion_nav.route_docking.first_support_connection", return_value=(False, 0., ())), \
             patch("mc2p.motion_nav.route_docking.select_forward_ground_entry", return_value=None):
            return admitter.admit_surface(candidate, observed,
                expected_request_id=candidate.request_id, goal_id=candidate.goal_id,
                goal_revision=candidate.goal_revision, changed_cells=())

    def control(self, route):
        executor = ActionRouteExecutor(self.profiles.ground, self.profiles.action_profiles,
                                       self.profiles.ground_modes)
        executor.start(route.action_route, self.observed)
        return RouteControl(route, executor)

    def proof_owner(self, route):
        return route.validation_plan.owner(f"{route.route_id}/validation/admission-proof")

    def test_default_and_full_constants(self):
        self.assertEqual(DEFAULT_RISK_TIERED_TRACKING, RiskTieredTrackingConfig())
        self.assertEqual(FULL_RISK_TIERED_TRACKING, RiskTieredTrackingConfig(True, True, True, True))
        self.assertIs(RouteAdmitter().risk_tiered_tracking, DEFAULT_RISK_TIERED_TRACKING)

    def test_same_support_and_direct_first_routes_carry_one_configuration(self):
        profile = ordinary_profile()
        for config in (DEFAULT_RISK_TIERED_TRACKING, FULL_RISK_TIERED_TRACKING):
            admitter = RouteAdmitter(risk_tiered_tracking=config)
            world = _world(64, 16)
            calls = (
                lambda: admitter.admit_ground_direct(
                    local_fixture.D062DirectWalkValidationTests._local_request(world),
                    frame(world, 64, (.5, -60., 9.1)), ground_profile=profile,
                    capability_identity=GroundCapabilityIdentity.from_profile(profile)),
                lambda: admitter.admit_ground_direct(_request(world),
                    frame(world, 64, (.5, -60., 1.5)), ground_profile=profile,
                    capability_identity=GroundCapabilityIdentity.from_profile(profile)),
            )
            for call in calls:
                with self.subTest(config=config, call=call):
                    result = call()
                    self.assertIs(result.status, AdmissionStatus.ACCEPTED, result)
                    self.assertEqual(result.route.fixed_route.risk_tiered_tracking, config)
                    self.assertEqual(result.route.action_route.actions[0].fixed_route.risk_tiered_tracking, config)

    def test_exact_terminal_tail_carries_same_full_or_off_configuration(self):
        goal = GoalState(Aabb(12.7, .99, 1.4, 12.9, 1.01, 1.6), GoalSupport.SOLID,
                         frozenset({MovementMode.WALK}), frozenset({"standing"}), .6)
        candidate = replace(self.candidate, goal_state=goal)
        for config in (DEFAULT_RISK_TIERED_TRACKING, FULL_RISK_TIERED_TRACKING):
            result = RouteAdmitter(risk_tiered_tracking=config).admit_surface(candidate,
                self.observed, expected_request_id=candidate.request_id,
                goal_id=candidate.goal_id, goal_revision=candidate.goal_revision,
                changed_cells=())
            self.assertIs(result.status, AdmissionStatus.ACCEPTED, result)
            final = result.route.action_route.actions[-1].fixed_route
            self.assertGreater(final.points[-1].x, 12.5)
            self.assertEqual(final.risk_tiered_tracking, config)

    def test_rejected_candidates_do_not_contribute_query_dependencies(self):
        from mc2p.motion_nav.fixed_route import FixedRouteController
        evaluate = FixedRouteController._evaluate_candidate
        caches = []
        def evaluated(controller, *args, query_cache, **kwargs):
            marker = (13, 3, 12 + len(caches))
            query_cache.cell(marker)
            checked = evaluate(controller, *args, query_cache=query_cache, **kwargs)
            caches.append((query_cache, marker))
            return replace(checked, blocked=True) if len(caches) == 1 else checked
        with patch.object(FixedRouteController, "_evaluate_candidate", evaluated):
            result = self.admit()
        self.assertIs(result.status, AdmissionStatus.ACCEPTED, result)
        self.assertGreater(len(caches), 1)
        dependencies = result.route.validation_plan.dependencies_for_owner(self.proof_owner(result.route).owner_id)
        self.assertEqual(dependencies, caches[-1][0].touched_cells)
        self.assertNotIn(caches[0][1], dependencies)
        self.assertIn(caches[-1][1], dependencies)

    def test_pending_proposal_keeps_proof_until_selection_and_current_validation(self):
        result = self.admit()
        self.assertIs(result.status, AdmissionStatus.ACCEPTED, result)
        pending = self.control(result.route)
        incumbent = self.control(result.route)
        supervisor = ExecutionSupervisor()
        supervisor._route = incumbent
        supervisor._pending_route = pending
        owner = self.proof_owner(result.route).owner_id
        current = self.observation(3, 2.)
        advance = supervisor.advance_body(current, None, None)
        self.assertIs(advance.route_advance.control, pending)
        self.assertIs(advance.route_advance.decision.state, ActionRouteState.RUNNING)
        self.assertIn(owner, pending.tracker._active_owner_dependencies)
        supervisor.record_selected_route_input(pending, 0, control_sequence=10)
        supervisor.adopt_route_selection(current, selected=True, control_sequence=10,
            movement=advance.route_advance.decision.movement)
        self.assertIn(owner, pending.tracker._active_owner_dependencies,
                      "selection alone does not replace the admission proof")
        current = self.observation(4, 2.15)
        supervisor.advance_body(current, None, None)
        self.assertNotIn(owner, pending.tracker._active_owner_dependencies)

    def test_behind_change_after_handoff_does_not_stop_safe_long_ground_segment(self):
        route = self.admit().route
        control = self.control(route)
        supervisor = ExecutionSupervisor()
        supervisor.offer_route(control, self.observed)
        supervisor.record_selected_route_input(control, 0, control_sequence=10)
        current = self.observation(3, 6.5)
        before = set(control.effective_dependencies)
        advance = supervisor.advance_body(current, None, None)
        self.assertIs(advance.route_advance.decision.state, ActionRouteState.RUNNING)
        self.assertNotIn(self.proof_owner(route).owner_id, control.tracker._active_owner_dependencies)
        self.assertIn((2, 0, 1), before)
        self.assertNotIn((2, 0, 1), control.effective_dependencies)
        self.world.confirm_air(ObservationStamp(self.world.session, 4, 4, "test-clock", 200_000_000),
                               ((2, 0, 1),))
        current = self.observation(4, 6.65, changed=((2, 0, 1),))
        advance = supervisor.advance_body(current, None, None)
        self.assertIs(advance.route_validation.incumbent.disposition, ActiveRouteValidationDisposition.UNAFFECTED)
        self.assertIs(advance.route_advance.decision.state, ActionRouteState.RUNNING)
        self.assertNotEqual(advance.route_advance.decision.movement, MovementV1())

    def test_changed_pending_proof_is_discarded_and_fresh_admission_checks_new_world(self):
        route = self.admit().route
        pending = self.control(route)
        supervisor = ExecutionSupervisor()
        supervisor._route = self.control(route)
        supervisor._pending_route = pending
        changed = ((2, 1, 1),)
        self.assertIn(changed[0], route.validation_plan.dependencies_for_owner(self.proof_owner(route).owner_id))
        self.world.observe_blocks(ObservationStamp(self.world.session, 3, 3, "test-clock", 150_000_000),
                                  {changed[0]: BlockGeometry.full_cube("minecraft:stone")})
        current = self.observation(3, 2., changed=changed)
        validation = supervisor._validate_routes(current)
        self.assertIs(validation.pending.disposition, ActiveRouteValidationDisposition.STOP)
        self.assertIs(validation.pending.reason, ActiveRouteValidationReason.NON_RECIPE_OWNER_CHANGED)
        self.assertFalse(supervisor.has_pending_route)
        fresh = replace(self.candidate, geometry_revision=current.world.geometry_revision)
        self.assertIs(self.admit(current, candidate=fresh).status, AdmissionStatus.REJECTED)
        # Restoring safe geometry must be proved again; it can then be admitted.
        self.world.confirm_air(ObservationStamp(self.world.session, 4, 4, "test-clock", 200_000_000), changed)
        current = self.observation(4, 2.)
        fresh = replace(self.candidate, geometry_revision=current.world.geometry_revision)
        self.assertIs(self.admit(current, candidate=fresh).status, AdmissionStatus.ACCEPTED)

    def test_current_lease_and_release_cells_still_protect_after_initial_retirement(self):
        route = self.admit().route
        control = self.control(route)
        supervisor = ExecutionSupervisor()
        supervisor.offer_route(control, self.observed)
        supervisor.record_selected_route_input(control, 0, control_sequence=10)
        supervisor.advance_body(self.observation(3, 6.5), None, None)
        changed = ((6, 1, 1),)
        self.world.observe_blocks(ObservationStamp(self.world.session, 4, 4, "test-clock", 200_000_000),
                                  {changed[0]: BlockGeometry.full_cube("minecraft:stone")})
        advance = supervisor.advance_body(self.observation(4, 6.55, changed=changed), None, None)
        decision = advance.route_advance.decision
        self.assertFalse(decision.state is ActionRouteState.RUNNING and decision.movement != MovementV1())

    @observed_walk_view()
    def test_release_only_cell_change_still_protects_after_initial_retirement(self):
        route = self.admit().route
        control = self.control(route)
        supervisor = ExecutionSupervisor()
        supervisor.offer_route(control, self.observed)
        supervisor.record_selected_route_input(control, 0, control_sequence=10)
        supervisor.advance_body(self.observation(3, 5.5), None, None)
        self.assertNotIn(self.proof_owner(route).owner_id, control.tracker._active_owner_dependencies)

        current = self.observation(4, 6.2)
        current = replace(current, body=replace(current.body,
            velocity_blocks_per_second=(3.8, 0., 0.)))
        controller = control.executor._controller
        body = controller._planar(current)
        movement = MovementV1(forward=1)
        target = (9., 1.5)
        rollout = controller._prepare_candidate_rollout(body, movement, target, braking=False)
        lease_end_index = rollout.states.index(rollout.tracking_end)
        half_width = (current.body.body_box.max_x - current.body.body_box.min_x) / 2
        # Cell x=7 is outside both the current body and the entire input lease.
        # Only the subsequent neutral drift enters it with the player's width.
        self.assertLess(current.body.body_box.max_x, 7.)
        self.assertTrue(all(state.x + half_width < 7.
                            for state in rollout.states[:lease_end_index + 1]))
        self.assertTrue(any(state.x + half_width > 7.
                            for state in rollout.states[lease_end_index + 1:]))
        before = controller._evaluate_candidate(current, body, movement, target,
            braking=False, query_cache=WorldQueryCache(current.world), rollout=rollout)
        self.assertFalse(before.blocked or before.unsupported or before.missing)

        changed = ((7, 1, 1),)
        self.world.observe_blocks(ObservationStamp(self.world.session, 4, 4, "test-clock", 200_000_000),
                                  {changed[0]: BlockGeometry.full_cube("minecraft:stone")})
        current = replace(current, world=self.world.view(), changed_cells=changed)
        after = controller._evaluate_candidate(current, body, movement, target,
            braking=False, query_cache=WorldQueryCache(current.world), rollout=rollout)
        self.assertTrue(after.blocked, "the complete lease/release proof must reject the changed tail")
        advance = supervisor.advance_body(current, None, None)
        self.assertIs(advance.route_validation.incumbent.disposition, ActiveRouteValidationDisposition.STOP)
        decision = advance.route_advance.decision
        self.assertFalse(decision.state is ActionRouteState.RUNNING and decision.movement == movement)

    def test_session_reissues_request_when_pending_initial_proof_changes(self):
        session = NavigationSession("t164-pending-change", self.profiles,
            route_admitter=RouteAdmitter(risk_tiered_tracking=FULL_RISK_TIERED_TRACKING),
            planner_worker=session_fixture._InlinePlanner(), clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close_resources_only)
        session.bind_source(session_fixture._source())
        session.start_goal("goal", 1, session_fixture._goal((12.5, 1., 1.5)), self.observed)
        ledger = InputApplicationLedger()
        initial = self.observation(3, 2.)
        session.propose(initial, session_fixture._ground_anchor(initial), 2_000_000_000,
                        input_ledger=ledger)
        self.assertIsNotNone(session.active_route)
        pending = self.control(self.admit().route)
        session._supervisor._pending_route = pending
        changed = ((2, 2, 1),)
        self.assertIn(changed[0], pending.effective_dependencies)
        self.world.observe_blocks(ObservationStamp(self.world.session, 4, 4, "test-clock", 200_000_000),
                                  {changed[0]: BlockGeometry.full_cube("minecraft:stone")})
        current = self.observation(4, 6.5, changed=changed)
        with patch.object(session, "_reissue_request_from_current",
                          wraps=session._reissue_request_from_current) as reissue:
            session.propose(current, session_fixture._ground_anchor(current), 2_000_000_000,
                            input_ledger=ledger)
        self.assertTrue(any(call.args[1] == "successor_route_dependency_changed"
                            for call in reissue.call_args_list), reissue.call_args_list)
        self.assertIsNot(session._supervisor.route, pending)

    def test_retirement_preserves_independent_non_recipe_dependency_that_overlaps_proof(self):
        marker = (13, 3, 13)
        last = self.candidate.path[-1]
        last = replace(last, surface=replace(last.surface,
            dependencies=tuple(sorted(set(last.dependencies) | {marker}))))
        self.candidate = replace(self.candidate, path=(*self.candidate.path[:-1], last))
        prove = RouteAdmitter._relaxed_connection_dependencies
        def with_overlap(admitter, *args):
            dependencies = prove(admitter, *args)
            return tuple(sorted(set(dependencies) | {marker}))
        with patch.object(RouteAdmitter, "_relaxed_connection_dependencies", with_overlap):
            result = self.admit()
        self.assertIs(result.status, AdmissionStatus.ACCEPTED, result)
        route = result.route
        control = self.control(route)
        supervisor = ExecutionSupervisor()
        supervisor.offer_route(control, self.observed)
        supervisor.record_selected_route_input(control, 0, control_sequence=10)
        supervisor.advance_body(self.observation(3, 6.5), None, None)
        self.assertNotIn(self.proof_owner(route).owner_id, control.tracker._active_owner_dependencies)
        self.assertIn(marker, control.effective_dependencies,
                      "an independent NON_RECIPE fact retains its original lifetime")

    def test_current_ground_proof_rejects_unrun_stale_neutral_and_recovery_states(self):
        helper = tracking_fixture.RiskTieredTrackingTests()
        controller, fixture, body = helper.controller()
        self.assertFalse(controller.has_current_ground_lease_proof(0))
        decision = controller.decide(fixture.frame(1, body))
        self.assertNotEqual(decision.movement, MovementV1())
        self.assertTrue(controller.has_current_ground_lease_proof(1))
        self.assertFalse(controller.has_current_ground_lease_proof(0))
        at_goal = replace(body, z=8.5)
        decision = controller.decide(fixture.frame(2, at_goal))
        self.assertEqual(decision.movement, MovementV1())
        self.assertFalse(controller.has_current_ground_lease_proof(2))
        controller, fixture, body = helper.controller()
        airborne = fixture.frame(1, body)
        airborne = replace(airborne, body=replace(airborne.body, is_on_ground=False,
                            velocity_blocks_per_second=(0., 3., 0.)))
        controller.decide(airborne)
        self.assertFalse(controller.has_current_ground_lease_proof(1))


if __name__ == "__main__":
    unittest.main()
