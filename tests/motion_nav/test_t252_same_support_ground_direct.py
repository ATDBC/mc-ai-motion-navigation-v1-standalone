"""Same-support goals use normal ground admission and selected-input handoff."""
from dataclasses import replace
from contextlib import nullcontext
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import ActionSnapshotV1, MovementV1
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor, ActionRouteState
from mc2p.motion_nav.body_control import StopCause
from mc2p.motion_nav.fixed_route import FixedRouteConfig
from mc2p.motion_nav.goal_observation import ObservedGoal, ObservedGoalStatus
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.known_map_planner import SurfacePlanningRequest
from mc2p.motion_nav.landing_edge_probe import LandingEdgeProbe, LandingEdgeProbeState
from mc2p.motion_nav.movement_transition import MovementMode, ResourceState
from mc2p.motion_nav.navigation_handoff import HandoffDestination, PendingGoalRevision
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionState
from mc2p.motion_nav.online_motion import (
    InputApplicationLedger, InputApplicationStatus, InputResponsibilityDisposition,
    assess_input_responsibility,
)
from mc2p.motion_nav.planning_coordinator import PlanningAttemptPermitKind
from mc2p.motion_nav.route_admission import (
    AdmissionReason, AdmissionResult, AdmissionStatus, RouteAdmitter,
)
from mc2p.motion_nav.route_validation import GroundCapabilityIdentity
from mc2p.motion_nav.route_body_controller import RouteControl
from mc2p.motion_nav.retry_ledger import RecoveryIdentity, TaskDemandState
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.motion_nav.world_model import BlockGeometry
from tests.motion_nav.delayed_planner import FlatSessionDriver, flat_goal
from tests.motion_nav.test_b07_step_transition import frame
from tests.motion_nav.test_b07_support_surfaces import surface_world
from tests.motion_nav.test_b07_surface_planning import ordinary_profile
from tests.motion_nav import test_navigation_session as fixtures
from tests.motion_nav import test_t218_route_stop as stop_fixtures


class SameSupportGroundDirectTests(unittest.TestCase):
    def session(self, *, position=(.3, 1., .5), target=(.8, 1., .5),
                keep_active=False, policy=GoalPlanningPolicy.BACKGROUND_PLANNER):
        world = fixtures._known_world({
            (x, 0, 0): BlockGeometry.full_cube("minecraft:stone")
            for x in range(-1, 5)
        })
        current = frame(world, 1, position)
        planner = fixtures._InlinePlanner(hold_first=True)
        session = NavigationSession(
            "t252", fixtures.NavigationSessionTests().profiles(),
            planner_worker=planner, clock_ns=lambda: 1_000_000_000,
        )
        self.addCleanup(session.close_resources_only)
        session.bind_source(fixtures._source())
        session.start_goal(
            "goal", 1, fixtures._goal(target), current,
            planning_policy=policy,
            reach_policy=(GoalReachPolicy.KEEP_ACTIVE_ON_REACH if keep_active
                          else GoalReachPolicy.COMPLETE_ON_REACH),
        )
        return world, session, current, planner, InputApplicationLedger()

    @staticmethod
    def propose(session, current, ledger):
        return session.propose(current, fixtures._ground_anchor(current),
                               2_000_000_000, input_ledger=ledger)

    def released_recovery(self, session, current, ledger, cause=StopCause.INPUT_LOST):
        owner, budget = session._handoff, session._retry_ledger
        permit = owner.observe_task_activity(budget=budget,
            observation_sequence=current.body.sequence_id, demand_state=TaskDemandState.UNMET)
        self.assertTrue(owner.request_recovery(
            request_id="released-recovery", destination=HandoffDestination.REPLAN,
            reason="landing_recovery", cause=cause, budget=budget,
            activity_permit=permit,
            recovery_identity=RecoveryIdentity(current.body.sequence_id, "landing-recovery"),
        ))
        released = session._supervisor.evaluate_quiescence(
            current, ledger, fixtures._ground_anchor(current))
        self.assertIsNotNone(owner.advance(current, handoff=released,
            goal_ready=True, start_ready=True, missing_cells=(),
            unavailable_reason="unavailable", budget=budget))
        self.assertIsNone(owner.stop_request)
        self.assertIs(owner.recovery_cause, cause)

    def terminal_case(self, world, session, current, ledger, case):
        goal, admission = session._request.goal_state, None
        changes = {}
        if case == "path_rejected":
            admission = AdmissionResult(AdmissionStatus.REJECTED,
                                        AdmissionReason.CURRENT_BODY_CANNOT_CONNECT)
        elif case == "path_not_applicable":
            admission = AdmissionResult(AdmissionStatus.NOT_APPLICABLE,
                                        AdmissionReason.CANDIDATE_BASIS_MISMATCH)
        elif case == "capability":
            admission = AdmissionResult(AdmissionStatus.REJECTED,
                                        AdmissionReason.ROUTE_CAPABILITIES_CHANGED)
        elif case == "mode":
            goal = replace(goal, allowed_modes=frozenset({MovementMode.JUMP_UP}))
        elif case == "pose":
            goal = replace(goal, allowed_poses=frozenset({"crouching"}))
        elif case == "resource":
            goal = replace(goal, minimum_resources=ResourceState((("unobserved_energy", 1.),)))
        elif case == "mode_timeout":
            changes = dict(is_sneaking=True, pose="crouching")
        elif case == "ambiguous":
            ledger.submit(world.session, ActionSnapshotV1(
                "episode", 1, 0, 2_000_000_000, movement=MovementV1(forward=1),
                valid_for_ticks=1), requested_first_tick=1)
            ledger.mark_ambiguous(1, at_tick=1)
        elif case == "complete":
            current = frame(world, current.body.sequence_id, (.8, 1., .5))
        else:
            raise AssertionError(case)
        session._request = replace(session._request, goal_state=goal,
            minimum_resources=(goal.minimum_resources if case == "resource"
                               else session._request.minimum_resources),
            initial_resources=(ResourceState(tuple(sorted((
                *session._request.initial_resources.values, *goal.minimum_resources.values))))
                if case == "resource" else session._request.initial_resources))
        session._direct_goal_request_id = session._request.request_id
        count = 9 if case == "mode_timeout" else 1
        observations = [replace(current, body=replace(current.body,
            sequence_id=current.body.sequence_id + index, **changes)) for index in range(count)]
        return observations, admission

    def test_moving_same_support_revision_keeps_incumbent_until_selected_handoff(self):
        driver = FlatSessionDriver(direct_first=True, keep_active=True)
        self.addCleanup(driver.close)
        driver.start(flat_goal((.5, 64., 18.5)))
        driver.advance(5)
        incumbent = driver.session._supervisor.incumbent_route
        self.assertIsNotNone(incumbent)
        x, y, z = driver.state.position
        target = (x, y, math.floor(z) + .94)
        self.assertTrue(driver.revise(flat_goal(target, radius=.02)))
        self.assertIs(driver.session._supervisor.incumbent_route, incumbent)
        self.assertIsNone(incumbent.executor._stop_cause)
        revision_tick = len(driver.rows)
        driver.tick()
        self.assertGreater(driver.rows[-1]["movement"].forward, 0)
        for _ in range(7):
            if (driver.session._supervisor.incumbent_route is not None
                    and driver.session._supervisor.incumbent_route.route.goal_revision == 2):
                break
            driver.tick()
        selected = [row for row in driver.rows[revision_tick:]
                    if row["proposal"].route_control is not None
                    and row["proposal"].route_control.route.goal_revision == 2
                    and row["movement"].forward]
        self.assertTrue(selected)
        self.assertLessEqual(selected[0]["tick"] - driver.rows[revision_tick]["tick"], 7)

    def test_satisfied_without_executor_finishes_once_or_keeps_active(self):
        for keep_active in (False, True):
            with self.subTest(keep_active=keep_active):
                _, session, current, planner, ledger = self.session(
                    position=(.5, 1., .5), target=(.5, 1., .5),
                    keep_active=keep_active,
                )
                proposal = self.propose(session, current, ledger)
                self.assertIsNone(session.active_route)
                self.assertFalse(planner.jobs)
                self.assertIs(proposal.report.state,
                              NavigationSessionState.EXECUTING if keep_active
                              else NavigationSessionState.COMPLETE)
                self.assertEqual(proposal.report.reason, "goal_state_satisfied")
                if keep_active:
                    self.assertTrue(session.goal_stably_satisfied)

    def test_satisfied_revision_stops_old_executor_then_finishes_latest_goal(self):
        world, session, current, _, ledger = self.session(keep_active=True)
        self.propose(session, current, ledger)
        incumbent = session._supervisor.incumbent_route
        with patch.object(session._supervisor, "request_route_stop",
                          wraps=session._supervisor.request_route_stop) as stop:
            self.assertTrue(session.update_goal("goal", 2, fixtures._goal(current.body.position)))
            self.propose(session, replace(current, body=replace(current.body, sequence_id=2)), ledger)
        self.assertTrue(any(call.args[0] is StopCause.CANCELLED
                            for call in stop.call_args_list))
        self.assertIsNotNone(incumbent.executor._stop_cause)
        for tick in range(3, 8):
            self.propose(session, frame(world, tick, current.body.position), ledger)
            if session.goal_stably_satisfied:
                break
        self.assertTrue(session.goal_stably_satisfied, session.report)
        self.assertFalse(session.has_owned_body_control)
        self.assertEqual(session._request.goal_revision, 2)

    def test_unowned_in_flight_input_waits_and_ambiguous_input_fails(self):
        for ambiguous in (False, True):
            with self.subTest(ambiguous=ambiguous):
                world, session, current, planner, ledger = self.session()
                ledger.submit(world.session, ActionSnapshotV1(
                    "episode", 1, 0, 2_000_000_000,
                    movement=MovementV1(forward=1), valid_for_ticks=1,
                ), requested_first_tick=1)
                if ambiguous:
                    ledger.mark_ambiguous(1, at_tick=1)
                proposal = session.propose(current, None, 2_000_000_000,
                                           input_ledger=ledger)
                self.assertEqual(proposal.report.reason,
                    "previous_input_application_ambiguous" if ambiguous
                    else "waiting_for_previous_input")
                self.assertIs(proposal.report.state,
                    NavigationSessionState.FAILED if ambiguous
                    else NavigationSessionState.EXECUTING)
                self.assertIsNone(session.active_route)
                self.assertFalse(planner.jobs)

    def test_satisfied_ownerless_goal_waits_for_in_flight_input_before_completion(self):
        world, session, current, planner, ledger = self.session(
            position=(.5, 1., .5), target=(.5, 1., .5),
        )
        self.released_recovery(session, current, ledger)
        ledger.submit(world.session, ActionSnapshotV1(
            "episode", 1, 0, 2_000_000_000,
            movement=MovementV1(forward=1), valid_for_ticks=1,
        ), requested_first_tick=1)
        with patch.object(session._handoff, "request_recovery",
                          wraps=session._handoff.request_recovery) as recovery:
            waiting = session.propose(current, None, 2_000_000_000, input_ledger=ledger)
            self.assertIs(waiting.report.state, NavigationSessionState.EXECUTING)
            self.assertEqual(waiting.report.reason, "waiting_for_previous_input")
            self.assertIs(waiting.report.failure_cause, StopCause.INPUT_LOST)
            ledger.expire(1, at_tick=2)
            completed = session.propose(frame(world, 2, current.body.position), None,
                                        2_000_000_000, input_ledger=ledger)
        self.assertIs(completed.report.state, NavigationSessionState.COMPLETE)
        self.assertEqual(completed.report.reason, "goal_state_satisfied")
        recovery.assert_not_called()
        self.assertIs(session._handoff.recovery_cause, StopCause.INPUT_LOST)
        self.assertIsNone(session.active_route)
        self.assertFalse(planner.jobs)

    def test_ownerless_terminations_preserve_the_released_recovery_cause(self):
        cases = (
            ("path_rejected", "same_support_local_path_unavailable"),
            ("path_not_applicable", "same_support_local_path_unavailable"),
            ("capability", "same_support_local_mode_unsupported"),
            ("mode", "same_support_local_mode_unsupported"),
            ("pose", "same_support_local_mode_unsupported"),
            ("mode_timeout", "same_support_mode_exit_timeout"),
            ("ambiguous", "previous_input_application_ambiguous"),
            ("resource", "goal_resource_unobservable"),
        )
        for cause in (StopCause.INPUT_LOST, StopCause.DEPENDENCY_CHANGED):
            for case, reason in cases:
                with self.subTest(cause=cause, case=case):
                    world, session, current, _, ledger = self.session()
                    self.released_recovery(session, current, ledger, cause)
                    observations, admission = self.terminal_case(
                        world, session, current, ledger, case)
                    injected = (nullcontext() if admission is None else
                        patch.object(session._admitter, "admit_ground_direct", return_value=admission))
                    with injected, patch.object(session._handoff, "request_recovery",
                            wraps=session._handoff.request_recovery) as recovery:
                        for observed in observations:
                            proposal = session.propose(observed,
                                None if case == "ambiguous" else fixtures._ground_anchor(observed),
                                2_000_000_000, input_ledger=ledger)
                    self.assertIs(proposal.report.state, NavigationSessionState.FAILED)
                    self.assertEqual(proposal.report.reason, reason)
                    self.assertIs(proposal.report.failure_cause, cause)
                    self.assertIs(session._handoff.recovery_cause, cause)
                    self.assertFalse(session.has_owned_body_control)
                    self.assertIsNone(session._handoff.stop_request)
                    recovery.assert_not_called()

    def test_ownerless_once_completion_does_not_start_another_recovery(self):
        world, session, current, _, ledger = self.session()
        self.released_recovery(session, current, ledger)
        observations, _ = self.terminal_case(world, session, current, ledger, "complete")
        with patch.object(session._handoff, "request_recovery",
                          wraps=session._handoff.request_recovery) as recovery:
            proposal = self.propose(session, observations[0], ledger)
        self.assertIs(proposal.report.state, NavigationSessionState.COMPLETE)
        self.assertEqual(proposal.report.reason, "goal_state_satisfied")
        self.assertIs(session._handoff.recovery_cause, StopCause.INPUT_LOST)
        recovery.assert_not_called()

    def test_owned_admission_refusals_release_before_retry_without_readmitting(self):
        for status, reason in (
            (AdmissionStatus.NOT_APPLICABLE, AdmissionReason.CANDIDATE_BASIS_MISMATCH),
            (AdmissionStatus.REJECTED, AdmissionReason.CURRENT_BODY_CANNOT_CONNECT),
            (AdmissionStatus.REJECTED, AdmissionReason.CANDIDATE_HAS_NO_ACTIONS),
        ):
            with self.subTest(status=status, reason=reason):
                world, session, current, _, ledger = self.session()
                self.propose(session, current, ledger)
                incumbent = session._supervisor.incumbent_route
                self.assertTrue(session.update_goal("goal", 2, fixtures._goal((.9, 1., .5))))
                self.assertEqual(session._request.start, session._request.goal)
                refused = AdmissionResult(status, reason)
                with patch.object(session._admitter, "admit_ground_direct", return_value=refused) as admit:
                    session._activate_ground_direct_route(current, fixtures._ground_anchor(current), ledger)
                    stop = session._handoff.stop_request
                    self.assertIsNotNone(stop)
                    self.assertIs(stop.destination, HandoffDestination.REPLAN)
                    self.assertEqual(stop.reason, "same_support_handoff_reanchored")
                    self.assertFalse(session.report.terminal)
                    self.assertIs(session._supervisor.incumbent_route, incumbent)
                    self.assertIs(incumbent.executor._stop_cause, StopCause.CANCELLED)
                    stopped = frame(world, 2, current.body.position)
                    session._activate_ground_direct_route(stopped, fixtures._ground_anchor(stopped), ledger)
                self.assertEqual(admit.call_count, 1)

    def test_same_support_stop_request_defers_admission_even_without_owner(self):
        _, session, current, _, ledger = self.session()
        self.assertFalse(session._has_body_owner())
        session._handoff.stage_reanchor(request_id="body-release",
            cause=StopCause.DEPENDENCY_CHANGED, reason="dependency_changed")
        pending = session._handoff.stop_request
        with patch.object(session._admitter, "admit_ground_direct",
                          wraps=session._admitter.admit_ground_direct) as admit:
            session._activate_ground_direct_route(current, fixtures._ground_anchor(current), ledger)
        admit.assert_not_called()
        self.assertIsNone(session.active_route)
        self.assertIs(session._handoff.stop_request, pending)

    def test_owned_same_support_requires_continuous_walk_eligibility(self):
        for changes in (
            dict(is_on_ground=False), dict(pose="crouching"), dict(is_sneaking=True),
        ):
            with self.subTest(changes=changes):
                _, session, current, _, ledger = self.session()
                self.propose(session, current, ledger)
                self.assertTrue(session.update_goal("goal", 2, fixtures._goal((.9, 1., .5))))
                self.assertEqual(session._request.start, session._request.goal)
                observed = replace(current, body=replace(current.body, sequence_id=2, **changes))
                with patch.object(session._admitter, "admit_ground_direct",
                                  wraps=session._admitter.admit_ground_direct) as admit:
                    session._activate_ground_direct_route(observed, fixtures._ground_anchor(observed), ledger)
                admit.assert_not_called()
                self.assertIsNotNone(session._handoff.stop_request)
                self.assertIs(session._handoff.stop_request.destination, HandoffDestination.REPLAN)
                self.assertEqual(session._handoff.stop_request.reason, "same_support_handoff_reanchored")
                self.assertFalse(session.report.terminal)

    def test_incumbent_ambiguous_input_reanchors_while_other_offer_refusals_keep_walking(self):
        for case in ("ambiguous", "in_flight", "offer_refused", "satisfied_ambiguous"):
            with self.subTest(case=case):
                driver = FlatSessionDriver(direct_first=True)
                self.addCleanup(driver.close)
                driver.start(flat_goal((.5, 64., 18.5)))
                driver.advance(5)
                incumbent = driver.session._supervisor.incumbent_route
                x, y, z = driver.state.position
                goal = (flat_goal((x, y, z), radius=.5, maximum_speed=10.)
                    if case == "satisfied_ambiguous" else
                    flat_goal((x, y, math.floor(z) + .94), radius=.02))
                self.assertTrue(driver.revise(goal))
                if case != "offer_refused":
                    sequence = len(driver.rows) + 1
                    tick = driver.state.movement_tick_id + 1
                    driver.ledger.submit(driver.frame.session, ActionSnapshotV1(
                        "episode", sequence, driver.sequence, 1_000_000,
                        movement=MovementV1(forward=1, sprint=True), valid_for_ticks=1),
                        requested_first_tick=tick)
                    if case != "in_flight":
                        driver.ledger.mark_ambiguous(sequence, at_tick=tick)
                        self.assertIs(assess_input_responsibility(driver.ledger, driver.anchor).disposition,
                                      InputResponsibilityDisposition.AMBIGUOUS_WAITING)
                    else:
                        self.assertIs(assess_input_responsibility(driver.ledger, driver.anchor).disposition,
                                      InputResponsibilityDisposition.IN_FLIGHT)
                refusal = (patch.object(driver.session._supervisor, "offer_route", return_value=False)
                           if case == "offer_refused" else nullcontext())
                with refusal, patch.object(driver.session._admitter, "admit_ground_direct",
                        wraps=driver.session._admitter.admit_ground_direct) as admit:
                    driver.session._activate_ground_direct_route(driver.frame, driver.anchor, driver.ledger)
                if case in ("ambiguous", "satisfied_ambiguous"):
                    admit.assert_not_called()
                    stop = driver.session._handoff.stop_request
                    self.assertIsNotNone(stop)
                    self.assertIs(stop.destination, HandoffDestination.COMPLETE
                        if case == "satisfied_ambiguous" else HandoffDestination.REPLAN)
                    self.assertEqual(stop.reason, "goal_state_satisfied"
                        if case == "satisfied_ambiguous" else "same_support_handoff_reanchored")
                    self.assertIs(incumbent.executor._stop_cause, StopCause.CANCELLED)
                else:
                    self.assertTrue(admit.called)
                    self.assertIsNone(driver.session._handoff.stop_request)
                    self.assertIs(driver.session._supervisor.incumbent_route, incumbent)
                    self.assertIsNone(incumbent.executor._stop_cause)
                    self.assertEqual(driver.session.report.reason,
                                     "ground_direct_waits_for_transferable_incumbent")

    def test_incumbent_sampled_ground_lease_still_accepts_same_support_successor(self):
        driver = FlatSessionDriver(direct_first=True)
        self.addCleanup(driver.close)
        driver.start(flat_goal((.5, 64., 18.5)))
        driver.advance(5)
        with patch("tests.motion_nav.delayed_planner.ActionSnapshotV1",
                side_effect=lambda *args, **kwargs: ActionSnapshotV1(
                    *args, **(kwargs | {"valid_for_ticks": 2}))):
            driver.tick()
        sequence = len(driver.rows)
        self.assertIs(driver.ledger.record(sequence).status, InputApplicationStatus.PARTIALLY_APPLIED)
        self.assertIs(assess_input_responsibility(driver.ledger, driver.anchor).disposition,
                      InputResponsibilityDisposition.IN_FLIGHT)
        incumbent = driver.session._supervisor.incumbent_route
        x, y, z = driver.state.position
        self.assertTrue(driver.revise(flat_goal((x, y, math.floor(z) + .94), radius=.02)))
        driver.session._activate_ground_direct_route(driver.frame, driver.anchor, driver.ledger)
        diagnostic = driver.session._supervisor.last_offer_diagnostic
        self.assertTrue(diagnostic["offered"])
        self.assertEqual(diagnostic["branch"], "sampled_ground_lease")
        self.assertIs(driver.session._supervisor.incumbent_route, incumbent)
        self.assertIsNotNone(driver.session._supervisor._pending_route)
        self.assertIsNone(incumbent.executor._stop_cause)
        self.assertIsNone(driver.session._handoff.stop_request)

    def test_pending_only_and_probe_owned_in_flight_input_do_not_enter_ownerless_wait(self):
        for owner_kind in ("pending_only", "probe"):
            with self.subTest(owner=owner_kind):
                _, session, current, _, ledger = self.session()
                if owner_kind == "pending_only":
                    self.propose(session, current, ledger)
                    self.assertTrue(session.update_goal("goal", 2, fixtures._goal((.9, 1., .5))))
                    admitted = session._admitter.admit_ground_direct(session._request, current,
                        ground_profile=session.profiles.ground,
                        ground_modes=session.profiles.ground_modes,
                        capability_identity=GroundCapabilityIdentity.from_profile(session.profiles.ground))
                    self.assertIs(admitted.status, AdmissionStatus.ACCEPTED)
                    executor = ActionRouteExecutor(session.profiles.ground,
                        session.profiles.action_profiles, session.profiles.ground_modes)
                    executor.start(admitted.route.action_route, current)
                    pending = RouteControl(admitted.route, executor)
                    self.assertTrue(session._supervisor.offer_route(pending, current,
                        ledger, fixtures._ground_anchor(current)))
                    self.assertFalse(session._supervisor.route_has_selected_input(pending, pending.action_index))
                    session._supervisor._route = None
                else:
                    session._edge_probe = LandingEdgeProbe("goal", 1, (0, 0, 1),
                                                           current.body.sequence_id)
                self.assertIsNone(session._supervisor.incumbent_route)
                self.assertTrue(session._has_body_owner())
                self.assertTrue(session._ordinary_walk_can_continue_during_direct(current))
                ledger.submit(current.session, ActionSnapshotV1(
                    "episode", 1, 0, 2_000_000_000, movement=MovementV1(forward=1),
                    valid_for_ticks=2), requested_first_tick=2)
                self.assertIs(assess_input_responsibility(ledger, fixtures._ground_anchor(current)).disposition,
                              InputResponsibilityDisposition.IN_FLIGHT)
                with patch.object(session._admitter, "admit_ground_direct",
                                  wraps=session._admitter.admit_ground_direct) as admit:
                    session._activate_ground_direct_route(current, fixtures._ground_anchor(current), ledger)
                self.assertTrue(admit.called)
                self.assertNotEqual(session.report.reason, "waiting_for_previous_input")
                self.assertFalse(session.report.terminal)
                self.assertIs(ledger.record(1).status, InputApplicationStatus.IN_FLIGHT)

    def test_owned_refusals_reanchor_and_satisfied_owners_complete_safely(self):
        for owner_kind in ("incumbent", "pending", "pending_only", "probe"):
            cases = ("path_rejected", "mode", "mode_timeout", "resource", "complete")
            if owner_kind in ("pending_only", "probe"):
                cases += ("ambiguous",)
            for case in cases:
                with self.subTest(owner=owner_kind, case=case):
                    world, session, current, _, ledger = self.session()
                    incumbent = candidate = probe = None
                    if owner_kind == "probe":
                        probe = LandingEdgeProbe("goal", 1, (0, 0, 1),
                                                 current.body.sequence_id)
                        session._edge_probe = probe
                    else:
                        self.propose(session, current, ledger)
                        incumbent = session._supervisor.incumbent_route
                        self.assertIsNotNone(incumbent)
                        if owner_kind in ("pending", "pending_only"):
                            route = replace(incumbent.route, route_id="unselected-successor")
                            executor = ActionRouteExecutor(session.profiles.ground,
                                session.profiles.action_profiles, session.profiles.ground_modes)
                            executor.start(route.action_route, current)
                            candidate = RouteControl(route, executor)
                            self.assertTrue(session._supervisor.offer_route(candidate, current,
                                ledger, fixtures._ground_anchor(current)))
                            self.assertFalse(session._supervisor.route_has_selected_input(
                                candidate, candidate.action_index))
                            if owner_kind == "pending_only":
                                # Isolate an installed, unselected candidate's
                                # ownership from the predecessor's presence.
                                session._supervisor._route = None
                                incumbent = None
                    self.assertTrue(session._has_body_owner())
                    observations, admission = self.terminal_case(
                        world, session, current, ledger, case)
                    injected = (nullcontext() if admission is None else
                        patch.object(session._admitter, "admit_ground_direct", return_value=admission))
                    with injected, patch.object(session._handoff, "request_recovery",
                            wraps=session._handoff.request_recovery) as recovery:
                        for observed in observations:
                            session._activate_ground_direct_route(observed,
                                None if case == "ambiguous" else fixtures._ground_anchor(observed),
                                ledger)
                    if case == "complete":
                        self.assertTrue(recovery.called)
                        self.assertIs(recovery.call_args.kwargs["destination"], HandoffDestination.COMPLETE)
                        self.assertIs(recovery.call_args.kwargs["cause"], StopCause.CANCELLED)
                    else:
                        recovery.assert_not_called()
                        stop = session._handoff.stop_request
                        self.assertIsNotNone(stop)
                        self.assertIs(stop.destination, HandoffDestination.REPLAN)
                        self.assertIs(stop.planning_permit_kind, PlanningAttemptPermitKind.PROGRESS)
                        self.assertEqual(stop.reason, "same_support_handoff_reanchored")
                    if owner_kind == "pending_only" and case == "complete":
                        self.assertFalse(session._has_body_owner())
                        self.assertIs(session.report.state, NavigationSessionState.COMPLETE)
                    else:
                        self.assertFalse(session.report.terminal)
                    if incumbent is not None:
                        self.assertIs(session._supervisor.incumbent_route, incumbent)
                        self.assertIs(incumbent.executor._stop_cause, StopCause.CANCELLED)
                    if candidate is not None:
                        self.assertFalse(session._supervisor.has_pending_route)
                    if probe is not None:
                        self.assertTrue(probe.owned)
                        self.assertIs(probe.state, LandingEdgeProbeState.STOPPING)

    def test_information_precheck_and_admission_preserve_incumbent_motion(self):
        for owned in (False, True):
            for source in ("observed", "admission"):
                with self.subTest(owned=owned, source=source):
                    world, session, current, _, ledger = self.session()
                    incumbent = None
                    if owned:
                        self.propose(session, current, ledger)
                        incumbent = session._supervisor.incumbent_route
                        self.assertTrue(session.update_goal("goal", 2, fixtures._goal((.9, 1., .5))))
                    current = frame(world, 2, current.body.position)
                    missing = ((0, 2, 0),)
                    observed = (patch("mc2p.motion_nav.navigation_session.evaluate_observed_goal",
                        return_value=ObservedGoal(ObservedGoalStatus.NEEDS_INFORMATION, missing))
                        if source == "observed" else nullcontext())
                    admission = (patch.object(session._admitter, "admit_ground_direct",
                        return_value=AdmissionResult(AdmissionStatus.NEEDS_INFORMATION,
                            AdmissionReason.GOAL_STANDING_POINT_NEEDS_INFORMATION, missing_cells=missing))
                        if source == "admission" else nullcontext())
                    with observed, admission:
                        proposal = self.propose(session, current, ledger)
                    self.assertIsNone(session._handoff.stop_request)
                    if owned:
                        self.assertIs(proposal.report.state, NavigationSessionState.EXECUTING)
                        self.assertIs(proposal.route_control, incumbent)
                        self.assertGreater(proposal.route_decision.movement.forward, 0)
                        self.assertIsNone(incumbent.executor._stop_cause)
                    else:
                        self.assertIs(proposal.report.state, NavigationSessionState.NEEDS_INFORMATION)
                        self.assertIsNone(proposal.route_control)

    def test_refused_moving_owner_reanchors_actual_same_or_changed_support(self):
        for slip in (False, True):
            with self.subTest(slip=slip):
                driver = FlatSessionDriver(direct_first=True)
                self.addCleanup(driver.close)
                driver.start(flat_goal((.5, 64., 18.5)))
                driver.advance(5)
                x, y, z = driver.state.position
                goal = flat_goal((x, y, math.floor(z) + .3))
                if slip:
                    driver.impulse((0., -.0784000015258789, .4))
                self.assertTrue(driver.revise(goal))
                admissions = []
                reanchors = []
                actual = driver.session._admitter.admit_ground_direct
                reissue = driver.session._reissue_request_from_current

                def admit(request, current, **kwargs):
                    owner = driver.session._has_body_owner()
                    admissions.append((owner, request, driver.session._handoff.stop_request))
                    if len(admissions) == 1:
                        return AdmissionResult(AdmissionStatus.NOT_APPLICABLE,
                                               AdmissionReason.CANDIDATE_BASIS_MISMATCH)
                    return actual(request, current, **kwargs)

                def record_reanchor(*args, **kwargs):
                    owned = driver.session._has_body_owner()
                    reissue(*args, **kwargs)
                    reanchors.append((owned, driver.session._request,
                                      driver.session._handoff.stop_request))

                with patch.object(driver.session._admitter, "admit_ground_direct", admit), \
                     patch.object(driver.session, "_reissue_request_from_current", record_reanchor):
                    for _ in range(160):
                        driver.tick()
                        self.assertIsNot(driver.session.report.state, NavigationSessionState.FAILED)
                        if driver.session.report.state is NavigationSessionState.COMPLETE:
                            break
                self.assertTrue(admissions[0][0])
                self.assertTrue(reanchors)
                owner, resumed, stop = reanchors[0]
                self.assertFalse(owner)
                self.assertIsNone(stop)
                self.assertEqual(resumed.start == resumed.goal, not slip)
                self.assertEqual(resumed.goal_revision, 2)
                self.assertEqual(resumed.goal_state, goal)
                if slip:
                    self.assertTrue(any(job.request.goal_revision == 2
                        and job.request.start != job.request.goal for job in driver.planner.submissions))
                else:
                    self.assertGreaterEqual(len(admissions), 2)
                    self.assertFalse(admissions[1][0])
                self.assertIs(driver.session.report.state, NavigationSessionState.COMPLETE)

    def test_probe_only_refusal_releases_and_consumes_reanchor_before_readmission(self):
        world, session, current, _, ledger = self.session()
        probe = LandingEdgeProbe("goal", 1, (0, 0, 1), current.body.sequence_id)
        session._edge_probe = probe
        with patch.object(session._admitter, "admit_ground_direct",
                return_value=AdmissionResult(AdmissionStatus.REJECTED,
                    AdmissionReason.CURRENT_BODY_CANNOT_CONNECT)):
            session._activate_ground_direct_route(current, fixtures._ground_anchor(current), ledger)
        self.assertIs(session._handoff.stop_request.destination, HandoffDestination.REPLAN)
        self.assertIs(probe.state, LandingEdgeProbeState.STOPPING)
        with patch.object(session._admitter, "admit_ground_direct",
                          wraps=session._admitter.admit_ground_direct) as admit:
            for tick in range(2, 10):
                self.propose(session, frame(world, tick, current.body.position), ledger)
                if session._edge_probe is None and session.active_route is not None:
                    break
        self.assertIsNone(session._edge_probe)
        self.assertIsNone(session._handoff.stop_request)
        self.assertIsNotNone(session.active_route)
        self.assertTrue(admit.called)

    def test_existing_retry_stop_keeps_its_identity_cause_and_permit(self):
        world, session, current, _, ledger = self.session()
        self.propose(session, current, ledger)
        self.assertTrue(session.update_goal("goal", 2, fixtures._goal((.9, 1., .5))))
        permit = session._handoff.observe_task_activity(budget=session._retry_ledger,
            observation_sequence=current.body.sequence_id, demand_state=TaskDemandState.UNMET)
        identity = RecoveryIdentity(current.body.sequence_id, "input-loss-recovery")
        self.assertTrue(session._handoff.request_recovery(
            request_id="input-loss-recovery", destination=HandoffDestination.REPLAN,
            reason="input_loss_recovery", cause=StopCause.INPUT_LOST, budget=session._retry_ledger,
            activity_permit=permit, recovery_identity=identity))
        original = session._handoff.stop_request
        session._supervisor.request_route_stop(StopCause.INPUT_LOST)
        with patch.object(session._admitter, "admit_ground_direct",
                          wraps=session._admitter.admit_ground_direct) as admit:
            session._activate_ground_direct_route(current, fixtures._ground_anchor(current), ledger)
        admit.assert_not_called()
        self.assertIs(session._handoff.stop_request, original)
        self.assertIs(session._handoff.recovery_cause, StopCause.INPUT_LOST)
        self.assertIs(original.planning_permit_kind, PlanningAttemptPermitKind.RETRY)
        with patch.object(session, "_reissue_request_from_current",
                          wraps=session._reissue_request_from_current) as reissue:
            for tick in range(2, 8):
                self.propose(session, frame(world, tick, current.body.position), ledger)
                if reissue.called:
                    break
        self.assertTrue(reissue.called)
        recovered = reissue.call_args.kwargs["planning_permit"]
        self.assertIs(recovered.kind, PlanningAttemptPermitKind.RETRY)
        self.assertEqual(recovered.recovery_identity, identity)
        self.assertIs(reissue.call_args.kwargs["context_cause"], StopCause.INPUT_LOST)

    def test_zero_length_with_speed_settles_then_completes(self):
        world, session, current, planner, ledger = self.session(
            position=(.5, 1., .5), target=(.5, 1., .5),
        )
        moving = replace(current, body=replace(
            current.body, velocity_blocks_per_second=(1., 0., 0.),
        ))
        with patch.object(session._admitter, "admit_ground_direct",
                          wraps=session._admitter.admit_ground_direct) as admit:
            proposal = self.propose(session, moving, ledger)
        self.assertTrue(admit.called)
        self.assertEqual(proposal.report.reason, "same_support_local_settling")
        self.assertIsNone(session.active_route)
        self.assertFalse(planner.jobs)
        completed = self.propose(session, frame(world, 2, current.body.position), ledger)
        self.assertIs(completed.report.state, NavigationSessionState.COMPLETE)

    def test_zero_length_revision_with_moving_walk_owner_eventually_reaches_latest_goal(self):
        driver = FlatSessionDriver(direct_first=True)
        self.addCleanup(driver.close)
        driver.start(flat_goal((.5, 64., 18.5)))
        driver.advance(5)
        incumbent = driver.session._supervisor.incumbent_route
        goal = flat_goal(driver.state.position)
        self.assertGreater(math.hypot(driver.state.velocity_blocks_per_tick[0],
                                      driver.state.velocity_blocks_per_tick[2]) * 20,
                           goal.maximum_terminal_speed_blocks_per_second)
        self.assertTrue(driver.revise(goal))
        self.assertIsNone(incumbent.executor._stop_cause)
        with patch.object(driver.session._admitter, "admit_ground_direct",
                          wraps=driver.session._admitter.admit_ground_direct) as admit:
            driver.tick()
        self.assertTrue(admit.called)
        self.assertIsNotNone(driver.session._handoff.stop_request)
        self.assertEqual(driver.session._handoff.stop_request.reason,
                         "same_support_handoff_reanchored")
        self.assertIs(incumbent.executor._stop_cause, StopCause.CANCELLED)
        for _ in range(160):
            driver.tick()
            self.assertIsNot(driver.session.report.state, NavigationSessionState.FAILED,
                             driver.session.report)
            if driver.session.report.state is NavigationSessionState.COMPLETE:
                break
        self.assertIs(driver.session.report.state, NavigationSessionState.COMPLETE,
                      driver.session.report)
        x, y, z = driver.state.position
        region = goal.region
        self.assertTrue(region.min_x <= x <= region.max_x
                        and region.min_y <= y <= region.max_y
                        and region.min_z <= z <= region.max_z, driver.state.position)
        self.assertEqual(driver.session._request.goal_revision, 2)

    def test_crouch_exit_wait_is_bounded_and_resumes_after_standing(self):
        world, session, current, planner, ledger = self.session()
        crouched = replace(current, body=replace(current.body, is_sneaking=True,
                                                pose="crouching"))
        for tick in range(1, 9):
            proposal = self.propose(session, replace(crouched, body=replace(
                crouched.body, sequence_id=tick)), ledger)
            self.assertEqual(proposal.report.reason, "same_support_mode_exit_pending")
            self.assertIsNone(session.active_route)
        self.assertFalse(planner.jobs)
        resumed = self.propose(session, frame(world, 9, current.body.position), ledger)
        self.assertIs(resumed.report.state, NavigationSessionState.EXECUTING)
        self.assertIsNotNone(session.active_route)

        _, timed_out, current, _, ledger = self.session()
        for tick in range(1, 10):
            crouched = replace(current, body=replace(current.body, sequence_id=tick,
                is_sneaking=True, pose="crouching"))
            proposal = self.propose(timed_out, crouched, ledger)
        self.assertIs(proposal.report.state, NavigationSessionState.FAILED)
        self.assertEqual(proposal.report.reason, "same_support_mode_exit_timeout")

    def test_low_support_parameter_permits_only_inward_grounded_start(self):
        world = surface_world({(0, 0, 0): BlockGeometry.full_cube("minecraft:stone")})
        profile = ordinary_profile()
        node = SurfaceNodeId(0, 0, 1, 0)
        request = SurfacePlanningRequest(1, "low", "goal", 1, world.session.value,
            node, node, goal_state=fixtures._goal((.5, 1., .5)))
        admitter = RouteAdmitter()
        kwargs = dict(ground_profile=profile,
                      capability_identity=GroundCapabilityIdentity.from_profile(profile))
        current = frame(world, 1, (-.18, 1., .5))
        strict = admitter.admit_ground_direct(request, current, **kwargs)
        inward = admitter.admit_ground_direct(request, current,
            observed_start_minimum_support=FixedRouteConfig().minimum_support_fraction,
            **kwargs)
        self.assertIsNot(strict.status, AdmissionStatus.ACCEPTED)
        self.assertIs(inward.status, AdmissionStatus.ACCEPTED)
        below = admitter.admit_ground_direct(request,
            frame(world, 2, (-.22, 1., .5)), observed_start_minimum_support=.15, **kwargs)
        self.assertIsNot(below.status, AdmissionStatus.ACCEPTED)

    def test_same_support_connects_observed_body_while_graph_requires_ground_mode_entry(self):
        world = surface_world({
            (x, 0, 0): BlockGeometry.full_cube("minecraft:stone") for x in range(4)
        })
        profile = ordinary_profile()
        node = SurfaceNodeId(0, 0, 1, 0)
        local = SurfacePlanningRequest(1, "body-entry", "goal", 1,
            world.session.value, node, node, goal_state=fixtures._goal((.8, 1., .5)))
        graph = replace(local, request_id="graph-entry", goal=SurfaceNodeId(1, 0, 1, 0),
                        goal_state=fixtures._goal((1.8, 1., .5)))
        initial = frame(world, 1, (.3, 1., .5))
        body_samples = (
            ("geometric_support", dict(is_on_ground=False)),
            ("crouched_pose", dict(pose="crouching")),
            ("sprint_sample", dict(is_sprinting=True)),
            ("combined", dict(is_on_ground=False, pose="crouching", is_sneaking=True)),
        )
        kwargs = dict(ground_profile=profile,
                      capability_identity=GroundCapabilityIdentity.from_profile(profile))
        for name, changes in body_samples:
            with self.subTest(sample=name):
                observed = replace(initial, body=replace(initial.body, **changes))
                same_support = RouteAdmitter().admit_ground_direct(local, observed, **kwargs)
                self.assertIs(same_support.status, AdmissionStatus.ACCEPTED, same_support)
                points = same_support.route.action_route.actions[0].fixed_route.points
                self.assertEqual((points[0].x, points[0].y, points[0].z), observed.body.position)
                endpoint = points[-1]
                self.assertTrue(local.goal_state.region.min_x <= endpoint.x
                                <= local.goal_state.region.max_x)
                different_support = RouteAdmitter().admit_ground_direct(graph, observed, **kwargs)
                self.assertIs(different_support.status, AdmissionStatus.NOT_APPLICABLE)
                self.assertIs(different_support.reason, AdmissionReason.CANDIDATE_BASIS_MISMATCH)
                self.assertIsNone(different_support.route)

    def test_body_leaving_requested_support_reanchors_from_observed_surface(self):
        world, session, current, _, ledger = self.session()
        old = session._request
        displaced = frame(world, 2, (1.2, 1., .5))
        with patch.object(session, "_reissue_request_from_current",
                          wraps=session._reissue_request_from_current) as reissue:
            self.propose(session, displaced, ledger)
        self.assertTrue(reissue.called)
        self.assertEqual(reissue.call_args.args[1], "local_goal_body_left_support")
        self.assertNotEqual(session._request.start, old.start)
        self.assertEqual(session._request.goal, old.goal)

    def test_same_support_not_applicable_fails_without_background_loop(self):
        for status in (AdmissionStatus.NOT_APPLICABLE, AdmissionStatus.REJECTED):
            for reason, expected in (
                (AdmissionReason.CURRENT_BODY_CANNOT_CONNECT, "same_support_local_path_unavailable"),
                (AdmissionReason.ROUTE_CAPABILITIES_CHANGED, "same_support_local_mode_unsupported"),
            ):
                with self.subTest(status=status, reason=reason):
                    _, session, current, planner, ledger = self.session()
                    with patch.object(session._admitter, "admit_ground_direct",
                            return_value=AdmissionResult(status, reason)):
                        proposal = self.propose(session, current, ledger)
                    self.assertIs(proposal.report.state, NavigationSessionState.FAILED)
                    self.assertEqual(proposal.report.reason, expected)
                    self.assertFalse(planner.jobs)

    def test_same_support_all_policies_use_ground_and_graph_background_stays_background(self):
        for policy in (GoalPlanningPolicy.BACKGROUND_PLANNER,
                       GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND):
            with self.subTest(policy=policy):
                _, session, current, planner, ledger = self.session(policy=policy)
                with patch.object(session._admitter, "admit_ground_direct",
                                  wraps=session._admitter.admit_ground_direct) as admit:
                    self.propose(session, current, ledger)
                self.assertTrue(admit.called)
                self.assertEqual(admit.call_args.kwargs["observed_start_minimum_support"], .15)
                self.assertFalse(planner.jobs)
        _, session, current, planner, ledger = self.session(target=(3.5, 1., .5))
        with patch.object(session._admitter, "admit_ground_direct",
                          wraps=session._admitter.admit_ground_direct) as admit:
            self.propose(session, current, ledger)
        admit.assert_not_called()
        self.assertTrue(planner.jobs)

    def test_satisfied_graph_result_keeps_selected_input_handoff(self):
        driver = FlatSessionDriver(delays=(0, 3))
        self.addCleanup(driver.close)
        driver.start(flat_goal((.5, 64., 18.5)))
        driver.advance(5)
        incumbent = driver.session._supervisor.incumbent_route
        self.assertIsNotNone(incumbent)
        x, y, z = driver.state.position
        goal = flat_goal((x, y, z + 1.), radius=.65, maximum_speed=10.)
        self.assertTrue(driver.revise(goal))
        admitted = []
        activate = driver.session._activate_planning_route

        def record(route, current, *args, **kwargs):
            activate(route, current, *args, **kwargs)
            if route.goal_revision == 2:
                request = driver.session._request
                pending = driver.session._supervisor._pending_route
                position = current.body.position
                predicted = tuple(value + velocity / 20. for value, velocity in zip(
                    position, current.body.velocity_blocks_per_second))
                admitted.append((request, position, predicted, pending,
                    driver.session._supervisor.incumbent_route,
                    incumbent.executor._stop_cause, driver.session.report,
                    pending is not None and driver.session._supervisor.route_has_selected_input(
                        pending, pending.action_index)))

        with patch.object(driver.session, "_activate_planning_route", record):
            for _ in range(9):
                driver.tick()
                if admitted:
                    break
        self.assertEqual(len(admitted), 1)
        request, position, predicted, pending, retained, stop, report, selected = admitted[0]
        self.assertNotEqual(request.start, request.goal)
        for sample in (position, predicted):
            self.assertTrue(all(lower <= value <= upper for lower, value, upper in zip(
                goal.region.as_tuple()[:3], sample, goal.region.as_tuple()[3:])))
        self.assertIs(retained, incumbent)
        self.assertIsNone(stop)
        self.assertFalse(report.terminal)
        self.assertIsNotNone(pending)
        self.assertEqual(pending.route.goal_revision, 2)
        self.assertFalse(selected)
        for index in range(2):
            if index:
                driver.tick()
            proposal = driver.rows[-1]["proposal"]
            self.assertIs(proposal.route_control, pending)
            self.assertTrue(proposal.route_decision.submit_input)
            self.assertEqual(proposal.route_decision.reason_code, "goal_braking")
            self.assertEqual(driver.rows[-1]["movement"], MovementV1())
            self.assertIsNone(incumbent.executor._stop_cause)

    def waiting_successor(self):
        session, world, current, incumbent, candidate, ledger, _ = (
            stop_fixtures.SessionRouteStopTests.pending_session(self)
        )
        # Admission happened while the body was at the start. The controllers
        # finish against the next observed endpoint without selecting input.
        endpoint = frame(world, 2, (6.5, 1., .5))
        incumbent.executor._actions_finished = True
        candidate.executor._actions_finished = True
        for control in (incumbent, candidate):
            decision = control.executor.decide(endpoint, input_ledger=ledger,
                                               state_anchor=fixtures._ground_anchor(endpoint))
            self.assertIs(decision.state, ActionRouteState.COMPLETE)
        session._request = replace(session._request,
            request_id=candidate.route.source_request_id,
            goal_revision=candidate.route.goal_revision)
        current = frame(world, 3, endpoint.body.position)
        return session, world, current, incumbent, candidate, ledger

    def test_successor_satisfied_after_offer_is_discarded_and_body_released(self):
        session, _, current, _, candidate, ledger = self.waiting_successor()
        with patch.object(session._supervisor, "discard_pending_route",
                          wraps=session._supervisor.discard_pending_route) as discard, \
             patch.object(session, "_selected_body_proposal",
                          wraps=session._selected_body_proposal) as select:
            self.propose(session, current, ledger)
        self.assertTrue(discard.called)
        self.assertEqual(select.call_args.args[0].kind.value, "candidate_wait")
        self.assertFalse(session._supervisor.has_pending_route)
        self.assertFalse(session.has_owned_body_control)
        self.assertTrue(session.goal_stably_satisfied, session.report)
        self.assertFalse(session._supervisor.route_has_selected_input(candidate,
                                                                     candidate.action_index))

    def test_waiting_old_revision_successor_restarts_latest_request_from_rest(self):
        session, world, current, _, candidate, ledger = self.waiting_successor()
        latest = PendingGoalRevision("goal", 3, fixtures._goal((6.8, 1., .5)),
                                     session._remaining_damage_budget())
        session._pending_goal = latest
        self.assertNotEqual(candidate.route.goal_revision, latest.goal_revision)
        with patch.object(session._supervisor, "discard_pending_route",
                          wraps=session._supervisor.discard_pending_route) as discard, \
             patch.object(session, "_selected_body_proposal",
                          wraps=session._selected_body_proposal) as select:
            self.propose(session, current, ledger)
        self.assertTrue(discard.called)
        self.assertEqual(select.call_args.args[0].kind.value, "candidate_wait")
        self.assertFalse(session._supervisor.has_pending_route)
        self.assertFalse(session.has_owned_body_control)
        for tick in range(4, 9):
            proposal = self.propose(session, frame(world, tick, current.body.position), ledger)
            if proposal.route_control is not None:
                break
        self.assertIsNotNone(proposal.route_control)
        self.assertEqual(proposal.route_control.route.goal_revision, 3)
        self.assertEqual(session._request.goal_state, latest.goal_state)
        self.assertTrue(proposal.route_decision.movement.forward
                        or proposal.route_decision.movement.strafe)


if __name__ == "__main__":
    unittest.main()
