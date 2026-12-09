"""Versioned route advice preserves one real destination and one body owner."""
import unittest
from unittest.mock import patch

from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.route_admission import RouteAdmitter
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.world_model import BlockGeometry
from tests.motion_nav.exploration_fixtures import Fixture, STONE
from tests.motion_nav.test_b10_online_motion import action, sample
from tests.motion_nav.test_fixed_route_walk import profile
from tests.motion_nav.test_navigation_session import _InlinePlanner, _ground_anchor, _source
from tests.motion_nav.test_navigation_suggested_segment import goal


class NavigationRouteAdviceTests(unittest.TestCase):
    def session(self, destination, *, obstacle=False, direct=False, added_blocks=None,
                missing_cells=()):
        fixture = Fixture((x, z) for x in range(-2, 12) for z in range(-2, 4))
        self.fixture = fixture
        if obstacle:
            fixture.blocks({(2, 1, 0): STONE, (2, 2, 0): STONE})
        if added_blocks is not None:
            fixture.blocks(added_blocks)
        if missing_cells:
            fixture.unknown(*missing_cells)
        frame = NavigationFrame(fixture.session, fixture.body(x=.5, z=.5),
                                fixture.world.view(), 'test')
        self.planner = _InlinePlanner(hold_first=True)
        session = NavigationSession(
            'route-advice', NavigationSessionProfiles(profile(), ActionProfiles({})),
            route_admitter=RouteAdmitter(rolling_ground=True),
            planner_worker=self.planner, clock_ns=lambda: 1_000_000_000,
        )
        self.addCleanup(session.close)
        session.bind_source(_source())
        session.start_goal('destination', 1, goal(destination), frame,
            reach_policy=GoalReachPolicy.KEEP_ACTIVE_ON_REACH,
            planning_policy=(GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND
                             if direct else GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE))
        return session, frame

    @staticmethod
    def propose(session, frame):
        return session.propose(frame, _ground_anchor(frame), 2_000_000_000,
                               input_ledger=InputApplicationLedger())

    def test_unknown_goal_keeps_real_identity_while_accepting_prefix(self):
        session, frame = self.session((30.5, 1., .5))
        self.assertEqual(session.report.goal_revision, 1)
        self.assertFalse(session.report.terminal)
        self.assertFalse(session.planning_in_progress)
        points = ((.5, 1., .5), (6.5, 1., .5))
        self.assertTrue(session.update_route_advice('destination', 1, route_version=1,
                                                  points=points, reaches_destination=False))
        self.propose(session, frame)
        self.assertIsNotNone(session.active_route)
        self.assertEqual(session.ground_progress.accepted_position, points[-1])
        self.assertEqual(session.report.goal_revision, 1)
        self.assertIsNone(session._request)
        self.assertFalse(session.goal_stably_satisfied)
        self.assertFalse(session.update_route_advice('destination', 0, route_version=2,
                                                   points=points, reaches_destination=False))

    def test_empty_advice_preserves_the_local_direct_goal_until_geometry_arrives(self):
        destination = (6.5, 1., .5)
        session, frame = self.session(destination, direct=True)
        request_id = session.report.request_id
        self.assertTrue(session.update_route_advice('destination', 1, route_version=1,
                                                  points=(), reaches_destination=False))
        self.assertIs(session.report.planning_policy,
                      GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)
        self.assertEqual(session.report.request_id, request_id)
        self.assertIsNone(session.route_advice_progress)
        self.propose(session, frame)
        incumbent = session.active_route
        self.assertIsNotNone(incumbent)

        self.assertTrue(session.update_route_advice('destination', 1, route_version=2,
                                                  points=(), reaches_destination=False))
        self.assertIs(session.active_route, incumbent)
        self.assertIs(session.report.planning_policy,
                      GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)
        self.assertTrue(session.update_route_advice('destination', 1, route_version=3,
                                                  points=((.5, 1., .5), destination),
                                                  reaches_destination=True))
        self.assertIs(session.report.planning_policy, GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE)
        self.assertEqual(session.route_advice_progress.version, 3)

    def test_single_point_does_not_switch_the_direct_planner(self):
        session, frame = self.session((6.5, 1., .5), direct=True)
        self.assertTrue(session.update_route_advice('destination', 1, route_version=1,
            points=(frame.body.position,), reaches_destination=True))
        self.assertIs(session.report.planning_policy,
                      GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)
        self.assertIsNone(session.route_advice_progress)

    def test_withdrawing_advice_releases_at_the_incumbent_endpoint(self):
        session, frame = self.session((30.5, 1., .5))
        points = ((.5, 1., .5), (6.5, 1., .5))
        session.update_route_advice('destination', 1, route_version=1,
                                    points=points, reaches_destination=False)
        self.propose(session, frame)
        route = session.active_route
        self.assertIsNotNone(route)
        successor = ((.5, 1., .5), (.5, 1., 3.5))
        session.update_route_advice('destination', 1, route_version=2,
                                    points=successor, reaches_destination=False)
        self.propose(session, frame)
        self.assertTrue(session._supervisor.has_pending_route)

        self.assertTrue(session.update_route_advice('destination', 1, route_version=3,
                                                  points=(), reaches_destination=False))
        self.assertFalse(session._supervisor.has_pending_route)
        self.assertIs(session.active_route, route)
        self.assertEqual(session.route_advice_progress.version, 3)
        self.assertFalse(session.update_route_advice('destination', 1, route_version=2,
                                                   points=successor, reaches_destination=False))
        with patch.object(session._ground_navigation, 'prove_route_advice',
                          side_effect=AssertionError("withdrawn advice was used")):
            stopped = NavigationFrame(self.fixture.session, self.fixture.body(x=6.5),
                                      self.fixture.world.view(), 'test')
            self.propose(session, stopped)
        self.assertIsNone(session.active_route)
        self.assertEqual(session.report.reason, 'route_advice_extension_required')

    def test_known_goal_uses_polyline_without_direction_probe(self):
        destination = (6.5, 1., .5)
        session, frame = self.session(destination, direct=True)
        points = ((.5, 1., .5), (4.5, 1., .5), destination)
        self.assertTrue(session.update_route_advice('destination', 1, route_version=1,
                                                  points=points, reaches_destination=True))
        with patch.object(session, 'ground_direction_candidate', side_effect=AssertionError):
            self.propose(session, frame)
        self.assertEqual(session.active_route.goal_state, goal(destination))
        self.assertEqual(session.route_advice_progress.accepted_version, 1)
        self.assertEqual(session.report.goal_revision, 1)
        self.assertIsNone(session._request)

    def test_successor_need_uses_the_incumbent_executor_distance(self):
        session, frame = self.session((30.5, 1., .5))
        session.update_route_advice('destination', 1, route_version=1,
                                    points=((.5, 1., .5), (6.5, 1., .5)),
                                    reaches_destination=False)
        proposal = self.propose(session, frame)
        session.register_verified_submission(proposal, control_sequence=1)
        first = session.route_advice_progress
        self.assertIsNone(first.need)
        incumbent = session._supervisor.incumbent_route
        self.fixture.sequence += 1
        later = NavigationFrame(self.fixture.session, self.fixture.body(x=1., z=.5),
                                self.fixture.world.view(), 'test')
        with patch.object(incumbent.executor, 'remaining_ground_length', return_value=.25) as distance:
            self.propose(session, later)
        distance.assert_called_once_with(later, include_cross_track=False)
        need = session.route_advice_progress.need
        self.assertIsNotNone(need)
        self.assertEqual(need.remaining_blocks, .25)
        self.assertEqual(need.incumbent_route_id, incumbent.route.route_id)

    def test_long_known_direct_corridor_keeps_local_proofs_without_background(self):
        destination = (10.5, 1., .5)
        session, frame = self.session(destination)
        points = ((.5, 1., .5), destination)
        session.update_route_advice('destination', 1, route_version=1,
                                    points=points, reaches_destination=True)
        with patch.object(session, 'ground_direction_candidate', side_effect=AssertionError):
            self.propose(session, frame)
        self.assertIsNotNone(session.active_route)
        self.assertEqual(session.ground_progress.accepted_position, (8.5, 1., .5))
        self.assertIsNone(session._request)

    def test_complete_and_partial_advice_return_local_missing_without_planning(self):
        points = ((.5, 1., .5), (6.5, 1., .5))
        missing = (6, 0, 0)
        for complete in (False, True):
            with self.subTest(complete=complete):
                session, frame = self.session(
                    points[-1] if complete else (30.5, 1., .5), missing_cells=(missing,))
                session.update_route_advice('destination', 1, route_version=1,
                                            points=points, reaches_destination=complete)
                with patch.object(self.planner, 'submit_surface_snapshot',
                                  wraps=self.planner.submit_surface_snapshot) as submit:
                    self.propose(session, frame)
                    submit.assert_not_called()
                progress = session.route_advice_progress
                self.assertEqual(progress.reason, 'ground_segment_requires_information')
                self.assertIn(missing, progress.missing_cells)
                self.assertIn(missing, session._snapshot_missing)
                self.assertIsNone(session._request)

    def test_new_advice_retires_the_previous_local_information_wait(self):
        missing = (1, 0, 0)
        session, frame = self.session((30.5, 1., .5), missing_cells=(missing,))
        start = frame.body.position
        session.update_route_advice('destination', 1, route_version=1,
                                    points=(start, (6.5, 1., .5)), reaches_destination=False)
        self.propose(session, frame)
        first_wait, = session._retry_ledger.active_waits()
        self.assertEqual(first_wait.wait_id, 'information')

        session.update_route_advice('destination', 1, route_version=2,
                                    points=(start, (7.5, 1., .5)), reaches_destination=False)
        self.assertEqual(session._retry_ledger.active_waits(), ())

    def test_feasible_detour_stays_local_across_advice_versions(self):
        destination = (6.5, 1., .5)
        session, frame = self.session(destination, obstacle=True)
        points = ((.5, 1., .5), (1.5, 1., 2.5), (4.5, 1., 2.5), destination)
        session.update_route_advice('destination', 1, route_version=1,
                                    points=points, reaches_destination=True)
        with patch.object(session, 'ground_direction_candidate', side_effect=AssertionError):
            self.propose(session, frame)
            self.assertEqual(session.route_advice_progress.accepted_version, 1)
            self.assertIsNone(session._request)
            lo_x, lo_y, lo_z, hi_x, hi_y, hi_z = session.active_route.goal_state.region.as_tuple()
            x, y, z = session.ground_progress.accepted_position
            self.assertTrue(lo_x <= x <= hi_x and lo_y <= y <= hi_y and lo_z <= z <= hi_z)
            session.update_route_advice('destination', 1, route_version=2,
                                        points=points, reaches_destination=True)
            self.fixture.sequence += 1
            next_frame = NavigationFrame(self.fixture.session, self.fixture.body(x=.6, z=.6),
                                         self.fixture.world.view(), 'test')
            self.propose(session, next_frame)
        self.assertFalse(session.planning_in_progress)
        self.assertEqual(session.report.goal_revision, 1)

    def next_frame(self):
        self.fixture.sequence += 1
        return NavigationFrame(self.fixture.session, self.fixture.body(),
                               self.fixture.world.view(), 'test')

    def test_complete_partial_complete_advice_stays_local(self):
        destination = (6.5, 1., .5)
        session, frame = self.session(destination, obstacle=True)
        points = ((.5, 1., .5), (1.5, 1., 2.5), (4.5, 1., 2.5), destination)
        with patch.object(self.planner, 'submit_surface_snapshot',
                          wraps=self.planner.submit_surface_snapshot) as submit:
            for version, route, complete in (
                (1, points, True), (2, points[:2], False), (3, points, True),
                (3, points, True), (4, points, True),
            ):
                self.assertTrue(session.update_route_advice('destination', 1,
                    route_version=version, points=route, reaches_destination=complete))
                self.propose(session, self.next_frame())
                submit.assert_not_called()
        self.assertEqual(session.report.goal_revision, 1)

    def test_direct_exploration_direct_restarts_the_background_job_once(self):
        destination = (6.5, 2., .5)
        session, frame = self.session(destination, direct=True,
                                      added_blocks={(6, 1, 0): STONE})
        with patch.object(self.planner, 'submit_surface_snapshot',
                          wraps=self.planner.submit_surface_snapshot) as submit:
            self.propose(session, frame)
            self.assertEqual(submit.call_count, 1)
            session.update_route_advice('destination', 1, route_version=1,
                points=((.5, 1., .5), (.5, 1., 2.5)), reaches_destination=False)
            self.assertIs(session.report.planning_policy, GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE)
            self.assertFalse(session.planning_in_progress)
            self.assertEqual(submit.call_count, 1)

            self.assertTrue(session.update_goal('destination', 2, goal(destination),
                planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND))
            self.propose(session, self.next_frame())
            self.assertEqual(session.report.goal_revision, 2)
            self.assertEqual(submit.call_count, 2)
            self.propose(session, self.next_frame())
            self.assertEqual(submit.call_count, 2)

    def test_geometric_proof_rejected_for_support_material_reports_blocked(self):
        points = ((.5, 1., .5), (6.5, 1., .5))
        for complete in (False, True):
            with self.subTest(complete=complete):
                session, _ = self.session(points[-1] if complete else (30.5, 1., .5))
                self.assertNotIn("minecraft:ice", session.profiles.ground.support_materials)
                self.fixture.blocks({(3, 0, 0): BlockGeometry.full_cube("minecraft:ice")})
                frame = NavigationFrame(self.fixture.session, self.fixture.body(),
                                        self.fixture.world.view(), 'test')
                session._frame = frame
                session.update_route_advice('destination', 1, route_version=1,
                                            points=points, reaches_destination=complete)
                legs, status, missing = session._ground_navigation.prove_route_advice(frame)
                self.assertEqual((status, missing), (QueryStatus.FEASIBLE, ()))
                self.assertEqual(legs[-1][1], points[-1])

                self.propose(session, frame)

                self.assertIsNotNone(session.active_route)
                route = session.active_route.fixed_route
                self.assertLessEqual(
                    route.execution_contract.completion_region.bounds.max_x + .3, 3.,
                )
                self.assertTrue(all(point.x + .3 <= 3. for point in route.points))
                self.assertEqual(session.route_advice_progress.reason, 'route_advice_blocked')
                self.assertFalse(session.planning_in_progress)
                self.assertIsNone(session._request)

    def test_known_obstruction_keeps_safe_prefix_for_complete_and_partial_advice(self):
        points = ((.5, 1., .5), (6.5, 1., .5))
        for known in (False, True):
            with self.subTest(known=known):
                destination = points[-1] if known else (30.5, 1., .5)
                session, frame = self.session(destination, obstacle=True)
                session.update_route_advice('destination', 1, route_version=1,
                                            points=points, reaches_destination=known)
                with patch.object(session, 'ground_direction_candidate', side_effect=AssertionError):
                    self.propose(session, frame)
                self.assertIsNone(session._request)
                self.assertEqual(session.route_advice_progress.reason, 'route_advice_blocked')
                self.assertIsNotNone(session.active_route)
                self.assertFalse(session.report.terminal)

    def test_stationary_successor_retries_after_in_flight_input_is_confirmed(self):
        session, frame = self.session((30.5, 1., .5))
        session.update_route_advice('destination', 1, route_version=1,
                                    points=((.5, 1., .5), (6.5, 1., .5)),
                                    reaches_destination=False)
        self.propose(session, frame)
        session.update_route_advice('destination', 1, route_version=2,
                                    points=((.5, 1., .5), (.5, 1., 3.5)),
                                    reaches_destination=False)
        ledger = InputApplicationLedger()
        tick = frame.body.sequence_id
        ledger.submit(frame.session, action(1), requested_first_tick=tick)
        session._advance_route_advice(frame, _ground_anchor(frame), ledger)
        self.assertEqual(session._supervisor.last_offer_diagnostic["branch"],
                         "input_responsibility_in_flight")
        self.assertFalse(session._supervisor.has_pending_route)

        ledger.observe_sample(sample(1, tick))
        later = NavigationFrame(self.fixture.session, self.fixture.body(),
                                self.fixture.world.view(), 'test')
        self.assertEqual((later.body.position, later.world.geometry_revision),
                         (frame.body.position, frame.world.geometry_revision))
        session._advance_route_advice(later, _ground_anchor(later), ledger)

        self.assertTrue(session._supervisor.has_pending_route)
        self.assertEqual(session.route_advice_progress.accepted_version, 2)

    def test_proved_prefix_retries_after_in_flight_input_without_new_geometry(self):
        session, frame = self.session((30.5, 1., .5), missing_cells=((3, 2, 2),))
        session.update_route_advice('destination', 1, route_version=1,
            points=((.5, 1., .5), (6.5, 1., .5)), reaches_destination=False)
        first = self.propose(session, frame)
        session.register_verified_submission(first, control_sequence=1)
        session.update_route_advice('destination', 1, route_version=2,
            points=((.5, 1., .5), (.5, 1., 2.5), (6.5, 1., 2.5)),
            reaches_destination=False)
        rejected = self.next_frame()
        legs, status, _ = session._ground_navigation.prove_route_advice(rejected)
        self.assertTrue(legs)
        self.assertIs(status, QueryStatus.NEEDS_INFORMATION)
        ledger = InputApplicationLedger()
        tick = rejected.body.sequence_id
        ledger.submit(rejected.session, action(1), requested_first_tick=tick)
        session.propose(rejected, _ground_anchor(rejected), 2_000_000_000,
                        input_ledger=ledger)
        self.assertEqual(session._supervisor.last_offer_diagnostic["branch"],
                         "input_responsibility_in_flight")
        self.assertFalse(session._supervisor.has_pending_route)

        ledger.observe_sample(sample(1, tick))
        later = self.next_frame()
        self.assertEqual((later.body.position, later.world.geometry_revision),
                         (rejected.body.position, rejected.world.geometry_revision))
        successor = session.propose(later, _ground_anchor(later), 2_000_000_000,
                                    input_ledger=ledger)

        self.assertTrue(session._supervisor.has_pending_route)
        self.assertIs(session._supervisor.route, successor.route_control)
        self.assertIsNot(successor.route_control, first.route_control)
        self.assertTrue(successor.route_decision.movement.forward)
        session.register_verified_submission(successor, control_sequence=2)
        self.assertIs(session._supervisor.incumbent_route, successor.route_control)
        self.assertEqual(session.route_advice_progress.takeover.version, 2)

    def test_checkpoint_ownership_waits_for_selected_route_input(self):
        session, frame = self.session((30.5, 1., .5))
        session.update_route_advice('destination', 1, route_version=1,
                                    points=((.5, 1., .5), (6.5, 1., .5)),
                                    reaches_destination=False)
        first = self.propose(session, frame)
        session.register_verified_submission(first, control_sequence=1)
        original = session.checkpoint_snapshot.pending
        self.assertEqual(len(original), 1)
        session.update_route_advice('destination', 1, route_version=2,
                                    points=((.5, 1., .5), (.5, 1., 3.5)),
                                    reaches_destination=False)
        successor = self.propose(session, frame)
        self.assertTrue(session._supervisor.has_pending_route)
        self.assertIs(session._supervisor.route, successor.route_control)
        self.assertEqual(session.checkpoint_snapshot.pending, original)

        session.reject_unselected_route_proposal(successor, frame)
        self.assertEqual(session.checkpoint_snapshot.pending, original)
        later = NavigationFrame(self.fixture.session, self.fixture.body(),
                                self.fixture.world.view(), 'test')
        successor = self.propose(session, later)
        session.register_verified_submission(successor, control_sequence=2)
        self.assertIs(session._supervisor.incumbent_route, successor.route_control)
        self.assertEqual([gate.route_id for gate in session.checkpoint_snapshot.pending],
                         [successor.route_control.route.route_id])

    def test_first_offer_and_cancel_cannot_leave_pending_checkpoints(self):
        session, frame = self.session((30.5, 1., .5))
        session.update_route_advice('destination', 1, route_version=1,
                                    points=((.5, 1., .5), (6.5, 1., .5)),
                                    reaches_destination=False)
        first = self.propose(session, frame)
        self.assertFalse(session.checkpoint_snapshot.pending)
        session.register_verified_submission(first, control_sequence=1)
        self.assertTrue(session.checkpoint_snapshot.pending)
        session.cancel("cancelled_with_pending_checkpoint")
        self.assertFalse(session.checkpoint_snapshot.pending)

    def test_known_boundary_releases_and_accepts_extension_on_same_goal(self):
        session, frame = self.session((30.5, 1., .5))
        points = ((.5, 1., .5), (6.5, 1., .5))
        session.update_route_advice('destination', 1, route_version=1,
                                    points=points, reaches_destination=False)
        self.propose(session, frame)
        parent = session.report.request_id
        stopped = NavigationFrame(self.fixture.session, self.fixture.body(x=6.5, z=.5),
                                  self.fixture.world.view(), 'test')
        self.propose(session, stopped)
        self.assertIsNone(session.active_route)
        self.assertEqual(session.report.reason, 'route_advice_extension_required')
        self.assertFalse(session.report.terminal)
        self.assertFalse(session.goal_stably_satisfied)
        with patch.object(session._ground_navigation, 'prove_route_advice',
                          wraps=session._ground_navigation.prove_route_advice) as proof:
            self.propose(session, stopped)
            self.propose(session, stopped)
        self.assertLessEqual(proof.call_count, 1)
        extension = (*points, (10.5, 1., .5))
        self.assertTrue(session.update_route_advice('destination', 1, route_version=2,
                                                  points=extension, reaches_destination=False))
        self.propose(session, stopped)
        self.assertEqual(session.ground_progress.accepted_position, extension[-1])
        self.assertEqual(session.report.request_id, parent)
        self.assertEqual(session.report.goal_revision, 1)
