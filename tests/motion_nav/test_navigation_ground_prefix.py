"""Navigation owns local route progress independently of the destination."""
from dataclasses import replace
import unittest

from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.route_admission import RouteAdmitter
from tests.motion_nav.test_b07_step_transition import frame, profile as step_profile
from tests.motion_nav.test_b07_surface_planning import ordinary_profile
from tests.motion_nav.test_d060_terminal_node_exact_proof import _world
from tests.motion_nav.test_d064_ground_direct_handoff import _goal
from tests.motion_nav.test_jump_up import jump_profile
from tests.motion_nav.test_navigation_session import _InlinePlanner, _ground_anchor, _source


class NavigationGroundPrefixTests(unittest.TestCase):
    def session(self):
        world = _world(64, 24)
        current = frame(world, 64, (.5, -60., 1.5))
        session = NavigationSession('ground-prefix', NavigationSessionProfiles(
            ordinary_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile()})),
            route_admitter=RouteAdmitter(rolling_ground=True),
            planner_worker=_InlinePlanner(hold_first=True), clock_ns=lambda: 1_000_000_000)
        session.bind_source(_source())
        session.start_goal('destination', 1, _goal(12.5), current,
            reach_policy=GoalReachPolicy.KEEP_ACTIVE_ON_REACH,
            planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)
        self.addCleanup(session.close)
        return session, current

    def test_short_prefix_preserves_destination_and_revision(self):
        session, current = self.session()
        session.propose(current, _ground_anchor(current), 2_000_000_000,
                        input_ledger=InputApplicationLedger())
        self.assertIsNotNone(session.active_route)
        self.assertEqual(session._request.goal_state, _goal(12.5))
        self.assertEqual(session.report.goal_revision, 1)
        progress = session.ground_progress
        self.assertIsNotNone(progress.accepted_prefix_id)
        self.assertLessEqual(progress.accepted_position[2] - current.body.position[2], 6.)
        self.assertFalse(session.goal_stably_satisfied)

    def test_arriving_at_prefix_endpoint_preserves_unmet_parent_destination(self):
        session, current = self.session()
        session.propose(current, _ground_anchor(current), 2_000_000_000,
                        input_ledger=InputApplicationLedger())
        endpoint = session.ground_progress.accepted_position
        arrived = frame(_world(64, 24), 65, endpoint)
        proposal = session.propose(arrived, _ground_anchor(arrived), 2_000_000_000,
                                   input_ledger=InputApplicationLedger())
        self.assertEqual(session._request.goal_state, _goal(12.5))
        self.assertEqual(session._request.goal_revision, 1)
        self.assertFalse(proposal.report.terminal)
        self.assertFalse(session.goal_stably_satisfied)

    def test_direction_query_has_one_shared_slot_per_tick(self):
        session, current = self.session()
        first = session.ground_direction_candidate(current, _goal(12.5))
        self.assertIsNotNone(first[0])
        second = session.ground_direction_candidate(current, _goal(15.5))
        self.assertIsNone(second[0])

    def test_new_destination_clears_old_progress_boundary(self):
        session,current = self.session()
        session.propose(current,_ground_anchor(current),2_000_000_000,
                        input_ledger=InputApplicationLedger())
        self.assertIsNotNone(session.ground_progress.boundary_position)
        self.assertTrue(session.update_goal('destination',2,_goal(14.5)))
        self.assertIsNone(session.ground_progress.boundary_position)

    def test_observed_boundary_advances_without_changing_destination(self):
        from mc2p.motion_nav.ground_navigation import GroundNavigation
        from types import SimpleNamespace
        ground = GroundNavigation()
        frame = SimpleNamespace(body=SimpleNamespace(position=(.5,64.,.5),movement_tick_id=1))
        ground.accepted(SimpleNamespace(route_id='first',goal_revision=1),(6.5,64.,.5),frame)
        frame.body.position=(4.8,64.,.5)
        ground.accepted(SimpleNamespace(route_id='second',goal_revision=1),(10.8,64.,.5),frame)
        self.assertEqual(ground.progress.advance_count,0)
        frame.body.position=(6.1,64.,.5)
        frame.body.movement_tick_id=8
        ground.observe(frame)
        self.assertEqual(ground.progress.advanced_position,(6.5,64.,.5))
        self.assertEqual(ground.progress.boundary_position,(10.8,64.,.5))
        self.assertEqual(ground.progress.advance_count,1)

    def test_two_edge_corner_is_optimized_with_destination_preserved(self):
        from types import SimpleNamespace
        from mc2p.motion_nav.rolling_ground_route import RollingGroundRefinement
        from tests.motion_nav.test_route_straightening import RouteStraighteningTests
        fixture = RouteStraighteningTests()
        fixture.setUpClass()
        candidate,request,current = fixture.fixture(dx=1,dz=1)
        route = SimpleNamespace(refinement_source=candidate,refinement_cursor=0,work_identity=None)
        work = RollingGroundRefinement(route)
        work.world = current.world
        list(work._build(current,None))
        self.assertIsNotNone(work.ready)
        self.assertEqual(work.ready.path[-1],candidate.path[-1])
        self.assertEqual(work.ready.planning_goal,candidate.planning_goal)
        self.assertLess(work.ready.total_cost_seconds,candidate.total_cost_seconds)

    def test_last_fraction_uses_current_support_and_ground_goal_entry(self):
        session,current = self.session()
        position=(.5,-60.,12.05)
        current=frame(_world(64,24),64,position)
        session._advance_ground_prefix(current,_ground_anchor(current),InputApplicationLedger(),required=True)
        self.assertEqual(session._request.start.column_z,12)
        self.assertEqual(session._request.goal_state,_goal(12.5))
        self.assertEqual(session._request.goal_revision,1)
        self.assertIsNotNone(session._direct_goal_request_id)

    def test_closer_revised_destination_replaces_old_long_prefix(self):
        from unittest.mock import patch
        session,current = self.session()
        session.propose(current,_ground_anchor(current),2_000_000_000,
                        input_ledger=InputApplicationLedger())
        self.assertTrue(session.update_goal('destination',2,_goal(3.5)))
        current=frame(_world(64,24),65,(.5,-60.,1.5))
        with patch.object(session,'ground_direction_candidate',wraps=session.ground_direction_candidate) as query:
            session._advance_ground_prefix(current,_ground_anchor(current),InputApplicationLedger(),required=True)
        query.assert_called_once()
        self.assertEqual(session.ground_progress.goal_revision,2)
        self.assertEqual(session.ground_progress.accepted_position,(.5,-60.,3.5))

    def test_blocked_successor_plans_from_observed_prefix_end(self):
        from mc2p.motion_nav.world_model import ObservationStamp,BlockGeometry
        session,current=self.session()
        session.propose(current,_ground_anchor(current),2_000_000_000,
                        input_ledger=InputApplicationLedger())
        world=_world(64,24)
        world.observe_blocks(ObservationStamp(world.session,2,2,'test-clock',100_000_000),
                             {(0,-60,10):BlockGeometry.full_cube('minecraft:stone')})
        current=frame(world,65,(.5,-60.,7.4))
        session._advance_ground_prefix(current,_ground_anchor(current),InputApplicationLedger(),required=True)
        self.assertEqual(session._request.start.column_z,7)
        self.assertEqual(session._request.goal_state,_goal(12.5))
        self.assertEqual(session._request.goal_revision,1)
        self.assertIsNone(session._direct_goal_request_id)
        self.assertTrue(session.planning_in_progress)

    def test_rejected_route_offer_preserves_accepted_progress(self):
        from unittest.mock import patch
        session,current=self.session()
        session.propose(current,_ground_anchor(current),2_000_000_000,
                        input_ledger=InputApplicationLedger())
        before=session.ground_progress
        current=frame(_world(64,24),65,(.5,-60.,5.8))
        with patch.object(session._supervisor,'offer_route',return_value=False) as offer:
            session._advance_ground_prefix(current,_ground_anchor(current),InputApplicationLedger(),required=True)
        offer.assert_called_once()
        self.assertEqual(session.ground_progress,before)
        self.assertEqual(session._request.goal_state,_goal(12.5))

    def test_selected_same_frame_direction_reuses_its_single_query(self):
        from unittest.mock import patch
        from mc2p.motion_nav import ground_navigation
        session,current=self.session()
        with patch.object(ground_navigation,'goal_direction_step',wraps=ground_navigation.goal_direction_step) as query:
            surface,point,_=session.ground_direction_candidate(current,_goal(12.5))
            self.assertIsNotNone(surface)
            self.assertTrue(session.update_goal('destination',2,_goal(point[2])))
            session.propose(current,_ground_anchor(current),2_000_000_000,
                            input_ledger=InputApplicationLedger())
        query.assert_called_once()
        self.assertEqual(session.ground_progress.accepted_position,point)
        self.assertEqual(session.ground_progress.goal_revision,2)

    def test_direction_candidate_does_not_cross_observation_or_goal(self):
        session,current=self.session()
        _,point,_=session.ground_direction_candidate(current,_goal(12.5))
        self.assertIsNone(session._ground_navigation.candidate_for(current,_goal(11.5)))
        changed=replace(current,body=replace(current.body,sequence_id=current.body.sequence_id+1))
        self.assertIsNone(session._ground_navigation.candidate_for(changed,_goal(point[2])))

    def test_local_admission_retires_background_identity_after_offer(self):
        session,current=self.session()
        session._fallback_ground_prefix(current)
        session._advance_planning(current,_ground_anchor(current),InputApplicationLedger())
        self.assertIsNotNone(session._request.work_identity)
        session._advance_ground_prefix(current,_ground_anchor(current),InputApplicationLedger())
        self.assertIsNotNone(session.ground_progress.accepted_prefix_id)
        self.assertIsNone(session._request.work_identity)
        self.assertIsNone(session.active_route.work_identity)

    def test_revised_final_goal_at_old_prefix_point_is_readmitted(self):
        session,current=self.session()
        session.propose(current,_ground_anchor(current),2_000_000_000,
                        input_ledger=InputApplicationLedger())
        point=session.ground_progress.accepted_position
        old_route=session.ground_progress.accepted_prefix_id
        self.assertTrue(session.update_goal('destination',2,_goal(point[2])))
        current=frame(_world(64,24),65,(.5,-60.,1.5))
        session._advance_ground_prefix(current,_ground_anchor(current),InputApplicationLedger(),required=True)
        self.assertEqual(session.ground_progress.accepted_position,point)
        self.assertNotEqual(session.ground_progress.accepted_prefix_id,old_route)
        self.assertEqual(session.ground_progress.goal_revision,2)
        self.assertEqual(session.active_route.goal_state,session._request.goal_state)
