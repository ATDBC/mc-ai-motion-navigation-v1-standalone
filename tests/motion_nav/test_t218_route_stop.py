"""Session stop requests release the incumbent and its unselected successor."""
from dataclasses import replace
import unittest

from mc2p.motion_nav.action_route_executor import ActionRouteExecutor
from mc2p.motion_nav.body_control import StopCause
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.route_validation import GroundCapabilityIdentity
from mc2p.motion_nav.navigation_session import NavigationSession
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.route_body_controller import RouteControl
from mc2p.motion_nav.support_surfaces import query_support_surfaces
from mc2p.motion_nav.world_model import Aabb, BlockGeometry
from tests.motion_nav.test_b07_step_route import frame
from tests.motion_nav import test_navigation_session as fixtures
from tests.motion_nav.test_navigation_session import (
    _InlinePlanner, _goal, _ground_anchor,
    _known_world, _source,
)


class SessionRouteStopTests(unittest.TestCase):
    def pending_session(self, *, step=False):
        blocks = {(x, 0, 0): BlockGeometry.full_cube("minecraft:stone")
                  for x in range(-1, 9)}
        if step:
            blocks[(0, 0, 0)] = BlockGeometry(
                "minecraft:smooth_stone_slab", "boxes", (Aabb(0, 0, 0, 1, .5, 1),))
        world = _known_world(blocks)
        position = (.5, .5 if step else 1., .5)
        destination = (1.5, 1., .5) if step else (6.5, 1., .5)
        current = frame(world, 1, position)
        session = NavigationSession(
            "t218-stop", fixtures.NavigationSessionTests().profiles(),
            planner_worker=_InlinePlanner(), clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close_resources_only)
        session.bind_source(_source())
        session.start_goal("goal", 1, _goal(destination), current,
                           reach_policy=GoalReachPolicy.KEEP_ACTIVE_ON_REACH)
        session.propose(current, None, 2_000_000_000)
        incumbent = session._supervisor.incumbent_route
        self.assertIsNotNone(incumbent)
        route = replace(incumbent.route, route_id="pending-successor",
                        source_request_id="request-2", goal_revision=2)
        executor = ActionRouteExecutor(session.profiles.ground,
                                       session.profiles.action_profiles,
                                       session.profiles.ground_modes)
        executor.start(route.action_route, current)
        candidate = RouteControl(route, executor)
        if step:
            # The incumbent walks within the slab while the successor has
            # prepared the transition out of it and has not taken body input.
            start = query_support_surfaces(world.view(), 0, 0, .5, .5).surfaces[0]
            local_request = replace(session._request, request_id="incumbent-local",
                                    start=start.node_id, goal=start.node_id,
                                    goal_state=_goal((.7, .5, .5)))
            local_route = session._admitter.admit_ground_direct(
                local_request, current, ground_profile=session.profiles.ground,
                capability_identity=GroundCapabilityIdentity.from_profile(
                    session.profiles.ground)).route
            self.assertIsNotNone(local_route)
            local_executor = ActionRouteExecutor(session.profiles.ground,
                                                 session.profiles.action_profiles,
                                                 session.profiles.ground_modes)
            local_executor.start(local_route.action_route, current)
            incumbent = RouteControl(local_route, local_executor)
            session._supervisor._route = incumbent
        ledger, anchor = InputApplicationLedger(), _ground_anchor(current)
        self.assertTrue(session._supervisor.offer_route(candidate, current, ledger, anchor))
        self.assertIs(session._supervisor.route, candidate)
        session._control_ledger, session._control_anchor = ledger, anchor
        return session, world, current, incumbent, candidate, ledger, anchor

    def assert_stopped_and_discarded(self, session, incumbent):
        self.assertFalse(session._supervisor.has_pending_route)
        self.assertIs(incumbent.executor._stop_cause, StopCause.CANCELLED)

    def test_same_support_goal_releases_pending_route_and_is_stably_satisfied(self):
        session, world, current, incumbent, _, ledger, anchor = self.pending_session()
        node = query_support_surfaces(world.view(), 0, 0, 1, 1).surfaces[0]
        request = replace(session._request, sequence=3, request_id="local-request",
                          start=node.node_id, goal=node.node_id, goal_revision=3,
                          goal_state=_goal(current.body.position))
        session._accept_goal_request(request, current, "same_support_revision")
        for tick in range(2, 8):
            current = frame(world, tick, current.body.position)
            anchor = _ground_anchor(current)
            session.propose(current, anchor, 2_000_000_000, input_ledger=ledger)
            if session.goal_stably_satisfied:
                break
        self.assertIsNone(session.diagnostics.incumbent_route_id)
        self.assertFalse(session._supervisor.has_pending_route)
        self.assertFalse(session.has_owned_body_control)
        self.assertTrue(session.goal_stably_satisfied, session.report)

    def test_superseded_unstarted_transition_stops_incumbent_and_discards_candidate(self):
        session, _, current, incumbent, _, _, _ = self.pending_session(step=True)
        session._request = replace(session._request, goal_revision=3)
        session._prepare_route_action(current, 2_000_000_000)
        self.assert_stopped_and_discarded(session, incumbent)

    def test_retire_route_discards_candidate_so_body_can_release(self):
        session, world, current, incumbent, _, ledger, _ = self.pending_session()
        session._retire_route()
        self.assert_stopped_and_discarded(session, incumbent)
        current = frame(world, 2, current.body.position)
        anchor = _ground_anchor(current)
        session.propose(current, anchor, 2_000_000_000, input_ledger=ledger)
        self.assertTrue(session._clear_active_execution())
        self.assertIsNone(session.active_route)

    def test_wait_for_active_terminal_stops_incumbent_and_discards_candidate(self):
        session, _, _, incumbent, _, _, _ = self.pending_session()
        self.assertTrue(session._wait_for_active_terminal(((7, 1, 0),), "wait_for_support"))
        self.assert_stopped_and_discarded(session, incumbent)
        self.assertEqual(session.report.missing_cells, ((7, 1, 0),))

    def test_route_activation_awaiting_safe_handoff_discards_pending_candidate(self):
        session, world, current, incumbent, candidate, _, _ = self.pending_session()
        airborne = frame(world, 2, (.5, 1.1, .5), on_ground=False)
        self.assertTrue(candidate.executor.requires_safe_handoff(airborne))
        session._request = replace(session._request, request_id="request-3", goal_revision=3)
        new_route = replace(candidate.route, route_id="new-route",
                            source_request_id="request-3", goal_revision=3)
        session._activate_planning_route(new_route, airborne, None, None)
        self.assert_stopped_and_discarded(session, incumbent)
        self.assertEqual(session.report.reason, "route_handoff_waiting_for_safe_terminal")


if __name__ == "__main__":
    unittest.main()
