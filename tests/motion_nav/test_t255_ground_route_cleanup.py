"""Same-support planning notifications and temporary ground optimization."""
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionState
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.planning_coordinator import PlanningUpdate, PlanningUpdateKind
from mc2p.motion_nav.route_admission import RouteAdmitter
from mc2p.motion_nav.world_model import BlockGeometry
from tests.motion_nav import test_navigation_session as fixtures
from tests.motion_nav import test_planning_coordinator as planning_fixtures
from tests.motion_nav.test_b07_step_route import frame


class GroundRouteCleanupTests(unittest.TestCase):
    def session(self, *, rolling=False, target=(.9, 1., .9)):
        world = fixtures._known_world({
            (x, 0, z): BlockGeometry.full_cube("minecraft:stone")
            for x in range(-1, 5) for z in range(-1, 3)
        })
        current = frame(world, 1, (.1, 1., .1))
        session = NavigationSession(
            "t255", fixtures.NavigationSessionTests().profiles(),
            route_admitter=RouteAdmitter(rolling_ground=rolling),
            planner_worker=fixtures._InlinePlanner(),
            clock_ns=lambda: 1_000_000_000,
        )
        self.addCleanup(session.close_resources_only)
        session.bind_source(fixtures._source())
        session.start_goal(
            "goal", 1, fixtures._goal(target), current,
            planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND,
        )
        return session, current, InputApplicationLedger()

    def no_search_result(self):
        world = planning_fixtures._world()
        request = planning_fixtures._request(world)
        request = replace(request, goal=request.start,
                          goal_state=fixtures._goal((-.4, 1., .5)))
        owner = planning_fixtures.PlanningCoordinatorTests().coordinator()
        owner.begin(
            request, frame(world, 0, (-.5, 1., .5)),
            permit=planning_fixtures._permit(), state_anchor=None,
            remaining_damage_budget=request.damage_budget,
        )

        def advance(tick):
            return owner.advance(
                frame(world, tick, (-.5, 1., .5)),
                current_scope=owner._request_ledger.current_computation_scope,
                state_anchor=None, edge_probe=None,
                remaining_damage_budget=request.damage_budget,
            )

        for tick in range(10):
            update = advance(tick)
            if update.candidate is not None and not owner.has_owned_work:
                return owner, world, update, tick, advance
        self.fail("same-support planning did not finish")

    def test_same_support_result_has_dedicated_kind_and_survives_next_tick(self):
        owner, _, update, tick, advance = self.no_search_result()
        self.assertIs(update.kind, PlanningUpdateKind.SAME_SUPPORT_GOAL)
        self.assertIs(advance(tick + 1), update)
        self.assertFalse(owner.has_owned_work)

    def test_ordinary_running_is_not_a_terminal_same_support_result(self):
        owner, world, update, tick, _ = self.no_search_result()
        owner._terminal_update = replace(update, kind=PlanningUpdateKind.RUNNING)
        self.assertIsNone(owner._boundary_update(frame(world, tick + 1, (-.5, 1., .5))))
        self.assertIsNone(owner._terminal_update)

    def planning_update(self, session, kind):
        request = session._request
        return PlanningUpdate(
            kind, request.world_session, "t255-planning-attempt",
            request.request_id, request.goal_revision,
            "same_support_local_goal" if kind is not PlanningUpdateKind.RUNNING
            else "snapshot_building", request,
        )

    def advance_update(self, session, current, ledger, update):
        session._direct_goal_request_id = None
        planning = SimpleNamespace(attempt_id=update.attempt_id,
                                   advance=Mock(return_value=update))
        with patch.object(session, "_ensure_planning_coordinator", return_value=planning):
            return session._advance_planning(current, fixtures._ground_anchor(current), ledger)

    def test_session_consumes_dedicated_same_support_result_through_ground_direct(self):
        session, current, ledger = self.session()
        update = self.planning_update(session, PlanningUpdateKind.SAME_SUPPORT_GOAL)
        with patch.object(session, "_accept_goal_request",
                          wraps=session._accept_goal_request) as accept, patch.object(
                session, "_activate_ground_direct_route",
                wraps=session._activate_ground_direct_route) as direct:
            self.assertIs(self.advance_update(session, current, ledger, update), update)
        accept.assert_called_once_with(update.request, current, update.reason,
                                      preserve_active_route=False)
        direct.assert_called_once_with(current, fixtures._ground_anchor(current), ledger)
        self.assertIsNotNone(session.active_route)
        self.assertEqual(session.active_route.goal_state, update.request.goal_state)

    def test_ordinary_running_with_same_support_request_keeps_planning(self):
        session, current, ledger = self.session()
        update = self.planning_update(session, PlanningUpdateKind.RUNNING)
        with patch.object(session, "_accept_goal_request") as accept, patch.object(
                session, "_activate_ground_direct_route") as direct:
            self.assertIs(self.advance_update(session, current, ledger, update), update)
        accept.assert_not_called()
        direct.assert_not_called()
        self.assertIs(session.report.state, NavigationSessionState.PLANNING)
        self.assertEqual(session.report.reason, update.reason)
        self.assertIsNone(session.active_route)

    def test_periodic_ground_prefix_excludes_same_support_request(self):
        session, current, ledger = self.session(rolling=True)
        self.assertEqual(session._request.start, session._request.goal)
        with patch.object(session, "_advance_ground_prefix",
                          wraps=session._advance_ground_prefix) as prefix:
            session.propose(current, fixtures._ground_anchor(current), 2_000_000_000,
                            input_ledger=ledger)
        prefix.assert_not_called()
        self.assertIsNotNone(session.active_route)

    def test_periodic_ground_prefix_still_handles_different_support_request(self):
        session, current, ledger = self.session(rolling=True, target=(3.5, 1., .1))
        self.assertNotEqual(session._request.start, session._request.goal)
        with patch.object(session, "_advance_ground_prefix",
                          wraps=session._advance_ground_prefix) as prefix:
            session.propose(current, fixtures._ground_anchor(current), 2_000_000_000,
                            input_ledger=ledger)
        self.assertTrue(any(not call.kwargs.get("required", False)
                            for call in prefix.call_args_list))

    def test_restore_ground_optimization_uses_creation_value_without_reissuing_route(self):
        for initial in (False, True):
            with self.subTest(initial=initial):
                session, current, ledger = self.session(rolling=initial)
                session.propose(current, fixtures._ground_anchor(current), 2_000_000_000,
                                input_ledger=ledger)
                route, request = session.active_route, session._request
                self.assertIsNotNone(route)
                for _ in range(2):
                    session.enable_ground_route_optimization()
                    self.assertTrue(session._admitter.rolling_ground)
                    session.restore_ground_route_optimization()
                    self.assertIs(session._admitter.rolling_ground, initial)
                    self.assertIs(session.active_route, route)
                    self.assertIs(session._request, request)


if __name__ == "__main__":
    unittest.main()
