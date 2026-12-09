"""D153: confirmed short diagonals, with search retained for blocked goals."""
import math
import unittest
from unittest.mock import patch
from unittest.mock import Mock
from types import SimpleNamespace

from mc2p.motion_nav.geometry import QueryStatus
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy as Policy
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.motion_nav.world_model import BlockGeometry
from tests.motion_nav.test_navigation_session import (
    _known_world, _nodes, _goal, _InlinePlanner, _source, frame,
)
from tests.motion_nav import test_t190b_exploration_driver as exploration_fixtures
from tests.sim.runner import CONFIG


class RevisionPlanningPolicyTests(unittest.TestCase):
    def session(self, *, pending=False, complete=False):
        world = _known_world({(x, 0, 0): BlockGeometry.full_cube('minecraft:stone')
                              for x in range(4)})
        start = _nodes(world, (0,))[0]
        initial = frame(world, 0, start.position)
        session = NavigationSession('goal-direction-policy', NavigationSessionProfiles.load(CONFIG),
                                    planner_worker=_InlinePlanner(), clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close_resources_only)
        session.bind_source(_source())
        target = start.position if complete else (10.5 if pending else 3.5, 1., .5)
        session.start_goal('goal', 1, _goal(target), initial)
        if complete:
            session.propose(initial, None, 2_000_000_000)
            self.assertTrue(session.report.terminal)
        return session

    def test_accepted_goal_chooses_direct_then_search_without_resetting_budgets(self):
        session = self.session()
        retry, risk = session._retry_ledger, session._risk_ledger
        self.assertTrue(session.update_goal('goal', 2, _goal((2.5, 1., .5)),
                                            planning_policy=Policy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND))
        self.assertIs(session.report.planning_policy, Policy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)
        self.assertTrue(session.update_goal('goal', 3, _goal((3.5, 1., .5)),
                                            planning_policy=Policy.BACKGROUND_PLANNER))
        self.assertIs(session.report.planning_policy, Policy.BACKGROUND_PLANNER)
        self.assertIs(session._retry_ledger, retry)
        self.assertIs(session._risk_ledger, risk)

    def test_invalid_revision_and_identity_do_not_change_policy(self):
        session = self.session()
        for identity, revision in [('goal', 1), ('other', 2)]:
            with self.subTest(identity=identity, revision=revision), self.assertRaises(ContractViolation):
                session.update_goal(identity, revision, _goal((2.5, 1., .5)),
                                    planning_policy=Policy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)
            self.assertIs(session.report.planning_policy, Policy.BACKGROUND_PLANNER)

    def test_terminal_rejection_does_not_change_policy(self):
        session = self.session(complete=True)
        self.assertFalse(session.update_goal('goal', 2, _goal((2.5, 1., .5)),
                                             planning_policy=Policy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND))
        self.assertIs(session.report.planning_policy, Policy.BACKGROUND_PLANNER)

    def test_rejected_pending_budget_does_not_change_policy(self):
        session = self.session(pending=True)
        with self.assertRaises(ContractViolation):
            session.update_goal('goal', 2, _goal((11.5, 1., .5)), damage_budget=object(),
                                planning_policy=Policy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)
        self.assertIs(session.report.planning_policy, Policy.BACKGROUND_PLANNER)

    def test_omitted_policy_retains_the_accepted_choice(self):
        session = self.session()
        session.update_goal('goal', 2, _goal((2.5, 1., .5)),
                            planning_policy=Policy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)
        session.update_goal('goal', 3, _goal((3.5, 1., .5)))
        self.assertIs(session.report.planning_policy, Policy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)

    def test_pending_goal_uses_accepted_policy(self):
        session = self.session(pending=True)
        self.assertTrue(session.update_goal('goal', 2, _goal((11.5, 1., .5)),
                                            planning_policy=Policy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND))
        self.assertIs(session.report.planning_policy, Policy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)
        self.assertEqual(session.report.goal_revision, 2)

    def test_runtime_driver_passes_explicit_policy_to_real_goal_revision(self):
        driver = object.__new__(RuntimeNavigationDriver)
        driver.session = SimpleNamespace(report=SimpleNamespace(terminal=False),
                                         ingest=Mock(), update_goal=Mock(return_value=True))
        driver.runtime = SimpleNamespace(observation=object())
        driver.source = object()
        driver._goal_id, driver._goal_revision = 'goal', 1
        driver._sync_report = Mock()
        target = _goal((2.5, 1., .5))
        self.assertTrue(driver.replace_goal('goal', 2, target, 1,
                                            planning_policy=Policy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND))
        self.assertIs(driver.session.update_goal.call_args.kwargs['planning_policy'],
                      Policy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)

    def test_exploration_delegates_route_proof_to_navigation(self):
        from tests.test_d161_exploration_integration import fixture, ExplorationSearchIntegrationTests
        decisions, worker, current, session = fixture()
        self.addCleanup(decisions.close)
        current, advice, _ = ExplorationSearchIntegrationTests().partial_result(
            decisions, worker, current, session)
        self.assertEqual(advice.submission.goal, decisions.goal)
        self.assertEqual(advice.submission.suggested_points[0], current.body.position)

    def test_exploration_prefix_preserves_the_actual_non_center_body_point(self):
        from dataclasses import replace
        from mc2p.motion_nav import exploration_search as search
        from mc2p.motion_nav.world_model import Aabb, WorldView
        from tests.test_d161_exploration_integration import fixture
        decisions, worker, current, session = fixture()
        self.addCleanup(decisions.close)
        point = (.742640687, 1., .742640687)
        current = replace(current, body=replace(current.body, position=point,
            body_box=Aabb(point[0]-.3, 1., point[2]-.3, point[0]+.3, 2.8, point[2]+.3)))
        facts = dict(current.world.known_cells((-100, 100, -20, 20, -100, 100)))
        facts.pop((20, 2, 0))
        current = replace(current, world=WorldView.detached(current.world.session, 2, 2, facts))
        decisions.decide(current, 0, session=session)
        worker.deliver(search.ExplorationSearchEngine().search(current.world, worker.submitted[-1]))
        advice = decisions.decide(current, 1, session=session)
        self.assertEqual(advice.submission.suggested_points[0], point)
        self.assertEqual(advice.submission.goal, decisions.goal)
        accepted = decisions._current_position
        decisions.submitted(current, 1, advice.submission)
        advice = decisions.decide(current, 2, session=session)
        self.assertEqual(decisions._current_position, accepted)
        self.assertIsNone(advice.submission)



if __name__ == '__main__':
    unittest.main()
