"""Task urgency survives goal revisions and same-task re-anchoring."""
from dataclasses import replace
import os
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.ground_modes import NavigationUrgency
from mc2p.motion_nav.known_map_planner import SurfacePlanningRequest
from mc2p.motion_nav.navigation_owners import GoalRequestLedger
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from tests.sim.continuity_courses import all_courses, long_jump_courses, sprint_courses


class NavigationUrgencyTests(unittest.TestCase):
    def test_omitted_urgency_defaults_to_normal(self):
        self.assertIs(GoalRequestLedger().urgency, NavigationUrgency.DEFAULT)

    def test_goal_revision_and_reanchor_preserve_task_urgency(self):
        node = SurfaceNodeId(0, 0, 1, 0)
        for urgency in NavigationUrgency:
            request = SurfacePlanningRequest(1, "request", "goal", 1, "world",
                                             node, node, urgency=urgency)
            owner = GoalRequestLedger(request)
            revised = owner.advance("session", goal_revision=2)
            self.assertIs(revised.urgency, urgency)
            fresh = GoalRequestLedger()
            fresh.resume_computation_after_reanchor(owner)
            self.assertIs(fresh.urgency, urgency)
            with self.assertRaises(ContractViolation):
                owner.accept(replace(request, urgency=next(
                    other for other in NavigationUrgency if other is not urgency)))

    def test_urgency_rejects_untyped_strings(self):
        with self.assertRaises(ContractViolation):
            GoalRequestLedger().select_urgency("urgent")

    def test_runtime_driver_forwards_typed_urgency_and_rejects_strings(self):
        from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
        from tests.navigation_session_fixtures import FakeNavigationSession
        from tests.test_c1_navigation_session import C1NavigationSessionTests
        from tests.sim.runner import _goal
        fixture = C1NavigationSessionTests()
        fixture.setUp()
        self.addCleanup(fixture.tearDown)
        session = FakeNavigationSession()
        driver = RuntimeNavigationDriver(
            fixture.runtime, session, clock_ns=lambda: fixture.clock[0])
        goal = _goal((.5, 64., 10.5), "no_expected_damage")
        with self.assertRaises(ContractViolation):
            driver.start("goal", 1, goal, fixture.clock[0], urgency="urgent")
        self.assertIsNone(driver.source)
        driver.start("goal", 1, goal, fixture.clock[0],
                     urgency=NavigationUrgency.URGENT)
        self.assertIs(session.start_options[0]["urgency"], NavigationUrgency.URGENT)

    def test_session_start_and_known_goal_revision_keep_urgency(self):
        from mc2p.motion_nav.navigation_session import NavigationSession
        from mc2p.motion_nav.world_model import BlockGeometry
        from tests.motion_nav import test_navigation_session as fixtures
        world = fixtures._known_world({
            (x, 0, 0): BlockGeometry.full_cube("minecraft:stone")
            for x in range(4)})
        initial = fixtures.frame(world, 0, (.5, 1., .5))
        for urgency in NavigationUrgency:
            session = NavigationSession(
                "urgency-session", fixtures.NavigationSessionTests().profiles(),
                planner_worker=fixtures._InlinePlanner(),
                clock_ns=lambda: 1_000_000_000)
            self.addCleanup(session.close_resources_only)
            session.start_goal("goal", 1, fixtures._goal((2.5, 1., .5)),
                               initial, urgency=urgency)
            self.assertIs(session._request.urgency, urgency)
            session.update_goal("goal", 2, fixtures._goal((3.5, 1., .5)))
            self.assertIs(session._request.urgency, urgency)
            self.assertIs(session.report.urgency, urgency)

    def test_pending_goal_revision_keeps_urgency_until_support_arrives(self):
        from mc2p.motion_nav.navigation_session import NavigationSession
        from mc2p.motion_nav.world_model import BlockGeometry
        from tests.motion_nav import test_navigation_session as fixtures
        world = fixtures._known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:stone")})
        initial = fixtures.frame(world, 0, (.5, 1., .5))
        session = NavigationSession(
            "pending-urgency", fixtures.NavigationSessionTests().profiles(),
            planner_worker=fixtures._InlinePlanner(),
            clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close_resources_only)
        session.start_goal("goal", 1, fixtures._goal((5.5, 1., .5)),
                           initial, urgency=NavigationUrgency.URGENT)
        session.update_goal("goal", 2, fixtures._goal((6.5, 1., .5)))
        self.assertIs(session._pending_goal.urgency, NavigationUrgency.URGENT)
        self.assertIs(session.report.urgency, NavigationUrgency.URGENT)

    def test_same_task_rebuild_and_restart_keep_urgency_when_omitted(self):
        from mc2p.motion_nav.navigation_session import NavigationSession
        from mc2p.motion_nav.navigation_lifecycle import NavigationTransitionAction
        from mc2p.motion_nav.world_model import BlockGeometry
        from tests.motion_nav import test_navigation_session as fixtures
        world = fixtures._known_world({
            (x, 0, 0): BlockGeometry.full_cube("minecraft:stone")
            for x in range(4)})
        initial = fixtures.frame(world, 0, (.5, 1., .5))
        session = NavigationSession(
            "urgency-before", fixtures.NavigationSessionTests().profiles(),
            planner_worker=fixtures._InlinePlanner(),
            clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close_resources_only)
        goal = fixtures._goal((3.5, 1., .5))
        session.start_goal("goal", 1, goal, initial,
                           urgency=NavigationUrgency.URGENT)
        session._transition(NavigationTransitionAction.MARK_FAILED, "bounded-end")
        evidence = session.same_task_continuation_evidence()
        self.assertIsNotNone(evidence)
        self.assertIs(evidence.urgency, NavigationUrgency.URGENT)
        continuation = session.rebuild_same_task("urgency-after", evidence)
        self.addCleanup(continuation.close_resources_only)
        continuation.start_goal("goal", 2, goal, initial)
        self.assertIs(continuation._request.urgency, NavigationUrgency.URGENT)


class SprintCourseTests(unittest.TestCase):
    def test_sprint_courses_have_t133_geometry_and_separate_selection(self):
        self.assertEqual(len(all_courses()), 17)
        self.assertEqual(len(long_jump_courses()), 7)
        courses = sprint_courses()
        self.assertEqual([c.name for c in courses],
                         ["straight-20", "straight-30", "L-15-15"])
        for course, end in zip(courses[:2], (20, 30)):
            self.assertEqual(course.start, (.5, 64., .5))
            self.assertEqual(course.goal, (.5, 64., end + .5))
            self.assertEqual(dict(course.heights),
                             {(x, z): 63 for x in (-1, 0, 1)
                              for z in range(end + 2)})
        expected = {(x, z): 63 for x in (-1, 0, 1) for z in range(17)}
        expected.update({(x, z): 63 for x in range(17) for z in (14, 15, 16)})
        self.assertEqual(dict(courses[2].heights), expected)
        self.assertEqual(courses[2].goal, (15.5, 64., 15.5))

    def test_fabric_selection_accepts_new_courses(self):
        from scripts.d138_continuity_fabric_runtime import selected_courses
        from scripts import run_action_continuity_fabric as launcher
        with patch.dict(os.environ, MC2P_D138_COURSES='["straight-30", "L-15-15"]'):
            self.assertEqual([c.name for c in selected_courses()],
                             ["straight-30", "L-15-15"])
        with patch.dict(os.environ, {}, clear=True), patch.object(
                launcher, "launcher_main", return_value=0) as launch:
            self.assertEqual(launcher.main(["--d138", "--d138-course", "straight-20",
                                            "--d138-course", "L-15-15"]), 0)
            self.assertEqual([c.name for c in selected_courses()],
                             ["straight-20", "L-15-15"])
            launch.assert_called_once()


if __name__ == "__main__":
    unittest.main()
