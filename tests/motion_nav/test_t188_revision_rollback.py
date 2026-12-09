"""A goal revision must supersede a same-tick timeout boundary update."""
import math
import unittest
from unittest.mock import patch

from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionState
from mc2p.motion_nav.planning_coordinator import (
    PlanningAttemptPermitKind, PlanningCoordinator, PlanningUpdateKind,
)
from tests.motion_nav.delayed_planner import FlatSessionDriver, flat_goal


class RevisionRollbackTests(unittest.TestCase):
    def test_goal_revision_on_timeout_boundary_keeps_new_request(self):
        driver = FlatSessionDriver(delays=(240,), default_delay=6)
        self.addCleanup(driver.close)
        session = driver.session
        self.assertIsInstance(session, NavigationSession)
        old_goal = flat_goal((.5, 64., 7.5))
        new_position = (.5, 64., 10.5)
        new_goal = flat_goal(new_position)
        driver.start(old_goal)
        planning = session._planning_coordinator
        self.assertIsInstance(planning, PlanningCoordinator)

        # start() allows ten seconds: the 200th observed movement tick expires
        # the held first result. ingest(), not a direct coordinator call,
        # creates the timeout retry and its boundary cache before update_goal.
        for _ in range(200):
            driver.tick()
            if planning._observation_update is not None:
                break
        cached = planning._observation_update
        self.assertIsNotNone(cached, "fixture never reached the timeout boundary")
        boundary_tick, update = cached
        self.assertEqual(boundary_tick, driver.frame.body.movement_tick_id)
        self.assertIs(update.kind, PlanningUpdateKind.RUNNING)
        self.assertEqual(update.reason, "planning_timeout_retry_started")
        self.assertEqual(update.request.goal_revision, 1)
        retry = planning._selected
        self.assertIs(retry.basis.permit.kind, PlanningAttemptPermitKind.RETRY)
        retry_identity = retry.basis.work_identity
        self.assertEqual(planning.local_attempt_failures, 1)
        self.assertTrue(driver.revise(new_goal))
        self.assertEqual(session._request.goal_revision, 2)
        self.assertEqual(session.diagnostics.goal_revision, 2)

        # Observe exactly at propose's return, before the driver's next ingest.
        after_propose = []
        original_propose = session.propose

        def propose(*args, **kwargs):
            result = original_propose(*args, **kwargs)
            after_propose.append((session._request.goal_revision,
                                  session.diagnostics.goal_revision))
            return result

        with patch.object(session, "propose", propose):
            driver.tick()
        self.assertEqual(after_propose, [(2, 2)],
                         f"cached revision={update.request.goal_revision}; "
                         f"accepted revision=2; after propose={after_propose}")
        self.assertEqual(session._request.goal_state, new_goal)
        self.assertEqual(planning.local_attempt_failures, 1)
        self.assertIn(retry, planning._works)
        self.assertEqual(retry.basis.work_identity, retry_identity)

        routes = []
        for _ in range(180):
            if session.active_route is not None:
                routes.append(session.active_route.goal_revision)
            if session.report.terminal:
                break
            driver.tick()
            self.assertEqual(session._request.goal_revision, 2)
            self.assertEqual(session.diagnostics.goal_revision, 2)

        # The existing retry progresses once; the new goal is then planned and
        # physically executed through the real session and Minecraft physics.
        retry_jobs = [job for job in driver.planner.submissions
                      if job.request.work_identity == retry_identity]
        self.assertEqual(len(retry_jobs), 1)
        self.assertEqual(retry_jobs[0].submitted_tick, boundary_tick)
        self.assertTrue(any(job.request.goal_revision == 2
                            and job.request.goal_state == new_goal
                            for _, job in driver.planner.deliveries))
        self.assertTrue(routes)
        self.assertEqual(set(routes), {2})
        self.assertIs(session.report.state, NavigationSessionState.COMPLETE,
                      session.report)
        self.assertEqual(session._request.goal_state, new_goal)
        self.assertLess(math.dist(driver.state.position, new_position), .7)


if __name__ == "__main__":
    unittest.main()
