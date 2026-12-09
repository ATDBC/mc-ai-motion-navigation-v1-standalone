"""Motion qualification resumes an already satisfied persistent direct goal."""
from dataclasses import replace
import math
from pathlib import Path
import unittest

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.goal_motion import GoalMotion
from mc2p.motion_nav.goal_observation import ObservedGoalStatus
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.reach import Destination, Reach, ReachUpdate
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from tests.motion_nav.delayed_planner import FlatSessionDriver, flat_goal
from tests.sim import known_world_following as follow_fixture


class GoalMotionResumeTests(unittest.TestCase):
    def runtime_navigation(self):
        clock = [100_000_000]
        scene = follow_fixture.lane([[63]] * 20, width=5).with_floor()
        scenario = follow_fixture.FollowScenario("motion-resume", 0., move_ticks=200)
        backend = follow_fixture.FollowingBackend(clock, scene, follow_fixture._START,
            scenario=scenario)
        runtime = PlayerRuntimeV1(backend, follow_fixture._RecordingTrace(), lambda: clock[0])
        self.addCleanup(runtime.close)
        self.assertTrue(runtime.reset(ResetRequestV0(
            "motion-resume-reset", backend.episode, "test", 1, 20_000_000_000)).succeeded)
        follow_fixture.seed_memory(runtime, scene)
        session = NavigationSession("motion-resume", NavigationSessionProfiles.load(
            Path("config/motion-navigation")), planner_worker=follow_fixture.InlinePlannerWorker(),
            motion_worker=follow_fixture.InlineMotionWorker(), clock_ns=lambda: clock[0])
        self.addCleanup(session.close_resources_only)
        navigation = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        return clock, backend, session, navigation

    def test_satisfied_released_direct_goal_accepts_motion_state_and_moves(self):
        clock, backend, session, navigation = self.runtime_navigation()
        reach = Reach(navigation, task_id="follow-task", goal_id="follow-goal",
                      revision_distance_blocks=.5, max_revision_interval_ns=250_000_000)
        goal = flat_goal((.5, 64., 5.5), radius=.5)
        reach.set_destination(
            Destination(goal, Vec3V0(.5, 64., 8.), "stand_line", "target_selected",
                        urgent=True, target_still=True),
            clock[0],
        )
        for _ in range(6):
            navigation.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
        self.assertTrue(session.has_owned_body_control)
        for _ in range(80):
            navigation.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            if (not session.has_owned_body_control
                    and session.report.observed_goal_status is ObservedGoalStatus.SATISFIED):
                break
        self.assertFalse(session.has_owned_body_control)
        stand = backend.state.position
        static_goal = flat_goal(stand, radius=.5)
        anchor = Vec3V0(stand[0], stand[1], stand[2] + 4.)
        revised = reach.set_destination(
            Destination(static_goal, anchor, "stand_line", "target_moved", target_still=True),
            clock[0],
        )
        self.assertIs(revised, ReachUpdate.REVISED)
        for _ in range(30):
            navigation.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            if (not session.has_owned_body_control
                    and session.report.observed_goal_status is ObservedGoalStatus.SATISFIED):
                break
        self.assertFalse(session.has_owned_body_control)
        self.assertIsNone(session.active_route)
        self.assertIs(session.report.observed_goal_status, ObservedGoalStatus.SATISFIED)
        direct_marker = session._direct_goal_request_id
        self.assertIsNotNone(direct_marker)
        self.assertEqual(direct_marker, session._request.request_id)
        self.assertFalse(navigation.goal_motion_route_status()[2])

        before = backend.state.position
        moving_goal = flat_goal((before[0], before[1], before[2] + 3.), radius=.5)
        motion = GoalMotion((before[0], before[1], before[2] + 1.5),
            (0., 0., .1), backend.movement_tick, reach.revision + 1)
        accepted = reach.set_destination(
            Destination(moving_goal, anchor, "stand_line", "target_moved",
                        motion=motion, target_still=False),
            clock[0],
        )
        self.assertIs(accepted, ReachUpdate.REVISED)
        self.assertEqual(reach.last_motion_revision_reason, "motion_state")
        self.assertEqual(session._request.goal_revision, reach.revision)
        self.assertEqual(session._goal_requests.goal_motion.goal_revision, reach.revision)
        for _ in range(5):
            navigation.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            if math.hypot(backend.state.position[0] - before[0],
                          backend.state.position[2] - before[2]) > .02:
                break
        self.assertGreater(math.hypot(backend.state.position[0] - before[0],
            backend.state.position[2] - before[2]), .02)
        self.assertTrue(session.has_owned_body_control)

    def test_unsatisfied_a_reanchor_wait_keeps_direct_request_pending(self):
        driver = FlatSessionDriver(direct_first=True, keep_active=True)
        self.addCleanup(driver.close)
        driver.start(flat_goal((.5, 64., 18.5)))
        driver.advance(5)
        self.assertTrue(driver.session.has_owned_body_control)
        x, y, z = driver.state.position
        self.assertTrue(driver.revise(flat_goal((x, y, math.floor(z) + .94), radius=.02)))
        observed = replace(driver.frame, body=replace(driver.frame.body,
            pose="crouching", is_sneaking=True))
        driver.session._activate_ground_direct_route(observed, driver.anchor, driver.ledger)
        self.assertIsNotNone(driver.session._handoff.stop_request)
        self.assertEqual(driver.session._handoff.stop_request.reason,
            "same_support_handoff_reanchored")
        self.assertIsNotNone(driver.session._direct_goal_request_id)
        self.assertIsNot(driver.session.report.observed_goal_status, ObservedGoalStatus.SATISFIED)
        self.assertTrue(driver.session.goal_motion_route_status()[2])


if __name__ == "__main__":
    unittest.main()
