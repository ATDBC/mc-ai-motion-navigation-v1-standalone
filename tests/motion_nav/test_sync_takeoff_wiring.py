"""Every public session uses capability declarations without a takeoff switch."""
import inspect
from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.support_surfaces import query_support_surfaces
from mc2p.motion_nav.world_model import BlockGeometry
from tests.motion_nav import test_navigation_session as session_fixtures
from tests.motion_nav import test_b10_motion_candidate as candidate_fixtures
from tests.motion_nav.test_d143_long_jump_solver import long_jump_fixture
from tests.motion_nav.test_action_continuity_formal import _DeliveryWorker
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.runner import Scenario, run
from tests.sim.transport import production_transport


class SyncTakeoffWiringTests(unittest.TestCase):
    def test_public_session_coordinator_and_scenario_have_no_takeoff_switch(self):
        for constructor in (NavigationSession, MotionRouteCoordinator, Scenario):
            with self.subTest(constructor=constructor.__name__):
                self.assertNotIn('sync_takeoff_kinds', inspect.signature(constructor).parameters)

    def test_scenario_uses_sync_checks_without_configuration(self):
        course = next(c for c in all_courses() if c.name == 'steps-up')
        base = Scenario(course.name, course_scene(course), course.start, course.goal,
                        yaw_degrees=course.yaw_degrees, max_ticks=600)
        checks = []
        def control(ctx):
            ctx.driver.tick(BehaviorProfileV0(), ctx.clock[0] + production_transport.owner_timeout_ns)
            coordinator = ctx.session._coordinator
            if coordinator is not None:
                checks.extend(coordinator.sync_takeoff_checks)
        result = run(base, transport=production_transport, control_step=control)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertTrue(checks)
        self.assertEqual({check['kind'] for check in checks}, {'jump_up'})

    def test_pure_jumpup_session_keeps_prewarmed_worker_without_submitting(self):
        world = session_fixtures._known_world({
            (0, 0, 0): BlockGeometry.full_cube('minecraft:grass_block'),
            (1, 1, 0): BlockGeometry.full_cube('minecraft:grass_block'),
        })
        start = query_support_surfaces(world.view(), 0, 0, 1, 1).surfaces[0]
        goal = query_support_surfaces(world.view(), 1, 0, 2, 2).surfaces[0]
        initial = session_fixtures.frame(world, 0, start.position)
        initial = replace(initial, body=replace(initial.body, movement_tick_id=0))
        profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
        session = NavigationSession('pure-sync', profiles,
            planner_worker=session_fixtures._InlinePlanner(), clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close_resources_only)
        worker = _DeliveryWorker(delivery_polls=0)
        with patch('mc2p.motion_nav.navigation_session.MotionSolverWorker',
                   return_value=worker) as factory:
            session.bind_source(session_fixtures._source())
            session.start_goal('pure-sync-goal', 1, session_fixtures._goal(goal.position), initial)
            for _ in range(50):
                proposal = session.propose(initial, session_fixtures._ground_anchor(initial),
                    2_000_000_000, input_ledger=InputApplicationLedger())
                if session.active_route is not None:
                    break
            factory.assert_called_once_with(max_pending=4)
        self.assertIsNotNone(session.active_route, session.report)
        self.assertEqual({type(action).__name__ for action in session.active_route.action_route.actions},
                         {'JumpUpSegment'})
        self.assertIs(session._motion_worker, worker)
        self.assertIsNotNone(session._coordinator)
        self.assertIs(session._coordinator.worker, worker)
        self.assertEqual(worker.jobs, [])
        self.assertIsNotNone(proposal.route_decision)

    def test_pure_longjump_session_keeps_prewarmed_worker_without_submitting(self):
        segment, anchor, world, _ = long_jump_fixture(2, walking=True)
        initial = candidate_fixtures.VerifiedMotionRouteIntegrationTests.frame(
            world._world, anchor.physics_state, anchor.observation_sequence_id)
        initial = replace(initial, body=replace(initial.body,
                          movement_tick_id=anchor.movement_tick_id))
        session = NavigationSession('pure-long-sync',
            NavigationSessionProfiles.load(Path('config/motion-navigation')),
            planner_worker=session_fixtures._InlinePlanner(), clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close_resources_only)
        worker = _DeliveryWorker(delivery_polls=0)
        with patch('mc2p.motion_nav.navigation_session.MotionSolverWorker',
                   return_value=worker) as factory:
            session.bind_source(session_fixtures._source())
            session.start_goal('pure-long-sync-goal', 1,
                               session_fixtures._goal(segment.end_surface.position), initial)
            for _ in range(50):
                session.propose(initial, anchor, 2_000_000_000,
                                input_ledger=InputApplicationLedger())
                if session.active_route is not None:
                    break
            factory.assert_called_once_with(max_pending=4)
        self.assertIsNotNone(session.active_route, session.report)
        kinds = {type(action).__name__ for action in session.active_route.action_route.actions}
        self.assertIn('LongJumpSegment', kinds)
        self.assertLessEqual(kinds, {'WalkSegment', 'LongJumpSegment'})
        self.assertIs(session._motion_worker, worker)
        self.assertIs(session._coordinator.worker, worker)
        self.assertEqual(worker.jobs, [])


if __name__ == '__main__':
    unittest.main()
