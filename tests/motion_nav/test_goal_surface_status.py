"""Goal surface queries preserve session ownership and use ingested state."""
import unittest
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.navigation_session import NavigationSession
from mc2p.motion_nav.world_model import BlockGeometry, WorldKnowledge, WorldSessionId
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from tests.motion_nav import test_navigation_session as fixtures
from tests.observation_v3_fixtures import valid_snapshot_v3


class GoalSurfaceStatusTests(unittest.TestCase):
    def setUp(self):
        self.session = NavigationSession(
            "surface-query", fixtures.NavigationSessionTests().profiles(),
            planner_worker=fixtures._InlinePlanner(), clock_ns=lambda: 1_000_000_000,
        )
        self.addCleanup(self.session.close_resources_only)

    def ingest(self, world, sequence=1):
        frame = fixtures.frame(world, sequence, (.5, 1., .5))
        with patch.object(self.session._adapter, "ingest", return_value=frame) as ingest:
            self.session.ingest(valid_snapshot_v3(sequence=sequence))
            self.assertEqual(ingest.call_count, 1)

    def test_no_ingested_frame_needs_information(self):
        self.assertEqual(self.session.goal_surface_status(fixtures._goal((.5, 1., .5))),
                         "needs_information")

    def test_available_query_is_read_only_and_does_not_ingest(self):
        world = fixtures._known_world({(0, 0, 0): BlockGeometry.full_cube("minecraft:stone")})
        self.ingest(world)
        report = self.session.report
        diagnostics = self.session.diagnostics
        with patch.object(self.session, "ingest", side_effect=AssertionError("query ingested")):
            self.assertEqual(self.session.goal_surface_status(fixtures._goal((.5, 1., .5))),
                             "available")
        self.assertEqual(self.session.report, report)
        self.assertEqual(self.session.diagnostics, diagnostics)

    def test_known_empty_goal_is_unavailable(self):
        world = fixtures._known_world({(0, 0, 0): BlockGeometry.full_cube("minecraft:stone")})
        self.ingest(world)
        self.assertEqual(self.session.goal_surface_status(fixtures._goal((2.5, 1., .5))),
                         "unavailable")

    def test_unknown_goal_needs_information(self):
        self.ingest(WorldKnowledge(WorldSessionId("unknown-surface-query")))
        self.assertEqual(self.session.goal_surface_status(fixtures._goal((.5, 1., .5))),
                         "needs_information")

    def test_query_uses_latest_ingested_frame(self):
        world = fixtures._known_world({(0, 0, 0): BlockGeometry.full_cube("minecraft:stone")})
        self.ingest(world)
        goal = fixtures._goal((2.5, 1., .5))
        self.assertEqual(self.session.goal_surface_status(goal), "unavailable")
        world = fixtures._known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
            (2, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        self.ingest(world, sequence=2)
        self.assertEqual(self.session.goal_surface_status(goal), "available")

    def test_runtime_query_delegates_without_ingesting(self):
        driver = RuntimeNavigationDriver.__new__(RuntimeNavigationDriver)
        driver.session = self.session
        goal = fixtures._goal((.5, 1., .5))
        with patch.object(self.session, "goal_surface_status", return_value="unavailable") as query:
            self.assertEqual(driver.goal_surface_status(goal), "unavailable")
        query.assert_called_once_with(goal)


class RuntimeNavigationIdleTests(unittest.TestCase):
    def setUp(self):
        from tests.motion_nav.test_known_world_follow_driver import KnownWorldFollowRuntimeTests
        self.case = KnownWorldFollowRuntimeTests()
        self.case.setUp()
        self.addCleanup(self.case.tearDown)

    def test_idle_frame_is_neutral_tracks_target_and_ingests_without_goal(self):
        from mc2p.contracts.action_v1 import MovementV1
        navigation = self.case.navigation
        before = len(self.case.backend.actions)
        result = navigation.idle_tick(BehaviorProfileV0(), self.case.clock[0] + 500_000_000)
        self.assertEqual(len(self.case.backend.actions), before + 1)
        self.assertEqual(self.case.backend.actions[-1].movement, MovementV1())
        self.assertEqual(self.case.backend.query_track, self.case.backend.track)
        self.assertEqual(self.case.session.frames[-1], result.observation.sequence_id)
        self.assertIsNone(navigation.source)
        self.assertIsNone(navigation.goal)
        self.assertEqual(self.case.session.starts, [])

    def test_idle_frame_rejects_an_active_navigation_owner(self):
        navigation = self.case.navigation
        navigation.source = object()
        with self.assertRaises(ContractViolation):
            navigation.idle_tick(BehaviorProfileV0(), self.case.clock[0] + 500_000_000)


if __name__ == "__main__":
    unittest.main()
