"""A proved completion region remains usable beside unknown candidates."""
from dataclasses import FrozenInstanceError
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.navigation_session import (
    NavigationSession, NavigationSessionProfiles, NavigationSessionState,
)
from mc2p.motion_nav.support_surfaces import StandablePointResult, StandableRegionResult
import mc2p.motion_nav.support_surfaces as surfaces
from tests.follow_v3_fixtures import observed_block
from tests.motion_nav.test_d063_goal_surface_information import (
    _COMPLETE_GOAL_MISSING, _goal, _snapshot,
)
from tests.motion_nav.test_navigation_session import _InlinePlanner


class GoalSurfacePartialInformationTests(unittest.TestCase):
    def session(self, blocks=()):
        planner = _InlinePlanner()
        session = NavigationSession(
            "partial-goal-surface",
            NavigationSessionProfiles.load(Path("config/motion-navigation")),
            planner_worker=planner, clock_ns=lambda: 100_000_000,
        )
        self.addCleanup(session.close)
        return session, session.ingest(_snapshot(additional_blocks=blocks)), planner

    @staticmethod
    def partial_air():
        # The central candidate remains unknown; its eastern neighbour has
        # known clearance and a positive completion region in the same goal.
        return tuple(observed_block((x, y, z), "minecraft:air", kind="empty")
                     for x in range(-3, 4) for y in (-60, -59)
                     for z in range(-2, 11)
                     if (x, z) not in ((0, 0), (0, 6)))

    def test_known_feasible_face_starts_planning_despite_other_missing_cells(self):
        session, frame, planner = self.session(self.partial_air())
        with patch("mc2p.motion_nav.navigation_session.standable_region_in_goal",
                   wraps=surfaces.standable_region_in_goal) as query:
            session.start_goal("goal", 1, _goal(), frame)
        self.assertIs(session.report.state, NavigationSessionState.PLANNING)
        self.assertTrue(session.diagnostics.planning_work_owned)
        diagnostics = session.diagnostics
        self.assertIsNotNone(diagnostics.goal_surface_selected)
        self.assertGreater(diagnostics.goal_surface_missing_count, 0)
        self.assertEqual(diagnostics.goal_surface_selection_tick, frame.body.movement_tick_id)
        self.assertEqual(diagnostics.goal_surface_selection_region, _goal().region)
        self.assertTrue(any(call.args[1].node_id == diagnostics.goal_surface_selected
                            for call in query.call_args_list))
        with self.assertRaises(FrozenInstanceError):
            diagnostics.goal_surface_missing_count = 0

    def test_region_only_face_is_checked_and_selected_despite_missing_cells(self):
        session, frame, _ = self.session(self.partial_air())
        with patch("mc2p.motion_nav.navigation_session.standable_point_in_region",
                   return_value=StandablePointResult(QueryStatus.BLOCKED)), patch(
                       "mc2p.motion_nav.navigation_session.standable_region_in_goal",
                       wraps=surfaces.standable_region_in_goal) as query:
            selected, missing = session._surface_for_goal(frame, _goal())
        self.assertIsNotNone(selected)
        self.assertEqual(missing, ())
        selected_calls = [call for call in query.call_args_list
                          if call.args[1].node_id == selected]
        self.assertEqual(len(selected_calls), 1)
        checked = selected_calls[0]
        self.assertIs(surfaces.standable_region_in_goal(
            *checked.args, **checked.kwargs).status, QueryStatus.FEASIBLE)

    def test_all_unknown_candidates_keep_the_complete_information_request(self):
        session, frame, planner = self.session()
        session.start_goal("goal", 1, _goal(), frame)
        self.assertIs(session.report.state, NavigationSessionState.NEEDS_INFORMATION)
        self.assertEqual(session.report.reason, "goal_surface_requires_information")
        self.assertEqual(session.report.missing_cells, _COMPLETE_GOAL_MISSING)
        self.assertEqual(planner.jobs, [])

    def test_known_blocked_candidates_keep_goal_surface_unavailable(self):
        blocks = tuple(observed_block((x, y, z))
                       for x in range(-4, 5) for y in (-60, -59)
                       for z in range(2, 11))
        session, frame, planner = self.session(blocks)
        session.start_goal("goal", 1, _goal(), frame)
        self.assertIs(session.report.state, NavigationSessionState.FAILED)
        self.assertEqual(session.report.reason, "goal_surface_unavailable")
        self.assertEqual(session.report.missing_cells, ())
        self.assertEqual(planner.jobs, [])

    def test_no_feasible_region_preserves_the_original_missing_list(self):
        session, frame, _ = self.session(self.partial_air())
        previous_missing = ((0, -60, 6), (0, -59, 6))
        point_missing = (100, -60, 100)
        with patch("mc2p.motion_nav.navigation_session.standable_point_in_region",
                   return_value=StandablePointResult(
                       QueryStatus.NEEDS_INFORMATION, missing_cells=(point_missing,))), patch(
                       "mc2p.motion_nav.navigation_session.standable_region_in_goal",
                       return_value=StandableRegionResult(QueryStatus.BLOCKED)):
            selected, missing = session._surface_for_goal(frame, _goal())
        self.assertIsNone(selected)
        self.assertEqual(missing, previous_missing)
        self.assertNotIn(point_missing, missing)


if __name__ == "__main__":
    unittest.main()
