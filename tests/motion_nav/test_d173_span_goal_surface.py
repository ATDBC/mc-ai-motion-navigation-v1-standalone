"""D173 T373: cross-height exploration goals resolve search targets onto real ground."""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.exploration_search import SearchResult
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, ObservationStamp
from mc2p.skills.exploration_decisions import ExplorationDecisions
from tests.motion_nav.test_navigation_session import _gap_session


class _RecordingSearchWorker:
    """Minimal in-process worker stub that records submitted tasks."""

    def __init__(self) -> None:
        self.submitted = []
        self._pending = None
        self.ready = True

    def bind(self, world, task) -> None:
        self.submitted.append(task)
        self._pending = task

    def observe_world(self, world, changed_cells=None):
        return ()

    def submit(self, task, world, changed_cells=None) -> bool:
        self.submitted.append(task)
        self._pending = task
        return True

    def poll(self):
        task = self._pending
        if task is None:
            return None
        self._pending = None
        return SearchResult(task.identity, task.sequence, task.version, "no_known_route")

    def release(self) -> None:
        pass

    def close(self) -> None:
        pass


def _goal_region(min_x: float, min_y: float, min_z: float,
                 max_x: float, max_y: float, max_z: float) -> GoalState:
    return GoalState(
        Aabb(min_x, min_y, min_z, max_x, max_y, max_z),
        GoalSupport.SOLID,
        frozenset({MovementMode.WALK, MovementMode.SPRINT}),
        frozenset({"standing"}),
        0.5,
    )


class SpanGoalSurfaceTests(unittest.TestCase):
    def setUp(self) -> None:
        self.profiles = NavigationSessionProfiles.load(Path("config/motion-navigation"))

    def test_session_goal_surface_matches_surface_query_and_shares_frame_cache(self):
        session, frame, _ = _gap_session()
        self.addCleanup(session.close)

        with self.assertRaises(ContractViolation):
            session.goal_surface("not-a-goal")  # type: ignore[arg-type]

        fresh = NavigationSession("fresh-goal-surface", self.profiles)
        self.addCleanup(fresh.close)
        span_goal = _goal_region(0.06, 63.9, 1.70, 1.06, 64.266, 2.70)
        self.assertIsNone(fresh.goal_surface(span_goal))

        # Re-observe on a new frame instance so the per-frame cache starts cold.
        next_frame = replace(frame)
        session.observe(next_frame, ())
        with patch.object(session, "_surface_for_goal", wraps=session._surface_for_goal) as surface_query:
            status = session.goal_surface_status(span_goal)
            pos = session.goal_surface(span_goal)
            self.assertEqual(status, "available")
            self.assertIsNotNone(pos)
            self.assertAlmostEqual(pos[1], 64.0, places=9)
            self.assertEqual(surface_query.call_count, 1)

        # Column (0, 1) is known air; no standable surface overlaps z in [1.1, 1.9].
        air_goal = _goal_region(0.1, 63.9, 1.1, 0.9, 64.4, 1.9)
        self.assertEqual(session.goal_surface_status(air_goal), "unavailable")
        self.assertIsNone(session.goal_surface(air_goal))

        unknown_goal = _goal_region(10.0, 63.9, 10.0, 11.0, 64.4, 11.0)
        self.assertEqual(session.goal_surface_status(unknown_goal), "needs_information")
        self.assertIsNone(session.goal_surface(unknown_goal))

    def test_cross_height_region_resolves_center_column_ground_height(self):
        session, frame, _ = _gap_session()
        self.addCleanup(session.close)
        # Center is (0.56, 64.083, 2.20) -> column (0, 2) has standable ground at y=64.0.
        span_goal = _goal_region(0.06, 63.9, 1.70, 1.06, 64.266, 2.70)
        worker = _RecordingSearchWorker()
        decisions = ExplorationDecisions(goal=span_goal, profiles=self.profiles, search_worker=worker)
        self.addCleanup(decisions.close)

        decisions.decide(frame, 1, session=session)
        task = worker.submitted[-1]
        self.assertEqual(task.goal_position, (0.56, 64.0, 2.20))
        self.assertEqual(task.request_template.goal, SurfaceNodeId(0, 2, 64, 0))

    def test_cross_height_region_resolves_non_integer_slab_height(self):
        session, frame, _ = _gap_session()
        self.addCleanup(session.close)
        knowledge = frame.world._owner
        stamp = ObservationStamp(frame.session, 2, 2, "test", 2)
        slab = BlockGeometry("minecraft:stone_slab", "boxes", (Aabb(0.0, 0.0, 0.0, 1.0, 0.5, 1.0),))
        knowledge.observe_blocks(stamp, {(1, 63, 2): slab})
        frame2 = replace(frame, world=knowledge.view())
        session.observe(frame2, ((1, 63, 2),))

        # Center is (1.56, 63.683, 2.40) -> column (1, 2) has slab surface at y=63.5.
        slab_goal = _goal_region(1.06, 63.4, 1.90, 2.06, 63.966, 2.90)
        worker = _RecordingSearchWorker()
        decisions = ExplorationDecisions(goal=slab_goal, profiles=self.profiles, search_worker=worker)
        self.addCleanup(decisions.close)

        decisions.decide(frame2, 2, session=session)
        task = worker.submitted[-1]
        self.assertEqual(task.goal_position, (1.56, 63.5, 2.40))
        self.assertEqual(task.request_template.goal, SurfaceNodeId(1, 2, 63, 0))

    def test_cross_height_region_falls_back_to_surface_xz_when_center_column_has_no_ground(self):
        session, frame, _ = _gap_session()
        self.addCleanup(session.close)
        # Region spans z in [1.1, 2.6] -> center is (0.5, 64.15, 1.85) in pit column (0, 1),
        # while column (0, 2) inside the region has standable ground at y=64.0.
        pit_center_goal = _goal_region(0.0, 63.9, 1.1, 1.0, 64.4, 2.6)
        surface = session.goal_surface(pit_center_goal)
        self.assertIsNotNone(surface)
        self.assertEqual(int(surface[2]), 2)
        self.assertAlmostEqual(surface[1], 64.0, places=9)

        worker = _RecordingSearchWorker()
        decisions = ExplorationDecisions(goal=pit_center_goal, profiles=self.profiles, search_worker=worker)
        self.addCleanup(decisions.close)

        decisions.decide(frame, 1, session=session)
        task = worker.submitted[-1]
        self.assertEqual(task.goal_position, surface)
        self.assertEqual(task.request_template.goal, SurfaceNodeId(0, 2, 64, 0))

    def test_flat_region_keeps_center_without_querying_session_surface(self):
        session, frame, _ = _gap_session()
        self.addCleanup(session.close)
        # Flat region (y span = 0.2 <= 0.2 + 1e-9), shifted slightly off y=64.0 to prove it is unchanged.
        flat_goal = _goal_region(0.06, 63.95, 1.70, 1.06, 64.15, 2.70)
        worker = _RecordingSearchWorker()
        decisions = ExplorationDecisions(goal=flat_goal, profiles=self.profiles, search_worker=worker)
        self.addCleanup(decisions.close)

        with patch.object(session, "goal_surface", wraps=session.goal_surface) as spy:
            decisions.decide(frame, 1, session=session)
            spy.assert_not_called()
        task = worker.submitted[-1]
        self.assertEqual(task.goal_position, ExplorationDecisions._center(flat_goal))

    def test_unresolved_cross_height_region_falls_back_to_center_and_reresolves_next_frame(self):
        session, frame, _ = _gap_session()
        self.addCleanup(session.close)
        # Column (0, 3) is initially air -> unavailable -> falls back to center.
        span_goal = _goal_region(0.1, 63.9, 3.1, 0.9, 64.35, 3.9)
        center = ExplorationDecisions._center(span_goal)
        self.assertIsNone(session.goal_surface(span_goal))

        worker = _RecordingSearchWorker()
        decisions = ExplorationDecisions(goal=span_goal, profiles=self.profiles, search_worker=worker)
        self.addCleanup(decisions.close)

        decisions.decide(frame, 1, session=session)
        self.assertEqual(worker.submitted[-1].goal_position, center)

        # On a later frame, ground appears at (0, 63, 3); _task must re-resolve without caching.
        knowledge = frame.world._owner
        stamp = ObservationStamp(frame.session, 2, 2, "test", 2)
        knowledge.observe_blocks(stamp, {(0, 63, 3): BlockGeometry.full_cube("minecraft:stone")})
        frame2 = replace(frame, world=knowledge.view())
        session.observe(frame2, ((0, 63, 3),))

        decisions.decide(frame2, 2, session=session)
        self.assertEqual(worker.submitted[-1].goal_position, (center[0], 64.0, center[2]))

    def test_replace_destination_resolves_fresh_for_new_goal(self):
        session, frame, _ = _gap_session()
        self.addCleanup(session.close)
        first = _goal_region(0.1, 63.9, 3.1, 0.9, 64.35, 3.9)  # air -> center
        second = _goal_region(0.06, 63.9, 1.70, 1.06, 64.266, 2.70)  # solid at y=64.0
        worker = _RecordingSearchWorker()
        decisions = ExplorationDecisions(goal=first, profiles=self.profiles, search_worker=worker)
        self.addCleanup(decisions.close)

        decisions.decide(frame, 1, session=session)
        self.assertEqual(worker.submitted[-1].goal_position, ExplorationDecisions._center(first))

        decisions.replace_destination(second)
        decisions.decide(frame, 2, session=session)
        self.assertEqual(worker.submitted[-1].goal_position, (0.56, 64.0, 2.20))

        # Switching back to a flat goal leaves center untouched.
        third = _goal_region(0.06, 63.95, 1.70, 1.06, 64.15, 2.70)
        decisions.replace_destination(third, session=session)
        decisions.decide(frame, 3, session=session)
        self.assertEqual(worker.submitted[-1].goal_position, ExplorationDecisions._center(third))


if __name__ == "__main__":
    unittest.main()
