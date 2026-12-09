"""Start the owned solver with planning and close it before any route exists."""
from pathlib import Path
import multiprocessing
import unittest
from unittest.mock import patch

from mc2p.motion_nav.known_map_planner import SurfacePlanningRequest
from mc2p.motion_nav.motion_worker import MotionSolverWorker
from mc2p.motion_nav.navigation_session import (
    NavigationSession, NavigationSessionProfiles, NavigationSessionState,
)
from mc2p.motion_nav.world_model import BlockGeometry
from tests.motion_nav.test_b07_step_route import frame
from tests.motion_nav.test_navigation_session import (
    _InlinePlanner, _goal, _known_world, _nodes, _source,
)
from tests.sim.runner import InlineMotionWorker


class D139MotionWorkerStartTests(unittest.TestCase):
    def setUp(self):
        world = _known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
            (1, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        self.start, self.goal = _nodes(world, (0, 1))
        self.frame = frame(world, 0, self.start.position)
        self.profiles = NavigationSessionProfiles.load(
            Path(__file__).resolve().parents[2] / "config/motion-navigation",
        )

    def session(self, **kwargs):
        session = NavigationSession(
            "d139-start", self.profiles, planner_worker=_InlinePlanner(), **kwargs,
        )
        self.addCleanup(session.close_resources_only)
        return session

    def start_goal(self, session):
        session.start_goal("goal", 1, _goal(self.goal.position), self.frame)

    def assert_live_before_admission(self, session):
        self.assertIsNone(session.active_route)
        self.assertEqual(session.report.state, NavigationSessionState.PLANNING)
        self.assertIsInstance(session._motion_worker, MotionSolverWorker)
        self.assertTrue(session._motion_worker.is_alive())
        self.assertTrue(session._owns_motion_worker)
        return session._motion_worker

    def test_constructing_unused_session_does_not_start_solver(self):
        with patch("mc2p.motion_nav.navigation_session.MotionSolverWorker") as factory:
            session = self.session()
            self.assertIsNone(session._motion_worker)
            factory.assert_not_called()

    def test_binding_source_prewarms_solver_before_any_goal_and_reuses_it(self):
        session = self.session()
        with patch('mc2p.motion_nav.navigation_session.MotionSolverWorker',
                   wraps=MotionSolverWorker) as factory:
            session.bind_source(_source())
            worker = session._motion_worker
            self.assertIsInstance(worker, MotionSolverWorker)
            self.assertTrue(worker.is_alive())
            self.assertIsNone(session._request)
            self.start_goal(session)
            self.assertIs(session._motion_worker, worker)
            factory.assert_called_once()
        session.close_resources_only()
        self.assertFalse(worker.is_alive())

    def test_start_goal_starts_real_worker_and_close_stops_it_without_a_route(self):
        session = self.session()
        self.start_goal(session)
        worker = self.assert_live_before_admission(session)
        session.close()
        self.assertFalse(worker.is_alive())
        self.assertIsNotNone(worker.exit_code)
        self.assertEqual(session.report.state, NavigationSessionState.CLOSED)

    def test_resources_only_close_stops_unused_real_worker(self):
        session = self.session(owns_planner_worker=False)
        self.start_goal(session)
        worker = self.assert_live_before_admission(session)
        report = session.close_resources_only()
        self.assertTrue(report.resources_closed)
        self.assertFalse(worker.is_alive())

    def test_start_request_starts_real_worker_and_reuses_it(self):
        session = self.session()
        with patch("mc2p.motion_nav.navigation_session.MotionSolverWorker",
                   wraps=MotionSolverWorker) as factory:
            for sequence in (1, 2):
                session.start(SurfacePlanningRequest(
                    sequence, f"request-{sequence}", "goal", 1,
                    self.frame.session.value, self.start.node_id, self.goal.node_id,
                    goal_state=_goal(self.goal.position),
                ), self.frame)
                if sequence == 1:
                    worker = self.assert_live_before_admission(session)
                else:
                    self.assertIs(session._motion_worker, worker)
                self.assertIsNone(session.active_route)
            factory.assert_called_once()
        session.close()
        self.assertFalse(worker.is_alive())

    def test_injected_inline_worker_is_preserved_without_an_extra_process(self):
        worker = InlineMotionWorker()
        self.addCleanup(worker.close)
        children = {child.pid for child in multiprocessing.active_children()}
        with patch("mc2p.motion_nav.navigation_session.MotionSolverWorker") as factory:
            session = self.session(motion_worker=worker)
            self.start_goal(session)
            self.assertIs(session._motion_worker, worker)
            self.assertFalse(session._owns_motion_worker)
            self.assertIsNone(session.active_route)
            session.close()
            factory.assert_not_called()
        self.assertEqual(children, {child.pid for child in multiprocessing.active_children()})


if __name__ == "__main__":
    unittest.main()
