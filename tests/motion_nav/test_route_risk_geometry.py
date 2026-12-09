"""Admission callbacks see the route after real geometric connections and tails."""
from dataclasses import replace
import unittest

from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, KnownMapSnapshotBuilder, SurfacePlanningRequest,
    SurfacePlanningStatus, astar_surface_plan, build_surface_graph,
    plan_known_surface_snapshot,
)
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.route_admission import AdmissionStatus, RouteAdmitter
from mc2p.motion_nav.route_risk import RouteRiskDisposition, RouteRiskHook, RouteRiskVerdict
from mc2p.motion_nav.runtime_adapter import BodyState, NavigationFrame
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.motion_nav.world_model import ObservationStamp
from tests.motion_nav.test_b07_step_transition import frame, profile as step_profile
from tests.motion_nav.test_b07_surface_planning import flat_surface_world, ordinary_profile
from tests.motion_nav.test_b09_air_transitions import air_profile
from tests.motion_nav.test_d058_validation_plan import _candidate, _admit
from tests.motion_nav.test_d064_ground_direct_handoff import _goal, _world
from tests.motion_nav.test_ground_traversal import downhill_fixture
from tests.motion_nav.test_navigation_session import _InlinePlanner


class RouteRiskGeometryTests(unittest.TestCase):
    def callback_at_activation(self, request, route, current, *, ground=None):
        """Use the actual activation entry and reject before it installs an owner."""
        profiles = NavigationSessionProfiles(ground or ordinary_profile(),
            ActionProfiles({'step': step_profile()}))
        session = NavigationSession("geometry-risk", profiles,
            planner_worker=_InlinePlanner(hold_first=True), clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close)
        session.start(request, current)
        seen = []
        def check(value):
            seen.append(value)
            return RouteRiskVerdict(RouteRiskDisposition.RETREAT_REQUIRED)
        session.select_route_risk(check, fact_basis="current-geometry-facts")
        session._activate_planning_route(route, current, None, None, planning_result=False)
        self.assertEqual(len(seen), 1)
        self.assertIsNone(session.body_route_snapshot)
        self.assertFalse(session.report.terminal)
        self.assertEqual(seen[0].route_id, route.route_id)
        return seen[0]

    def test_current_body_connection_is_checked_before_first_graph_node(self):
        world = flat_surface_world(5)
        request, candidate = _candidate(world, (1, 1), (3, 1))
        position = (.8, 1., 1.25)
        route = _admit(world, request, candidate, position)
        self.assertGreater(route.connection_length_blocks, .5)
        value = self.callback_at_activation(request, route, frame(world, 2, position))
        points = [point for part in value.route_geometry for point in part]

        self.assertEqual(points[0], position)
        self.assertIn(candidate.path[0].position, points)
        self.assertIn(candidate.path[-1].position, points)
        self.assertLess(points.index(position), points.index(candidate.path[0].position))

    def test_forward_entry_checks_current_join_without_obsolete_backtracking(self):
        world = flat_surface_world(5)
        request, candidate = _candidate(world, (1, 1), (3, 1), request_id="forward-risk")
        old_start = candidate.path[0].position
        position = (old_start[0] + .451, old_start[1], old_start[2])
        route = _admit(world, request, candidate, position)
        self.assertIsNotNone(route.validation_plan.initial_connection)
        self.assertNotIn(candidate.path[0].node_id, route.action_route.actions[0].node_ids)
        value = self.callback_at_activation(request, route, frame(world, 2, position))
        points = [point for part in value.route_geometry for point in part]

        self.assertEqual(points[0], position)
        self.assertNotIn(old_start, points)
        self.assertNotIn(candidate.path[1].position, points)
        self.assertEqual(points[-1], candidate.path[-1].position)
        self.assertTrue(all(point[0] >= position[0] for point in points))

    def test_exact_goal_tail_is_checked_even_beyond_forty_tick_preview(self):
        world = _world(1461, 16)
        request = SurfacePlanningRequest(1, "far-exact-goal", "far-goal", 1,
            world.session.value, SurfaceNodeId(0, 0, -60, 0),
            SurfaceNodeId(0, 14, -60, 0), goal_state=_goal(14.8))
        graph = build_surface_graph(world.view(),
            KnownMapBounds(0, 0, -60, -60, 0, 14, False), ordinary_profile(),
            ActionProfiles({'step': step_profile()}))
        candidate = astar_surface_plan(graph, request)
        self.assertIs(candidate.status, SurfacePlanningStatus.COMPLETE)
        current = frame(world, 2, (.5, -60., .5), yaw=0.)
        route = _admit(world, request, candidate, current.body.position)
        endpoint = route.action_route.actions[-1].fixed_route.points[-1]
        self.assertGreater(endpoint.z, candidate.path[-1].position[2])
        value = self.callback_at_activation(request, route, current)

        self.assertEqual(value.route_geometry[-1][-1], (endpoint.x, endpoint.y, endpoint.z))
        self.assertEqual(value.preview[-1][0], 40)
        self.assertLess(max(point[2] for _, point in value.preview), endpoint.z - 1.)
        self.assertTrue(any(point[2] > candidate.path[-1].position[2]
            for part in value.route_geometry for point in part))

    def test_real_traversal_entry_and_physical_ticks_survive_cost_rescoring(self):
        state, _, physics_world, _ = downhill_fixture(1)
        world = physics_world._world
        ground = replace(
            ordinary_profile(), support_materials=frozenset({"minecraft:grass_block"}),
        )
        bounds = KnownMapBounds(0, 0, 63, 64, 0, 3, True)
        snapshot = KnownMapSnapshotBuilder(world, bounds).advance(world, 10000).snapshot
        request = SurfacePlanningRequest(1, "traversal-risk", "traversal-goal", 1,
            state.session.value, SurfaceNodeId(0, 0, 64, 0), SurfaceNodeId(0, 3, 63, 0),
            entry_physics_state=state)
        candidate = plan_known_surface_snapshot(snapshot, ground,
            ActionProfiles({"step": replace(step_profile(), cost_seconds=.8),
                            "controlled_drop": air_profile(MovementMode.CONTROLLED_DROP)}),
            request)
        self.assertIs(candidate.status, SurfacePlanningStatus.COMPLETE)
        self.assertTrue(candidate.ground_traversal_plans)
        stamp = ObservationStamp(state.session, 0, 0, "test-clock", 0)
        body = BodyState(state.session, 0, stamp, state.position,
            tuple(value * 20 for value in state.velocity_blocks_per_tick),
            state.yaw_radians, 0., "standing", state.body_box, True, False, False)
        current = NavigationFrame(state.session, body, world, "fixture")
        observed = []
        for score in (candidate.selection_score, 1_000_000.):
            selected = replace(candidate, selection_score=score)
            result = RouteAdmitter().admit_surface(selected, current,
                expected_request_id=request.request_id, goal_id=request.goal_id,
                goal_revision=request.goal_revision, changed_cells=())
            self.assertIs(result.status, AdmissionStatus.ACCEPTED)
            observed.append(self.callback_at_activation(request, result.route, current, ground=ground))
        value = observed[0]
        proof = candidate.ground_traversal_plans[0]
        tick = min(10, proof.estimated_ticks)

        self.assertIn((.5, 63., 2.5),
            [point for part in value.route_geometry for point in part])
        self.assertEqual(value.route_geometry[-1][-1], (.5, 63., 3.5))
        self.assertEqual(dict(value.preview)[tick], proof.trajectory[tick].position)
        self.assertTrue(any(point[1] < state.position[1] for _, point in value.preview))
        self.assertEqual(observed[0].preview, observed[1].preview)
        self.assertEqual(value.timing_quality, "estimated")

    def test_same_support_local_activation_checks_the_actual_short_connection(self):
        world = _world(1462, 16)
        current = frame(world, 2, (.5, -60., 1.5))
        node = SurfaceNodeId(0, 1, -60, 0)
        goal = _goal(1.8)
        request = SurfacePlanningRequest(1, "local-risk", "local-goal", 1,
            world.session.value, node, node, goal_state=goal)
        session = NavigationSession("local-geometry-risk", NavigationSessionProfiles(
            ordinary_profile(), ActionProfiles({'step': step_profile()})),
            planner_worker=_InlinePlanner(hold_first=True), clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close)
        session.start(request, current)
        seen = []
        def check(value):
            if value.hook is RouteRiskHook.ADMISSION:
                seen.append(value)
                return RouteRiskVerdict(RouteRiskDisposition.RETREAT_REQUIRED)
            return RouteRiskVerdict(RouteRiskDisposition.ALLOW)
        session.select_route_risk(check)
        session.propose(current, None, 2_000_000_000)

        self.assertEqual(len(seen), 1)
        value = seen[0]
        self.assertEqual(value.route_geometry[0][0], current.body.position)
        endpoint = value.route_geometry[-1][-1]
        self.assertGreater(endpoint[2], current.body.position[2])
        self.assertLessEqual(goal.region.min_z, endpoint[2])
        self.assertLessEqual(endpoint[2], goal.region.max_z)
        self.assertIsNone(session.body_route_snapshot)
        self.assertFalse(session.report.terminal)


if __name__ == "__main__":
    unittest.main()
