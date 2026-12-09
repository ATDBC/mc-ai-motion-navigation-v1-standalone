"""T151b: admit an in-flight ground route without returning to its old centre."""
from dataclasses import replace
from pathlib import Path
import unittest

from mc2p.motion_nav.action_route_executor import ActionRouteExecutor, ActionRouteState
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.flat_sprint import annotate_sprint_candidate
from mc2p.motion_nav.ground_modes import NavigationUrgency
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, SurfacePlanningRequest, astar_surface_plan, build_surface_graph,
)
from mc2p.motion_nav.movement_transition import MovementMode, ResourceState
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.route_admission import AdmissionStatus, RouteAdmitter
from tests.motion_nav.test_b07_step_transition import frame
from tests.motion_nav.test_b07_surface_planning import flat_surface_world


class SprintForwardEntryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
        cls.world = flat_surface_world(14)
        walk = cls.profiles.ground_modes.require(MovementMode.WALK)
        graph = build_surface_graph(cls.world.view(), KnownMapBounds(1, 12, 1, 1, 1, 2, True),
                                    walk.motion, ActionProfiles({}), ground_mode_profile=walk)
        nodes = {(node.node_id.column_x, node.node_id.column_z): node for node in graph.nodes}
        cls.request = SurfacePlanningRequest(1, 't151b-forward-entry', 'goal', 1,
            cls.world.session.value, nodes[1, 1].node_id, nodes[12, 1].node_id,
            initial_resources=ResourceState((('food_points', 20.),)),
            urgency=NavigationUrgency.DEFAULT)
        cls.candidate = astar_surface_plan(graph, cls.request)

    def observation(self, position=(1.9, 1., 1.5), *, sprint=True):
        observed = frame(self.world, 2, position, velocity=(3.064335, -1.568000030517578, 0.))
        return replace(observed, body=replace(observed.body, is_sprinting=sprint, food_points=20))

    def annotate(self, observed):
        return annotate_sprint_candidate(self.candidate, self.request, observed,
                                         self.profiles.ground_modes)

    def admit(self, candidate, observed):
        result = RouteAdmitter().admit_surface(candidate, observed,
            expected_request_id=self.request.request_id, goal_id=self.request.goal_id,
            goal_revision=self.request.goal_revision, changed_cells=())
        self.assertIs(result.status, AdmissionStatus.ACCEPTED, result)
        return result.route

    def test_sprinting_body_enters_sprint_without_a_point_behind_it(self):
        observed = self.observation()
        candidate = self.annotate(observed)
        self.assertIs(candidate.segments[0].transition.mode, MovementMode.SPRINT)
        route = self.admit(candidate, observed)
        first = route.action_route.actions[0]
        self.assertIs(first.transition.mode, MovementMode.SPRINT)
        points = first.fixed_route.points
        self.assertEqual((points[0].x, points[0].y, points[0].z), observed.body.position)
        self.assertEqual((points[1].x, points[1].y, points[1].z), candidate.path[1].position)
        self.assertTrue(all(point.x >= observed.body.position[0] for point in points))
        self.assertNotIn(candidate.path[0].node_id, first.node_ids)
        self.assertEqual([edge.transition.mode for edge in candidate.segments[-2:]],
                         [MovementMode.WALK, MovementMode.WALK])

        executor = ActionRouteExecutor(self.profiles.ground, self.profiles.action_profiles,
                                       ground_modes=self.profiles.ground_modes)
        executor.start(route.action_route, observed)
        decision = executor.decide(observed)
        self.assertIs(decision.state, ActionRouteState.RUNNING, decision)
        self.assertGreater(decision.movement.forward, 0., decision)
        self.assertTrue(decision.movement.sprint, decision)

    def test_walking_body_keeps_walk_connector_and_existing_forward_entry(self):
        observed = self.observation(sprint=False)
        candidate = self.annotate(observed)
        self.assertIs(candidate.segments[0].transition.mode, MovementMode.WALK)
        self.assertIs(candidate.segments[1].transition.mode, MovementMode.SPRINT)
        route = self.admit(candidate, observed)
        first = route.action_route.actions[0]
        # Existing admission skips the first Walk edge, then merges the proved
        # connector with the following Sprint edges.
        self.assertIs(first.transition.mode, MovementMode.SPRINT)
        points = first.fixed_route.points
        self.assertEqual((points[0].x, points[0].y, points[0].z), observed.body.position)
        self.assertEqual((points[1].x, points[1].y, points[1].z), candidate.path[1].position)
        self.assertNotIn(candidate.path[0].node_id, first.node_ids)

    def test_ground_mode_mismatch_keeps_original_start(self):
        sprint = self.annotate(self.observation(self.candidate.path[0].position))
        for body_sprint, candidate in ((True, self.candidate), (False, sprint)):
            with self.subTest(body_sprint=body_sprint):
                observed = self.observation(sprint=body_sprint)
                route = self.admit(candidate, observed)
                first = route.action_route.actions[0]
                self.assertIs(first.transition.mode, candidate.segments[0].transition.mode)
                self.assertEqual((first.fixed_route.points[1].x, first.fixed_route.points[1].y,
                                  first.fixed_route.points[1].z), self.candidate.path[0].position)
                self.assertIn(self.candidate.path[0].node_id, first.node_ids)

    def test_sprint_entry_keeps_projection_boundaries_and_different_direction(self):
        sprint_candidate = self.annotate(self.observation(self.candidate.path[0].position))
        self.assertIs(sprint_candidate.segments[0].transition.mode, MovementMode.SPRINT)
        # The initial point and points before it cannot project into the prefix.
        # A body moving along z from the anchor also has zero projection on its x edge.
        for position, velocity in (
            ((1.5, 1., 1.5), (3., -1.568, 0.)),
            ((1.4, 1., 1.5), (3., -1.568, 0.)),
            ((1.5, 1., 1.7), (0., -1.568, 3.)),
        ):
            with self.subTest(position=position):
                observed = self.observation(position)
                observed = replace(observed, body=replace(observed.body,
                    velocity_blocks_per_second=velocity))
                self.assertIsNone(RouteAdmitter._forward_ground_entry(sprint_candidate, observed))
        # An internal node belongs to the outgoing edge; its interior also
        # remains eligible after the body has passed the original first edge.
        for position in ((2.5, 1., 1.5), (2.6, 1., 1.5)):
            with self.subTest(position=position):
                entry = RouteAdmitter._forward_ground_entry(
                    sprint_candidate, self.observation(position))
                self.assertIsNotNone(entry)
                self.assertEqual(entry.path_index, 2)
                self.assertEqual(entry.proof.args.position,
                                 sprint_candidate.path[2].position)

    def test_traversal_proof_still_withholds_forward_entry(self):
        observed = self.observation()
        candidate = self.annotate(self.observation(self.candidate.path[0].position))
        first = replace(candidate.segments[0], requires_ground_traversal_proof=True)
        candidate = replace(candidate, segments=(first, *candidate.segments[1:]))
        self.assertIsNone(RouteAdmitter._forward_ground_entry(candidate, observed))


if __name__ == '__main__':
    unittest.main()
