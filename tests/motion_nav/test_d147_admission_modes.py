"""D147 admission keeps every ground proof bound to its actual mode."""
from dataclasses import replace
from pathlib import Path
import unittest

from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, SurfacePlanningRequest, astar_surface_plan, build_surface_graph,
    _walk_transition,
)
from mc2p.motion_nav.movement_transition import MovementMode, ResourceState
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.route_admission import AdmissionStatus, RouteAdmitter, ActiveRouteTracker
from mc2p.motion_nav.route_validation import ActiveRouteValidationDisposition
from tests.motion_nav.test_b07_surface_planning import flat_surface_world
from tests.motion_nav.test_b07_step_transition import frame


class D147AdmissionModeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))

    def mixed(self):
        world = flat_surface_world(5)
        walk = self.profiles.ground_modes.require(MovementMode.WALK)
        sprint = replace(self.profiles.ground_modes.require(MovementMode.SPRINT), minimum_food_points=10)
        graph = build_surface_graph(world.view(), KnownMapBounds(0, 4, 1, 1, 0, 4, True),
                                    walk.motion, ActionProfiles({}), ground_mode_profile=walk)
        nodes = {(node.node_id.column_x, node.node_id.column_z): node for node in graph.nodes}
        request = SurfacePlanningRequest(1, 'sprint-admit', 'goal', 1, world.session.value,
            nodes[0, 1].node_id, nodes[4, 1].node_id,
            initial_resources=ResourceState((('food_points', 20.),)))
        candidate = astar_surface_plan(graph, request)
        edges = list(candidate.segments)
        for index, edge in enumerate(edges[:2]):
            edges[index] = replace(edge, transition=_walk_transition(sprint.motion,
                edge.cost_seconds, edge.dependencies, mode_profile=sprint))
        candidate = replace(candidate, segments=tuple(edges), ground_mode_profiles=(walk, sprint))
        return world, request, candidate

    def admit(self, world, request, candidate):
        return RouteAdmitter().admit_surface(candidate, frame(world, 2, candidate.path[0].position),
            expected_request_id=request.request_id, goal_id=request.goal_id,
            goal_revision=request.goal_revision, changed_cells=())

    def test_mixed_route_recipes_use_each_segments_actual_motion_profile(self):
        world, request, candidate = self.mixed()
        result = self.admit(world, request, candidate)
        self.assertIs(result.status, AdmissionStatus.ACCEPTED)
        route = result.route
        self.assertEqual([a.transition.mode for a in route.action_route.actions],
                         [MovementMode.SPRINT, MovementMode.WALK])
        plan = route.validation_plan
        self.assertEqual([len(p.legs) for p in plan.action_plans], [2, 2])
        for action_plan in plan.action_plans:
            action = route.action_route.actions[action_plan.action_index]
            expected = self.profiles.ground_modes.require(action.transition.mode).motion
            for leg in action_plan.legs:
                recipe = plan.recipe(leg.recipe_ref)
                self.assertEqual(recipe.ground_profile, expected)
                self.assertEqual(recipe.capability.profile_id, expected.profile_id)

    def test_changed_sprint_fact_revalidates_against_current_sprint_capability(self):
        world, request, candidate = self.mixed()
        route = self.admit(world, request, candidate).route
        recipe = route.validation_plan.recipes[0]
        changed = (recipe.surface_edge.start_surface.node_id.column_x, 0, 1)
        result = ActiveRouteTracker(route).validate(world.view(), (changed,),
            ground_profile=self.profiles.ground, ground_modes=self.profiles.ground_modes)
        self.assertIs(result.disposition, ActiveRouteValidationDisposition.CONTINUE)

    def test_wrong_sprint_trajectory_profile_is_rejected_before_route_creation(self):
        world, request, candidate = self.mixed()
        edge = candidate.segments[0]
        bad = replace(edge, transition=replace(edge.transition,
            trajectory_profile_id=candidate.ground_profile.profile_id))
        candidate = replace(candidate, segments=(bad, *candidate.segments[1:]))
        result = self.admit(world, request, candidate)
        self.assertIs(result.status, AdmissionStatus.REJECTED)


    def test_changed_current_sprint_dynamics_cannot_reuse_admitted_recipe(self):
        world, request, candidate = self.mixed()
        route = self.admit(world, request, candidate).route
        recipe = route.validation_plan.recipes[0]
        changed = (recipe.surface_edge.start_surface.node_id.column_x, 0, 1)
        modes = dict(self.profiles.ground_modes.modes)
        sprint = modes[MovementMode.SPRINT]
        modes[MovementMode.SPRINT] = replace(sprint, motion=replace(sprint.motion,
            acceleration_blocks_per_second2=sprint.motion.acceleration_blocks_per_second2 + 1.))
        result = ActiveRouteTracker(route).validate(world.view(), (changed,),
            ground_profile=self.profiles.ground, ground_modes=replace(self.profiles.ground_modes, modes=modes))
        self.assertIs(result.disposition, ActiveRouteValidationDisposition.STOP)

    def test_sprint_sweep_is_rechecked_before_admitting_stale_path_geometry(self):
        from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp
        world, request, candidate = self.mixed()
        world.observe_blocks(ObservationStamp(world.session, 3, 3, 'test-clock', 150_000_000),
                             {(1, 1, 1): BlockGeometry.full_cube('minecraft:stone')})
        candidate = replace(candidate, geometry_revision=world.view().geometry_revision)
        result = self.admit(world, request, candidate)
        self.assertIs(result.status, AdmissionStatus.REJECTED)

if __name__ == '__main__':
    unittest.main()
