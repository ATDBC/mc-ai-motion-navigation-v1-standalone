"""D148: a delayed ground route starts at the current body's proved entry."""
from dataclasses import replace
import unittest

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor, ActionRouteState
from mc2p.motion_nav.movement_transition import (
    GoalState, GoalSupport, MovementMode, ResourceChange, ResourceState,
)
from mc2p.motion_nav.motion_risk import MOVEMENT_DAMAGE_BUDGET_RESOURCE
from mc2p.motion_nav.route_admission import AdmissionReason, AdmissionStatus, RouteAdmitter
from mc2p.motion_nav.route_risk import complete_route_geometry
from mc2p.motion_nav.support_surfaces import HorizontalRegion, SurfaceNodeId
from mc2p.motion_nav.step_transition import StepEdge
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, ObservationStamp
from tests.motion_nav.test_b07_step_transition import frame
from tests.motion_nav.test_b07_surface_planning import flat_surface_world
from tests.motion_nav import test_t151b_sprint_forward_entry as fixture


class CurrentBodyEntryTests(unittest.TestCase):
    setUpClass = classmethod(fixture.SprintForwardEntryTests.setUpClass.__func__)
    observation = fixture.SprintForwardEntryTests.observation
    annotate = fixture.SprintForwardEntryTests.annotate
    admit = fixture.SprintForwardEntryTests.admit

    def test_entry_beyond_first_two_edges_uses_proved_connector_and_suffix(self):
        observed = self.observation((4.2, 1., 1.5))
        candidate = self.annotate(observed)
        route = self.admit(candidate, observed)
        first = route.action_route.actions[0]
        self.assertEqual(first.node_ids[0], candidate.path[3].node_id)
        self.assertEqual((first.fixed_route.points[1].x,
                          first.fixed_route.points[1].y,
                          first.fixed_route.points[1].z), candidate.path[3].position)
        self.assertEqual(route.corridor.node_ids[0], candidate.path[3].node_id)
        self.assertAlmostEqual(route.connection_length_blocks, .3)
        self.assertAlmostEqual(route.fixed_route_length_blocks, 12.5 - 4.2)
        self.assertIs(first.transition.mode, MovementMode.SPRINT)
        self.assertEqual(route.work_identity, candidate.work_identity)
        _, geometry = complete_route_geometry(route, observed.body.position)
        self.assertEqual(geometry[0][0], observed.body.position)
        self.assertEqual(geometry[0][1], candidate.path[3].position)
        self.assertTrue(all(point[0] >= observed.body.position[0]
                            for part in geometry for point in part))
        initial = route.validation_plan.initial_connection
        owner = route.validation_plan.owner(initial.owner_ref)
        recipe = route.validation_plan.recipe(owner.recipe_ref)
        self.assertEqual(recipe.standable_connection.connection_from, observed.body.position)
        self.assertEqual(recipe.standable_connection.position, candidate.path[3].position)

    def test_projection_at_internal_node_belongs_to_outgoing_edge(self):
        observed = self.observation((4.5, 1., 1.5))
        candidate = self.annotate(observed)
        route = self.admit(candidate, observed)
        first = route.action_route.actions[0]
        self.assertEqual(first.node_ids[0], candidate.path[4].node_id)
        self.assertAlmostEqual(route.connection_length_blocks, 1.)

    def test_only_connector_retains_sprint_transition_profile_and_input(self):
        observed = self.observation((2.4, 1., 1.5))
        sprint = self.annotate(self.observation(self.candidate.path[0].position))
        edge = replace(sprint.segments[0], end=sprint.path[10].node_id)
        candidate = replace(sprint, path=(sprint.path[0], sprint.path[10]), segments=(edge,),
                            planning_goal=sprint.path[10].node_id, goal_state=None)
        route = self.admit(candidate, observed)
        self.assertEqual(len(route.action_route.actions), 1)
        action = route.action_route.actions[0]
        self.assertEqual(len(action.fixed_route.points), 2)
        self.assertIs(action.transition.mode, MovementMode.SPRINT)
        self.assertEqual(action.transition.trajectory_profile_id,
                         edge.transition.trajectory_profile_id)
        initial = route.validation_plan.initial_connection
        owner = route.validation_plan.owner(initial.owner_ref)
        recipe = route.validation_plan.recipe(owner.recipe_ref)
        self.assertEqual(recipe.ground_profile.profile_id,
                         edge.transition.trajectory_profile_id)
        executor = ActionRouteExecutor(self.profiles.ground, self.profiles.action_profiles,
                                       ground_modes=self.profiles.ground_modes)
        executor.start(route.action_route, observed)
        decision = executor.decide(observed)
        self.assertIs(decision.state, ActionRouteState.RUNNING, decision)
        self.assertTrue(decision.movement.sprint, decision)

    def test_connector_material_must_be_supported_by_inherited_profile(self):
        world = flat_surface_world(14)
        world.observe_blocks(ObservationStamp(world.session, 3, 3, 'test-clock', 150_000_000),
                             {(4, 0, 3): BlockGeometry.full_cube('minecraft:soul_sand')})
        observed = self.observation((4.2, 1., 4.5))
        observed = replace(observed, world=world.view())
        candidate = replace(self.annotate(observed), geometry_revision=observed.world.geometry_revision)
        result = RouteAdmitter().admit_surface(candidate, observed,
            expected_request_id=self.request.request_id, goal_id=self.request.goal_id,
            goal_revision=self.request.goal_revision, changed_cells=())
        self.assertIs(result.status, AdmissionStatus.REJECTED, result)
        self.assertIs(result.reason, AdmissionReason.ROUTE_CAPABILITIES_CHANGED)

    def test_removed_prefix_does_not_consume_resources_or_damage_budget(self):
        observed = self.observation((4.2, 1., 1.5), sprint=False)
        candidate = self.candidate
        edges = list(candidate.segments)
        changes = ((-100., -100.), (-100., -100.))
        for index, (food, damage) in enumerate(changes):
            transition = replace(edges[index].transition,
                resource_change=ResourceChange(tuple(sorted((
                    ('food_points', food), (MOVEMENT_DAMAGE_BUDGET_RESOURCE, damage))))))
            edges[index] = replace(edges[index], transition=transition)
        candidate = replace(candidate, segments=tuple(edges),
            initial_resources=ResourceState(tuple(sorted((
                ('food_points', 20.), (MOVEMENT_DAMAGE_BUDGET_RESOURCE, 5.))))))
        route = self.admit(candidate, observed)
        self.assertEqual(route.action_route.final_resources.as_dict(),
                         {'food_points': 20., MOVEMENT_DAMAGE_BUDGET_RESOURCE: 5.})
        # The connector goes to the farthest known Walk node. Its inherited
        # transition still enforces the entry resource requirements.
        for index in (len(candidate.segments) - 1,):
            with self.subTest(index=index):
                changed = list(candidate.segments)
                changed[index] = replace(changed[index],
                    transition=replace(changed[index].transition,
                        minimum_entry_resources=ResourceState(((
                            MOVEMENT_DAMAGE_BUDGET_RESOURCE, 6.),))))
                result = RouteAdmitter().admit_surface(
                    replace(candidate, segments=tuple(changed)), observed,
                    expected_request_id=self.request.request_id, goal_id=self.request.goal_id,
                    goal_revision=self.request.goal_revision, changed_cells=())
                self.assertIs(result.status, AdmissionStatus.REJECTED, result)
                self.assertIs(result.reason, AdmissionReason.ROUTE_ENTRY_RESOURCES_UNAVAILABLE)

    def test_connector_still_requires_its_entry_resources(self):
        observed = self.observation((4.2, 1., 1.5))
        observed = replace(observed, body=replace(observed.body, food_points=5))
        candidate = self.annotate(self.observation(self.candidate.path[0].position))
        result = RouteAdmitter().admit_surface(candidate, observed,
            expected_request_id=self.request.request_id, goal_id=self.request.goal_id,
            goal_revision=self.request.goal_revision, changed_cells=())
        self.assertIs(result.status, AdmissionStatus.REJECTED, result)
        self.assertIs(result.reason, AdmissionReason.ROUTE_ENTRY_RESOURCES_UNAVAILABLE)

    def test_only_connector_retains_resource_cost_and_risk_tags(self):
        observed = self.observation((4.2, 1., 1.5), sprint=False)
        node = self.candidate.path[10]
        transition = replace(self.candidate.segments[0].transition,
            resource_change=ResourceChange(((MOVEMENT_DAMAGE_BUDGET_RESOURCE, -.5),)),
            risk_tags=frozenset({'test-connector-risk'}))
        edge = replace(self.candidate.segments[0], end=node.node_id, transition=transition)
        candidate = replace(self.candidate, path=(self.candidate.path[0], node),
            segments=(edge,), planning_goal=node.node_id,
            initial_resources=ResourceState(((MOVEMENT_DAMAGE_BUDGET_RESOURCE, 5.),)))
        route = self.admit(candidate, observed)
        self.assertEqual(route.action_route.final_resources.as_dict(),
                         {MOVEMENT_DAMAGE_BUDGET_RESOURCE: 4.5})
        self.assertEqual(route.action_route.actions[0].transition.risk_tags,
                         frozenset({'test-connector-risk'}))

    def test_projection_is_not_lateral_distance_permission(self):
        observed = self.observation((4.2, 1., 2.5))
        candidate = self.annotate(observed)
        # The selector may consider a distant projection; only a real support
        # connection is allowed to authorize the resulting diagonal connector.
        entry = RouteAdmitter._forward_ground_entry(candidate, observed)
        self.assertIsNotNone(entry)
        self.assertGreater(entry.length_blocks, 1.)

    def test_collision_still_rejects_a_valid_projection(self):
        world = flat_surface_world(14)
        world.observe_blocks(ObservationStamp(world.session, 3, 3, 'test-clock', 150_000_000),
                             {(4, 1, 3): BlockGeometry.full_cube('minecraft:stone')})
        observed = frame(world, 4, (4.2, 1., 4.5))
        self.assertIsNone(RouteAdmitter._forward_ground_entry(self.candidate, observed))

    def test_unknown_connector_space_rejects_a_valid_projection(self):
        world = flat_surface_world(14)
        world.invalidate(ObservationStamp(world.session, 3, 3, 'test-clock', 150_000_000),
                         ((4, 1, 3),))
        observed = frame(world, 4, (4.2, 1., 4.5))
        self.assertIsNone(RouteAdmitter._forward_ground_entry(self.candidate, observed))

    def test_nearest_projection_selects_the_bent_prefix_edge(self):
        first, second, third, last = self.candidate.path[:4]
        def moved(node, x, z):
            return replace(node, surface=replace(node.surface,
                node_id=SurfaceNodeId(x, z, 1, 0), position=(x + .5, 1., z + .5),
                region=HorizontalRegion(x, z, x + 1., z + 1.)))
        second = moved(second, 4, 1)
        third = moved(third, 4, 4)
        last = moved(last, 7, 4)
        edges = tuple(replace(edge, start=start.node_id, end=end.node_id)
                      for edge, start, end in zip(self.candidate.segments,
                          (first, second, third), (second, third, last)))
        candidate = replace(self.candidate, path=(first, second, third, last), segments=edges)
        entry = RouteAdmitter._forward_ground_entry(
            candidate, self.observation((3.9, 1., 3.2), sprint=False))
        self.assertIsNotNone(entry)
        self.assertEqual(entry.path_index, 3)
        self.assertEqual(entry.proof.args.position, last.position)

    def test_prefix_stops_at_height_change_instead_of_skipping_it(self):
        observed = self.observation((4.2, 1., 1.5), sprint=False)
        path = list(self.candidate.path)
        path[2] = replace(path[2], surface=replace(path[2].surface,
            position=(path[2].position[0], 2., 1.5)))
        self.assertIsNone(RouteAdmitter._forward_ground_entry(
            replace(self.candidate, path=tuple(path)), observed))

    def test_prefix_reaches_step_entry_but_never_projects_past_it(self):
        edges = list(self.candidate.segments)
        edge = edges[2]
        edges[2] = StepEdge(edge.start, edge.end, 'test-step-profile', 'up',
                            edge.cost_seconds, edge.dependencies, edge.transition)
        candidate = replace(self.candidate, segments=tuple(edges))
        entry = RouteAdmitter._forward_ground_entry(candidate,
            self.observation((3.2, 1., 1.5), sprint=False))
        self.assertIsNotNone(entry)
        self.assertEqual(entry.path_index, 2)
        self.assertEqual(entry.proof.args.position, candidate.path[2].position)
        self.assertIsNone(RouteAdmitter._forward_ground_entry(candidate,
            self.observation((4.2, 1., 1.5), sprint=False)))

    def test_airborne_body_and_mismatched_mode_cannot_project(self):
        candidate = self.annotate(self.observation(self.candidate.path[0].position))
        observed = self.observation((4.2, 1., 1.5))
        for body in (replace(observed.body, is_on_ground=False),
                     replace(observed.body, is_sprinting=False)):
            with self.subTest(body=body):
                self.assertIsNone(RouteAdmitter._forward_ground_entry(
                    candidate, replace(observed, body=body)))

    def test_prefix_stops_at_traversal_edge_instead_of_skipping_it(self):
        observed = self.observation((4.2, 1., 1.5))
        candidate = self.annotate(observed)
        edges = list(candidate.segments)
        edges[1] = replace(edges[1], requires_ground_traversal_proof=True)
        self.assertIsNone(RouteAdmitter._forward_ground_entry(
            replace(candidate, segments=tuple(edges)), observed))

    def test_only_connector_terminal_proof_belongs_to_initial_connection(self):
        observed = self.observation((4.2, 1., 1.5), sprint=False)
        goal = GoalState(Aabb(4.45, .99, 1.45, 4.55, 1.01, 1.55),
                         GoalSupport.SOLID, frozenset({MovementMode.WALK}),
                         frozenset({'standing'}), .6)
        candidate = replace(self.candidate, path=self.candidate.path[:4],
                            segments=self.candidate.segments[:3],
                            planning_goal=self.candidate.path[3].node_id, goal_state=goal)
        route = self.admit(candidate, observed)
        self.assertEqual(len(route.action_route.actions), 1)
        initial = route.validation_plan.initial_connection
        owner = route.validation_plan.owner(initial.owner_ref)
        recipe = route.validation_plan.recipe(owner.recipe_ref)
        action = route.action_route.actions[0]
        self.assertEqual(recipe.standable_connection.position,
                         (action.fixed_route.points[-1].x,
                          action.fixed_route.points[-1].y,
                          action.fixed_route.points[-1].z))
        self.assertTrue(set(recipe.dependencies).issubset(action.dependencies))
        self.assertEqual(action.fixed_route.execution_contract.dependencies, action.dependencies)

    def test_only_connector_offset_terminal_proof_belongs_to_initial_connection(self):
        observed = self.observation((4.2, 1., 1.5), sprint=False)
        goal = GoalState(Aabb(4.65, .99, 1.45, 4.75, 1.01, 1.55),
                         GoalSupport.SOLID, frozenset({MovementMode.WALK}),
                         frozenset({'standing'}), .6)
        candidate = replace(self.candidate, path=self.candidate.path[:4],
                            segments=self.candidate.segments[:3],
                            planning_goal=self.candidate.path[3].node_id, goal_state=goal)
        route = self.admit(candidate, observed)
        action = route.action_route.actions[0]
        self.assertEqual(len(route.action_route.actions), 1)
        initial = route.validation_plan.initial_connection
        owner = route.validation_plan.owner(initial.owner_ref)
        recipe = route.validation_plan.recipe(owner.recipe_ref)
        self.assertEqual(recipe.standable_connection.connection_from, observed.body.position)
        self.assertEqual(recipe.standable_connection.position,
                         (action.fixed_route.points[-1].x,
                          action.fixed_route.points[-1].y,
                          action.fixed_route.points[-1].z))
        self.assertGreater(recipe.standable_connection.position[0], candidate.path[-1].position[0])
        self.assertEqual(route.connection_dependencies, recipe.dependencies)
        self.assertTrue(set(recipe.dependencies).issubset(action.dependencies))
        self.assertEqual(action.fixed_route.execution_contract.dependencies, action.dependencies)
        self.assertAlmostEqual(route.connection_length_blocks,
                               action.fixed_route.points[-1].x - observed.body.position[0])

    def test_sprint_only_completion_without_walk_tail_remains_unsupported(self):
        # The formal Sprint annotator keeps two Walk edges at the terminal.
        # This handcrafted candidate bypasses that boundary. Keep the current
        # controller rejection visible instead of extending completion support.
        observed = self.observation((2.4, 1., 1.5))
        sprint = self.annotate(self.observation(self.candidate.path[0].position))
        node = sprint.path[10]
        goal = GoalState(Aabb(11.65, .99, 1.45, 11.75, 1.01, 1.55),
                         GoalSupport.SOLID, frozenset({MovementMode.SPRINT}),
                         frozenset({'standing'}), 6.)
        edge = replace(sprint.segments[0], end=node.node_id)
        candidate = replace(sprint, path=(sprint.path[0], node), segments=(edge,),
                            planning_goal=node.node_id, goal_state=goal)
        route = self.admit(candidate, observed)
        action = route.action_route.actions[0]
        initial = route.validation_plan.initial_connection
        owner = route.validation_plan.owner(initial.owner_ref)
        recipe = route.validation_plan.recipe(owner.recipe_ref)
        self.assertEqual(recipe.standable_connection.connection_from, observed.body.position)
        self.assertEqual(recipe.standable_connection.position,
                         (action.fixed_route.points[-1].x,
                          action.fixed_route.points[-1].y,
                          action.fixed_route.points[-1].z))
        self.assertGreater(recipe.standable_connection.position[0], node.position[0])
        self.assertEqual(route.connection_dependencies, recipe.dependencies)
        executor = ActionRouteExecutor(self.profiles.ground, self.profiles.action_profiles,
                                       ground_modes=self.profiles.ground_modes)
        with self.assertRaises(ContractViolation):
            executor.start(route.action_route, observed)


if __name__ == '__main__':
    unittest.main()
