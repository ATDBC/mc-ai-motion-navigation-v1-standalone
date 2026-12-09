"""Monitoring and completion consume registered capability facts."""
from dataclasses import fields, replace
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.action_route import WalkSegment
from mc2p.motion_nav.actions import registry
from mc2p.motion_nav.actions.contracts import DependencyValidation
from mc2p.motion_nav import route_admission
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteController, RoutePoint
from mc2p.motion_nav.ground_route_execution import GroundRouteExecutionContract
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.route_validation import DependencyOwnerKind
from mc2p.motion_nav.support_surfaces import standable_region_in_goal
from tests.motion_nav.test_b07_surface_planning import flat_surface_world
from tests.motion_nav.test_d058_validation_plan import _admit, _candidate
from tests.motion_nav import test_d139_landing_preview as landing_preview_tests
from tests.motion_nav.test_f2_ground_completion_region import PROFILES, region_fixture
from scripts.f2_ground_route_evidence import _frame


class ExtraWalkSegment(WalkSegment):
    pass


def changed_walk(**changes):
    original = registry.ACTION_REGISTRY.for_type(WalkSegment)
    return registry.ActionRegistry(tuple(
        replace(spec, **changes) if spec is original else spec
        for spec in registry.ACTION_REGISTRY.specs
    ))


class MonitoringCompletionDescriptionTests(unittest.TestCase):
    def test_registered_segment_with_corridor_plan_keeps_all_bindings(self):
        world = flat_surface_world(5)
        request, candidate = _candidate(world, (1, 1), (3, 1))
        route = _admit(world, request, candidate, candidate.path[0].position)
        original = route.action_route.actions[0]
        extra = ExtraWalkSegment(**{
            field.name: getattr(original, field.name) for field in fields(original)
        })
        declarations = changed_walk(segment_type=ExtraWalkSegment)
        with patch.object(registry, 'ACTION_REGISTRY', declarations):
            extended = replace(route, action_route=replace(
                route.action_route, actions=(extra,),
            ))
        self.assertEqual(extended.validation_plan, route.validation_plan)
        self.assertEqual(extended.action_route.actions, (extra,))

    def test_registered_strict_validation_does_not_make_walk_leg_owners(self):
        world = flat_surface_world(5)
        request, candidate = _candidate(world, (1, 1), (3, 1))
        declarations = changed_walk(
            dependency_validation=DependencyValidation.STRICT_ACTION,
            owns_segmented_validation_plan=False,
        )
        with patch.object(registry, 'ACTION_REGISTRY', declarations), patch.object(
                route_admission, 'ACTION_REGISTRY', declarations):
            route = _admit(world, request, candidate, candidate.path[0].position)
        self.assertEqual(route.validation_plan.action_plans, ())
        self.assertEqual(tuple(owner.kind for owner in route.validation_plan.owners),
                         (DependencyOwnerKind.STRICT_ACTION,))

    def test_plan_binding_rejects_capability_without_segmented_plan_permission(self):
        world = flat_surface_world(5)
        request, candidate = _candidate(world, (1, 1), (3, 1))
        route = _admit(world, request, candidate, candidate.path[0].position)
        declarations = changed_walk(owns_segmented_validation_plan=False)
        with patch.object(registry, 'ACTION_REGISTRY', declarations):
            with self.assertRaisesRegex(ContractViolation, 'validation action plan differs'):
                replace(route)

    def test_completion_controller_consumes_registered_start_permission(self):
        backend, surface, goal = region_fixture('player_corridor_end')
        selected = standable_region_in_goal(backend.world._world, surface, goal.region)
        region = selected.completion_region
        route = FixedRoute('completion-declaration', (
            RoutePoint(*backend.state.position), RoutePoint(*region.reference_point),
        ), GroundRouteExecutionContract.for_completion(
            region, region.dependencies, PROFILES.ground.profile_id,
        ))
        controller = FixedRouteController(PROFILES.ground)
        declarations = changed_walk(allows_completion_execution=lambda plan, mode: False)
        with patch.object(registry, 'ACTION_REGISTRY', declarations):
            with self.assertRaisesRegex(ContractViolation, 'completion region requires ordinary'):
                controller.start(route, _frame(backend.state, backend.world._world, 0))

    def test_sprint_terminal_contract_attachment_and_start_keep_distinct_rules(self):
        from mc2p.motion_nav.movement_transition import GoalState, GoalSupport
        from mc2p.motion_nav.world_model import Aabb
        from tests.motion_nav.test_b07_step_transition import frame
        from tests.motion_nav.test_b07_surface_planning import ordinary_profile

        world = flat_surface_world(4)
        goal = GoalState(Aabb(2.72, .99, 1.52, 2.92, 1.01, 1.72),
                         GoalSupport.SOLID, frozenset({MovementMode.WALK}),
                         frozenset({'standing'}), .6)
        request, candidate = _candidate(world, (1, 1), (2, 1), goal_state=goal)
        edge = candidate.segments[-1]
        sprint_edge = replace(edge, transition=replace(edge.transition, mode=MovementMode.SPRINT))
        candidate = replace(candidate, segments=(*candidate.segments[:-1], sprint_edge))
        route = _admit(world, request, candidate, candidate.path[0].position)
        final = route.action_route.actions[-1]
        self.assertIs(final.transition.mode, MovementMode.SPRINT)
        self.assertIsNone(final.traversal_plan)
        self.assertIsNotNone(final.fixed_route.execution_contract)
        sprint_mode = replace(PROFILES.ground_modes.require(MovementMode.SPRINT),
                              motion=ordinary_profile())
        controller = FixedRouteController(ordinary_profile(), mode_profile=sprint_mode)
        with self.assertRaisesRegex(ContractViolation, 'completion region requires ordinary'):
            controller.start(final.fixed_route, frame(world, 2, candidate.path[0].position))

    def test_sprint_preview_keeps_its_permission_independent_of_route_look(self):
        fixture = landing_preview_tests.LandingPreviewTests()
        fixture.profiles = PROFILES
        session, current, control, _ = fixture.fixture()
        action = control.executor.route.actions[0]
        # The original preview selected every WalkSegment, including Sprint.
        # A look-binding predicate would incorrectly remove this preview.
        from mc2p.motion_nav.known_map_planner import _walk_transition
        transition = _walk_transition(PROFILES.ground, 1., ())
        sprint = replace(action, transition=replace(transition, mode=MovementMode.SPRINT))
        control.executor.route = replace(control.executor.route,
                                        actions=(sprint, *control.executor.route.actions[1:]))
        self.assertFalse(registry.action_spec(sprint).accepts_route_look_binding(sprint))
        self.assertIsNotNone(session._landing_preview_entry(current))
        declarations = changed_walk(previews_successor_landing=False)
        with patch.object(registry, 'ACTION_REGISTRY', declarations):
            self.assertIsNone(session._landing_preview_entry(current))


if __name__ == '__main__':
    unittest.main()
