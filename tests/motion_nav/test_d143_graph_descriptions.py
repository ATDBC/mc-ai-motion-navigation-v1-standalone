
from mc2p.motion_nav.actions.profiles import ActionProfiles
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.action_route import ActionRoute, WalkSegment
from mc2p.motion_nav.actions import registry
from mc2p.motion_nav.fixed_route import FixedRoute, RoutePoint
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, PlannerStateKey, SurfaceWalkEdge, _surface_successor_states,
    build_surface_graph,
)
from mc2p.motion_nav.movement_transition import MovementMode
from tests.motion_nav.test_b07_surface_planning import (
    flat_surface_world, ordinary_profile,
)
from tests.motion_nav.test_b07_step_transition import profile as step_profile


class ExtraWalkEdge(SurfaceWalkEdge):
    pass


class ExtraWalkSegment(WalkSegment):
    pass


def flat_graph():
    return build_surface_graph(flat_surface_world(2).view(), KnownMapBounds(0, 1, 1, 1, 0, 0, True), ordinary_profile(), ActionProfiles({'step': step_profile()}))


class GraphDescriptionTests(unittest.TestCase):
    def test_registered_additional_edge_and_segment_are_accepted(self):
        graph = flat_graph()
        edge = graph.edges[0]
        extra_edge = ExtraWalkEdge(
            edge.start, edge.end, edge.cost_seconds, edge.dependencies,
            edge.transition, edge.requires_ground_traversal_proof,
            edge.body_height_blocks,
        )
        extra_spec = replace(
            registry.ACTION_REGISTRY.for_edge(SurfaceWalkEdge),
            kind_name='extra_walk',
            edge_type=ExtraWalkEdge, segment_type=ExtraWalkSegment,
            edge_generation_order=max(spec.edge_generation_order
                                      for spec in registry.ACTION_REGISTRY.specs) + 1,
        )
        declarations = registry.ActionRegistry((*registry.ACTION_REGISTRY.specs, extra_spec))
        action = ExtraWalkSegment(FixedRoute(
            'extra-fixed', (RoutePoint(.5, 1, .5), RoutePoint(1.5, 1, .5)),
        ), (edge.start, edge.end), edge.dependencies, edge.transition)
        with patch.object(registry, 'ACTION_REGISTRY', declarations):
            extended = replace(graph, edges=(extra_edge,))
            self.assertEqual(extended.edges, (extra_edge,))
            self.assertEqual(ActionRoute('extra-route', (action,)).actions, (action,))
        with self.assertRaises(ContractViolation):
            replace(graph, edges=(extra_edge,))
        with self.assertRaises(ContractViolation):
            ActionRoute('extra-route', (action,))

    def test_merging_permission_does_not_make_an_edge_a_ground_run(self):
        edge = flat_graph().edges[0]
        declarations = registry.ActionRegistry(tuple(
            replace(spec, forms_ground_traversal_run=False)
            if spec.edge_type is SurfaceWalkEdge else spec
            for spec in registry.ACTION_REGISTRY.specs
        ))
        current = PlannerStateKey(edge.start, None, None)
        with patch.object(registry, 'ACTION_REGISTRY', declarations):
            self.assertTrue(declarations.for_edge(type(edge)).merges_consecutive_edges)
            self.assertTrue(all(not state.first_ground_run
                                for state in _surface_successor_states(current, edge)))

    def test_edge_generation_respects_declared_source_modes(self):
        self.assertEqual(len(flat_graph().edges), 2)
        declarations = registry.ActionRegistry(tuple(
            replace(spec, edge_source_modes=frozenset({MovementMode.SPRINT}))
            if spec.edge_type is SurfaceWalkEdge else spec
            for spec in registry.ACTION_REGISTRY.specs
        ))
        with patch.object(registry, 'ACTION_REGISTRY', declarations):
            graph = flat_graph()
        self.assertEqual(len(graph.nodes), 2)
        self.assertEqual(graph.edges, ())

    def test_incomplete_and_duplicate_edge_declarations_are_rejected(self):
        specs = registry.ACTION_REGISTRY.specs
        for changed in (
            replace(specs[0], build_edges=None),
            replace(specs[0], validate_profile_geometry=None),
            replace(specs[0], edge_source_modes=frozenset()),
            replace(specs[0], forms_ground_traversal_run=1),
            replace(specs[0], edge_generation_order=specs[1].edge_generation_order),
        ):
            with self.subTest(declaration=changed):
                with self.assertRaises(ContractViolation):
                    registry.ActionRegistry((changed, *specs[1:]))

    def test_air_profile_geometry_keeps_calibrated_height_and_fall_limits(self):
        from tests.motion_nav.test_b09_air_transitions import air_profile
        from mc2p.motion_nav.actions.jump_gap import JUMP_GAP_SPEC
        from mc2p.motion_nav.actions.controlled_drop import CONTROLLED_DROP_SPEC

        gap = air_profile(MovementMode.JUMP_GAP)
        with self.assertRaisesRegex(ContractViolation, 'must land at the start height'):
            JUMP_GAP_SPEC.validate_profile_geometry(replace(gap, target_height_delta_blocks=.5,
                    reference_positions=(*gap.reference_positions[:-1], (0.0, .5, 2.0))))
        drop = air_profile(MovementMode.CONTROLLED_DROP)
        with self.assertRaisesRegex(ContractViolation, 'exceeds its zero-damage fall range'):
            CONTROLLED_DROP_SPEC.validate_profile_geometry(replace(drop, maximum_fall_distance_blocks=.5))
        self.assertEqual(replace(drop, maximum_fall_distance_blocks=1.0 - .5e-9)
                         .target_height_delta_blocks, -1.0)

    def test_air_profile_geometry_preserves_existing_string_mode_boundary(self):
        from tests.motion_nav.test_b09_air_transitions import air_profile
        from mc2p.motion_nav.actions.jump_gap import JUMP_GAP_SPEC

        gap = air_profile(MovementMode.JUMP_GAP)
        self.assertEqual(replace(gap, mode='jump_gap').target_height_delta_blocks, 0.0)
        JUMP_GAP_SPEC.validate_profile_geometry(replace(gap, mode='jump_gap'))
        drop = air_profile(MovementMode.CONTROLLED_DROP)
        with self.assertRaisesRegex(ContractViolation, 'must land at the start height'):
            JUMP_GAP_SPEC.validate_profile_geometry(replace(drop, mode='controlled_drop'))
        self.assertEqual(replace(
            drop, mode='controlled_drop', target_height_delta_blocks=0.0,
            reference_positions=(*drop.reference_positions[:-1], (0.0, 0.0, 1.0)),
        ).target_height_delta_blocks, 0.0)
        JUMP_GAP_SPEC.validate_profile_geometry(replace(
            drop, mode='controlled_drop', target_height_delta_blocks=0.0,
            reference_positions=(*drop.reference_positions[:-1], (0.0, 0.0, 1.0)),
        ))


if __name__ == '__main__':
    unittest.main()
