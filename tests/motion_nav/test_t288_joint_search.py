"""The T271c cheaper-arrival counterexample for both surface A* paths."""

import unittest

from mc2p.motion_nav import known_map_planner as planner
from mc2p.motion_nav.movement_transition import ResourceState
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from tests.motion_nav.test_fixed_route_walk import profile


class JointSearchTests(unittest.TestCase):
    def test_incompatible_cheap_arrival_cannot_dominate_compatible_arrival(self):
        start = SurfaceNodeId(0, 0, 64, 0)
        detour = SurfaceNodeId(0, 1, 64, 0)
        landing = SurfaceNodeId(1, 0, 64, 0)
        goal = SurfaceNodeId(2, 0, 64, 0)
        movement = planner._walk_transition(profile(), 1., ())

        def leg(source, target):
            return planner.SurfaceWalkEdge(source, target, 1., (), movement)

        # Distinct physical arrivals have equal graph state at the landing.
        # Model that merge with identical transition metadata on every edge.
        cheaper = leg(start, landing)
        via_detour = leg(start, detour)
        compatible = leg(detour, landing)
        successor = leg(landing, goal)
        graph = {
            start: (cheaper, via_detour),
            detour: (compatible,),
            landing: (successor,),
            goal: (),
        }
        resources = ResourceState((("food_points", 20.),))
        key = planner.PlannerStateKey(start, None, None)

        for resource_aware in (False, True):
            with self.subTest(resource_aware=resource_aware):
                def search(next_states):
                    return (planner._resource_aware_search(
                        key, goal, resources, ResourceState(), 50,
                        lambda _: 0., lambda state: graph[state.node_id],
                        goal_test=lambda state: state.node_id == goal,
                        next_states=next_states,
                    ) if resource_aware else planner._plain_search(
                        key, goal, resources, 50,
                        lambda _: 0., lambda state: graph[state.node_id],
                        goal_test=lambda state: state.node_id == goal,
                        next_states=next_states,
                    ))

                initial = search(planner._surface_successor_states)
                self.assertEqual(initial.segments, (cheaper, successor))
                self.assertEqual(initial.cost_seconds, 2.)

                # Reproduce the lost route when rejection uses the merged
                # state and the first arrival still dominates that state.
                first_arrival = {}

                def reject_merged_arrival(state, edge):
                    if edge is successor and first_arrival[state] is cheaper:
                        return ()
                    next_keys = planner._surface_successor_states(state, edge)
                    for next_key in next_keys:
                        first_arrival.setdefault(next_key, edge)
                    return next_keys

                merged = search(reject_merged_arrival)
                self.assertFalse(merged.path)
                self.assertFalse(merged.timed_out)

                refine = planner._JointRouteRefinement()
                refine.reject((cheaper, successor))
                repaired = search(refine.next_states)
                self.assertEqual(repaired.segments, (via_detour, compatible, successor))
                self.assertEqual(repaired.cost_seconds, 3.)
                self.assertEqual(repaired.final_resources, resources)
                self.assertEqual(repaired.path[-1], initial.path[-1])
