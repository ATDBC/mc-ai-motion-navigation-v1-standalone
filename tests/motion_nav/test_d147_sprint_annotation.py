"""D147 route annotations depend on geometry, food and current remainder."""
from dataclasses import replace
from pathlib import Path
import math
import unittest
from unittest.mock import patch

from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.flat_sprint import annotate_sprint_candidate, estimate_sprint_savings, sprint_braking_distance, sprint_is_profitable, estimate_ground_travel_ticks
from mc2p.motion_nav.ground_modes import NavigationUrgency
from mc2p.motion_nav.known_map_planner import KnownMapBounds, SurfacePlanningRequest, astar_surface_plan, build_surface_graph
from mc2p.motion_nav.movement_transition import MovementMode, ResourceState
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from tests.motion_nav.test_b07_surface_planning import flat_surface_world
from tests.motion_nav.test_b07_step_transition import frame
from tests.motion_nav import test_d147_continuous_handoff as handoff_tests

class SprintAnnotationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles=NavigationSessionProfiles.load(Path('config/motion-navigation'))
        cls.world=flat_surface_world(13)
        walk=cls.profiles.ground_modes.require(MovementMode.WALK)
        graph=build_surface_graph(cls.world.view(),KnownMapBounds(0,12,1,1,0,2,True),
                                  walk.motion,ActionProfiles({}),ground_mode_profile=walk)
        nodes={(n.node_id.column_x,n.node_id.column_z):n for n in graph.nodes}
        cls.request=SurfacePlanningRequest(1,'annotation','goal',1,cls.world.session.value,
            nodes[0,1].node_id,nodes[12,1].node_id,
            initial_resources=ResourceState((('food_points',20.),)))
        cls.candidate=astar_surface_plan(graph,cls.request)
        cls.frame=frame(cls.world,2,cls.candidate.path[0].position)

    def annotate(self,urgency,food):
        observation=replace(self.frame,body=replace(self.frame.body,food_points=food))
        return annotate_sprint_candidate(self.candidate,replace(self.request,urgency=urgency),
                                         observation,self.profiles.ground_modes)

    def test_food_thresholds_in_both_enabled_preferences(self):
        for urgency in (NavigationUrgency.DEFAULT,NavigationUrgency.URGENT):
            for food in (20,10,9,8,7,6):
                with self.subTest(urgency=urgency,food=food):
                    actual=self.annotate(urgency,food)
                    enabled=any(e.transition.mode is MovementMode.SPRINT for e in actual.segments)
                    self.assertEqual(enabled, food>=urgency.minimum_food_points)
                    if enabled:
                        sprint=actual.segments[0].transition
                        self.assertEqual(sprint.minimum_entry_resources.as_dict()['food_points'],urgency.minimum_food_points)

    def test_unhurried_returns_identical_candidate(self):
        self.assertIs(self.annotate(NavigationUrgency.UNHURRIED,20),self.candidate)

    def test_endpoint_retains_known_walk_deceleration_tail(self):
        actual=self.annotate(NavigationUrgency.DEFAULT,20)
        self.assertEqual([e.transition.mode for e in actual.segments[-2:]], [MovementMode.WALK]*2)
        self.assertTrue(all(e.transition.mode is MovementMode.SPRINT for e in actual.segments[:-2]))

    def test_traversal_never_sprints(self):
        candidate=replace(self.candidate,segments=tuple(replace(e,requires_ground_traversal_proof=True) for e in self.candidate.segments))
        self.assertIs(annotate_sprint_candidate(candidate,self.request,self.frame,self.profiles.ground_modes),candidate)

    def test_short_actual_remaining_line_does_not_reuse_old_permission(self):
        observation=replace(self.frame,body=replace(self.frame.body,position=self.candidate.path[-4].position))
        self.assertIs(annotate_sprint_candidate(self.candidate,self.request,observation,self.profiles.ground_modes),self.candidate)

    def test_unprofitable_remaining_line_skips_formal_braking_samples(self):
        from mc2p.motion_nav.physics_1_21 import step
        for remaining in (1, 2, 3):
            with self.subTest(remaining=remaining):
                observation = replace(self.frame, body=replace(
                    self.frame.body, position=self.candidate.path[-remaining-1].position))
                physics = handoff_tests.ContinuousSprintHandoffTests.physics(observation)
                self.assertFalse(sprint_is_profitable(float(remaining)))
                with patch('mc2p.motion_nav.physics_1_21.step', wraps=step) as physics_step:
                    actual = annotate_sprint_candidate(self.candidate, self.request, observation,
                        self.profiles.ground_modes, physics_state=physics)
                self.assertIs(actual, self.candidate)
                self.assertEqual(physics_step.call_count, 0)

    def test_unknown_braking_cell_withholds_sprint(self):
        from mc2p.motion_nav.world_model import WorldKnowledge
        # A fresh view cannot borrow the original candidate's known clearance.
        unknown=WorldKnowledge(self.frame.session).view()
        actual=annotate_sprint_candidate(self.candidate,self.request,replace(self.frame,world=unknown),self.profiles.ground_modes)
        self.assertIs(actual,self.candidate)

    def test_formal_braking_includes_six_walk_ticks_and_input_lease(self):
        physics=handoff_tests.ContinuousSprintHandoffTests.physics(self.frame)
        actual=sprint_braking_distance(physics,self.frame.world)
        self.assertGreater(actual,1.9)
        self.assertLess(actual,2.)

    def test_facing_a_touching_wall_cannot_remove_the_walk_tail(self):
        from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp
        world = flat_surface_world(13)
        world.observe_blocks(ObservationStamp(world.session, 3, 3, 'test-clock', 150_000_000),
                             {(0, y, 2): BlockGeometry.full_cube('minecraft:stone')
                              for y in (1, 2)})
        observation = frame(world, 4, (.5, 1., 1.7), yaw=0.)
        physics = handoff_tests.ContinuousSprintHandoffTests.physics(observation)
        # Current view faces the wall; collision cannot calibrate a zero tail.
        self.assertTrue(math.isinf(sprint_braking_distance(physics, observation.world)))
        actual = annotate_sprint_candidate(self.candidate, self.request, observation,
                                          self.profiles.ground_modes, physics_state=physics)
        self.assertTrue(any(edge.transition.mode is MovementMode.SPRINT
                            for edge in actual.segments))
        self.assertEqual([edge.transition.mode for edge in actual.segments[-2:]],
                         [MovementMode.WALK, MovementMode.WALK])

    def test_short_post_air_straights_preserve_the_walk_continuation_cost(self):
        from tests.sim.continuity_courses import all_courses, course_scene
        from tests.sim.runner import LatencyMotionWorker, Scenario, run
        for course in all_courses():
            if course.name not in ('drop-2', 'drop-4-budget'):
                continue
            with self.subTest(course=course.name):
                results = {}
                for urgency in (NavigationUrgency.UNHURRIED, NavigationUrgency.DEFAULT):
                    results[urgency] = run(Scenario(course.name, course_scene(course),
                        course.start, course.goal, yaw_degrees=course.yaw_degrees,
                        max_ticks=600, damage_points=course.damage_budget),
                        urgency=urgency, motion_factory=LatencyMotionWorker)
                baseline, actual = (results[NavigationUrgency.UNHURRIED],
                                    results[NavigationUrgency.DEFAULT])
                self.assertEqual(actual.outcome, baseline.outcome)
                self.assertEqual(actual.outcome, 'success', actual.reason)
                self.assertEqual(actual.damage, baseline.damage)
                self.assertEqual(actual.violations, [])
                self.assertLessEqual(actual.ticks, baseline.ticks,
                                     (course.name, actual.ticks, baseline.ticks))

    def test_long_post_air_straight_preserves_walk_window_and_can_still_sprint(self):
        from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
        from mc2p.motion_nav.world_model import (
            WorldKnowledge, WorldSessionId, ObservationStamp, BlockGeometry,
        )
        world = WorldKnowledge(WorldSessionId('d147b-post-air-annotation'))
        stamp = ObservationStamp(world.session, 1, 1, 'test-clock', 50_000_000)
        world.confirm_air(stamp, tuple((x, y, z)
            for x in range(-1, 2) for y in range(-2, 8) for z in range(-1, 27)))
        world.observe_blocks(stamp, {
            (x, 2 if z < 4 else 0, z): BlockGeometry.full_cube('minecraft:stone')
            for x in range(-1, 2) for z in range(26)})
        walk = self.profiles.ground_modes.require(MovementMode.WALK)
        graph = build_surface_graph(world.view(), KnownMapBounds(0, 0, 1, 3, 0, 25, True),
            walk.motion, self.profiles.action_profiles, ground_mode_profile=walk)
        nodes = {(node.node_id.column_x, node.node_id.column_z): node for node in graph.nodes}
        for goal_z in (11, 25):
            with self.subTest(goal_z=goal_z):
                request = SurfacePlanningRequest(1, 'post-air-annotation', 'goal', 1,
                    world.session.value, nodes[0, 0].node_id, nodes[0, goal_z].node_id,
                    initial_resources=ResourceState((('food_points', 20.),)))
                candidate = astar_surface_plan(graph, request)
                actual = annotate_sprint_candidate(candidate, request,
                    frame(world, 2, candidate.path[0].position), self.profiles.ground_modes)
                air_index = next(i for i, edge in enumerate(candidate.segments)
                    if ACTION_REGISTRY.for_edge(type(edge)).requires_verified_motion)
                suffix = actual.segments[air_index+1:]
                self.assertEqual([edge.transition.mode for edge in suffix[:5]],
                                 [MovementMode.WALK]*5)
                if goal_z == 11:
                    self.assertIs(actual, candidate)
                else:
                    self.assertTrue(any(edge.transition.mode is MovementMode.SPRINT
                                        for edge in suffix[5:-2]))
                    self.assertEqual([edge.transition.mode for edge in suffix[-2:]],
                                     [MovementMode.WALK]*2)
                    # Five Walk edges end 4.5 blocks after landing here. This
                    # whole edge contains the 4.4-block protected boundary.
                    path = list(candidate.path)
                    boundary = path[air_index + 6]
                    x, y, z = boundary.position
                    path[air_index + 6] = replace(boundary, surface=replace(
                        boundary.surface, position=(x, y, z - .5)))
                    actual = annotate_sprint_candidate(replace(candidate, path=tuple(path)),
                        request, frame(world, 2, path[0].position), self.profiles.ground_modes)
                    self.assertEqual([edge.transition.mode
                                      for edge in actual.segments[air_index+1:air_index+6]],
                                     [MovementMode.WALK] * 5)
                    self.assertIs(actual.segments[air_index + 6].transition.mode,
                                  MovementMode.SPRINT)

    def test_shared_landing_walk_prefix_is_excluded_from_sprint_savings(self):
        self.assertEqual(estimate_sprint_savings(7., walk_prefix_blocks=5.), 0)
        longer = estimate_sprint_savings(20., walk_prefix_blocks=5.)
        self.assertGreaterEqual(longer, 5)
        self.assertLess(longer, estimate_sprint_savings(20.))

    def test_savings_estimate_requires_nine_percent_and_favors_long_lines(self):
        self.assertFalse(sprint_is_profitable(3.))
        self.assertTrue(sprint_is_profitable(4.))
        walk, sprint = estimate_ground_travel_ticks(6.)
        self.assertLess(walk-sprint, 5)
        self.assertGreaterEqual((walk-sprint)/walk, .09)
        self.assertTrue(sprint_is_profitable(6.))
        self.assertGreater(estimate_sprint_savings(20.),15)
        self.assertGreater(estimate_sprint_savings(30.),estimate_sprint_savings(20.))

if __name__=='__main__': unittest.main()
