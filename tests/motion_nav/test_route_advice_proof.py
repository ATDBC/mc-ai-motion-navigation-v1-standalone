from dataclasses import replace
import math
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav import ground_navigation
from mc2p.motion_nav.ground_route_execution import GroundCompletionRegion
from mc2p.motion_nav.known_map_planner import SurfacePlanningRequest
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode, ResourceState
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.route_admission import RouteAdmitter
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.world_model import Aabb
from tests.motion_nav.exploration_fixtures import Fixture, STONE
from tests.motion_nav.test_fixed_route_walk import profile


class RouteAdviceProofTests(unittest.TestCase):
    def setUp(self):
        self.fixture = Fixture((x, z) for x in range(-2, 43) for z in range(-2, 8))

    def frame(self, x=.5, z=.5, speed=0.):
        body = replace(self.fixture.body(x=x, z=z),
                       velocity_blocks_per_second=(speed, 0., 0.))
        return NavigationFrame(self.fixture.session, body, self.fixture.world.view(), 'test')

    def test_unknown_two_block_drop_admits_the_promoted_prefix(self):
        from mc2p.contracts import observation_v3
        from tests.sim.continuity_courses import all_courses, course_scene
        from tests.sim.explore_runner import run_exploration

        course = next(course for course in all_courses() if course.name == 'drop-2')
        with patch.object(observation_v3, 'SIM_FULL_VIEW_AIR', True):
            result = run_exploration(course_scene(course).with_floor(), course.start, course.goal,
                yaw_degrees=course.yaw_degrees, max_ticks=120, add_floor=False,
                capture_navigation=True, search_worker_mode='deterministic')

        self.assertEqual(result.result, 'arrived', result.reason)
        airborne = [frame for frame in result.trace if not frame['on_ground']]
        self.assertTrue(airborne)
        self.assertTrue(all(frame['action_kind'] == 'WalkSegment' for frame in airborne))
        self.assertFalse(any(frame['damage'] for frame in result.trace))

    def test_low_wall_maze_admits_the_descent_after_crossing_the_wall(self):
        from scripts import exploration_gauge

        with patch.object(exploration_gauge, 'MAX_TICKS', 240):
            result = exploration_gauge.run_case(1, 'maze_06_low', search_worker_mode='deterministic')

        self.assertEqual(result['result'], 'arrived', result['reason'])
        self.assertTrue(result['compliant_arrived'])
        self.assertEqual(result['damage'], 0.)

    def advice(self, points):
        ground = ground_navigation.GroundNavigation()
        ground.set_route_advice(ground_navigation.GroundRouteAdvice(1, points, True))
        return ground

    def test_straight_proof_is_bounded_and_invariant_under_resampling(self):
        sparse = ((.5, 1., .5), (40.5, 1., .5))
        dense = tuple((.5 + index / 4., 1., .5) for index in range(161))
        frame = self.frame(x=.75, z=.75)
        results = []
        for points in (sparse, dense):
            ground = self.advice(points)
            legs, status, missing = ground.prove_route_advice(frame)
            self.assertTrue(ground.advice_proof_limited)
            self.assertEqual((status, missing), (QueryStatus.FEASIBLE, ()))
            proved = (frame.body.position, *(leg[1] for leg in legs))
            length = sum(math.dist(a, b) for a, b in zip(proved, proved[1:]))
            self.assertGreater(length, 7.5)
            self.assertLessEqual(length, 8.)
            results.append(legs)
        self.assertEqual(results[0], results[1])

    def test_farthest_corner_still_joins_from_the_observed_body(self):
        points = ((.5, 1., .5), (.5, 1., 2.5), (2.5, 1., 2.5), (2.5, 1., 4.5))
        ground = self.advice(points)
        legs, status, missing = ground.prove_route_advice(self.frame())
        self.assertEqual((status, missing), (QueryStatus.FEASIBLE, ()))
        self.assertEqual(tuple(leg[1] for leg in legs), (points[-1],))
        self.assertFalse(ground.advice_proof_limited)

    def test_completed_corner_is_retained_when_direct_join_crosses_a_wall(self):
        self.fixture.blocks({(-1, y, z): STONE for y in (1, 2) for z in range(1, 5)})
        frame = self.frame(x=.12, z=.60)
        corner, end = (.5, 1., .5), (.5, 1., 4.5)
        ground = self.advice((frame.body.position, corner, end))
        ground.progress = replace(ground.progress, accepted_position=corner)
        completion = GroundCompletionRegion(
            Aabb(0., .95, .3, .7, 1.05, .7), corner, 1., (0, 0, 1, 0), (),
        )
        ground.accepted_completion_region = completion
        self.assertTrue(completion.contains(frame.body.position))
        _, direct_status, _ = ground_navigation.prove_ground_polyline(
            frame.world, (frame.body.position, end),
        )
        self.assertIs(direct_status, QueryStatus.BLOCKED)

        legs, status, missing = ground.prove_route_advice(frame)

        self.assertEqual((status, missing), (QueryStatus.FEASIBLE, ()))
        self.assertEqual(tuple(leg[1] for leg in legs), (corner, end))

    def test_projection_on_the_outgoing_leg_preserves_its_corner(self):
        self.fixture.blocks({(-1, y, z): STONE for y in (1, 2) for z in range(1, 5)})
        frame = self.frame(x=.12, z=.60)
        corner, end = (.5, 1., .5), (.5, 1., 4.5)
        ground = self.advice(((2.5, 1., .5), corner, end))
        ground.progress = replace(ground.progress, accepted_position=corner)
        ground.accepted_completion_region = GroundCompletionRegion(
            Aabb(0., .95, .3, .7, 1.05, .7), corner, 1., (0, 0, 1, 0), (),
        )
        _, direct_status, _ = ground_navigation.prove_ground_polyline(
            frame.world, (frame.body.position, end),
        )
        self.assertIs(direct_status, QueryStatus.BLOCKED)

        legs, status, missing = ground.prove_route_advice(frame)
        self.assertEqual((status, missing), (QueryStatus.FEASIBLE, ()))
        self.assertEqual(tuple(leg[1] for leg in legs), (corner, end))

    def test_unknown_straight_leg_keeps_safe_progress_and_exact_missing(self):
        self.fixture.unknown((5, 2, 0))
        ground = self.advice(((.5, 1., .5), (40.5, 1., .5)))
        legs, status, missing = ground.prove_route_advice(self.frame())
        self.assertIs(status, QueryStatus.NEEDS_INFORMATION)
        self.assertEqual(missing, ((5, 2, 0),))
        self.assertTrue(legs)
        self.assertGreater(legs[-1][1][0], 3.)
        self.assertLess(legs[-1][1][0], 5.)

    def test_unknown_straight_leg_proves_forward_from_body_midway_along_it(self):
        self.fixture.unknown((8, 2, 0))
        frame = self.frame(x=5.5)
        ground = self.advice(((.5, 1., .5), (12.5, 1., .5)))

        legs, status, missing = ground.prove_route_advice(frame)

        self.assertTrue(legs)
        self.assertTrue(all(end[0] > frame.body.position[0] for _, end, _ in legs),
                        tuple(end for _, end, _ in legs))
        self.assertLess(legs[-1][1][0], 8.)
        self.assertIs(status, QueryStatus.NEEDS_INFORMATION)
        self.assertEqual(missing, ((8, 2, 0),))

    def test_many_turns_use_a_bounded_number_of_checks(self):
        points = tuple((.5 + index / 8., 1., .5 + (index % 2) / 8.)
                       for index in range(35))
        ground = self.advice(points)
        with patch.object(ground_navigation, 'query_standable_connection',
                          wraps=ground_navigation.query_standable_connection) as checked:
            legs, status, _ = ground.prove_route_advice(self.frame())
        self.assertTrue(legs)
        self.assertIs(status, QueryStatus.FEASIBLE)
        self.assertTrue(ground.advice_proof_limited)
        self.assertLessEqual(checked.call_count, 26)

    def test_known_wall_in_cut_leg_is_distinct_from_missing_information(self):
        self.fixture.blocks({(5, 1, 0): STONE})
        ground = self.advice(((.5, 1., .5), (40.5, 1., .5)))
        legs, status, missing = ground.prove_route_advice(self.frame())
        self.assertEqual((status, missing), (QueryStatus.BLOCKED, ()))
        self.assertTrue(legs)
        self.assertLess(legs[-1][1][0], 5.)

    def test_proof_lead_includes_compute_travel_and_current_release(self):
        walking = profile()
        stopped = ground_navigation.ground_proof_window(self.frame(), walking, None)
        moving = ground_navigation.ground_proof_window(self.frame(speed=2.), walking, None)
        self.assertAlmostEqual(stopped, .1 * walking.maximum_speed_blocks_per_second)
        self.assertGreater(moving, stopped)

    def test_strict_candidates_match_the_shared_action_builders(self):
        from mc2p.motion_nav.actions.registry import ACTION_REGISTRY, action_spec
        from mc2p.motion_nav.exploration_route import StrictAdviceLeg
        from mc2p.motion_nav.known_map_planner import KnownMapBounds, _SurfaceExpander
        from mc2p.motion_nav.support_surfaces import SurfaceNodeId
        from mc2p.motion_nav.world_model import BlockGeometry

        profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
        for kind, distance, height in (
                ('step', 1, 1.5), ('jump_up', 1, 2.), ('jump_gap', 2, 1.),
                ('long_jump', 4, 1.), ('controlled_drop', 1, 0.)):
            with self.subTest(kind=kind):
                fixture = Fixture((x, z) for x in range(-2, 3) for z in range(-3, 16))
                for z in range(1, distance):
                    fixture.air(*((x, y, z) for x in range(-1, 2) for y in (-1, 0)))
                if height == 0.:
                    fixture.air(*((x, 0, z) for x in range(-1, 2) for z in range(1, 15)))
                if height > 1.:
                    top = (STONE if height == 2. else BlockGeometry(
                        'minecraft:smooth_stone_slab', 'boxes',
                        (Aabb(0., 0., 0., 1., .5, 1.),)))
                    fixture.blocks({(x, 1, z): top for x in range(-1, 2)
                                    for z in range(distance, 15)})
                frame = NavigationFrame(fixture.session, fixture.body(), fixture.world.view(), 'test')
                source = SurfaceNodeId(0, 0, 1, 0)
                target = SurfaceNodeId(0, distance, math.floor(height), 0)
                spec = next(spec for spec in ACTION_REGISTRY.edge_generation_specs
                            if spec.kind_name == kind)
                expander = _SurfaceExpander(frame.world, KnownMapBounds(-1, 1, 0, 2, -1, 10, False, 4),
                    profiles.ground, profiles.action_profiles, allow_partial_surfaces=True,
                    enabled_action_specs=(spec,))
                edge, *_ = spec.build_edges(expander.edge_context, expander.node(source), expander.node(target))
                profile_id = spec.edge_identity_profile_id(edge)
                points = ((.5, 1., .5), (.5, height, distance + .5),
                          (.5, height, distance + 1.5), (.5, height, distance + 2.5))
                goal_point = points[-1]
                strict = StrictAdviceLeg(0, kind, profile_id, source, target)
                ground = ground_navigation.GroundNavigation()
                ground.set_route_advice(ground_navigation.GroundRouteAdvice(
                    1, points, True, strict_legs=(strict,)))
                proof = ground.prove_mixed_route_advice(frame, profiles=profiles,
                    damage_budget=TaskDamageBudget(), state_anchor=None)
                self.assertEqual((proof.status, proof.missing_cells), (QueryStatus.FEASIBLE, ()))
                self.assertEqual(proof.segments[0], edge)
                goal_state = GoalState(Aabb(.1, height-.05, goal_point[2]-.4,
                                            .9, height+.05, goal_point[2]+.4),
                                       GoalSupport.SOLID, frozenset({MovementMode.WALK}),
                                       frozenset({'standing'}), .4, ResourceState())
                request = SurfacePlanningRequest(1, 'advice/test', 'goal', 1, frame.session.value,
                    proof.path[0].node_id, proof.path[-1].node_id, goal_state=goal_state)
                result = RouteAdmitter().admit_mixed_route_advice(proof, request, frame,
                    ground_modes=profiles.ground_modes, remaining_damage_budget=TaskDamageBudget(),
                    state_anchor=None)
                self.assertIsNotNone(result.route, result)
                executed = result.route.action_route
                mapping = proof.action_legs(executed)
                self.assertEqual(tuple(item for item in mapping if item is not None), (strict,))
                self.assertEqual(action_spec(executed.actions[mapping.index(strict)]).kind_name, kind)

    def long_jump_advice(self):
        from mc2p.motion_nav.actions.long_jump import LONG_JUMP_SPEC
        from mc2p.motion_nav.exploration_route import StrictAdviceLeg
        from mc2p.motion_nav.known_map_planner import KnownMapBounds, _SurfaceExpander
        from mc2p.motion_nav.support_surfaces import SurfaceNodeId

        fixture = Fixture((x, z) for x in range(-2, 3) for z in range(-3, 25))
        fixture.air(*((x, y, z) for x in range(-1, 2) for y in (-1, 0)
                     for z in (11, 12, 13)))
        profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
        frame = NavigationFrame(fixture.session, fixture.body(), fixture.world.view(), 'test')
        start, end = SurfaceNodeId(0, 10, 1, 0), SurfaceNodeId(0, 14, 1, 0)
        expander = _SurfaceExpander(frame.world, KnownMapBounds(-1, 1, 1, 1, 7, 16, False, 4),
            profiles.ground, profiles.action_profiles, enabled_action_specs=(LONG_JUMP_SPEC,))
        edge, *_ = LONG_JUMP_SPEC.build_edges(expander.edge_context, expander.node(start), expander.node(end))
        leg = StrictAdviceLeg(10, 'long_jump', LONG_JUMP_SPEC.edge_identity_profile_id(edge), start, end)
        points = tuple((.5, 1., z + .5) for z in (*range(11), *range(14, 21)))
        ground = ground_navigation.GroundNavigation()
        ground.set_route_advice(ground_navigation.GroundRouteAdvice(1, points, True, strict_legs=(leg,)))
        return fixture, frame, profiles, ground, leg

    def test_low_drop_advice_is_reproved_from_the_moving_body(self):
        for height in (1, 2, 3):
            with self.subTest(height=height):
                self._assert_low_drop_advice(height)

    def test_mixed_advice_and_admission_reuse_both_proved_landings(self):
        from mc2p.motion_nav.action_route import WalkSegment
        from mc2p.motion_nav.exploration_route import StrictAdviceLeg
        from mc2p.motion_nav.support_surfaces import SurfaceNodeId
        from tests.motion_nav.test_continuous_descent import world_and_anchor
        from tests.motion_nav.test_continuous_height_execution import frame_from_state
        from tests.motion_nav.test_ground_traversal import downhill_fixture

        state, route, world, _ = downhill_fixture(2)
        state = replace(state, position=(.5, 64., 1.5))
        anchor = replace(world_and_anchor()[0], physics_state=state)
        frame = frame_from_state(state, world, 1)
        profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
        drop_profile, = profiles.action_profiles.profiles_for('controlled_drop')
        points = tuple((p.x, p.y, p.z) for p in route.points[1:])
        nodes = tuple(SurfaceNodeId(0, int(z), int(y), 0) for _, y, z in points)
        strict = tuple(StrictAdviceLeg(i, 'controlled_drop', drop_profile.profile_id,
                                      nodes[i], nodes[i + 1]) for i in (0, 3))
        ground = ground_navigation.GroundNavigation()
        ground.set_route_advice(ground_navigation.GroundRouteAdvice(1, points, True, strict_legs=strict))
        proof = ground.prove_mixed_route_advice(frame, profiles=profiles,
            damage_budget=TaskDamageBudget(), state_anchor=anchor)

        self.assertIs(proof.status, QueryStatus.FEASIBLE)
        self.assertEqual(proof.strict_legs, ())
        plan, = proof.traversal_plans
        self.assertEqual([plan.route.points[i].y for i, _ in plan.drop_landing], [63., 61.])
        goal_state = GoalState(Aabb(.1, 60.95, 6.1, .9, 61.05, 6.9),
                               GoalSupport.SOLID, frozenset({MovementMode.WALK}),
                               frozenset({'standing'}), .4)
        request = SurfacePlanningRequest(1, 'advice/downhill', 'goal', 1, frame.session.value,
            nodes[0], nodes[-1], goal_state=goal_state)
        admitted = RouteAdmitter().admit_mixed_route_advice(proof, request, frame,
            ground_modes=profiles.ground_modes, remaining_damage_budget=TaskDamageBudget(),
            state_anchor=anchor)

        self.assertIsNotNone(admitted.route, admitted)
        self.assertTrue(all(type(action) is WalkSegment for action in admitted.route.action_route.actions))
        self.assertTrue(any(action.traversal_plan is plan for action in admitted.route.action_route.actions))

    def _assert_low_drop_advice(self, height):
        from mc2p.motion_nav.actions.controlled_drop import SurfaceControlledDropEdge
        from mc2p.motion_nav.exploration_route import StrictAdviceLeg
        from mc2p.motion_nav.support_surfaces import SurfaceNodeId
        from tests.motion_nav.test_continuous_descent import world_and_anchor
        from tests.motion_nav.test_continuous_height_execution import frame_from_state

        profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
        profile, = profiles.action_profiles.profiles_for('controlled_drop')
        anchor, world = world_and_anchor(direct_height=height)
        frame = frame_from_state(anchor.physics_state, world, 1)
        owner = world._world._owner
        feet = 64 - height
        owner.observe_blocks(frame.body.stamp, {(0, feet - 1, z): STONE for z in range(2, 5)})
        frame = replace(frame, world=owner.view())
        points = ((.5, 64., .5), (.5, float(feet), 1.5), (.5, float(feet), 2.5))
        leg = StrictAdviceLeg(0, 'controlled_drop', profile.profile_id,
                             SurfaceNodeId(0, 0, 64, 0), SurfaceNodeId(0, 1, feet, 0))
        ground = ground_navigation.GroundNavigation()
        ground.set_route_advice(ground_navigation.GroundRouteAdvice(1, points, True, strict_legs=(leg,)))
        fallback = ground.prove_mixed_route_advice(frame, profiles=profiles,
            damage_budget=TaskDamageBudget(), state_anchor=None)
        self.assertIs(type(fallback.segments[0]), SurfaceControlledDropEdge)

        proof = ground.prove_mixed_route_advice(frame, profiles=profiles,
            damage_budget=TaskDamageBudget(), state_anchor=anchor)
        self.assertIs(proof.status, QueryStatus.FEASIBLE)
        self.assertFalse(proof.strict_legs)
        plan, = proof.traversal_plans
        self.assertEqual(plan.trajectory[0], anchor.physics_state)
        airborne = next(i for i, state in enumerate(plan.trajectory) if not state.on_ground)
        landed = next(i for i in range(airborne + 1, len(plan.trajectory))
                      if plan.trajectory[i].on_ground)
        before, after = plan.trajectory[landed - 1:landed + 1]
        self.assertTrue(plan.preserves_drop_landing(before, after))
        self.assertTrue(plan.preserves_drop_landing(before, replace(after, position=(.5, float(feet), 2.1))))
        self.assertFalse(plan.preserves_drop_landing(before, replace(after, position=(1.1, float(feet), 2.1))))
        end = landed + 2 if height == 1 else airborne + 1
        steps = [math.dist(a.position[::2], b.position[::2])
                 for a, b in zip(plan.trajectory, plan.trajectory[1:end])]
        self.assertTrue(all(max(a, b) >= .03 for a, b in zip(steps, steps[1:])))
        self.assertGreater(plan.trajectory[-1].position[2], 2.1)

    def test_known_oversized_group_keeps_sprint_and_real_walk_entry(self):
        from mc2p.motion_nav.actions.registry import action_spec
        from mc2p.motion_nav.flat_sprint import SPRINT_CALIBRATED_INERTIAL_SPEED, sprint_braking_distance

        _, frame, profiles, ground, leg = self.long_jump_advice()
        with patch.object(ground_navigation, 'prove_ground_polyline',
                          wraps=ground_navigation.prove_ground_polyline) as prove_walk:
            proof = ground.prove_mixed_route_advice(frame, profiles=profiles,
                damage_budget=TaskDamageBudget(), state_anchor=None)
        self.assertEqual(proof.status, QueryStatus.FEASIBLE)
        self.assertEqual(proof.strict_legs, (leg,))
        self.assertGreater(len(proof.segments), 8)
        self.assertGreater(proof.path[-1].position[2] - frame.body.position[2], 8.)
        checked = tuple(call.args[1] for call in prove_walk.call_args_list)
        self.assertEqual(len(checked), len(proof.segments) - 1)
        self.assertEqual(len(set(checked)), len(checked))

        end_z = proof.path[-1].position[2]
        goal_state = GoalState(Aabb(.1, .95, end_z-.4, .9, 1.05, end_z+.4), GoalSupport.SOLID,
                               frozenset({MovementMode.WALK}), frozenset({'standing'}), .4)
        request = SurfacePlanningRequest(1, 'advice/long', 'goal', 1, frame.session.value,
            proof.path[0].node_id, proof.path[-1].node_id, goal_state=goal_state,
            initial_resources=ResourceState((('food_points', 20.),)))
        with (patch('mc2p.motion_nav.route_validation.query_surface_walk_edge') as repeated,
              patch('mc2p.motion_nav.route_admission.query_surface_walk_edge') as admission_repeated):
            result = RouteAdmitter().admit_mixed_route_advice(proof, request, frame,
                ground_modes=profiles.ground_modes, remaining_damage_budget=TaskDamageBudget(),
                state_anchor=None)
        repeated.assert_not_called()
        admission_repeated.assert_not_called()
        self.assertIsNotNone(result.route, result)
        route = result.route.action_route
        action_index = proof.action_legs(route).index(leg)
        sprint, approach = route.actions[action_index - 2:action_index]
        self.assertIs(sprint.transition.mode, MovementMode.SPRINT)
        self.assertIs(approach.transition.mode, MovementMode.WALK)
        self.assertGreaterEqual(action_spec(approach).segment_path_length(approach), sprint_braking_distance())
        self.assertGreater(SPRINT_CALIBRATED_INERTIAL_SPEED,
                           route.actions[action_index].entry_window.maximum_speed_blocks_per_second)

    def test_landing_tail_unknown_rejects_the_whole_group_and_reports_the_cell(self):
        fixture, frame, profiles, ground, leg = self.long_jump_advice()
        fixture.unknown((0, 0, 15))
        frame = replace(frame, world=fixture.world.view())
        proof = ground.prove_mixed_route_advice(frame, profiles=profiles,
            damage_budget=TaskDamageBudget(), state_anchor=None)
        self.assertIs(proof.status, QueryStatus.NEEDS_INFORMATION)
        self.assertIn((0, 0, 15), proof.missing_cells)
        self.assertEqual(proof.failed_leg, leg)
        self.assertFalse(proof.strict_legs)
        self.assertEqual(proof.path[-1].position, (.5, 1., 7.5))

    def test_mixed_candidate_sprint_hands_off_with_forward_speed_to_walk_approach(self):
        from mc2p.contracts.behavior import BehaviorProfileV0
        from mc2p.motion_nav.flat_sprint import SPRINT_CALIBRATED_INERTIAL_SPEED, SPRINT_ENTRY_SPEED_TOLERANCE
        from tests.sim.backend import Scene
        from tests.sim.runner import Scenario, run

        _, _, _, ground, leg = self.long_jump_advice()
        points = ground.advice.points
        solids = {(x, 0, z): 'minecraft:grass_block' for x in range(-1, 2)
                  for z in (*range(-2, 11), *range(14, 25))}
        scenario = Scenario('sprint-to-long-jump-advice',
            Scene(solids, ((-2, 2), (-5, 5), (-3, 25))), points[0], points[-1], max_ticks=180)
        trace = []
        approach_speeds = {}

        def control(context):
            driver = context.driver
            if context.tick == 1:
                self.assertTrue(driver.update_route_advice('goal', 1, route_version=1,
                    points=points, reaches_destination=True, strict_legs=(leg,)))
            velocity = context.backend.state.velocity_blocks_per_tick
            approach_speeds[context.tick] = math.hypot(velocity[0], velocity[2]) * 20.
            driver.tick(BehaviorProfileV0(), context.clock[0] + 2_000_000_000)

        outcome = run(scenario, control_step=control, trace_sink=trace.append,
                      after_terminal_ticks=2)
        self.assertEqual((outcome.outcome, outcome.violations), ('success', []), outcome.reason)
        sprint_rows = [row for row in trace if row['applied_movement']['sprint']
                       and row['action_kind'] == 'WalkSegment' and row['action_index'] == 0]
        self.assertTrue(sprint_rows)
        first_walk = next(row for row in trace if row['applied_body_activity']
            and row['applied_body_activity']['action_index'] == 1
            and row['applied_movement']['forward'] > 0.)
        self.assertFalse(first_walk['applied_movement']['sprint'])
        speed = approach_speeds[first_walk['loop_tick']]
        self.assertGreater(speed, .6)
        self.assertLessEqual(speed, SPRINT_CALIBRATED_INERTIAL_SPEED + SPRINT_ENTRY_SPEED_TOLERANCE)
        takeoff, = (r for r in trace if r['applied_movement']['jump'] and not r['on_ground'])
        self.assertTrue(takeoff['applied_movement']['sprint'])
