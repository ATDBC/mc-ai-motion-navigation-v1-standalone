"""Versioned route advice keeps exact geometry and knowledge semantics."""
from dataclasses import replace
from itertools import pairwise
import json
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.exploration_search import decode_fact
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.flat_sprint import (
    SPRINT_CALIBRATED_INERTIAL_SPEED, SPRINT_SUBBLOCK_DESCENT_INERTIAL_SPEED,
    sprint_braking_distance,
)
from mc2p.motion_nav.ground_navigation import GroundNavigation, GroundRouteAdvice, prove_ground_polyline
from mc2p.motion_nav.known_map_planner import SurfacePlanningRequest
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.route_admission import RouteAdmitter
from mc2p.motion_nav.route_validation import GroundCapabilityIdentity, replay_walk_validation_recipe
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.support_surfaces import query_support_surfaces
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, ObservationStamp, WorldSessionId, WorldView
from tests.motion_nav.test_fixed_route_walk import profile
from tests.motion_nav.test_navigation_session import _InlinePlanner, _ground_anchor, _source
from tests.motion_nav.exploration_fixtures import Fixture, STONE


POINTS = ((.37, 1., .68), (.37, 1., 4.5), (4.5, 1., 4.5))
UNKNOWN = (3, 2, 4)


def goal(point):
    x, y, z = point
    return GoalState(Aabb(x-.5, y-.08, z-.5, x+.5, y+.08, z+.5),
        GoalSupport.SOLID, frozenset({MovementMode.WALK}), frozenset({'standing'}), .6)


class SuggestedSegmentTests(unittest.TestCase):
    def fixture(self):
        fixture = Fixture((x, z) for x in range(-2, 10) for z in range(-2, 10))
        return fixture

    def blocked_diagonal_fixture(self):
        fixture = self.fixture()
        fixture.blocks({(2, 1, 3): STONE, (3, 1, 3): STONE})
        return fixture

    def frame(self, fixture, position=POINTS[0]):
        body = fixture.body(x=position[0], y=position[1], z=position[2])
        return NavigationFrame(fixture.session, body, fixture.world.view(), 'test')

    def session(self, fixture):
        current = self.frame(fixture)
        session = NavigationSession('suggested-segment',
            NavigationSessionProfiles(profile(), ActionProfiles({})),
            route_admitter=RouteAdmitter(rolling_ground=True),
            planner_worker=_InlinePlanner(hold_first=True), clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close)
        session.bind_source(_source())
        session.start_goal('destination', 1, goal(POINTS[-1]), current,
            planning_policy=GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE)
        session.update_route_advice('destination', 1, route_version=1,
                                    points=POINTS, reaches_destination=True)
        return session, current

    def test_known_advice_ends_at_its_boundary_without_advancing_the_goal(self):
        ground = GroundNavigation()
        ground.set_route_advice(GroundRouteAdvice(1, POINTS, False))
        legs, status, missing = ground.prove_route_advice(self.frame(self.blocked_diagonal_fixture()))
        self.assertIs(status, QueryStatus.FEASIBLE, missing)
        self.assertEqual(tuple(leg[1] for leg in legs), POINTS[1:])
        self.assertFalse(ground.advice.reaches_destination)

    def test_proof_joins_the_farthest_point_past_a_distant_corner(self):
        points = ((.5, 1., .5), (.5, 1., 2.5), (2.5, 1., 2.5), (2.5, 1., 4.5))
        ground = GroundNavigation()
        ground.set_route_advice(GroundRouteAdvice(2, points, False))
        current = self.frame(self.fixture(), points[0])
        legs, status, missing = ground.prove_route_advice(current)
        self.assertIs(status, QueryStatus.FEASIBLE)
        self.assertEqual(missing, ())
        self.assertEqual(tuple(leg[1] for leg in legs), (points[-1],))

    def test_proof_keeps_the_corner_when_the_diagonal_hits_a_wall(self):
        points = ((.5, 1., .5), (.5, 1., 1.5), (3.5, 1., 1.5))
        fixture = self.fixture()
        fixture.blocks({(1, 1, 0): STONE, (1, 2, 0): STONE})
        current = self.frame(fixture, points[0])
        ground = GroundNavigation()
        ground.set_route_advice(GroundRouteAdvice(2, points, False))
        expected = prove_ground_polyline(current.world, points)
        self.assertIs(expected[1], QueryStatus.FEASIBLE)
        self.assertEqual(ground.prove_route_advice(current), expected)

    def test_proof_joins_a_nearer_vertex_when_wall_blocks_the_direct_chord(self):
        points = ((.5, 1., .5), (.5, 1., 2.5), (2.5, 1., 2.5), (2.5, 1., 4.5), (4.5, 1., 4.5))
        fixture = self.fixture()
        fixture.blocks({(3, 1, 3): STONE, (3, 2, 3): STONE})
        current = self.frame(fixture, points[0])
        ground = GroundNavigation()
        ground.set_route_advice(GroundRouteAdvice(2, points, False))
        legs, status, missing = ground.prove_route_advice(current)
        self.assertIs(status, QueryStatus.FEASIBLE, missing)
        self.assertEqual(tuple(leg[1] for leg in legs), points[-2:])

    def test_proof_never_skips_a_height_change(self):
        points = ((.5, 1., .5), (.5, 2., 1.5), (2.5, 1., 1.5))
        current = self.frame(self.fixture(), points[0])
        ground = GroundNavigation()
        ground.set_route_advice(GroundRouteAdvice(2, points, False))
        expected = prove_ground_polyline(current.world, points)
        self.assertFalse(expected[0])
        self.assertEqual(ground.prove_route_advice(current), expected)

    def test_proof_preserves_partial_geometry_on_the_original_first_leg(self):
        points = ((.5, 1., .5), (.5, 1., 3.5), (2.5, 1., 3.5), (2.5, 1., 4.5), (4.5, 1., 4.5))
        fixture = self.fixture()
        fixture.blocks({(0, 1, 2): BlockGeometry(
            'minecraft:stone', 'boxes', (Aabb(0., 0., 0., .1, .5, 1.),))})
        current = self.frame(fixture, points[0])
        ground = GroundNavigation()
        ground.set_route_advice(GroundRouteAdvice(2, points, False))
        expected = prove_ground_polyline(current.world, points)
        self.assertIs(expected[1], QueryStatus.FEASIBLE)
        self.assertEqual(ground.prove_route_advice(current), expected)

    def test_replayed_corner_handoffs_and_corridor_turnarounds(self):
        path = Path(__file__).with_name('t275b_suggestion_replays.json')
        cases = json.loads(path.read_text(encoding='utf-8'))
        shortcuts = {'maze_01': 57, 'maze_05': 118, 'scatter-15-s1': 297}
        furthest = {'maze_01': 3, 'maze_05': 3, 'scatter-15-s1': 2}
        self.assertEqual({c['scene']: c['frame'] for c in cases if c['expected_shortcut']}, shortcuts)
        self.assertEqual(sum(not c['expected_shortcut'] for c in cases), 8)
        for case in cases:
            with self.subTest(scene=case['scene'], frame=case['frame']):
                session = WorldSessionId(case['scene'])
                sequence = case['observation']
                stamp = ObservationStamp(session, sequence, sequence, 'replay', 0)
                facts = {tuple(cell): decode_fact(value, stamp)
                         for value, cells in case['geometry'] for cell in cells}
                world = WorldView.detached(session, 0, 0, facts)
                body = tuple(case['body'])
                frame = SimpleNamespace(body=SimpleNamespace(position=body), world=world)
                ground = GroundNavigation()
                ground.set_route_advice(GroundRouteAdvice(
                    1, tuple(tuple(p) for p in case['points']), False))
                remaining = tuple(tuple(p) for p in case['remaining'])
                original, status, missing = prove_ground_polyline(world, remaining)
                self.assertIs(status, QueryStatus.FEASIBLE, missing)
                self.assertEqual(original[0][1], remaining[1])
                legs, status, missing = ground.prove_route_advice(frame)
                self.assertIs(status, QueryStatus.FEASIBLE, missing)
                if not ground.advice_proof_limited:
                    self.assertEqual(legs[-1][1], original[-1][1])
                approach = case['approach']
                incoming = (body[0] - approach[0], body[2] - approach[2])
                target = legs[0][1]
                outgoing = (target[0] - body[0], target[2] - body[2])
                cosine = math.fsum(a*b for a, b in zip(incoming, outgoing)) / (
                    math.hypot(*incoming) * math.hypot(*outgoing))
                if case['expected_shortcut']:
                    self.assertEqual(target, remaining[furthest[case['scene']]])
                    attached = (body, *(leg[1] for leg in legs))
                    self.assertNotIn(remaining[1], attached)
                    self.assertLess(sum(math.dist(a, b) for a, b in pairwise(attached)),
                                    sum(math.dist(a, b) for a, b in pairwise(remaining)))
                else:
                    self.assertLess(cosine, -.5)
                    if case['scene'] == 'maze_08':
                        self.assertEqual(target, remaining[2])

    def test_missing_leg_preserves_proved_prefix_and_reports_exact_missing_cells(self):
        fixture = self.blocked_diagonal_fixture()
        fixture.unknown(UNKNOWN)
        current = self.frame(fixture)
        ground = GroundNavigation()
        ground.set_route_advice(GroundRouteAdvice(2, POINTS, False))
        legs, status, missing = ground.prove_route_advice(current)
        self.assertIs(status, QueryStatus.NEEDS_INFORMATION)
        self.assertEqual(legs[0][1], POINTS[1])
        self.assertLess(legs[-1][1][0], UNKNOWN[0])
        self.assertIn(UNKNOWN, missing)
        self.assertEqual(ground.progress.local_missing, missing)

    def test_known_obstruction_is_distinct_from_missing_information(self):
        fixture = self.blocked_diagonal_fixture()
        fixture.blocks({(3, 1, 4): STONE})
        ground = GroundNavigation()
        ground.set_route_advice(GroundRouteAdvice(2, POINTS, False))
        legs, status, missing = ground.prove_route_advice(self.frame(fixture))
        self.assertIs(status, QueryStatus.BLOCKED)
        self.assertEqual(legs[0][1], POINTS[1])
        self.assertLess(legs[-1][1][0], 3.)
        self.assertEqual(missing, ())

    def test_admission_preserves_polyline_and_body_start_without_grid_docking(self):
        fixture = self.fixture()
        fixture.blocks({(3, 1, 3): STONE, (3, 2, 3): STONE})
        session, current = self.session(fixture)
        session._advance_route_advice(current, _ground_anchor(current), InputApplicationLedger())
        self.assertIsNone(session._request)
        route = session.active_route
        self.assertIsNotNone(route)
        self.assertEqual(tuple((p.x, p.y, p.z) for p in route.fixed_route.points), POINTS)
        self.assertEqual(len(route.validation_plan.action_plans[0].legs), 2)
        for recipe in route.validation_plan.recipes:
            self.assertIs(replay_walk_validation_recipe(recipe, current.world)[0], QueryStatus.FEASIBLE)

    def test_suggestion_resampling_keeps_the_off_axis_body_connection(self):
        sparse = ((.5, 1., .5), (.5, 1., 7.5), (7.5, 1., 7.5))
        dense = (
            (.5, 1., .5), (.5, 1., 1.5), (.5, 1., 2.5), (.5, 1., 3.5),
            (.5, 1., 4.5), (.5, 1., 5.5), (.5, 1., 6.5), (.5, 1., 7.5),
            (1.5, 1., 7.5), (2.5, 1., 7.5), (3.5, 1., 7.5), (4.5, 1., 7.5),
            (5.5, 1., 7.5), (6.5, 1., 7.5), (7.5, 1., 7.5),
        )
        body = (.75, 1., .8)
        current = self.frame(self.fixture(), body)
        results = []
        for points in (sparse, dense):
            ground = GroundNavigation()
            ground.set_route_advice(GroundRouteAdvice(3, points, False))
            legs, status, missing = ground.prove_route_advice(current)
            self.assertIs(status, QueryStatus.FEASIBLE, missing)
            proved = (body, *(leg[1] for leg in legs))
            route, _ = self.admit_polyline(current, proved, proved_legs=legs)
            modes = [action.transition.mode for action in route.action_route.actions]
            results.append((proved, legs, modes))
        self.assertEqual(results[0][0][0], body)
        self.assertLess(results[0][0][-1][0], sparse[-1][0])
        self.assertGreater(results[0][0][-1][0], sparse[-2][0])
        self.assertEqual(results[0][2], [MovementMode.SPRINT, MovementMode.WALK])
        self.assertEqual(results[0], results[1])

    def test_single_leg_keeps_existing_direct_sprint_geometry_and_proofs(self):
        from tests.motion_nav.test_d060_terminal_node_exact_proof import _world
        from tests.motion_nav.test_b07_step_transition import frame
        from tests.motion_nav.test_d064_ground_direct_handoff import _request
        profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
        current = frame(_world(64, 16), 64, (.5, -60., 1.5))
        request = _request(current.world)
        ground = GroundNavigation()
        ground.set_route_advice(GroundRouteAdvice(3, (current.body.position, (.5, -60., 7.5)), True))
        legs, status, _ = ground.prove_route_advice(current)
        self.assertIs(status, QueryStatus.FEASIBLE)
        options = dict(ground_profile=profiles.ground, ground_modes=profiles.ground_modes,
                       capability_identity=GroundCapabilityIdentity.from_profile(profiles.ground))
        admitter = RouteAdmitter()
        direct = admitter.admit_ground_direct(request, current, **options)
        suggested = admitter.admit_ground_polyline(request, current, legs, **options)
        for a, b in zip(direct.route.action_route.actions, suggested.route.action_route.actions, strict=True):
            self.assertEqual(a.transition.mode, b.transition.mode)
            self.assertEqual(a.fixed_route.points, b.fixed_route.points)
        for recipe in suggested.route.validation_plan.recipes:
            self.assertIs(replay_walk_validation_recipe(recipe, current.world)[0], QueryStatus.FEASIBLE)

    def test_sprint_entry_speed_for_direct_and_suggested_routes(self):
        from tests.motion_nav.test_b07_step_transition import frame
        from tests.motion_nav.test_d060_terminal_node_exact_proof import _world
        from tests.motion_nav.test_d064_ground_direct_handoff import _request

        profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
        world = _world(64, 16)
        request = _request(world, goal_z=9)
        options = dict(ground_profile=profiles.ground, ground_modes=profiles.ground_modes,
                       capability_identity=GroundCapabilityIdentity.from_profile(profiles.ground))
        admitter = RouteAdmitter()
        for speed, expected_modes in (
            (3.06433583, [MovementMode.SPRINT, MovementMode.WALK]),
            (3.27, [MovementMode.SPRINT, MovementMode.WALK]),
            (SPRINT_SUBBLOCK_DESCENT_INERTIAL_SPEED + .01, [MovementMode.WALK]),
        ):
            current = frame(world, 64, (.5, -60., 1.5), velocity=(0., 0., speed))
            current = replace(current, body=replace(current.body, is_sprinting=True))
            ground = GroundNavigation()
            ground.set_route_advice(GroundRouteAdvice(3, (current.body.position, (.5, -60., 9.5)), True))
            legs, status, missing = ground.prove_route_advice(current)
            self.assertIs(status, QueryStatus.FEASIBLE, missing)
            for path, result in (
                ('direct', admitter.admit_ground_direct(request, current, **options)),
                ('suggested', admitter.admit_ground_polyline(request, current, legs, **options)),
            ):
                with self.subTest(speed=speed, path=path):
                    self.assertIsNotNone(result.route, result.reason)
                    self.assertEqual([action.transition.mode for action in result.route.action_route.actions],
                                     expected_modes)

    def admit_polyline(self, current, points, *, proved_legs=None, allow_sprint=True):
        if proved_legs is None:
            # The admission tests supply per-leg proofs to preserve their intended
            # sample spacing before testing sprint grouping and validation recipes.
            proved_legs, status, missing = prove_ground_polyline(current.world, points)
            self.assertIs(status, QueryStatus.FEASIBLE, missing)
            self.assertEqual(len(proved_legs), len(points) - 1)
        profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
        x, y, z = points[0]
        start_surface = query_support_surfaces(current.world, math.floor(x), math.floor(z), y, y).surfaces[0]
        request = SurfacePlanningRequest(
            1, 'polyline', 'goal', 3, current.session.value,
            start_surface.node_id, proved_legs[-1][0].node_id,
            goal_state=goal(points[-1]))
        admitted = RouteAdmitter().admit_ground_polyline(
            request, current, proved_legs, ground_profile=profiles.ground,
            ground_modes=profiles.ground_modes, allow_sprint=allow_sprint,
            capability_identity=GroundCapabilityIdentity.from_profile(profiles.ground))
        self.assertIsNotNone(admitted.route, admitted.reason)
        return admitted.route, proved_legs

    def assert_polyline_recipes_replay(self, route, world, points, proved_legs):
        recipes = {recipe.recipe_id: recipe for recipe in route.validation_plan.recipes}
        recovered = [points[0]]
        original = {point: deps for _, point, deps in proved_legs}
        for action, plan in zip(route.action_route.actions, route.validation_plan.action_plans, strict=True):
            action_points = tuple((p.x, p.y, p.z) for p in action.fixed_route.points)
            self.assertEqual(recovered[-1], action_points[0])
            for index, binding in enumerate(plan.legs):
                start, end = action_points[index:index + 2]
                recipe = recipes[binding.recipe_ref]
                args = recipe.standable_connection
                self.assertEqual((args.connection_from, args.position), (start, end))
                if start in points and end in original:
                    self.assertEqual(recipe.dependencies, original[end])
                self.assertAlmostEqual(binding.end_progress_blocks - binding.start_progress_blocks,
                                       math.dist(start, end))
                self.assertTrue(set(recipe.dependencies).issubset(action.dependencies))
                recovered.append(end)
        self.assertEqual(tuple(point for point in recovered if point in points), points)
        for recipe in recipes.values():
            self.assertIs(replay_walk_validation_recipe(recipe, world)[0], QueryStatus.FEASIBLE)

    def test_straight_run_sprint_and_completion_are_sampling_invariant(self):
        current = self.frame(self.fixture(), (.5, 1., -.5))
        end = (.5, 1., 8.5)
        completion = None
        for count in (1, 4, 15):
            with self.subTest(count=count):
                # Small representational noise does not create turns.
                points = (current.body.position, *(
                    (.5 + (-1)**index * 1.e-11, 1., -.5 + 9. * index / count)
                    for index in range(1, count)), end)
                route, proved_legs = self.admit_polyline(current, points)
                actions = route.action_route.actions
                self.assertEqual([action.transition.mode for action in actions],
                                 [MovementMode.SPRINT, MovementMode.WALK])
                cut = actions[0].fixed_route.points[-1]
                self.assertAlmostEqual(cut.x, .5)
                self.assertAlmostEqual(cut.z, end[2] - sprint_braking_distance())
                region_recipe = route.validation_plan.recipes[-1].standable_region
                self.assertEqual(region_recipe.connection_from, points[0])
                if completion is None:
                    completion = region_recipe.expected_region
                self.assertEqual(region_recipe.expected_region, completion)
                self.assert_polyline_recipes_replay(route, current.world, points, proved_legs)

    def test_body_offset_is_measured_against_the_whole_sprint_run(self):
        for offset, modes, incoming in (
                (.007, [MovementMode.SPRINT, MovementMode.WALK], 0),
                (.2, [MovementMode.WALK, MovementMode.SPRINT, MovementMode.WALK], 1)):
            with self.subTest(offset=offset):
                points = ((.5 + offset, 1., .5), (.5, 1., 1.5),
                          (.5, 1., 4.5), (.5, 1., 8.5))
                current = self.frame(self.fixture(), points[0])
                route, proved_legs = self.admit_polyline(current, points)
                self.assertEqual([action.transition.mode for action in route.action_route.actions], modes)
                self.assertEqual(route.validation_plan.recipes[-1].standable_region.connection_from,
                                 points[incoming])
                self.assert_polyline_recipes_replay(route, current.world, points, proved_legs)

    def test_small_adjacent_offsets_cannot_accumulate_into_one_sprint_run(self):
        points = ((.5, 1., .5), (.54, 1., 2.5), (.58, 1., 4.5),
                  (.54, 1., 6.5), (.5, 1., 8.5))
        current = self.frame(self.fixture(), points[0])
        route, proved_legs = self.admit_polyline(current, points)
        self.assertEqual(route.validation_plan.recipes[-1].standable_region.connection_from,
                         points[2])
        self.assert_polyline_recipes_replay(route, current.world, points, proved_legs)

    def test_collinear_reversal_breaks_sprint_run(self):
        points = ((.5, 1., .5), (.5, 1., 7.5), (.5, 1., 2.5))
        current = self.frame(self.fixture(), points[0])
        route, proved_legs = self.admit_polyline(current, points)
        first = route.action_route.actions[0]
        self.assertIs(first.transition.mode, MovementMode.SPRINT)
        self.assertAlmostEqual(first.fixed_route.points[-1].z, 7.5 - sprint_braking_distance())
        self.assertEqual(route.validation_plan.recipes[-1].standable_region.connection_from,
                         points[1])
        self.assert_polyline_recipes_replay(route, current.world, points, proved_legs)

    def test_braking_cut_at_original_endpoint_keeps_original_legs(self):
        points = ((.5, 1., .5), (.5, 1., 3.5), (.5, 1., 6.5), (.5, 1., 8.5))
        current = self.frame(self.fixture(), points[0])
        with patch('mc2p.motion_nav.flat_sprint.sprint_braking_distance', return_value=2.):
            route, proved_legs = self.admit_polyline(current, points)
        actions = route.action_route.actions
        self.assertEqual([action.transition.mode for action in actions],
                         [MovementMode.SPRINT, MovementMode.WALK])
        self.assertEqual([len(action.fixed_route.points) for action in actions], [3, 2])
        self.assertEqual(actions[0].fixed_route.points[-1].z, 6.5)
        self.assert_polyline_recipes_replay(route, current.world, points, proved_legs)

    def test_turn_breaks_straight_run_before_braking(self):
        points = ((.5, 1., .5), (.5, 1., 3.5), (.5, 1., 7.5), (3.5, 1., 7.5), (7.5, 1., 7.5))
        current = self.frame(self.fixture(), points[0])
        route, proved_legs = self.admit_polyline(current, points)
        actions = route.action_route.actions
        self.assertEqual([action.transition.mode for action in actions],
                         [MovementMode.SPRINT, MovementMode.WALK] * 2)
        self.assertAlmostEqual(actions[0].fixed_route.points[-1].z, 7.5 - sprint_braking_distance())
        self.assertAlmostEqual(actions[2].fixed_route.points[-1].x, 7.5 - sprint_braking_distance())
        self.assertEqual(route.validation_plan.recipes[-1].standable_region.connection_from, points[2])
        self.assert_polyline_recipes_replay(route, current.world, points, proved_legs)

    def test_vertical_leg_breaks_straight_run(self):
        fixture = self.fixture()
        fixture.air(*((x, 0, z) for x in range(-1, 2) for z in range(4)))
        points = ((.5, 0., .5), (.5, 0., 3.5), (.5, 1., 4.5), (.5, 1., 7.5))
        current = self.frame(fixture, points[0])
        # Supply the receiver's verified-leg input. The live suggestion prover
        # currently declines different heights before reaching admission.
        proved_legs = []
        for x, y, z in points[1:]:
            surface = query_support_surfaces(current.world, int(x), int(z), y, y).surfaces[0]
            proved_legs.append((surface, (x, y, z), surface.dependencies))
        route, _ = self.admit_polyline(current, points, proved_legs=tuple(proved_legs))
        actions = route.action_route.actions
        self.assertTrue(all(action.transition.mode is MovementMode.WALK for action in actions))
        self.assertEqual(route.validation_plan.recipes[-1].standable_region.connection_from, points[2])

    def test_sprint_entry_inertia_uses_actual_first_action(self):
        points = ((.5, 1., .5), (.5, 1., 4.5), (.5, 1., 8.5))
        current = self.frame(self.fixture(), points[0])
        current = replace(current, body=replace(current.body, is_sprinting=True))
        for allow_sprint, first_mode, inertia in (
                (True, MovementMode.SPRINT, False), (False, MovementMode.WALK, True)):
            with self.subTest(allow_sprint=allow_sprint):
                route, _ = self.admit_polyline(current, points, allow_sprint=allow_sprint)
                first = route.action_route.actions[0]
                self.assertIs(first.transition.mode, first_mode)
                self.assertEqual(first.fixed_route.sprint_entry_inertia, inertia)

    def test_missing_information_does_not_launch_graph_search(self):
        fixture = self.blocked_diagonal_fixture()
        fixture.unknown(UNKNOWN)
        session, current = self.session(fixture)
        session.update_route_advice('destination', 1, route_version=2,
                                    points=POINTS, reaches_destination=False)
        session._advance_route_advice(current, _ground_anchor(current), InputApplicationLedger())
        self.assertIsNone(session._request)
        self.assertEqual(session.route_advice_progress.reason, 'ground_segment_requires_information')
        self.assertLess(session.ground_progress.accepted_position[0], UNKNOWN[0])
        self.assertIn(UNKNOWN, session.ground_progress.local_missing)

    def test_known_blockage_returns_wait_for_the_same_destination(self):
        fixture = self.blocked_diagonal_fixture()
        fixture.blocks({(3, 1, 4): STONE})
        session, current = self.session(fixture)
        session._advance_route_advice(current, _ground_anchor(current), InputApplicationLedger())
        self.assertEqual(session.route_advice_progress.goal_revision, 1)
        self.assertEqual(session.route_advice_progress.reason, 'route_advice_blocked')
        self.assertIsNone(session._request)
        self.assertFalse(session.planning_in_progress)

    def test_newly_proved_legs_are_offered_as_successor_to_incumbent(self):
        fixture = self.blocked_diagonal_fixture()
        fixture.unknown(UNKNOWN)
        session, current = self.session(fixture)
        session.update_route_advice('destination', 1, route_version=2,
                                    points=POINTS[:2], reaches_destination=False)
        ledger = InputApplicationLedger()
        session._advance_route_advice(current, _ground_anchor(current), ledger)
        incumbent = session._supervisor.incumbent_route
        fixture.air(UNKNOWN)
        current = self.frame(fixture, (.37, 1., 4.35))
        session.update_route_advice('destination', 1, route_version=3,
                                    points=POINTS, reaches_destination=True)
        with patch.object(session._supervisor, 'offer_route', wraps=session._supervisor.offer_route) as offer:
            session._advance_route_advice(current, _ground_anchor(current), ledger)
        offer.assert_called_once()
        self.assertIs(session._supervisor.incumbent_route, incumbent)
        self.assertTrue(session._supervisor.has_pending_route)
        self.assertEqual(session.ground_progress.accepted_position, POINTS[-1])
        self.assertEqual(session._supervisor.route.route.fixed_route.points[0].z, 4.35)

    def completed_prefix(self):
        fixture = self.blocked_diagonal_fixture()
        fixture.unknown(UNKNOWN)
        session, current = self.session(fixture)
        session.update_route_advice('destination', 1, route_version=2,
                                    points=POINTS[:2], reaches_destination=False)
        ledger = InputApplicationLedger()
        session._advance_route_advice(current, _ground_anchor(current), ledger)
        completion = session.active_route.action_route.actions[-1].fixed_route.execution_contract.completion_region
        current = self.frame(fixture, (.4, 1., 4.3))
        self.assertTrue(completion.contains(current.body.position))
        session.update_route_advice('destination', 1, route_version=3,
                                    points=POINTS, reaches_destination=False)
        return fixture, session, current, ledger, completion

    def test_completed_vertex_remains_available_to_the_proof(self):
        _, session, current, _, completion = self.completed_prefix()
        ground = session._ground_navigation
        remaining, _ = ground._route_advice_window(current.body.position)
        self.assertEqual(remaining, (current.body.position, *POINTS))

    def test_completed_prefix_with_missing_next_leg_enters_information_wait(self):
        _, session, current, ledger, _ = self.completed_prefix()
        # The completed prefix has already released its body owner.
        session._supervisor._route = None
        session._advance_route_advice(current, _ground_anchor(current), ledger)
        self.assertEqual(session.route_advice_progress.reason, 'ground_segment_requires_information')
        self.assertIn(UNKNOWN, session.report.missing_cells)
        self.assertIn(UNKNOWN, session.ground_progress.local_missing)


if __name__ == '__main__':
    unittest.main()
