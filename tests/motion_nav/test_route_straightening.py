"""T196: geometric shortcuts retain the ordinary surface-edge contracts."""
from dataclasses import replace
import json
from pathlib import Path
import math
import unittest
from unittest.mock import Mock, patch

from mc2p.motion_nav.known_map_planner import (
    SurfaceNode, SurfacePlanningRequest, SurfacePlanningStatus, SurfaceRouteCandidate,
    SurfaceWalkEdge, _walk_transition, seconds_to_planning_ticks,
)
from mc2p.motion_nav.movement_transition import MovementMode, ResourceState
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.route_validation import query_surface_walk_edge, replay_walk_validation_recipe
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.standing_regions import LineDecision, StandingRegions
from mc2p.motion_nav.support_surfaces import query_support_surfaces
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp
from tests.motion_nav.test_b07_surface_planning import flat_surface_world
from tests.motion_nav.test_b07_step_transition import frame
from mc2p.motion_nav.route_straightening import RouteStraighteningConfig, straighten_candidate


class RouteStraighteningTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))

    def fixture(self, dx=12, dz=12, *, cells=None, walls=()):
        world = flat_surface_world(max(dx, dz) + 4)
        if walls:
            world.observe_blocks(ObservationStamp(world.session, 2, 2, 'test-clock', 100_000_000),
                {p: BlockGeometry.full_cube('minecraft:stone') for p in walls})
        walk = self.profiles.ground_modes.require(MovementMode.WALK)
        if cells is None:
            cells = [(1, z) for z in range(1, dz+2)] + [(x, dz+1) for x in range(2, dx+2)]
        nodes = tuple(SurfaceNode(query_support_surfaces(world.view(), x, z, 1., 1.).surfaces[0])
                      for x, z in cells)
        edges = []
        for a, b in zip(nodes, nodes[1:]):
            status, deps = query_surface_walk_edge(world.view(), a.surface, b.surface)
            self.assertIs(status, QueryStatus.FEASIBLE)
            cost = math.dist(a.position, b.position)/walk.motion.maximum_speed_blocks_per_second
            edges.append(SurfaceWalkEdge(a.node_id, b.node_id, cost, deps,
                _walk_transition(walk.motion, cost, deps, mode_profile=walk)))
        request = SurfacePlanningRequest(1, 'straighten', 'goal', 1, world.session.value,
            nodes[0].node_id, nodes[-1].node_id,
            initial_resources=ResourceState((('food_points', 20.),)))
        candidate = SurfaceRouteCandidate(1, request.request_id, request.goal_id, 1,
            world.session.value, world.view().geometry_revision, request.start, request.goal,
            SurfacePlanningStatus.COMPLETE, nodes, tuple(edges), sum(e.cost_seconds for e in edges),
            tuple(sorted({p for e in edges for p in e.dependencies})), 0,
            initial_resources=request.initial_resources, ground_profile=walk.motion,
            ground_mode_profiles=(walk,), total_cost_ticks=sum(seconds_to_planning_ticks(e.cost_seconds) for e in edges))
        return candidate, request, frame(world, 2, nodes[0].position)

    def with_strict_jump(self, candidate, index):
        from mc2p.motion_nav.known_map_planner import SurfaceJumpUpEdge, _action_entry_window

        original = candidate.segments[index]
        first, second = candidate.path[index:index + 2]
        window = _action_entry_window(first, second, profile_id="window-test-jump",
            minimum_speed=0., maximum_speed=3., center_tolerance=.1,
            maximum_forward_offset=.1, maximum_backward_offset=.1,
            maximum_lateral_offset=.08, maximum_yaw_error_degrees=2.)
        # Only the immutable edge boundary is under test on this level fixture.
        edge = object.__new__(SurfaceJumpUpEdge)
        object.__setattr__(edge, "start", original.start)
        object.__setattr__(edge, "end", original.end)
        object.__setattr__(edge, "jump_edge", original)
        object.__setattr__(edge, "entry_window", window)
        segments = (*candidate.segments[:index], edge, *candidate.segments[index + 1:])
        return replace(candidate, segments=segments), edge

    def test_first_corner_ends_landing_reservation(self):
        for straight_legs in (1, 7):
            with self.subTest(straight_legs=straight_legs):
                corner = 2 + straight_legs
                cells = ([(1, z) for z in range(1, corner + 1)]
                         + [(2, corner), (3, corner), (3, corner + 1), (3, corner + 2)]
                         + [(x, corner + 2) for x in range(4, 8)])
                candidate, request, observed = self.fixture(cells=cells)
                candidate, air = self.with_strict_jump(candidate, 0)
                actual = straighten_candidate(candidate, request, observed.world)
                keep = min(straight_legs, 5)
                self.assertIs(actual.segments[0], air)
                self.assertEqual(actual.segments[1:keep + 1], candidate.segments[1:keep + 1])
                self.assertLess(actual.total_cost_seconds, candidate.total_cost_seconds)

    def test_aligned_approach_keeps_entry_distance_without_three_legs(self):
        cells = [(1, 1), (1, 2), (2, 2), (2, 3), (3, 3), (4, 3)]
        candidate, request, observed = self.fixture(cells=cells)
        candidate, air = self.with_strict_jump(candidate, len(candidate.segments) - 1)
        actual = straighten_candidate(candidate, request, observed.world)
        self.assertEqual(actual.segments[-2:], (candidate.segments[-2], air))
        self.assertLess(actual.total_cost_seconds, candidate.total_cost_seconds)

    def test_open_l_shortens_and_preserves_final_edge(self):
        c, r, f = self.fixture()
        actual = straighten_candidate(c, r, f.world)
        self.assertLess(actual.total_cost_seconds, c.total_cost_seconds*.8)
        self.assertEqual(actual.segments[-1], c.segments[-1])
        self.assertEqual(actual.path[-2:], c.path[-2:])
        self.assertEqual(len(actual.path), len({n.node_id for n in actual.path}))
        self.assertTrue(all(.999 <= math.dist(a.position,b.position) <= math.sqrt(2)+1e-9
                            for a,b in zip(actual.path,actual.path[1:])))
        a, b = actual.path[0].position, actual.path[-2].position
        for n in actual.path[:-1]:
            self.assertAlmostEqual((n.position[0]-a[0])*(b[2]-a[2]),
                                   (n.position[2]-a[2])*(b[0]-a[0]))

    def test_exhausted_budget_keeps_remaining_route(self):
        c, r, f = self.fixture()
        self.assertIs(straighten_candidate(c, r, f.world, RouteStraighteningConfig(
            maximum_line_checks=0)), c)
        # One probe proves the direct chord across the open L; the final leg stays.
        actual = straighten_candidate(c, r, f.world, RouteStraighteningConfig(maximum_line_checks=1))
        self.assertLess(actual.total_cost_seconds, c.total_cost_seconds)
        self.assertEqual(actual.segments[-1], c.segments[-1])

    def test_anchor_intervals_share_the_probe_budget(self):
        cells = ([(1, z) for z in range(1, 6)] + [(x, 5) for x in range(2, 6)]
                 + [(5, z) for z in range(6, 11)] + [(x, 10) for x in range(6, 11)])
        c, r, f = self.fixture(cells=cells)
        checks = Mock(return_value=True)
        # The sole probe proves the open L before the anchor; the suffix has no budget left.
        actual = straighten_candidate(c, r, f.world, RouteStraighteningConfig(
            maximum_line_checks=1), line_query=checks, anchor=8)
        self.assertEqual(checks.call_count, 1)
        self.assertLess(actual.total_cost_seconds, c.total_cost_seconds)
        self.assertEqual(actual.segments[4:], c.segments[8:])

    def test_anchor_keeps_real_and_hypothetical_chords_separate(self):
        cells = [(1, 1), (1, 2), (2, 2), (2, 3), (3, 3), (4, 3)]
        c, r, f = self.fixture(cells=cells)
        checks = Mock(return_value=True)
        actual = straighten_candidate(c, r, f.world, line_query=checks, anchor=2)
        self.assertEqual([(call.args[:2], call.kwargs['real_only']) for call in checks.call_args_list],
                         [((c.path[0].position, c.path[2].position), True),
                          ((c.path[2].position, c.path[4].position), False)])
        self.assertIn(c.path[2], actual.path)
        self.assertEqual(actual.segments[-1], c.segments[-1])

    def test_search_budget_also_bounds_long_diagonals(self):
        c,r,f = self.fixture(64,64)
        query = StandingRegions().bind_real(f.world)

        def probe(a, b, world, profile, height, margin, *, real_only):
            return query.line(a, b, .3, margin, profile, real_only=real_only) is LineDecision.ACCEPT

        checks = Mock(side_effect=probe)
        actual = straighten_candidate(c, r, f.world, standing_query=query, line_query=checks)
        self.assertEqual(checks.call_count, 1)
        self.assertLess(actual.total_cost_seconds, c.total_cost_seconds * .8)

    def test_straight_run_uses_no_probes(self):
        c, r, f = self.fixture(cells=[(1, z) for z in range(1, 13)])
        checks = Mock()
        self.assertIs(straighten_candidate(c, r, f.world, line_query=checks), c)
        checks.assert_not_called()

    def test_three_u_bends_cut_and_replay(self):
        from mc2p.motion_nav.route_admission import AdmissionStatus, RouteAdmitter

        layout = (Path('experiments/navigation-floating-wall-mazes-v1/layouts')
                  / 'maze_06_floating.json')
        walls = [(x, 2, z) for x, z in
                 json.loads(layout.read_text(encoding='utf-8'))['privileged_layout']['wall_columns']]
        cells = [
            (17, 9), (17, 10), (17, 11), (18, 11), (19, 11),
            (19, 12), (19, 13), (19, 14), (18, 14), (17, 14),
            (17, 15), (17, 16), (17, 17), (18, 17), (19, 17),
            (19, 18), (19, 19),
        ]
        c, r, f = self.fixture(22, 22, cells=cells, walls=walls)
        query = StandingRegions().bind_real(f.world)
        checks = Mock(side_effect=lambda a, b, world, profile, height, margin, *, real_only:
                      query.line(a, b, .3, margin, profile, real_only=real_only) is LineDecision.ACCEPT)
        actual = straighten_candidate(c, r, f.world, standing_query=query, line_query=checks)

        self.assertEqual(math.fsum(math.dist(a.position, b.position)
                                  for a, b in zip(c.path, c.path[1:])), 16.)
        legs = [(a.position, b.position) for a, b in zip(actual.path, actual.path[1:])]
        self.assertLessEqual(math.fsum(math.dist(a, b) for a, b in legs), 13.72)
        self.assertEqual({math.floor(max(a[2], b[2])) for a, b in legs
                          if a[0] != b[0] and a[2] != b[2]}, {11, 14, 17})
        print(f'\nThree U bends: {checks.call_count} shortcut probes')
        self.assertLessEqual(checks.call_count, 32)
        original_indices = {node.position: i for i, node in enumerate(c.path)}
        for call in checks.call_args_list:
            a, b = call.args[:2]
            self.assertGreater(original_indices[b] - original_indices[a], math.dist(a, b) + 1.e-9)
        admitted = RouteAdmitter().admit_surface(actual, f, expected_request_id=r.request_id,
            goal_id=r.goal_id, goal_revision=r.goal_revision, changed_cells=())
        self.assertIs(admitted.status, AdmissionStatus.ACCEPTED, admitted.reason)
        recipes = admitted.route.validation_plan.recipes
        self.assertEqual([(recipe.surface_edge.start_surface.position, recipe.surface_edge.end_surface.position)
                          for recipe in recipes if recipe.surface_edge is not None], legs)
        for recipe in recipes:
            self.assertIs(replay_walk_validation_recipe(recipe, f.world)[0], QueryStatus.FEASIBLE)

    def test_shortcut_dependencies_participate_in_admission(self):
        from mc2p.motion_nav.route_admission import RouteAdmitter, AdmissionReason
        c,r,f=self.fixture()
        actual=straighten_candidate(c,r,f.world)
        introduced=set(actual.dependencies)-set(c.dependencies)
        self.assertTrue(introduced)
        self.assertTrue(set(c.dependencies) - set(actual.dependencies))
        self.assertEqual(set(actual.dependencies), {p for e in actual.segments for p in e.dependencies})
        result=RouteAdmitter().admit_surface(actual,f,expected_request_id=r.request_id,
            goal_id=r.goal_id,goal_revision=r.goal_revision,changed_cells=(min(introduced),))
        self.assertIs(result.reason,AdmissionReason.ROUTE_DEPENDENCIES_CHANGED)

    def test_risk_costs_and_incomplete_are_unchanged(self):
        from types import SimpleNamespace
        c,r,f = self.fixture()
        for request in (SimpleNamespace(cost_recipe=object(),route_costs=None),
                        SimpleNamespace(cost_recipe=None,route_costs=object())):
            self.assertIs(straighten_candidate(c,request,f.world),c)
        for c in (replace(c,route_costs=object()), replace(c,status=SurfacePlanningStatus.NO_KNOWN_ROUTE)):
            self.assertIs(straighten_candidate(c,r,f.world),c)

    def test_wall_corner_pit_and_unknown_decline_without_waiting(self):
        from mc2p.motion_nav.world_model import WorldView, BlockGeometry
        c,r,f = self.fixture(2,2)
        # The only corner-cutting shortcut crosses column (2,2); the original
        # L remains on columns x=1 and z=3.
        for kind in ('wall','pit','unknown'):
            with self.subTest(kind=kind):
                facts = {(x,y,z):f.world.cell((x,y,z)) for x in range(-1,7)
                         for y in range(-1,4) for z in range(-1,7)}
                if kind == 'wall':
                    facts[(2,1,2)] = replace(facts[(2,0,2)],block=BlockGeometry.full_cube('minecraft:stone'))
                elif kind == 'pit':
                    facts[(2,0,2)] = replace(facts[(2,1,2)])
                else:
                    facts.pop((2,1,2),None)
                view=WorldView.detached(f.session,f.world.geometry_revision,f.world.evidence_revision,facts)
                actual=straighten_candidate(c,r,view)
                self.assertIs(actual,c)

    def test_clear_body_still_rejects_a_corner_without_margin(self):
        from mc2p.motion_nav.standing_regions import LineDecision, StandingRegions
        from mc2p.motion_nav.world_model import WorldView, BlockGeometry
        c,r,f=self.fixture(2,5)
        facts={(x,y,z):f.world.cell((x,y,z))for x in range(-1,10)
               for y in range(-1,4)for z in range(-1,10)}
        facts[(2,1,1)]=replace(facts[(2,0,1)],block=BlockGeometry.full_cube('minecraft:stone'))
        view=WorldView.detached(f.session,f.world.geometry_revision,f.world.evidence_revision,facts)
        a,b=c.path[0].position,c.path[-2].position
        query = StandingRegions().bind_real(view)
        self.assertIs(query.line(a,b,.3,0.,c.ground_profile), LineDecision.ACCEPT)
        self.assertIsNot(query.line(a,b,.3,.2,c.ground_profile), LineDecision.ACCEPT)
        actual = straighten_candidate(c, r, view)
        self.assertEqual(actual.path[1].position[0], a[0])
        self.assertLess(actual.total_cost_seconds, c.total_cost_seconds)

    def test_blocked_short_l_returns_original_candidate(self):
        c, r, f = self.fixture(2, 2, walls=((2, 1, 2),))
        self.assertIs(straighten_candidate(c, r, f.world), c)

    def test_strict_entry_tail_and_exit_prefix_stay_unchanged(self):
        from mc2p.motion_nav.actions.long_jump import SurfaceLongJumpEdge
        from mc2p.motion_nav.known_map_planner import (
            SurfaceJumpUpEdge, SurfaceControlledDropEdge, _action_entry_window,
        )
        # Isolate the action boundary: these strict wrappers expose the original
        # immutable cost/dependencies and never enter action admission.
        for edge_type in (SurfaceJumpUpEdge, SurfaceControlledDropEdge, SurfaceLongJumpEdge):
            for at_start in (False,True):
                with self.subTest(action=edge_type.__name__,at_start=at_start):
                    c,r,f=self.fixture(20,20)
                    middle=0 if at_start else len(c.segments)-1
                    original=c.segments[middle]
                    strict=object.__new__(edge_type)
                    object.__setattr__(strict,'start',original.start)
                    object.__setattr__(strict,'end',original.end)
                    object.__setattr__(strict,'jump_edge' if edge_type is SurfaceJumpUpEdge
                                       else 'air_edge',original)
                    first, second = c.path[middle:middle + 2]
                    window = _action_entry_window(first, second, profile_id="window-test-strict",
                        minimum_speed=0., maximum_speed=3., center_tolerance=.1,
                        maximum_forward_offset=.1, maximum_backward_offset=.1,
                        maximum_lateral_offset=.08, maximum_yaw_error_degrees=2.)
                    object.__setattr__(strict, 'entry_window', window)
                    c=replace(c,segments=c.segments[:middle]+(strict,)+c.segments[middle+1:])
                    actual=straighten_candidate(c,r,f.world)
                    self.assertIsNot(actual,c)
                    self.assertLess(actual.total_cost_seconds,c.total_cost_seconds)
                    idx=next(i for i,e in enumerate(actual.segments) if e is strict)
                    if at_start:
                        self.assertEqual(actual.segments[idx+1:idx+6],c.segments[middle+1:middle+6])
                    else:
                        self.assertEqual(actual.segments[idx-1],c.segments[middle-1])

    def test_planning_worker_returns_straightened_route(self):
        from mc2p.motion_nav import planner_worker
        from mc2p.motion_nav.known_map_planner import KnownMapBounds, KnownMapSnapshot
        from mc2p.motion_nav.world_model import WorldView

        raw, request, frame = self.fixture()
        bounds = KnownMapBounds(-2, 20, 0, 3, -2, 20, True)
        world = frame.world
        detached = WorldView.detached(world.session, world.geometry_revision,
            world.evidence_revision, dict(world.known_cells((-2, 20, -2, 4, -2, 20))))
        snapshot = KnownMapSnapshot(detached, bounds)
        job = planner_worker._PlanningJob(
            snapshot, raw.ground_profile, raw.ground_mode_profiles[0],
            self.profiles.action_profiles, request,
        )
        def plan(*args, shape_candidate, **kwargs):
            return shape_candidate(raw)

        with patch.object(planner_worker, 'plan_known_surface_snapshot', side_effect=plan):
            result = planner_worker._execute_job(job)
        self.assertEqual(result, straighten_candidate(raw, request, frame.world))
        self.assertLess(result.total_cost_seconds, raw.total_cost_seconds)

    def test_admission_and_validation_replay(self):
        from mc2p.motion_nav.route_admission import RouteAdmitter, AdmissionStatus
        c,r,f = self.fixture()
        c = straighten_candidate(c,r,f.world)
        admitted = RouteAdmitter().admit_surface(c,f,expected_request_id=r.request_id,
            goal_id=r.goal_id,goal_revision=r.goal_revision,changed_cells=())
        self.assertIs(admitted.status,AdmissionStatus.ACCEPTED,admitted.reason)
        for recipe in admitted.route.validation_plan.recipes:
            self.assertIs(replay_walk_validation_recipe(recipe,f.world)[0],QueryStatus.FEASIBLE)
        from mc2p.motion_nav.action_route_executor import ActionRouteExecutor
        from mc2p.motion_nav.execution_supervisor import ExecutionSupervisor
        from mc2p.motion_nav.route_body_controller import RouteControl
        executor=ActionRouteExecutor(c.ground_profile,self.profiles.action_profiles)
        executor.start(admitted.route.action_route,f)
        control=RouteControl(admitted.route,executor)
        supervisor=ExecutionSupervisor()
        supervisor._route=control
        for leg in admitted.route.validation_plan.action_plans[0].legs:
            recipe=admitted.route.validation_plan.recipe(leg.recipe_ref)
            changed=recipe.dependencies[0]
            validation=supervisor._validate_routes(replace(f,changed_cells=(changed,)))
            self.assertNotEqual(validation.incumbent.disposition.value,'stop')

    def test_slopes_still_form_one_sprint_run_with_walk_tail(self):
        from mc2p.motion_nav.flat_sprint import annotate_sprint_candidate
        for dx,dz in ((20,20),(12,36),(14,49),(5,37),(36,37)):
            with self.subTest(slope=(dx,dz)):
                c,r,f = self.fixture(dx+1,dz)
                c = straighten_candidate(c,r,f.world)
                f = replace(f,body=replace(f.body,food_points=20))
                annotated=annotate_sprint_candidate(c,r,f,self.profiles.ground_modes)
                modes=[e.transition.mode for e in annotated.segments]
                self.assertIn(MovementMode.SPRINT,modes)
                self.assertIs(modes[-1],MovementMode.WALK)
                self.assertEqual(sum(a is not b for a,b in zip(modes,modes[1:])),1)


if __name__ == '__main__':
    unittest.main()
