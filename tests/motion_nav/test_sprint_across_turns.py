"""T201: optional Sprint across ordinary flat-ground turns."""
from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace
import math
import unittest
from unittest.mock import patch

from mc2p.motion_nav import flat_sprint, rolling_ground_route as rolling
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor, ActionRouteState
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.fixed_route import FixedRouteConfig
from mc2p.motion_nav.ground_modes import NavigationUrgency
from mc2p.motion_nav.known_map_planner import (
    SurfaceNode, SurfaceWalkEdge, SurfaceRouteCandidate, SurfacePlanningStatus,
    _walk_transition, seconds_to_planning_ticks,
)
from mc2p.motion_nav.movement_transition import MovementMode, ResourceState
from mc2p.motion_nav.online_motion import project_movement_command
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.route_admission import RouteAdmitter, AdmissionStatus
from mc2p.motion_nav.route_validation import query_surface_walk_edge
from mc2p.motion_nav.support_surfaces import query_support_surfaces
from tests.motion_nav.test_corner_without_release import (
    ACTION_CASES, GROUND_CASES, STONE, corner_scene, frame, profiles,
)
from mc2p.motion_nav.world_model import WorldKnowledge, ObservationStamp
from tests.motion_nav import test_d147_sprint_annotation as annotation
from tests.sim import runner
from tests.sim.backend import CalculatorBackend, Scene


RESULTS = []


def candidate_for_points(backend, points):
    """Admit a specified, individually proved shape through production admission."""
    loaded = profiles()
    mode = loaded.ground_modes.require(MovementMode.WALK)
    world = backend.truth.view()
    nodes = []
    for position in points:
        found = query_support_surfaces(world, math.floor(position[0]),
            math.floor(position[2]), position[1], position[1])
        surface = next(s for s in found.surfaces
            if s.region.min_x <= position[0] <= s.region.max_x
            and s.region.min_z <= position[2] <= s.region.max_z)
        nodes.append(SurfaceNode(replace(surface, position=position)))
    edges = []
    for first, last in zip(nodes, nodes[1:]):
        status, deps = query_surface_walk_edge(world, first.surface, last.surface)
        if status is not QueryStatus.FEASIBLE:
            raise AssertionError((status, first.position, last.position))
        duration = math.dist(first.position, last.position) / mode.motion.maximum_speed_blocks_per_second
        edges.append(SurfaceWalkEdge(first.node_id, last.node_id, duration, deps,
            _walk_transition(mode.motion, duration, deps, mode_profile=mode)))
    resources = ResourceState((("food_points", 20.),))
    cost = sum(e.cost_seconds for e in edges)
    return SurfaceRouteCandidate(1, "t201-shape", "goal", 1, world.session.value,
        world.geometry_revision, nodes[0].node_id, nodes[-1].node_id,
        SurfacePlanningStatus.COMPLETE, tuple(nodes), tuple(edges), cost,
        tuple(sorted({p for e in edges for p in e.dependencies})), 0,
        initial_resources=resources, final_resources=resources,
        total_cost_ticks=sum(seconds_to_planning_ticks(e.cost_seconds) for e in edges),
        ground_profile=mode.motion, ground_mode_profiles=(mode,))


def corner_proof_fixture(kind='open'):
    floor = {(x,63,z): 'minecraft:stone' for x in range(-3,13) for z in range(-3,12)}
    interior = {(x,z) for x in range(1,7) for z in range(0,6)}
    if kind == 'pit':
        floor = {p:b for p,b in floor.items() if (p[0],p[2]) not in interior}
    scene = (corner_scene('wall_1') if kind == 'corridor1' else
             Scene(floor, ((-3,12),(60,70),(-3,11))))
    if kind == 'corridor2':
        walkable = {(x,z) for x in range(2) for z in range(8)}
        walkable |= {(x,z) for x in range(10) for z in (6,7)}
        boundary = {(x+dx,z+dz) for x,z in walkable
                    for dx,dz in ((-1,0),(1,0),(0,-1),(0,1))} - walkable
        solids = {(x,63,z): 'minecraft:stone' for x,z in walkable}
        solids.update({(x,y,z): 'minecraft:stone' for x,z in boundary for y in (63,64,65)})
        scene = Scene(solids,((-3,12),(60,70),(-3,11)))
    backend = CalculatorBackend([0],scene,(.5,64.,.5))
    known = WorldKnowledge(backend.truth.session)
    stamp = ObservationStamp(known.session,0,0,'t201-turn-proof',0)
    omitted = lambda p: kind == 'unknown' and (p[0],p[2]) in interior
    known.observe_blocks(stamp,{p:scene.geometry(b) for p,b in scene.solids.items()
                               if not omitted(p)})
    known.confirm_air(stamp,tuple(p for p in scene.air_cells() if not omitted(p)))
    positions = [(.5,64.,z+.5) for z in range(7)]
    positions += [(x+.5,64.,6.5) for x in range(1,9)]
    nodes = []
    for p in positions:
        surface = query_support_surfaces(known.view(),math.floor(p[0]),math.floor(p[2]),64.,64.).surfaces[0]
        nodes.append(SurfaceNode(replace(surface,position=p)))
    walk = profiles().ground_modes.require(MovementMode.WALK)
    edges = []
    for a,b in zip(nodes,nodes[1:]):
        duration = math.dist(a.position,b.position)/walk.motion.maximum_speed_blocks_per_second
        deps = tuple(sorted(set(a.dependencies+b.dependencies)))
        edges.append(SurfaceWalkEdge(a.node_id,b.node_id,duration,deps,
            _walk_transition(walk.motion,duration,deps,mode_profile=walk)))
    template = annotation.SprintAnnotationTests
    if not hasattr(template,'candidate'):
        template.setUpClass()
    candidate = replace(template.candidate,path=tuple(nodes),segments=tuple(edges),
        world_session=known.session.value,geometry_revision=known.view().geometry_revision,
        planning_start=nodes[0].node_id,planning_goal=nodes[-1].node_id,
        ground_profile=walk.motion,ground_mode_profiles=(walk,),
        dependencies=tuple(sorted({p for e in edges for p in e.dependencies})),
        total_cost_seconds=sum(e.cost_seconds for e in edges),
        total_cost_ticks=sum(seconds_to_planning_ticks(e.cost_seconds) for e in edges))
    route = SimpleNamespace(refinement_source=candidate,refinement_cursor=0,work_identity=None)
    return rolling.RollingGroundRefinement(route),backend.state,known


def run_formal_corner(kind, distance=3, *, across_turns=True):
    scene = corner_scene(kind, distance=distance)
    current = {}
    rows = []
    routes = []

    def context_ready(context):
        current["context"] = context

    def record(row):
        context = current["context"]
        row["collision"] = context.backend.state.horizontal_collision
        route = context.session.active_route
        if route is not None and route.action_route is not None:
            actions = []
            for action in route.action_route.actions:
                transition = getattr(action, "transition", None)
                fixed = getattr(action, "fixed_route", None)
                actions.append(dict(kind=type(action).__name__,
                    mode=None if transition is None else transition.mode.value,
                    points=[] if fixed is None else [(p.x,p.y,p.z) for p in fixed.points]))
            if not routes or routes[-1]["actions"] != actions:
                routes.append(dict(tick=row["movement_tick"], actions=actions))
        rows.append(row)

    goal_y = 65. if kind == "jump_up" else 62. if kind == "controlled_drop" else 64.
    unknown = (frozenset((x, y, 7) for x in range(-1, 11)
                        for y in (63, 64, 65, 66)) if kind == "unknown" else frozenset())
    scenario = runner.Scenario(f"t201-{kind}-{distance}", scene,
        (.5, 64., .5), (8.5, goal_y, 6.5), max_ticks=650,
        initial_unknown_cells=unknown,
        events=[runner.Event("record_context", lambda c: True, context_ready)])
    with patch.object(flat_sprint, "SPRINT_ACROSS_TURNS", across_turns):
        result = runner.run(scenario, trace_sink=record)
    row = dict(kind=kind, distance=distance, result=result.outcome,
        reason=result.reason, ticks=result.ticks, final=result.final_position,
        damage=result.damage, routes=routes, trace=rows)
    RESULTS.append(row)
    return row


def run_specified_shape(kind):
    # The four-neighbour shortest-path planner cannot emit a 135-degree edge or
    # deliberately retrace an edge. These already-proved shapes therefore enter
    # at the candidate boundary, retaining production annotation and admission.
    points = [(.5, 64., z+.5) for z in range(9)]
    if kind == "135":
        points += [(.5-k, 64., 8.5-k) for k in range(1, 7)]
    elif kind == "180":
        points += [(.5, 64., 8.5-k) for k in range(1, 7)]
    elif kind == "z":
        points += [(x+.5, 64., 8.5) for x in range(1, 7)]
        points += [(6.5, 64., z+.5) for z in range(9, 16)]
    else:
        points += [(1.5, 64., 8.5)]
    scene = Scene({(x, 63, z): STONE for x in range(-9, 11)
                   for z in range(-3, 19)}, ((-10, 12), (60, 69), (-4, 20)))
    backend = CalculatorBackend([0], scene, points[0])
    state = backend.state
    loaded = profiles()
    candidate = candidate_for_points(backend, points)
    observed = frame(state, backend.truth, 0)
    with patch.object(flat_sprint, "SPRINT_ACROSS_TURNS", True):
        candidate = flat_sprint._finish_steps(flat_sprint._annotate_sprint_steps(
            candidate, observed, loaded.ground_modes.require(MovementMode.WALK),
            loaded.ground_modes.require(MovementMode.SPRINT), physics_state=state))
    admission = RouteAdmitter().admit_surface(candidate, observed,
        expected_request_id=candidate.request_id, goal_id=candidate.goal_id,
        goal_revision=candidate.goal_revision, changed_cells=())
    if admission.status is not AdmissionStatus.ACCEPTED:
        raise AssertionError(admission)
    executor = ActionRouteExecutor(loaded.ground, loaded.action_profiles,
                                   ground_modes=loaded.ground_modes)
    executor.start(admission.route.action_route, observed)
    rows = []
    for tick in range(1, 401):
        decision = executor.decide(frame(state, backend.truth, tick))
        if decision.look is not None:
            state = replace(state, yaw_radians=state.yaw_radians
                            + math.radians(decision.look.yaw_delta_degrees))
        advanced = step(state, project_movement_command(state, decision.movement).tick_input,
                        backend.world, JAVA_1_21_RULESET)
        if advanced.next_state is None:
            raise AssertionError(advanced)
        state = advanced.next_state
        rows.append(dict(tick=tick, position=state.position, on_ground=state.on_ground,
            collision=state.horizontal_collision, reason=decision.reason_code,
            sprint=decision.movement.sprint, action_index=decision.action_index))
        if decision.state is not ActionRouteState.RUNNING:
            break
    row = dict(kind=kind, result=decision.state.value, reason=decision.reason_code,
        ticks=tick, final=state.position, points=points,
        modes=[e.transition.mode.value for e in candidate.segments], trace=rows)
    RESULTS.append(row)
    return row


class SprintAcrossTurnsAnnotationTests(unittest.TestCase):
    def test_shared_proof_rejects_overlong_edges_without_geometry_work(self):
        work, state, known = corner_proof_fixture()
        first = work.source.path[0]
        mode = profiles().ground_modes.require(MovementMode.WALK)
        with patch.object(rolling, 'sweep', wraps=rolling.sweep) as sweep:
            self.assertIsNone(rolling.prove_ground_shortcut(known.view(),first,
                (.5,64.,3.5),mode.motion,mode))
        self.assertEqual(sweep.call_count, 0)

    def test_one_cell_corridor_keeps_walk_before_the_corner(self):
        work, state, known = corner_proof_fixture('corridor1')
        loaded = profiles()
        with patch.object(flat_sprint, 'SPRINT_ACROSS_TURNS', True):
            actual = flat_sprint._finish_steps(flat_sprint._annotate_sprint_steps(
                work.source, frame(state, known, 0),
                loaded.ground_modes.require(MovementMode.WALK),
                loaded.ground_modes.require(MovementMode.SPRINT), physics_state=state))
        self.assertEqual([e.transition.mode for e in actual.segments[4:6]],
                         [MovementMode.WALK, MovementMode.WALK])

    def test_open_and_two_cell_corners_keep_sprint_across_the_corner(self):
        loaded = profiles()
        for kind in ('open', 'corridor2'):
            with self.subTest(kind=kind):
                work, state, known = corner_proof_fixture(kind)
                dependencies = set()
                with patch.object(flat_sprint, 'SPRINT_ACROSS_TURNS', True):
                    actual = flat_sprint._finish_steps(flat_sprint._annotate_sprint_steps(
                        work.source, frame(state, known, 0),
                        loaded.ground_modes.require(MovementMode.WALK),
                        loaded.ground_modes.require(MovementMode.SPRINT),
                        physics_state=state, dependencies=dependencies))
                self.assertTrue(all(e.transition.mode is MovementMode.SPRINT
                                    for e in actual.segments[:-2]))
                self.assertIn((1, 63, 5), dependencies)
                self.assertIn((1, 63, 5), actual.dependencies)

    def test_inner_pit_and_unknown_support_break_sprint_before_the_corner(self):
        loaded = profiles()
        for kind in ('pit', 'unknown'):
            with self.subTest(kind=kind):
                work, state, known = corner_proof_fixture(kind)
                with patch.object(flat_sprint, 'SPRINT_ACROSS_TURNS', True):
                    actual = flat_sprint._finish_steps(flat_sprint._annotate_sprint_steps(
                        work.source, frame(state, known, 0),
                        loaded.ground_modes.require(MovementMode.WALK),
                        loaded.ground_modes.require(MovementMode.SPRINT), physics_state=state))
                self.assertEqual([e.transition.mode for e in actual.segments[4:6]],
                                 [MovementMode.WALK, MovementMode.WALK])

    def test_sharp_turn_proof_has_its_own_work_unit(self):
        from mc2p.motion_nav import physics_1_21, route_validation, rolling_ground_route
        work, state, known = corner_proof_fixture()
        loaded = profiles()
        dependencies = set()
        steps = flat_sprint._annotate_sprint_steps(work.source, frame(state, known, 0),
            loaded.ground_modes.require(MovementMode.WALK),
            loaded.ground_modes.require(MovementMode.SPRINT),
            physics_state=state, dependencies=dependencies)
        kinds = []
        with patch.object(flat_sprint, 'SPRINT_ACROSS_TURNS', True), \
                patch.object(rolling_ground_route, 'prove_ground_shortcut',
                             wraps=rolling_ground_route.prove_ground_shortcut) as turn, \
                patch.object(route_validation, 'query_surface_walk_edge',
                             wraps=route_validation.query_surface_walk_edge) as edge, \
                patch.object(physics_1_21, 'step', wraps=physics_1_21.step) as physics:
            while True:
                before = turn.call_count, edge.call_count, physics.call_count
                try:
                    kind = next(steps)
                except StopIteration:
                    break
                kinds.append(kind)
                turn_work = turn.call_count-before[0]
                edge_work = edge.call_count-before[1]
                physics_work = physics.call_count-before[2]
                self.assertLessEqual(turn_work+edge_work, 1)
                self.assertLessEqual(physics_work, 4)
                self.assertFalse((turn_work+edge_work) and physics_work)
            self.assertEqual(turn.call_count, 1)
        self.assertIn('turn_edge', kinds)
        self.assertEqual(kinds[kinds.index('turn_edge')-1], 'turn_metadata')

    def test_one_sprint_run_crosses_turn_and_keeps_only_terminal_walk_tail(self):
        scene = Scene({(x, 63, z): STONE for x in range(-2, 14)
                       for z in range(-2, 14)}, ((-3, 15), (60, 69), (-3, 15)))
        backend = CalculatorBackend([0], scene, (.5, 64., .5))
        points = [(0.5, 64., z+.5) for z in range(9)]
        points += [(x+.5, 64., 8.5) for x in range(1, 9)]
        candidate = candidate_for_points(backend, points)
        observed = frame(backend.state, backend.truth, 0)
        loaded = profiles()
        with patch.object(flat_sprint, "SPRINT_ACROSS_TURNS", True):
            actual = flat_sprint._finish_steps(flat_sprint._annotate_sprint_steps(
                candidate, observed, loaded.ground_modes.require(MovementMode.WALK),
                loaded.ground_modes.require(MovementMode.SPRINT)))
        modes = [e.transition.mode for e in actual.segments]
        self.assertEqual(modes, [MovementMode.SPRINT]*14 + [MovementMode.WALK]*2)

    def test_passed_distance_projects_on_the_first_edge_before_a_turn(self):
        scene = Scene({(x, 63, z): STONE for x in range(-2, 14)
                       for z in range(-2, 14)}, ((-3, 15), (60, 69), (-3, 15)))
        backend = CalculatorBackend([0], scene, (.5, 64., 8.5))
        points = [(.5, 64., z+.5) for z in range(9)]
        points += [(x+.5, 64., 8.5) for x in range(1, 9)]
        candidate = candidate_for_points(backend, points)
        observed = frame(backend.state, backend.truth, 0)
        loaded = profiles()
        with patch.object(flat_sprint, "SPRINT_ACROSS_TURNS", True):
            actual = flat_sprint._finish_steps(flat_sprint._annotate_sprint_steps(
                candidate, observed, loaded.ground_modes.require(MovementMode.WALK),
                loaded.ground_modes.require(MovementMode.SPRINT)))
        self.assertEqual([e.transition.mode for e in actual.segments],
                         [MovementMode.WALK]*9 + [MovementMode.SPRINT]*5 + [MovementMode.WALK]*2)

    def test_terminal_heading_uses_terminal_support_in_a_proved_corner(self):
        scene = corner_scene("wall_2")
        backend = CalculatorBackend([0], scene, (.5, 64., .5))
        points = [(.5, 64., z+.5) for z in range(7)]
        points += [(x+.5, 64., 6.5) for x in range(1, 9)]
        candidate = candidate_for_points(backend, points)
        observed = frame(backend.state, backend.truth, 0)
        loaded = profiles()
        with patch.object(flat_sprint, "SPRINT_ACROSS_TURNS", True):
            actual = flat_sprint._finish_steps(flat_sprint._annotate_sprint_steps(
                candidate, observed, loaded.ground_modes.require(MovementMode.WALK),
                loaded.ground_modes.require(MovementMode.SPRINT), physics_state=backend.state))
        self.assertTrue(all(e.transition.mode is MovementMode.SPRINT
                            for e in actual.segments[:-2]))
        self.assertEqual([e.transition.mode for e in actual.segments[-2:]],
                         [MovementMode.WALK]*2)


class SprintAcrossTurnsProductionTests(unittest.TestCase):
    def check_ground(self, kind):
        row = run_formal_corner(kind)
        detail = {k: v for k, v in row.items() if k not in ("trace", "routes")}
        self.assertEqual(row["result"], "success", detail)
        self.assertEqual(row["damage"], 0., detail)
        self.assertEqual(sum(r["collision"] for r in row["trace"]), 0, detail)
        self.assertTrue(all(r["on_ground"] for r in row["trace"]), detail)
        self.assertGreaterEqual(min(r["position"][1] for r in row["trace"]), 64.-1.e-8, detail)
        if kind == "wall_2":
            # The two legs overlap across four cells. Straightening can
            # place the turn in any of those cells.
            corner_frames = [
                r for r in row["trace"]
                if 0. <= r["position"][0] < 2. and 5. <= r["position"][2] < 7.
            ]
        else:
            corner_frames = [
                r for r in row["trace"]
                if math.dist(r["position"], (.5, 64., 6.5)) < 1.2
            ]
        self.assertTrue(any(r["applied_movement"]["sprint"] for r in corner_frames), detail)

    def check_action(self, kind, distance):
        if kind == "controlled_drop":
            # Exercise Sprint's handoff to strict descent when a continuous
            # descent proof is unavailable for the original two-block ledge.
            with patch("mc2p.motion_nav.actions.controlled_drop.prove_low_descent",
                       return_value=None):
                row = run_formal_corner(kind, distance)
        else:
            row = run_formal_corner(kind, distance)
        detail = {k: v for k, v in row.items() if k not in ("trace", "routes")}
        segment_name = {"jump_up": "JumpUpSegment", "jump_gap": "JumpGapSegment",
                        "controlled_drop": "ControlledDropSegment"}[kind]
        active = [r for r in row["trace"] if r["action_kind"] == segment_name
                  and r["controller_phase"] == "running"]
        self.assertTrue(active, detail)
        if kind != "controlled_drop":
            self.assertTrue(any(not r["on_ground"] for r in active), detail)
        before = row["trace"][:row["trace"].index(active[0])]
        self.assertTrue(all(r["on_ground"] for r in before), detail)
        self.assertGreaterEqual(min(r["position"][1] for r in before), 64.-1.e-8, detail)
        self.assertTrue(any(actions[i-1]["mode"] == "walk"
            for snapshot in row["routes"] for actions in (snapshot["actions"],)
            for i in range(1, len(actions)) if actions[i]["kind"] == segment_name), row["routes"])
        self.assertTrue(any(not r["applied_movement"]["sprint"] for r in before[-10:]), detail)
        self.assertEqual(sum(r["collision"] for r in row["trace"]), 0, detail)
        self.assertEqual(row["damage"], 0., detail)
        self.assertEqual(row["result"], "success", detail)


class SprintAcrossTurnsSpecifiedShapeTests(unittest.TestCase):
    def check_shape(self, kind):
        row = run_specified_shape(kind)
        detail = {k: v for k, v in row.items() if k != "trace"}
        self.assertEqual(row["result"], "complete", detail)
        self.assertTrue(all(r["on_ground"] for r in row["trace"]), detail)
        self.assertGreaterEqual(min(r["position"][1] for r in row["trace"]), 64.-1.e-8, detail)
        self.assertFalse(any(r["collision"] for r in row["trace"]), detail)
        self.assertTrue(any(r["sprint"] for r in row["trace"]), detail)
        self.assertLessEqual(min(math.dist(r["position"], (.5, 64., 8.5))
                                 for r in row["trace"]),
                             FixedRouteConfig().maximum_cross_track_blocks, detail)
        if kind != "near_goal":
            self.assertTrue(any(r["sprint"] and math.dist(r["position"], (.5, 64., 8.5)) < 1.
                                for r in row["trace"]), detail)
        self.assertLess(math.dist(row["final"], row["points"][-1]), .35, detail)

    def test_135_degree_turn(self):
        self.check_shape("135")

    def test_180_degree_reversal(self):
        self.check_shape("180")

    def test_z_two_turns(self):
        self.check_shape("z")

    def test_goal_one_block_after_turn(self):
        self.check_shape("near_goal")


def _ground_test(kind):
    def test(self):
        self.check_ground(kind)
    return test


def _action_test(kind, distance):
    def test(self):
        self.check_action(kind, distance)
    return test


for _kind in GROUND_CASES:
    setattr(SprintAcrossTurnsProductionTests, "test_" + _kind, _ground_test(_kind))
for _kind in ACTION_CASES:
    for _distance in (1, 2, 3):
        setattr(SprintAcrossTurnsProductionTests, f"test_{_kind}_{_distance}",
                _action_test(_kind, _distance))


if __name__ == "__main__":
    unittest.main()
