"""D161 worker certificates preserve legal world facts and exact dependencies."""
from dataclasses import replace
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.motion_nav import exploration_search as search, ground_navigation
from mc2p.motion_nav import known_map_planner as planner
from mc2p.motion_nav import air_motion
from mc2p.motion_nav.exploration_route import StrictAdviceLeg
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.ground_navigation import GroundNavigation, GroundRouteAdvice
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.route_admission import RouteAdmitter
from mc2p.motion_nav.runtime_adapter import BodyState, NavigationFrame
from mc2p.motion_nav.physics_adapter import build_physics_state
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET, PhysicsState
from mc2p.motion_nav.support_surfaces import StandablePointResult, SurfaceNodeId, surface_for_body
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, CellFact, CellKnowledge, ObservationStamp, WorldSessionId, WorldView
from mc2p.skills.exploration_decisions import ExplorationDecisions
from tests.motion_nav.test_exploration_search_client import FakeWorker
from tests.motion_nav.test_navigation_session import _ground_anchor, _InlinePlanner, _source
from tests.sim.planning_clock import deterministic_planning_clock


def worker_fixture(length=4, *, facts=None, body_position=(.5, 1., .5), goal=None):
    profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
    session = WorldSessionId('exploration-worker-tests')
    stamp = ObservationStamp(session, 1, 1, 'worker-test', 0)
    if facts is None:
        facts = {(x,y,z): CellFact(CellKnowledge.AIR,stamp)
                 for x in range(-2,length+3) for y in range(-5,9) for z in range(-2,3)}
        facts.update({(x,0,z):CellFact(CellKnowledge.BLOCK,stamp,BlockGeometry.full_cube('minecraft:stone'))
                      for x in range(-2,length+3) for z in range(-2,3)})
    body = BodyState(session,1,stamp,body_position,(0.,0.,0.),0.,0.,'standing',
        Aabb(body_position[0]-.3,body_position[1],body_position[2]-.3,
             body_position[0]+.3,body_position[1]+1.8,body_position[2]+.3), True,False,True,
        movement_tick_id=1,health_points=20.)
    world = WorldView.detached(session,1,1,facts)
    physics = build_physics_state(NavigationFrame(session,body,world,'test'),JAVA_1_21_RULESET,
        dict(jumping_cooldown_ticks=0,movement_speed_attribute=.1,step_height_blocks=.6,
             gravity_attribute=.08,jump_strength_attribute=.42)).require_state()
    request = planner.SurfacePlanningRequest(1,'worker-test-request','worker-test-goal',0,session.value,
        SurfaceNodeId(0,0,1,0),SurfaceNodeId(length,0,1,0),entry_physics_state=physics,
        maximum_planning_seconds=60.)
    goal = goal or (length+.5,1.,.5)
    identity = search.SearchIdentity(session.value,('goal',goal))
    task = search.ExplorationSearchTask(identity,1,1,body,goal,request,profiles.ground,
        profiles.action_profiles,profiles.ground_modes.require(search.MovementMode.WALK))
    return world,task


def maze_07_airborne_request():
    # The request was frozen one frame after the +X JumpGap launch.
    return frozen_worker_request('maze_07_airborne_search.json')


def frozen_worker_request(name):
    fixture = json.loads(Path(__file__).with_name(name).read_text(encoding='utf-8'))
    fields = fixture['body']
    session = WorldSessionId(**fields['session'])
    stamp = ObservationStamp(**{**fields['stamp'], 'session': session})
    body = BodyState(**{**fields, 'session': session, 'stamp': stamp,
        'body_box': Aabb(**fields['body_box']), 'position': tuple(fields['position']),
        'velocity_blocks_per_second': tuple(fields['velocity_blocks_per_second']),
        'status_effects': tuple(fields['status_effects'])})
    air = CellFact(CellKnowledge.AIR, stamp)
    materials = (air, *(CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry.full_cube(material))
                        for material in fixture['materials'][1:]))
    facts = {(x, y, z): materials[material]
             for y, z, material, first, last in fixture['cell_runs_y_z_material_minx_maxx']
             for x in range(first, last + 1)}
    version = fixture['version']
    world = WorldView.detached(session, fixture.get('geometry_revision', version),
                               fixture.get('evidence_revision', version), facts)
    from tests.sim.runner import _goal

    physics_fields = fixture['entry_physics']
    physics = PhysicsState(**{**physics_fields, 'session': session,
        'position': tuple(physics_fields['position']),
        'velocity_blocks_per_tick': tuple(physics_fields['velocity_blocks_per_tick']),
        'status_effects': tuple(physics_fields['status_effects'])})
    profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
    decisions = ExplorationDecisions(goal=_goal(tuple(fixture['goal'])), profiles=profiles)
    task = decisions._task(NavigationFrame(session, body, world, 'test'),
                           SimpleNamespace(physics_state=physics))
    task = replace(task, sequence=fixture['sequence'], version=version,
        submitted_ns=fixture.get('submitted_ns', task.submitted_ns),
        identity=replace(task.identity, enabled_actions=tuple(fixture['enabled_actions'])),
        scope_bounds=planner.KnownMapBounds(**fixture['bounds']))

    return world, task


class ExplorationSearchWorkerTests(unittest.TestCase):
    def test_irregular_field_neighbor_start_preserves_the_legacy_result(self):
        world, task = frozen_worker_request('irregular_field_neighbor_start.json')
        selection, _ = surface_for_body(world, task.body)
        self.assertEqual(selection, SurfaceNodeId(0, 0, 65, 0))
        self.assertIsNone(search._surface_at(world, task.body.position)[0])
        with deterministic_planning_clock():
            result = search.ExplorationSearchEngine().search(world, task)
        self.assertEqual((result.status, result.reasons, result.route, result.legs, result.missing),
                         ('no_route_within_complete_scope', ('start_surface_missing',), (), (), ()))

        ground = GroundNavigation()
        ground.set_route_advice(GroundRouteAdvice(1, (task.body.position, (.5, 65., .5)), True))
        profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
        proof = ground.prove_mixed_route_advice(NavigationFrame(world.session, task.body, world, 'test'),
            profiles=profiles, damage_budget=task.request_template.damage_budget, state_anchor=None)
        self.assertEqual((proof.status, proof.path, proof.segments, proof.missing_cells),
                         (QueryStatus.BLOCKED, (), (), ()))

    def test_mixed_advice_uses_the_center_when_neighbor_entry_fails(self):
        world, task = worker_fixture(body_position=(1., 1., .5))
        profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
        ground = GroundNavigation()
        ground.set_route_advice(GroundRouteAdvice(1,
            (task.body.position, task.goal_position, (5.5, 1., .5)), True,
            traversal_groups=((1, 2),)))
        connect = ground_navigation.query_standable_connection

        def block_neighbor_entry(world, surface, position, connection_from, **kwargs):
            if surface.node_id == SurfaceNodeId(0, 0, 1, 0) and connection_from == task.body.position:
                return StandablePointResult(QueryStatus.BLOCKED)
            return connect(world, surface, position, connection_from, **kwargs)

        with patch.object(ground_navigation, 'query_standable_connection', block_neighbor_entry):
            proof = ground.prove_mixed_route_advice(
                NavigationFrame(world.session, task.body, world, 'test'), profiles=profiles,
                damage_budget=task.request_template.damage_budget, state_anchor=None)
        self.assertEqual((proof.status, proof.missing_cells), (QueryStatus.FEASIBLE, ()))
        self.assertEqual(tuple(node.node_id for node in proof.path),
                         (SurfaceNodeId(1, 0, 1, 0), SurfaceNodeId(4, 0, 1, 0)))

    def test_fabric_walltop_request_produces_an_attachable_prefix(self):
        world, task = frozen_worker_request('maze_03_low_walltop_search.json')
        profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
        frame = NavigationFrame(world.session, task.body, world, 'test')
        with deterministic_planning_clock():
            result = search.ExplorationSearchEngine().search(world, task)
        self.assertEqual((result.status, result.reasons), ('complete', ()))
        self.assertGreater(len(result.prefix_points), 1)
        self.assertEqual(result.route[0].surface_id, (5135, 4105, 37, 0))
        strict = tuple(StrictAdviceLeg(index, *leg.action,
            SurfaceNodeId(*leg.start.surface_id), SurfaceNodeId(*leg.end.surface_id),
            tuple(dep.position for dep in leg.real_dependencies))
            for index, leg in enumerate(result.legs[:result.prefix_boundary])
            if leg.action is not None)
        groups = tuple((group.first_leg, group.end_leg) for group in result.groups
                       if group.end_leg <= result.prefix_boundary)
        self.assertTrue(strict or groups)
        ground = GroundNavigation()
        points = tuple(point.position for point in result.prefix_points)
        ground.set_route_advice(GroundRouteAdvice(task.version, points,
            result.all_known, strict_legs=strict, traversal_groups=groups))
        proof = ground.prove_mixed_route_advice(frame, profiles=profiles,
            damage_budget=task.request_template.damage_budget, state_anchor=None)
        self.assertIs(proof.status, QueryStatus.FEASIBLE)
        self.assertTrue(proof.segments)
        self.assertEqual(proof.path[0].node_id, SurfaceNodeId(5135, 4105, 37, 0))

        # The frozen Fabric request carries its own submitted_ns; a fixed clock
        # keeps that deadline in the future regardless of machine uptime.
        session = NavigationSession('walltop-advice', profiles,
            route_admitter=RouteAdmitter(rolling_ground=True), planner_worker=_InlinePlanner(),
            clock_ns=lambda: task.submitted_ns - 1_000_000)
        self.addCleanup(session.close)
        session.bind_source(_source())
        session.start_goal('destination', 1, task.goal_state, frame,
            planning_policy=GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE)
        self.assertTrue(session.update_route_advice('destination', 1,
            route_version=task.version, points=points, reaches_destination=result.all_known,
            strict_legs=strict, traversal_groups=groups))
        anchor = replace(_ground_anchor(frame), movement_tick_id=task.body.movement_tick_id,
                         physics_state=task.request_template.entry_physics_state)
        session.propose(frame, anchor, task.submitted_ns, input_ledger=InputApplicationLedger())
        self.assertIsNotNone(session.active_route, session.report)
        self.assertNotEqual(session.report.reason, 'route_advice_blocked')

    def test_grounded_origins_share_the_navigation_support(self):
        for x, center_x in ((.5, 0), (1., 1)):
            with self.subTest(x=x):
                world, task = worker_fixture(body_position=(x, 1., .5))
                profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
                selection, _ = surface_for_body(world, task.body)
                self.assertEqual(selection, SurfaceNodeId(0, 0, 1, 0))
                legacy, _ = search._surface_at(world, task.body.position)
                self.assertEqual(legacy.node_id, SurfaceNodeId(center_x, 0, 1, 0))

                with deterministic_planning_clock():
                    result = search.ExplorationSearchEngine().search(world, task)
                self.assertEqual(result.status, 'complete')
                self.assertEqual(result.route[0].surface_id, search.face_id(selection))

                ground = GroundNavigation()
                ground.set_route_advice(GroundRouteAdvice(1, (task.body.position, task.goal_position), True))
                proof = ground.prove_mixed_route_advice(
                    NavigationFrame(world.session, task.body, world, 'test'), profiles=profiles,
                    damage_budget=task.request_template.damage_budget, state_anchor=None)
                self.assertIs(proof.status, QueryStatus.FEASIBLE)
                self.assertEqual(proof.path[0].node_id, selection)

    def test_maze_07_airborne_request_matches_eager_templates(self):
        world, task = maze_07_airborne_request()
        self.assertFalse(task.body.is_on_ground)

        with patch.dict(air_motion._AIR_MOTION_TEMPLATES, clear=True):
            air_motion.prepare_air_motion_templates(task.action_profiles.all_profiles())
            eager = search.ExplorationSearchEngine().search(world, task)
        with patch.dict(air_motion._AIR_MOTION_TEMPLATES, clear=True):
            result = search.ExplorationSearchEngine().search(world, task)
        self.assertEqual((eager.status, eager.reasons, eager.route, eager.legs),
                         ('no_route_within_complete_scope', ('start_surface_missing',), (), ()))
        self.assertEqual((result.status, result.reasons, result.route, result.legs),
                         (eager.status, eager.reasons, eager.route, eager.legs))

        worker = FakeWorker()
        client = search.ExplorationSearchClient(worker)
        self.addCleanup(client.close)
        client.bind(world, task)
        submitted, = worker.submitted
        worker.deliver(replace(result, sequence=submitted.sequence, version=submitted.version))
        client.observe(world, task)
        self.assertEqual(client.diagnostics['rejections'][-1]['reason'], 'airborne_start_missing')
        self.assertEqual(len(worker.submitted), 1)
        grounded = replace(task, body=replace(task.body, is_on_ground=True))
        client.observe(world, grounded)
        self.assertEqual(len(worker.submitted), 2)
        self.assertIn('grounded_start_required', client.diagnostics['requests'][-1]['triggers'])

    def test_wall_top_long_jump_turn_has_no_synthetic_pit_bottom_dependency(self):
        _, task = worker_fixture(facts={}, body_position=(.5, -59., .5),
                                 goal=(1.5, -59., 3.5))
        task = replace(task, identity=replace(task.identity, enabled_actions=("walk", "long_jump")),
                       body=replace(task.body, food_points=20),
                       request_template=replace(task.request_template,
                           initial_resources=search.ResourceState((("food_points", 20.),))))
        pit_bottom = {(0, -61, 1), (0, -61, 2), (1, -61, 4)}
        air = CellFact(CellKnowledge.AIR, task.body.stamp)
        stone = CellFact(CellKnowledge.BLOCK, task.body.stamp,
                         BlockGeometry.full_cube("minecraft:stone"))
        facts = {(x, y, z): air for x in range(-4, 6) for y in range(-64, -51)
                 for z in range(-4, 8) if (x, y, z) not in pit_bottom}
        facts.update(dict.fromkeys(((0, -60, 0), (0, -60, 3), (0, -60, 4),
                                   (1, -60, 3)), stone))
        world = WorldView.detached(task.body.session, 1, 1, facts)
        engine = search.ExplorationSearchEngine()

        result = engine.search(world, task)

        self.assertEqual((result.status, result.reasons), ("complete", ()))
        index, jump = next((i, leg) for i, leg in enumerate(result.legs)
                           if leg.action is not None and leg.action[0] == "long_jump")
        self.assertEqual((jump.start.position, jump.end.position),
                         ((.5, -59., .5), (.5, -59., 3.5)))
        self.assertEqual(result.legs[index + 1].end.position, task.goal_position)
        self.assertEqual(jump.synthetic_dependencies, ())
        self.assertTrue(pit_bottom.isdisjoint(d.position for d in jump.real_dependencies))
        self.assertLess(index, result.prefix_boundary)

    def test_search_from_wall_top_to_unseen_lower_floor(self):
        world, task = worker_fixture(length=7, body_position=(.5, 2., .5))
        task = replace(task, identity=replace(task.identity, enabled_actions=tuple(
            spec.kind_name for spec in search.ACTION_REGISTRY.edge_generation_specs)))
        facts = {p: fact for p, fact in world._snapshot_facts.items()
                 if p[0] < 5 or p[1] != 0}
        facts[(0, 1, 0)] = facts[(0, 0, 0)]
        world = WorldView.detached(world.session, 2, 2, facts)

        result = search.ExplorationSearchEngine().search(world, task)

        self.assertEqual((result.status, result.reasons), ('complete', ()))
        self.assertEqual(result.prefix_points[0].position, task.body.position)
        self.assertTrue(any(p.position[1] == 1. for p in result.prefix_points))
        self.assertTrue(any(position[1] == 0 for position, _ in result.questions))
        self.assertTrue(all(not leg.synthetic_dependencies for leg in result.legs))
        self.assertFalse(result.all_known)

    def test_direct_route_uses_one_proof_and_never_calls_astar(self):
        world,task=worker_fixture()
        with patch.object(search.planner,'plan_known_surface_snapshot',side_effect=AssertionError('unexpected A*')), patch.object(search,'_prove_polyline',wraps=search._prove_polyline) as prove:
            result=search.ExplorationSearchEngine().search(world,task)
        self.assertEqual(prove.call_count,1)
        self.assertEqual(result.status,'complete')
        self.assertTrue(result.all_known)
        self.assertTrue(result.legs)
        for leg in result.legs:
            self.assertIsNotNone(leg.start.surface_id)
            self.assertIsNotNone(leg.end.surface_id)
        self.assertEqual(dict(result.metrics)['astar_calls'],0)

    def test_unknown_start_publishes_no_unproved_support(self):
        world,task=worker_fixture(facts={})
        result=search.ExplorationSearchEngine().search(world,task)
        self.assertEqual(result.status,'no_known_route')
        self.assertIn((0,0,0),result.start_missing)
        self.assertEqual(world.cell((0,0,0)).knowledge,CellKnowledge.UNKNOWN)
        self.assertFalse(result.all_known)
        self.assertEqual(result.prefix_points,())
        self.assertEqual(result.legs,())

    def test_known_air_under_feet_stays_a_pit(self):
        world,task=worker_fixture()
        facts=dict(world._snapshot_facts)
        facts[(2,0,0)]=CellFact(CellKnowledge.AIR,task.body.stamp)
        real=WorldView.detached(world.session,2,2,facts)
        self.assertEqual(real.cell((2,0,0)).knowledge,CellKnowledge.AIR)
        result=search.ExplorationSearchEngine().search(real,task)
        self.assertEqual(result.status,'complete')
        self.assertGreater(dict(result.metrics)['astar_calls'],0)
        self.assertFalse(any(p.position[:3]==(2.5,1.,.5) for p in result.route))
        self.assertNotIn((2,1.,0),dict(result.metrics).get("continuation",()))

    def test_only_head_unknown_cuts_at_first_affected_leg(self):
        world,task=worker_fixture(length=6)
        facts=dict(world._snapshot_facts)
        facts.pop((3,2,0))
        result=search.ExplorationSearchEngine().search(WorldView.detached(world.session,2,2,facts),task)
        self.assertEqual(result.status,'complete')
        self.assertFalse(result.all_known)
        self.assertGreater(result.prefix_boundary,0)
        self.assertIn((3,2,0),{p for p,source in result.questions})
        self.assertTrue(all(type(v) is int for p,source in result.questions for v in source))

    def test_same_face_checks_its_own_dependencies(self):
        world,task=worker_fixture(goal=(.6,1.,.5))
        result=search.ExplorationSearchEngine().search(world,task)
        self.assertEqual(result.status,'no_graph_search_needed')
        self.assertEqual(result.legs,())
        self.assertTrue(result.origin_real_dependencies)
        self.assertTrue(result.all_known)
        unknown,task=worker_fixture(facts={},goal=(.6,1.,.5))
        result=search.ExplorationSearchEngine().search(unknown,task)
        self.assertEqual(result.status,'no_known_route')
        self.assertFalse(result.all_known)
        self.assertTrue(result.start_missing)
        self.assertEqual(result.prefix_points,())

    def test_wire_has_primitive_values_and_round_trips(self):
        world,task=worker_fixture(length=8)
        result=search.ExplorationSearchEngine().search(world,task)
        wire=search.encode_search_result(result)
        def primitive(value):
            if isinstance(value,dict):
                for k,v in value.items():self.assertIs(type(k),str);primitive(v)
            elif isinstance(value,(tuple,list)):
                for v in value:primitive(v)
            else:self.assertIn(type(value),(str,int,float,bool,type(None)))
        primitive(wire)
        self.assertEqual(search.decode_search_result(wire),result)
        self.assertLess(len(wire['geometries']),len(result.legs))

    def test_crossing_keeps_profile_and_both_standing_faces_through_wire(self):
        world, task = worker_fixture(length=6)
        facts = dict(world._snapshot_facts)
        for z in range(-2, 3):
            facts[2, 0, z] = CellFact(CellKnowledge.AIR, task.body.stamp)
        task = replace(task, identity=replace(task.identity, enabled_actions=('walk', 'jump_gap')),
                       request_template=replace(task.request_template,
                           initial_resources=search.ResourceState((('food_points', 20.),))))
        world = WorldView.detached(world.session, 2, 2, facts)
        result = search.ExplorationSearchEngine().search(world, task)
        self.assertTrue(result.all_known)
        crossing, = (leg for leg in result.legs if leg.start.position == (1.5, 1., .5)
                     and leg.end.position == (3.5, 1., .5))
        kind, profile = crossing.action
        self.assertEqual(kind, 'jump_gap')
        self.assertIn(profile, {p.profile_id for p in task.action_profiles.profiles_for(kind)})
        restored = search.SearchResult.from_wire(result.to_wire())
        self.assertEqual(restored, result)
        for point in (crossing.start, crossing.end):
            self.assertIn(point, restored.prefix_points)

    def test_wall_top_drop_is_sent_as_a_strict_leg_for_live_proof(self):
        world, task = worker_fixture(length=3, body_position=(.5, 2., .5))
        facts = dict(world._snapshot_facts)
        facts[0, 1, 0] = facts[0, 0, 0]
        world = WorldView.detached(world.session, 2, 2, facts)
        task = replace(task, identity=replace(task.identity, enabled_actions=('walk', 'controlled_drop')))
        result = search.ExplorationSearchEngine().search(world, task)
        restored = search.SearchResult.from_wire(result.to_wire())
        self.assertTrue(restored.all_known)
        self.assertFalse(restored.groups)
        drop, = (leg for leg in restored.legs if leg.action is not None)
        controlled_drop, = task.action_profiles.profiles_for('controlled_drop')
        self.assertEqual(drop.action, ('controlled_drop', controlled_drop.profile_id))
        self.assertEqual((drop.start.position, drop.end.position), ((.5, 2., .5), (1.5, 1., .5)))
        self.assertIn((1, 0, 0), {fact.position for fact in drop.real_dependencies})

    def test_direct_shortcut_respects_goal_support(self):
        from mc2p.motion_nav.movement_transition import GoalState, GoalSupport
        world,task=worker_fixture()
        x,y,z=task.goal_position
        goal=GoalState(Aabb(x-.2,y-.1,z-.2,x+.2,y+.1,z+.2),GoalSupport.FLUID,
            frozenset({search.MovementMode.WALK}),frozenset({'standing'}),100.)
        result=search.ExplorationSearchEngine().search(world,replace(task,goal_state=goal))
        self.assertEqual(result.status,'unsupported')

    def test_graph_route_has_actual_body_entry_geometry(self):
        world,task=worker_fixture(length=6,body_position=(.72,1.,.5))
        facts=dict(world._snapshot_facts)
        facts[(2,0,0)]=CellFact(CellKnowledge.AIR,task.body.stamp)
        result=search.ExplorationSearchEngine().search(WorldView.detached(world.session,2,2,facts),task)
        self.assertEqual(result.status,'complete')
        self.assertEqual(result.route[0].position,task.body.position)
        self.assertEqual(result.legs[0].geometry[0].position,task.body.position)

    def test_drop_traversal_retains_exact_proved_entry_and_atomic_group(self):
        world, task = worker_fixture(length=3, body_position=(.4, 3., .5), goal=(3.5, 1., .5))
        facts = dict(world._snapshot_facts)
        # Consecutive one-block drops exercise the worker's atomic descent proof.
        facts[(0, 1, 0)] = facts[(0, 0, 0)]
        facts[(0, 2, 0)] = facts[(0, 0, 0)]
        facts[(1, 1, 0)] = facts[(1, 0, 0)]
        world = WorldView.detached(world.session, 2, 2, facts)
        task = replace(task, identity=replace(task.identity, enabled_actions=('walk', 'controlled_drop')))
        captured=[]
        original=search.planner.plan_known_surface_snapshot
        def capture(*args,**kwargs):
            value=original(*args,**kwargs);captured.append(value);return value
        with patch.object(search.planner,'plan_known_surface_snapshot',capture):
            result=search.ExplorationSearchEngine().search(world,task)
        self.assertEqual(result.status,'complete')
        self.assertTrue(captured[-1].ground_traversal_plans)
        proof=captured[-1].ground_traversal_plans[0]
        self.assertEqual(result.route[0].position,task.body.position)
        self.assertEqual(tuple(p.position for p in result.route),
                         tuple((p.x,p.y,p.z) for p in proof.route.points))
        self.assertEqual(result.groups,(search.ProofGroup(0,len(result.legs)),))
        for leg in result.legs:
            self.assertLessEqual(set(proof.dependencies),{d.position for d in (*leg.real_dependencies,*leg.synthetic_dependencies)})

    def test_partial_support_geometry_is_preserved(self):
        world,task=worker_fixture(length=2,body_position=(.35,1.,.5))
        facts=dict(world._snapshot_facts)
        facts[(0,0,0)]=CellFact(CellKnowledge.BLOCK,task.body.stamp,
            BlockGeometry('minecraft:stone','boxes',(Aabb(0,0,0,.7,1,1),)))
        result=search.ExplorationSearchEngine().search(WorldView.detached(world.session,2,2,facts),task)
        self.assertEqual(result.status,'complete')
        self.assertTrue(any(d.value[1] is not None and d.value[1][1]=='boxes'
                            for l in result.legs for d in l.real_dependencies))

    def test_enclosed_start_exhausts_complete_scope(self):
        world,task=worker_fixture(length=3)
        facts=dict(world._snapshot_facts)
        for x in range(-2,7):
            for z in range(-2,3):
                for y in (*range(-6,0),*range(6,10)):
                    facts[(x,y,z)]=CellFact(CellKnowledge.AIR,task.body.stamp)
        for x,z in ((-1,0),(1,0),(0,-1),(0,1)):
            for y in (1,2,3):
                facts[(x,y,z)]=CellFact(CellKnowledge.BLOCK,task.body.stamp,BlockGeometry.full_cube('minecraft:stone'))
        result=search.ExplorationSearchEngine().search(WorldView.detached(world.session,2,2,facts),task)
        self.assertEqual(result.status,'no_route_within_complete_scope')
        self.assertEqual(dict(result.metrics)['scope_expansions'],0)

    def test_real_budget_timeout_remains_distinct(self):
        world,task=worker_fixture(length=3)
        facts=dict(world._snapshot_facts)
        for y in (1,2):facts[(1,y,0)]=CellFact(CellKnowledge.BLOCK,task.body.stamp,BlockGeometry.full_cube('minecraft:stone'))
        task=replace(task,request_template=replace(task.request_template,maximum_planning_seconds=1.e-9))
        result=search.ExplorationSearchEngine().search(WorldView.detached(world.session,2,2,facts),task)
        self.assertEqual(result.status,'timeout')

    def test_candidate_dependencies_survive_certificate_conversion(self):
        world,task=worker_fixture(length=6,body_position=(.72,1.,.5))
        facts=dict(world._snapshot_facts)
        facts[(2,0,0)]=CellFact(CellKnowledge.AIR,task.body.stamp)
        real=WorldView.detached(world.session,2,2,facts)
        captured=[];native=search.ExplorationSearchEngine._candidate_geometry
        def capture(engine, world, task, candidate, start, **kwargs):
            captured.append(candidate)
            return native(engine, world, task, candidate, start, **kwargs)
        with patch.object(search.ExplorationSearchEngine,'_candidate_geometry',capture):
            result=search.ExplorationSearchEngine().search(real,task)
        candidate=captured[-1]
        actual={d.position for l in result.legs for d in (*l.real_dependencies,*l.synthetic_dependencies)}
        actual.update(d.position for d in (*result.origin_real_dependencies,*result.origin_synthetic_dependencies))
        expected={p for n in candidate.path for p in n.dependencies}
        expected.update(p for e in candidate.segments for p in e.dependencies)
        expected.update(p for plan in candidate.ground_traversal_plans for p in plan.dependencies)
        self.assertLessEqual(expected,actual)
        for index,edge in enumerate(candidate.segments):
            matching=[leg for leg in result.legs if leg.start.surface_id==search.face_id(edge.start)
                      and leg.end.surface_id==search.face_id(edge.end)]
            self.assertTrue(matching)
            required=set(edge.dependencies)|set(candidate.path[index].dependencies)|set(candidate.path[index+1].dependencies)
            self.assertTrue(any(required<={d.position for d in (*l.real_dependencies,*l.synthetic_dependencies)} for l in matching))
        metrics=dict(result.metrics)
        self.assertEqual(metrics['route_cost_ticks'],candidate.total_cost_ticks)
        self.assertEqual(metrics['planning_cost_ticks'],candidate.selection_score)
        self.assertTrue(metrics['prefix_proof_ok'])

    def test_identity_treats_exclusions_and_actions_as_sets(self):
        identity=search.SearchIdentity('session',('goal',),excluded=((1,0,1,0),(0,0,1,0),(1,0,1,0)),enabled_actions=('walk','step','walk'))
        self.assertEqual(identity.excluded,((0,0,1,0),(1,0,1,0)))
        self.assertEqual(identity.enabled_actions,('step','walk'))

    def test_stair_surface_keeps_known_geometry(self):
        world,task=worker_fixture(length=2,goal=(1.75,1.,.5))
        facts=dict(world._snapshot_facts)
        facts[(1,0,0)]=CellFact(CellKnowledge.BLOCK,task.body.stamp,
            BlockGeometry('minecraft:oak_stairs','boxes',(
                Aabb(0,0,0,1,.5,1),Aabb(.5,.5,0,1,1,1))))
        result=search.ExplorationSearchEngine().search(WorldView.detached(world.session,2,2,facts),task)
        self.assertEqual(result.status,'complete')
        self.assertTrue(any(d.value[1] is not None and d.value[1][0]=='minecraft:oak_stairs'
                            for l in result.legs for d in l.real_dependencies))

    def test_same_face_blocked_connection_preserves_native_advice_and_reports_proof(self):
        from mc2p.motion_nav.support_surfaces import StandablePointResult
        world,task=worker_fixture(goal=(.6,1.,.5))
        blocked=StandablePointResult(search.QueryStatus.BLOCKED,dependencies=((0,1,0),))
        with patch.object(search,'query_standable_connection',return_value=blocked):
            result=search.ExplorationSearchEngine().search(world,task)
        self.assertEqual(result.status,'no_graph_search_needed')
        self.assertEqual(tuple(p.position for p in result.prefix_points),(task.body.position,task.goal_position))
        self.assertFalse(result.all_known)
        self.assertFalse(dict(result.metrics)['prefix_proof_ok'])
        self.assertEqual(dict(result.metrics)['prefix_proof_status'],'blocked')

    def test_surface_identity_counts_all_surfaces_in_same_height_band(self):
        world,task=worker_fixture(length=2,body_position=(.8,.8,.5),goal=(2.5,1.,.5))
        facts=dict(world._snapshot_facts)
        facts[(0,0,0)]=CellFact(CellKnowledge.BLOCK,task.body.stamp,
            BlockGeometry('minecraft:stone','boxes',(
                Aabb(0,0,0,.5,.5,1),Aabb(.5,0,0,1,.8,1))))
        world=WorldView.detached(world.session,2,2,facts)
        facts[(-1,0,0)]=CellFact(CellKnowledge.AIR,task.body.stamp)
        world=WorldView.detached(world.session,2,2,facts)
        broad=search.query_support_surfaces(world,0,0,0.,1.,allow_partial_surfaces=True)
        expected=next(s for s in broad.surfaces if s.position[1]==.8)
        self.assertEqual(expected.node_id.surface_index,1)
        actual,_=search._surface_at(world,task.body.position)
        self.assertEqual(actual.node_id,expected.node_id)

    def test_unsupported_is_not_folded_into_no_route(self):
        world,task=worker_fixture()
        task=replace(task,identity=replace(task.identity,enabled_actions=('missing-action',)))
        result=search.ExplorationSearchEngine().search(world,task)
        self.assertEqual(result.status,'unsupported')

    def test_moving_off_start_surface_missing_wait_resubmits_search(self):
        from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker

        # When a transient pose fails with start_surface_missing, staying put keeps
        # waiting on the missing cell, but moving away clears the stale wait and re-searches.
        world, task = worker_fixture(length=4, body_position=(.5, 1., .5), goal=(3.5, 1., .5))
        facts = dict(world._snapshot_facts)
        facts.pop((0, 0, 0))
        partial = WorldView.detached(world.session, 2, 2, facts)
        worker = DeterministicExplorationSearchWorker()
        client = search.ExplorationSearchClient(worker)
        try:
            client.bind(partial, task)
            worker.begin_frame(3)
            view = client.observe(partial, replace(task, body=replace(task.body, sequence_id=2)))
            self.assertEqual(view.status, 'no_known_route')
            self.assertIn((0, 0, 0), view.start_missing)
            submitted = client.diagnostics['submitted']
            # Standing still must keep waiting without spamming re-searches.
            worker.begin_frame(6)
            same = client.observe(partial, replace(task, body=replace(task.body, sequence_id=3)))
            self.assertEqual(same.status, 'no_known_route')
            self.assertEqual(client.diagnostics['submitted'], submitted)
            # Moving >= 0.25 blocks onto known ground clears the stale wait and finds a route.
            moved_pos = (1.5, 1., .5)
            moved_box = Aabb(moved_pos[0] - .3, 1., moved_pos[2] - .3,
                             moved_pos[0] + .3, 2.8, moved_pos[2] + .3)
            moved_body = replace(task.body, sequence_id=4, position=moved_pos, body_box=moved_box)
            worker.begin_frame(7)
            client.observe(partial, replace(task, body=moved_body))
            self.assertGreater(client.diagnostics['submitted'], submitted)
            worker.begin_frame(10)
            recovered = client.observe(partial, replace(task, body=replace(moved_body, sequence_id=5)))
            self.assertIn(recovered.status, ('complete', 'no_graph_search_needed'))
            self.assertEqual(recovered.start_missing, ())
        finally:
            client.close()


if __name__=='__main__':unittest.main()
