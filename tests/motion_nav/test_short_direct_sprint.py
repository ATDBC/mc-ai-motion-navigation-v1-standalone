"""Short direct routes share the normal Sprint/Walk braking contract."""
from dataclasses import replace
from pathlib import Path
import math
import unittest
from unittest.mock import patch

from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.route_admission import RouteAdmitter, AdmissionStatus
from mc2p.motion_nav.route_validation import GroundCapabilityIdentity, replay_walk_validation_recipe
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.ground_modes import NavigationUrgency
from tests.motion_nav.test_d064_ground_direct_handoff import _request
from tests.motion_nav.test_d060_terminal_node_exact_proof import _world
from tests.motion_nav.test_b07_step_transition import frame

class ShortDirectSprintTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))

    def admit(self, *, food=20, urgency=NavigationUrgency.DEFAULT, goal_z=7, sprinting=False, speed=None):
        world = _world(64, 16)
        current = frame(world, 64, (.5, -60., 1.5))
        current = replace(current, body=replace(current.body, food_points=food,
            is_sprinting=sprinting,
            velocity_blocks_per_second=(0., 0., (3.0 if sprinting else 0.) if speed is None else speed)))
        request = replace(_request(world, goal_z=goal_z), urgency=urgency)
        walk = self.profiles.ground
        result = RouteAdmitter().admit_ground_direct(request, current,
            ground_profile=walk, capability_identity=GroundCapabilityIdentity.from_profile(walk),
            ground_modes=self.profiles.ground_modes)
        return result, current

    def test_six_block_direct_has_sprint_prefix_and_walk_brake(self):
        from mc2p.motion_nav.flat_sprint import estimate_ground_travel_ticks
        with patch('mc2p.motion_nav.physics_1_21.step') as step, \
                patch('mc2p.motion_nav.flat_sprint.estimate_ground_travel_ticks',
                      wraps=estimate_ground_travel_ticks) as estimate:
            result, current = self.admit()
        estimate.assert_called_once()
        step.assert_not_called()
        self.assertIs(result.status, AdmissionStatus.ACCEPTED)
        self.assertIsNone(result.route.fixed_route)
        actions = result.route.action_route.actions
        self.assertEqual([a.transition.mode for a in actions], [MovementMode.SPRINT, MovementMode.WALK])
        tail = actions[-1].fixed_route.points
        self.assertGreaterEqual(math.dist(tuple((tail[0].x,tail[0].y,tail[0].z)),
            tuple((tail[-1].x,tail[-1].y,tail[-1].z))), 1.93)
        self.assertIsNone(actions[0].fixed_route.execution_contract)
        self.assertIsNotNone(actions[1].fixed_route.execution_contract.completion_region)
        for recipe in result.route.validation_plan.recipes:
            status, dependencies = replay_walk_validation_recipe(recipe, current.world)
            self.assertIs(status, QueryStatus.FEASIBLE)
            self.assertTrue(set(dependencies).issubset(result.route.corridor.dependencies))

    def test_ineligible_routes_keep_walk_and_no_physics_sampling(self):
        for kwargs in ({'food':9}, {'urgency':NavigationUrgency.UNHURRIED}, {'goal_z':2}):
            with self.subTest(kwargs=kwargs), patch('mc2p.motion_nav.physics_1_21.step') as step:
                result, _ = self.admit(**kwargs)
                self.assertIs(result.status, AdmissionStatus.ACCEPTED)
                self.assertEqual(len(result.route.action_route.actions), 1)
                self.assertIs(result.route.action_route.actions[0].transition.mode, MovementMode.WALK)
                step.assert_not_called()

    def test_short_walk_accepts_real_sprint_inertia(self):
        result, _ = self.admit(sprinting=True, goal_z=2)
        self.assertIs(result.status, AdmissionStatus.ACCEPTED)
        self.assertTrue(result.route.action_route.actions[0].fixed_route.sprint_entry_inertia)

    def test_sprint_above_calibrated_inertial_speed_uses_walk(self):
        result, _ = self.admit(sprinting=True, speed=5.5)
        self.assertIs(result.status, AdmissionStatus.ACCEPTED)
        self.assertEqual(len(result.route.action_route.actions), 1)
        self.assertIs(result.route.action_route.actions[0].transition.mode, MovementMode.WALK)
        self.assertTrue(result.route.action_route.actions[0].fixed_route.sprint_entry_inertia)

    def runtime_trial(self, goal, maximum):
        from scripts.exploration_fabric_runtime import build_fixture
        from tests.sim.explore_runner import run_exploration
        from tests.sim.native_vision import NativeVisionBackend
        fixture = build_fixture('yard-64', offset=(0,0,0))
        backends, samples, moving_entries = [], [], []
        class Backend(NativeVisionBackend):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, **kwargs)
                backends.append(self)
        original = RouteAdmitter.admit_ground_direct
        def admit(admitter, request, current, **kwargs):
            answer = original(admitter, request, current, **kwargs)
            if current.body.is_sprinting and answer.status is AdmissionStatus.ACCEPTED:
                moving_entries.append((current.body, answer.route))
            return answer
        def record(row):
            samples.append((row, backends[0].state.sprinting))
        with patch.object(RouteAdmitter, 'admit_ground_direct', admit):
            # Exercise the same sprint/braking contract through the graph
            # worker's deterministic delayed delivery.
            result = run_exploration(fixture.scene, fixture.start, goal,
                max_ticks=maximum, backend_factory=Backend, trace_sink=record,
                search_worker_mode="deterministic")
        return result, backends[0], samples, moving_entries

    def test_runtime_diagonal_sprint_and_braked_arrival(self):
        result, backend, samples, _ = self.runtime_trial((5.5,64.,5.5), 100)
        self.assertEqual(result.result, 'arrived')
        self.assertEqual(backend.damage_taken, 0.)
        diagonal = [row for row, sprint in samples if sprint
            and abs(row['position'][0]-row['pre_position'][0]) > .01
            and abs(row['position'][2]-row['pre_position'][2]) > .01]
        self.assertTrue(diagonal)
        self.assertTrue(all(row['applied_movement']['sprint'] for row in diagonal))
        self.assertLessEqual(samples[-1][0]['horizontal_speed'], .6)
        self.assertFalse(samples[-1][1])
        self.assertTrue(samples[-1][0]['released'])
        self.assertFalse(any(row['session_reason'] == 'navigation_internal_contract_failure'
            for row, _ in samples))

    def test_runtime_real_sprint_to_short_walk_revision_has_no_fault_or_rebuild(self):
        from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
        from tests.sim.backend import Scene
        from tests.sim.runner import Scenario, Event, run, _goal
        from tests.sim.transport import production_transport
        moving_entries = []
        revisions = []
        def revise(context):
            x,y,z = context.backend.state.position
            context.goal_position = (x,y,z+2.5)
            context.goal_state = _goal(context.goal_position)
            revisions.append(context.driver.replace_goal('goal',2,context.goal_state,context.clock[0],
                planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND))
        scene = Scene({(x,63,z):'minecraft:stone' for x in range(-2,4) for z in range(-2,25)},
                      ((-2,3),(60,69),(-2,24)))
        case = Scenario('sprint-to-short-walk',scene,(.5,64.,.5),(.5,64.,20.5),
            events=[Event('revise-while-sprinting',lambda c: c.backend.state.sprinting,revise)],
            max_ticks=200)
        original = RouteAdmitter.admit_ground_direct
        def admit(admitter,request,current,**kwargs):
            answer=original(admitter,request,current,**kwargs)
            if current.body.is_sprinting and answer.status is AdmissionStatus.ACCEPTED:
                moving_entries.append((current.body,answer.route))
            return answer
        with patch.object(RouteAdmitter,'admit_ground_direct',admit):
            result=run(case,route_admitter=RouteAdmitter(rolling_ground=True),transport=production_transport)
        self.assertEqual(revisions,[True])
        self.assertEqual(result.outcome,'success',result.reason)
        self.assertTrue(moving_entries)
        self.assertEqual(result.damage,0.)
        self.assertFalse(result.violations)
        self.assertFalse(any(row['session_reason']=='navigation_internal_contract_failure' for row in result.trace))
        walk_fallbacks = [route for _, route in moving_entries
            if route.action_route.actions[0].transition.mode is MovementMode.WALK]
        self.assertTrue(walk_fallbacks)
        self.assertTrue(all(route.action_route.actions[0].fixed_route.sprint_entry_inertia
                            for route in walk_fallbacks))
        for body, route in moving_entries:
            first = route.action_route.actions[0].fixed_route.points[0]
            self.assertEqual((first.x, first.y, first.z), body.position)

    def test_same_support_revision_uses_ground_eligibility_from_sprint(self):
        from mc2p.motion_nav.navigation_session import NavigationSession
        from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
        from tests.motion_nav.test_navigation_session import _InlinePlanner, _source
        from tests.motion_nav.test_d064_ground_direct_handoff import _goal
        world = _world(64,16)
        current = frame(world,64,(.5,-60.,1.5))
        current = replace(current,body=replace(current.body,is_sprinting=True,
            velocity_blocks_per_second=(0.,0.,3.)))
        session = NavigationSession('local-sprint-entry',self.profiles,
            planner_worker=_InlinePlanner(hold_first=True),clock_ns=lambda:1_000_000_000)
        session.bind_source(_source())
        try:
            session.start_goal('same-surface',1,_goal(1.8),current,
                planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)
            self.assertTrue(session._can_attempt_ground_direct_request(session._request,current))
        finally:
            session.close()

    def test_actual_normal_sprint_steady_speed_keeps_sprint(self):
        for speed in (3.06433510940482, 3.0643351071157916):
            with self.subTest(speed=speed):
                result, _ = self.admit(sprinting=True, speed=speed)
                self.assertIs(result.route.action_route.actions[0].transition.mode, MovementMode.SPRINT)

    def test_actual_tail_estimate_keeps_fractional_sprint_boundary(self):
        from mc2p.motion_nav.flat_sprint import estimate_ground_travel_ticks, sprint_braking_distance
        for length, speed in ((5.783190,2.357188), (5.822514,2.3571808), (5.647069,2.7432063)):
            with self.subTest(length=length):
                old_walk, old_sprint = estimate_ground_travel_ticks(length,speed)
                self.assertLess((old_walk-old_sprint)/old_walk,.1)
                walk, sprint = estimate_ground_travel_ticks(length,speed,
                    walk_tail_blocks=sprint_braking_distance())
                self.assertGreaterEqual((walk-sprint)/walk,.1)
                self.assertEqual(walk,old_walk)

    def test_fractional_direct_and_controller_start_use_identical_tail(self):
        from mc2p.motion_nav.actions.contracts import ControllerFactoryContext
        from mc2p.motion_nav.actions.walk import create_controller
        from mc2p.motion_nav.flat_sprint import estimate_ground_travel_ticks, sprint_braking_distance
        from mc2p.motion_nav.world_model import Aabb
        from tests.motion_nav.test_d064_ground_direct_handoff import _goal
        for length, speed in ((5.783190,2.357188), (5.822514,2.3571808), (5.647069,2.7432063)):
            with self.subTest(length=length):
                world = _world(64,16)
                current = frame(world,64,(.5,-60.,1.5))
                current = replace(current,body=replace(current.body,
                    velocity_blocks_per_second=(0.,0.,speed)))
                end = 1.5+length
                goal = replace(_goal(end),region=Aabb(.49,-60.01,end-.01,.51,-59.99,end+.01))
                request = replace(_request(world),goal_state=goal)
                with patch('mc2p.motion_nav.physics_1_21.step') as step, \
                        patch('mc2p.motion_nav.flat_sprint.estimate_ground_travel_ticks',
                              wraps=estimate_ground_travel_ticks) as estimate:
                    answer = RouteAdmitter().admit_ground_direct(request,current,
                        ground_profile=self.profiles.ground,
                        capability_identity=GroundCapabilityIdentity.from_profile(self.profiles.ground),
                        ground_modes=self.profiles.ground_modes)
                    self.assertIs(answer.status,AdmissionStatus.ACCEPTED)
                    route = answer.route.action_route
                    self.assertIs(route.actions[0].transition.mode,MovementMode.SPRINT)
                    self.assertEqual(estimate.call_count,1)
                    admitted_tail = estimate.call_args.kwargs['walk_tail_blocks']
                    controller = create_controller(ControllerFactoryContext(route,0,current,
                        self.profiles.ground,self.profiles.action_profiles,self.profiles.ground_modes,
                        {},frozenset(),{}))
                    self.assertIs(controller.mode_profile.mode,MovementMode.SPRINT)
                    self.assertEqual(estimate.call_count,2)
                    startup_tail = estimate.call_args.kwargs['walk_tail_blocks']
                    self.assertAlmostEqual(startup_tail,admitted_tail,places=12)
                    self.assertAlmostEqual(admitted_tail,sprint_braking_distance(),places=12)
                    step.assert_not_called()

    def test_nine_percent_accepts_real_fractional_gain_and_rejects_lower_gain(self):
        from mc2p.motion_nav.flat_sprint import estimate_ground_travel_ticks, sprint_is_profitable
        walk, sprint = estimate_ground_travel_ticks(5.783190,2.357188)
        self.assertEqual((walk,sprint),(32,29))
        self.assertTrue(sprint_is_profitable(5.783190,2.357188))
        walk, sprint = estimate_ground_travel_ticks(3.)
        self.assertLess((walk-sprint)/walk,.09)
        self.assertFalse(sprint_is_profitable(3.))
