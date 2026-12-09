"""LongJump proves moving entries while JumpGap and ControlledDrop check heading."""
from dataclasses import replace
import math
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.action_route import (
    ActionRoute, ControlledDropSegment, JumpGapSegment, JumpUpSegment, StepSegment, WalkSegment,
)
from mc2p.motion_nav.actions.contracts import ControllerFactoryContext
from mc2p.motion_nav.actions.long_jump import LongJumpSegment
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY, ActionRegistry
from mc2p.motion_nav.actions.walk import create_controller
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteConfig, RoutePoint
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.jump_gap import JumpGapEdge
from mc2p.motion_nav.jump_up import JumpUpEdge
from mc2p.motion_nav.motion_solver import (
    AirTransitionSolveRequest,
    DEFAULT_AIR_TRANSITION_POLICIES,
    LandingRegion,
    SolveStatus,
    solve_air_transition,
)
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.online_motion import CandidateExecutionWindow
from mc2p.motion_nav.segment_entry import SegmentEntryWindow
from scripts.exploration_gauge import load_scene
from tests.motion_nav.test_air_transition_solver import fixture as air_transition_fixture
from tests.motion_nav.test_d143_long_jump_solver import long_jump_fixture
from tests.motion_nav.test_fixed_route_walk import FlatFixture
from tests.sim.backend import Scene
from tests.sim.explore_runner import run_exploration
from tests.sim.runner import Scenario, run
from tests.sim.transport import production_transport


def with_lateral_drift(anchor, degrees, *, forward_speed=2.3):
    state = anchor.physics_state
    forward = forward_speed / 20.
    return replace(anchor, physics_state=replace(
        state, velocity_blocks_per_tick=(
            forward * math.tan(math.radians(degrees)),
            state.velocity_blocks_per_tick[1],
            forward,
        ),
    ))


class JumpEntryApproachTests(unittest.TestCase):
    def test_long_jump_takes_off_immediately_with_ten_degrees_of_drift(self):
        _, anchor, world, request = long_jump_fixture(2, moving_exit=False, walking=True)
        anchor = with_lateral_drift(anchor, 10.)
        result = solve_air_transition(anchor, world, request)

        self.assertIs(result.status, SolveStatus.SOLVED, result.reasons)
        proof = result.proof
        self.assertEqual(proof.entry_state, anchor.physics_state)
        self.assertTrue(proof.tick_inputs[0].jump)
        self.assertEqual(proof.maximum_expected_damage_points, 0.)
        window = request.execution_window
        for tick in (window.earliest_start_tick, window.latest_start_tick):
            with self.subTest(start_tick=tick):
                variant = proof.start_variant(tick)
                self.assertIsNotNone(variant)
                self.assertTrue(variant.exit_state.on_ground)
                self.assertTrue(request.landing.contains(variant.exit_state))
                tail = variant.preloaded_tail
                self.assertIsNotNone(tail)
                self.assertEqual(tail.jump_command_index, 0)
                self.assertFalse(variant.trajectory[1].on_ground)
                self.assertEqual(len(variant.fallback_tails), len(variant.trajectory))
                airborne_release = variant.fallback_tails[1]
                self.assertEqual(airborne_release.preloaded_inputs,
                                 variant.tick_inputs[1:tail.end_boundary_index])
                self.assertTrue(airborne_release.trajectory[-1].on_ground)
                self.assertEqual(airborne_release.expected_damage_points, 0.)

    def test_long_jump_rejects_drift_outside_the_landing_recovery_margin(self):
        _, anchor, world, request = long_jump_fixture(2, moving_exit=False, walking=True)
        result = solve_air_transition(with_lateral_drift(anchor, 30.), world, request)

        self.assertIs(result.status, SolveStatus.NO_SOLUTION_WITHIN_SEARCH, result.reasons)
        self.assertIsNone(result.proof)
        self.assertEqual(result.candidates_evaluated, 3)
        self.assertEqual(result.reasons, (
            'validated_candidates_failed',
            'candidate_1:landing_recovery_margin',
            'candidate_2:landing_recovery_margin',
            'candidate_3:landing_recovery_margin',
        ))

    def test_long_jump_rejects_entry_above_three_blocks_per_second(self):
        _, anchor, world, request = long_jump_fixture(2, moving_exit=False, walking=True)
        anchor = with_lateral_drift(anchor, 0., forward_speed=3.1)
        result = solve_air_transition(anchor, world, request)

        self.assertIs(result.status, SolveStatus.NEEDS_STATE)
        self.assertEqual(result.reasons, ('entry_speed_outside_trial',))

    def test_jump_gap_and_controlled_drop_reject_the_same_ten_degree_drift(self):
        for kind in ('jump_gap', 'controlled_drop'):
            with self.subTest(kind=kind):
                anchor, world, target = air_transition_fixture(kind)
                request = AirTransitionSolveRequest(
                    kind, (0, 1), LandingRegion(*target), CandidateExecutionWindow(11, 12),
                    policy=DEFAULT_AIR_TRANSITION_POLICIES[kind],
                )
                result = solve_air_transition(with_lateral_drift(anchor, 10.), world, request)

                self.assertIs(result.status, SolveStatus.NEEDS_STATE)
                self.assertEqual(result.reasons, ('entry_velocity_direction',))

    def test_maze_03_low_reaches_goal_with_moving_long_jump_takeoffs(self):
        scene, start, goal, yaw, *_ = load_scene('maze_03_low')
        with patch('mc2p.contracts.observation_v3.SIM_FULL_VIEW_AIR', True):
            result = run_exploration(
                scene, start, goal, yaw_degrees=yaw, max_ticks=400, add_floor=False,
                search_worker_mode='deterministic', capture_navigation=True,
            )

        self.assertEqual(result.result, 'arrived', (result.reason, result.final_position))
        self.assertEqual(result.trace[-1]['damage'], 0.)
        self.assertTrue(result.trace[-1]['released'])
        self.assertTrue(all(row['navigation_contract_violation'] is None for row in result.trace))
        frames = {row['movement_tick']: row for row in result.trace}
        takeoff_ticks = [
            event['tick'] for row in result.trace for event in row['navigation_events']
            if event['kind'] == 'strict_start' and event['action']['kind'] == 'long_jump'
            and event['jump']
        ]
        self.assertTrue(takeoff_ticks)
        for tick in takeoff_ticks:
            with self.subTest(takeoff_tick=tick):
                approach = frames[tick - 1]
                self.assertTrue(approach['on_ground'])
                self.assertGreater(approach['horizontal_speed'], 1.5)


class WalkEntryLookTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = NavigationSessionProfiles.load(
            Path(__file__).resolve().parents[2] / 'config/motion-navigation',
        )

    def setUp(self):
        self.fixture = FlatFixture()

    def frame(self, x, z):
        return self.fixture.frame(0, PlanarBodyState(x, z, 0., 0., .25))

    def controller(self, successor, *points):
        route = FixedRoute('entry-look', tuple(RoutePoint(x, 1., z) for x, z in points))
        nodes = tuple((math.floor(x), 1, math.floor(z)) for x, z in points)
        action_route = ActionRoute(route.route_id, (WalkSegment(route, nodes, ()), successor))
        return create_controller(ControllerFactoryContext(
            action_route, 0, self.frame(*points[0]), self.profiles.ground,
            self.profiles.action_profiles, self.profiles.ground_modes,
            {}, frozenset({1}), DEFAULT_AIR_TRANSITION_POLICIES,
        ))

    def entry_window(self, x, z, direction):
        return SegmentEntryWindow(
            (x, 1., z), (0., direction), -.8, .2, .25, 1., 1., 0., 3.,
            math.pi, frozenset({'standing'}), frozenset({MovementMode.WALK}),
            math.atan2(0., direction), .01, 'entry-look',
        )

    def jump_up(self, window):
        x, y, z = map(math.floor, window.reference_point)
        dz = int(window.horizontal_approach_direction[1])
        profile = self.profiles.action_profiles.profiles_for('jump_up')[0]
        return JumpUpSegment(JumpUpEdge(
            (x, y, z), (x, y + 1, z + dz), profile.profile_id, (0, dz), 1., (),
        ), (), entry_window=window)

    def assert_entry_look(self, controller, frame, action, *, active):
        self.assertEqual(controller.successor_requires_route_look(frame, action), active)
        entry_look = controller._upcoming_entry_look(frame, action, None)
        route_look = controller._route_heading_look(frame, action)
        if active:
            self.assertIsNotNone(entry_look)
            yaw, look = entry_look
            self.assertEqual(yaw, action.entry_window.required_yaw_radians)
            delta = yaw - frame.body.yaw_radians
            self.assertAlmostEqual(look.yaw_delta_degrees,
                                   math.degrees(math.atan2(math.sin(delta), math.cos(delta))))
            self.assertIsNone(route_look)
        else:
            self.assertIsNone(entry_look)
            self.assertIsNotNone(route_look)

    def test_entry_lookahead_is_declared_only_by_jump_up_and_long_jump(self):
        for action_type, expected in (
            (JumpUpSegment, 3.0), (LongJumpSegment, 3.0), (JumpGapSegment, None),
            (StepSegment, None), (ControlledDropSegment, None), (WalkSegment, None),
        ):
            with self.subTest(action=action_type.__name__):
                self.assertEqual(ACTION_REGISTRY.for_type(action_type).entry_lookahead_blocks,
                                 expected)

    def test_lookahead_contracts_reject_invalid_radii(self):
        spec = ACTION_REGISTRY.for_type(JumpUpSegment)
        for value in (True, '3.0', -1., math.inf, -math.inf, math.nan):
            with self.subTest(radius=value):
                with self.assertRaises(ContractViolation):
                    ActionRegistry((replace(spec, entry_lookahead_blocks=value),))
                with self.assertRaises(ContractViolation):
                    FixedRouteConfig(successor_entry_lookahead_blocks=value)
        with self.assertRaises(ContractViolation):
            ActionRegistry((replace(spec, entry_lookahead_blocks=0.),))
        self.assertEqual(FixedRouteConfig(successor_entry_lookahead_blocks=0.)
                         .successor_entry_lookahead_blocks, 0.)

    def test_sync_takeoff_entry_look_owns_all_three_paths_within_three_blocks(self):
        long_jump, *_ = long_jump_fixture(2)
        profile = self.profiles.action_profiles.profiles_for('long_jump')[0]
        long_jump = replace(long_jump, edge=replace(long_jump.edge, profile_id=profile.profile_id))
        window = self.entry_window(.5, .5, 1.)
        for action in (self.jump_up(window), replace(long_jump, entry_window=window)):
            controller = self.controller(action, (.5, -4.5), (.5, .5))
            self.assertEqual(controller.config.successor_entry_lookahead_blocks, 3.0)
            for distance, active in ((2.5, True), (3.05, False)):
                with self.subTest(action=type(action).__name__, distance=distance):
                    self.assert_entry_look(controller, self.frame(.5, .5 - distance),
                                           action, active=active)

    def test_background_gap_keeps_ordinary_lookahead(self):
        long_jump, *_ = long_jump_fixture(2)
        start, end = long_jump.start_surface, long_jump.end_surface
        x, _, z = start.position
        window = self.entry_window(x, z, 1.)
        profile = self.profiles.action_profiles.profiles_for('jump_gap')[0]
        action = JumpGapSegment(JumpGapEdge(start.node_id, end.node_id, profile.profile_id,
                                            1., ()), start, end, (), entry_window=window)
        controller = self.controller(action, (x, z - 4.), (x, z))
        self.assertIsNone(controller.config.successor_entry_lookahead_blocks)
        self.assert_entry_look(controller, self.frame(x, z - 1.5), action, active=False)

    def test_sync_takeoff_looks_only_near_the_end_of_the_route_even_after_extension(self):
        action = self.jump_up(self.entry_window(2.5, .5, -1.))
        controller = self.controller(action, (.5, .5), (.5, 3.5), (2.5, 3.5), (2.5, .5))
        self.assert_entry_look(controller, self.frame(.5, .5), action, active=False)

        # Simulate the route tracker having reached the last leg of the U.
        controller._segment_index = 2
        controller._progress = 5.
        approaching = self.frame(2.5, 3.)
        self.assert_entry_look(controller, approaching, action, active=True)
        controller.set_sync_takeoff_approach((2.5, -.5), (0, -1))
        controller._enter_sync_takeoff_approach()
        self.assertTrue(controller._sync_takeoff_approach_active())
        self.assert_entry_look(controller, approaching, action, active=True)

    def test_early_turn_still_walks_around_a_wall_and_jumps_up(self):
        # A one-block-wide L, with a two-block approach from the corner to the entry.
        lane = {(0, z) for z in range(6)} | {(x, 5) for x in range(6)}
        solids = {(x, 63, z): 'minecraft:stone'
                  for x in range(-1, 7) for z in range(-1, 7)}
        solids.update({(x, y, z): 'minecraft:stone'
                       for x in range(-1, 7) for z in range(-1, 7)
                       if (x, z) not in lane for y in range(64, 68)})
        solids.update({(x, 64, 5): 'minecraft:stone' for x in range(3, 6)})
        scene = Scene(solids, ((-2, 7), (61, 71), (-2, 7)))
        scenario = Scenario('t346-wall-corner', scene, (.5, 64., .5), (5.5, 65., 5.5),
                            max_ticks=200)

        def control(context):
            context.driver.tick(BehaviorProfileV0(),
                                context.clock[0] + production_transport.owner_timeout_ns)
            self.assertIsNone(context.driver.last_contract_violation)
            return ()

        result = run(scenario, transport=production_transport, control_step=control,
                     add_floor=False)
        self.assertEqual(result.outcome, 'success', (result.reason, result.final_position))
        self.assertEqual(result.damage, 0.)
        self.assertFalse(result.violations)
        self.assertFalse(result.trace[-1]['source_bound'])
        self.assertTrue(any(
            row['action_kind'] == 'WalkSegment' and row['position'][0] < 1.
            and row['position'][2] < 5. and abs(row['yaw_radians'] + math.pi / 2) < 1.e-8
            for row in result.trace
        ), 'Walk must align to the jump while still approaching the corner')
        self.assertTrue(any(
            row['action_kind'] == 'JumpUpSegment' and row['applied_movement']['jump']
            and not row['on_ground'] for row in result.trace
        ), 'the JumpUp command must get the player airborne')

    def test_low_wall_mazes_arrive_without_regressing_phase_1a_ticks(self):
        for name, baseline_tick in (('maze_03_low', 180), ('maze_04_low', 154),
                                    ('maze_06_low', 169)):
            with self.subTest(scene=name):
                scene, start, goal, yaw, *_ = load_scene(name)
                with patch('mc2p.contracts.observation_v3.SIM_FULL_VIEW_AIR', True):
                    result = run_exploration(
                        scene, start, goal, yaw_degrees=yaw, max_ticks=400, add_floor=False,
                        search_worker_mode='deterministic', capture_navigation=True,
                    )
                self.assertEqual(result.result, 'arrived', (result.reason, result.final_position))
                self.assertEqual(result.trace[-1]['damage'], 0.)
                self.assertTrue(result.trace[-1]['released'])
                self.assertTrue(all(row['navigation_contract_violation'] is None
                                    for row in result.trace))
                self.assertLessEqual(result.arrival_tick, baseline_tick)
