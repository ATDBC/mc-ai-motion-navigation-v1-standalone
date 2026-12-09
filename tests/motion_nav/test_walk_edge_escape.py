from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.fixed_route import (
    _MOVEMENTS, FixedRoute, FixedRouteController, FixedRouteState, RoutePoint,
)
from mc2p.motion_nav.geometry import query_support
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.online_motion import project_movement_command
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView, build_physics_state
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.runtime_adapter import BodyState, NavigationFrame
from mc2p.motion_nav.safety import verified_ground_route_candidate
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, ObservationStamp, WorldKnowledge, WorldQueryCache, WorldSessionId,
)


class WalkEdgeEscapeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        config = Path(__file__).resolve().parents[2] / 'config/motion-navigation'
        cls.profile = NavigationSessionProfiles.load(config).ground

    def start(self, *, narrow=False, position=(-.216, -.216)):
        session = WorldSessionId('walk-edge-escape')
        world = WorldKnowledge(session)
        stamp = ObservationStamp(session, 0, 0, 'test', 0)
        world.confirm_air(stamp, tuple((x, y, z) for x in range(-3, 7)
                                       for y in range(-2, 5) for z in range(-3, 7)))
        if narrow:
            world.observe_blocks(stamp, {(0, 0, 0): BlockGeometry(
                'minecraft:smooth_stone_slab', 'boxes', (Aabb(.458, 0, .458, .542, 1, .542),),
            )})
            x = z = .5
        else:
            world.observe_blocks(stamp, {(x, 0, z): BlockGeometry.full_cube('minecraft:stone')
                                         for x in range(5) for z in range(5)})
            x, z = position
        body = BodyState(session, 0, stamp, (x, 1., z), (0., -1.568, 0.), 0., 0.,
                         'standing', Aabb(x-.3, 1., z-.3, x+.3, 2.8, z+.3), True, False, True)
        frame = NavigationFrame(session, body, world.view(), 'fabric')
        physics = build_physics_state(frame, JAVA_1_21_RULESET, dict(
            jumping_cooldown_ticks=0, movement_speed_attribute=.1, step_height_blocks=.6,
            gravity_attribute=.08, jump_strength_attribute=.42,
        )).require_state()
        controller = FixedRouteController(self.profile)
        controller.start(FixedRoute('edge', (RoutePoint(x, 1., z), RoutePoint(2.5, 1., 2.5))), frame)
        return controller, frame, physics

    def next_frame(self, frame, state):
        sequence = frame.body.sequence_id + 1
        return replace(frame, body=replace(
            frame.body, sequence_id=sequence, position=state.position, body_box=state.body_box,
            velocity_blocks_per_second=tuple(v * 20 for v in state.velocity_blocks_per_tick),
            is_on_ground=state.on_ground, horizontal_collision=state.horizontal_collision,
            vertical_collision=state.vertical_collision, fall_distance_blocks=state.fall_distance_blocks,
        ))

    def test_edge_escape_releases_then_walks_to_goal(self):
        controller, frame, state = self.start()
        self.assertAlmostEqual(query_support(state.body_box, frame.world).support_fraction, .0196)
        world = PhysicsWorldView(frame.world, JAVA_1_21_RULESET)
        reasons = []
        for _ in range(80):
            decision = controller.decide(frame, physics_state=state)
            reasons.append(decision.reason)
            if decision.state is FixedRouteState.SUCCEEDED:
                break
            self.assertIn(decision.state, (FixedRouteState.RUNNING, FixedRouteState.BRAKING),
                          decision.reason)
            if decision.reason == 'edge_escape_hold':
                self.assertEqual(decision.input_lease_ticks, 1)
                self.assertNotEqual(decision.movement, MovementV1())
            elif decision.reason == 'edge_escape_release':
                self.assertEqual(decision.movement, MovementV1())
            tick_input = project_movement_command(state, decision.movement).tick_input
            state = step(state, tick_input, world, JAVA_1_21_RULESET).next_state
            self.assertTrue(state.on_ground)
            self.assertEqual(state.position[1], 1.)
            frame = self.next_frame(frame, state)
        self.assertIs(decision.state, FixedRouteState.SUCCEEDED, reasons)
        release = reasons.index('edge_escape_release')
        walking = reasons.index('tracking_fixed_route')
        self.assertGreater(release, 0)
        self.assertGreater(walking, release)
        self.assertEqual(reasons[:release], ['edge_escape_hold'] * release)
        self.assertEqual(reasons[release:walking], ['edge_escape_release'] * (walking-release))

    def test_narrow_support_keeps_existing_blocked_result(self):
        controller, frame, state = self.start(narrow=True)
        self.assertAlmostEqual(query_support(state.body_box, frame.world).support_fraction, .0196)
        decision = controller.decide(frame, physics_state=state)
        self.assertIs(decision.state, FixedRouteState.BLOCKED)
        self.assertEqual(decision.reason, 'no_safe_ground_candidate')
        self.assertEqual(decision.movement, MovementV1())

    def test_full_support_starts_with_ordinary_walk(self):
        controller, frame, state = self.start(position=(.5, .5))
        self.assertAlmostEqual(query_support(state.body_box, frame.world).support_fraction, 1.)
        decision = controller.decide(frame, physics_state=state)
        self.assertEqual(decision.reason, 'tracking_fixed_route')
        self.assertIs(decision.state, FixedRouteState.RUNNING)
        self.assertNotEqual(decision.movement, MovementV1())

    def test_edge_escape_matches_exhaustive_search_with_fewer_replays(self):
        controller, frame, state = self.start()
        cache = WorldQueryCache(frame.world)
        support = query_support(state.body_box, frame.world, query_cache=cache).support_fraction
        candidates = []
        for movement in _MOVEMENTS:
            if movement == MovementV1():
                continue
            for ticks in range(1, 7):
                end = controller._verified_edge_escape_end(frame, state, cache, movement, ticks, support)
                if end is not None:
                    progress = controller._geometry.project(
                        end.position[0], end.position[2], 0., 0,
                        controller.config.maximum_cross_track_blocks,
                    ).progress
                    candidates.append((ticks, -progress, movement))
        ticks, _, movement = min(candidates, key=lambda candidate: candidate[:2])
        exhaustive_replays = controller._full_candidates
        self.assertEqual(exhaustive_replays, 48)

        program = controller._find_edge_escape(frame, state, WorldQueryCache(frame.world), support)
        self.assertIsNotNone(program)
        self.assertEqual((program.program_id, program.movement, program.remaining_ticks, program.minimum_support),
                         (frame.body.sequence_id, movement, ticks, support))
        self.assertLess(controller._full_candidates - exhaustive_replays, exhaustive_replays)

    def test_push_invalidates_remaining_program(self):
        controller, frame, state = self.start()
        first = controller.decide(frame, physics_state=state)
        self.assertEqual(first.reason, 'edge_escape_hold')
        world = PhysicsWorldView(frame.world, JAVA_1_21_RULESET)
        tick_input = project_movement_command(state, first.movement).tick_input
        held = step(state, tick_input, world, JAVA_1_21_RULESET).next_state
        pushed = replace(held, position=(-.285, 1., -.285),
                         velocity_blocks_per_tick=(-.04, -.0784, -.04))
        self.assertTrue(pushed.on_ground)
        self.assertLess(query_support(pushed.body_box, frame.world).support_fraction, .0196)
        pushed_frame = self.next_frame(frame, pushed)
        replay_path = 'mc2p.motion_nav.fixed_route.verified_ground_route_candidate'
        with patch(replay_path, wraps=verified_ground_route_candidate) as replay:
            decision = controller.decide(pushed_frame, physics_state=pushed)
        thresholds = [call.kwargs['minimum_support'] for call in replay.call_args_list]
        self.assertEqual(len(thresholds), 4)
        self.assertAlmostEqual(thresholds[0], .0196)
        self.assertEqual(thresholds[1:], [.15, .15, .15])
        self.assertIs(decision.state, FixedRouteState.BLOCKED)
        self.assertEqual(decision.reason, 'no_safe_ground_candidate')
        self.assertEqual(decision.movement, MovementV1())
