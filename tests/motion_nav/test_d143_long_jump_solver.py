"""Long jumps prove the actual preloaded airborne suffix before releasing."""
import unittest
from dataclasses import replace
import math
import pickle

from mc2p.contracts.action_v1 import MovementV1
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.actions.long_jump import LONG_JUMP_SPEC, LongJumpSegment, LongJumpEdge
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
from mc2p.motion_nav.motion_chain import FallbackCandidate, PreloadedMotionTail
from mc2p.motion_nav.motion_solver import (
    DEFAULT_AIR_TRANSITION_POLICIES, AirTransitionSolveRequest, LandingRegion,
    SolveStatus, solve_air_transition, revalidate_air_transition,
    _release_recovery_evidence, validate_gap_trajectory,
)
from mc2p.motion_nav.online_motion import CandidateExecutionWindow
from mc2p.motion_nav.physics_types import PhysicsEffect, TickInput, JAVA_1_21_RULESET
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.segment_entry import (
    MotionContinuationRequirement, SegmentEntryWindow, turn_exit_window,
)
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.support_surfaces import SupportSurface, SurfaceNodeId, HorizontalRegion
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp, WorldKnowledge
from tests.motion_nav.test_b10_gap_solver import fixture as gap_fixture


def long_jump_fixture(gap, *, moving_exit=True, walking=False):
    anchor, _, _, _ = gap_fixture()
    knowledge = WorldKnowledge(anchor.session)
    stamp = ObservationStamp(anchor.session, 0, 0, 'test', 0)
    knowledge.confirm_air(stamp, tuple((x, y, z) for x in range(-4, 5)
        for y in range(60, 70) for z in range(-12, 14)))
    knowledge.observe_blocks(stamp, {
        (x, 63, z): BlockGeometry.full_cube('minecraft:stone')
        for x in range(-2, 3) for z in range(-10, gap + 6)
        if z <= 0 or gap + 1 <= z <= gap + 5})
    world = PhysicsWorldView(knowledge.view(), JAVA_1_21_RULESET)
    if walking:
        state = replace(anchor.physics_state, position=(.5, 64., -9.5))
        for _ in range(20):
            calculated = step(state, TickInput(1., 0., False, False, False, 0.),
                              world, JAVA_1_21_RULESET)
            state = calculated.next_state
        # Translation along a uniform stone approach retains the exact WALK velocity.
        anchor = replace(anchor, movement_tick_id=state.movement_tick_id,
                         physics_state=replace(state, position=(.5, 64., -.3)))
    def surface(z):
        return SupportSurface(SurfaceNodeId(0, z, 64, 0), (.5, 64., z + .5),
            HorizontalRegion(0., float(z), 1., z + 1.), 1., ('minecraft:stone',), ())
    source, target = surface(0), surface(gap + 1)
    edge = LongJumpEdge(source.node_id, target.node_id, f'long-jump-{gap}', .7, ())
    segment = LongJumpSegment(edge, source, target, ())
    geometry = LONG_JUMP_SPEC.solve_geometry(segment, anchor)
    continuation = None
    if moving_exit:
        continuation = MotionContinuationRequirement(SegmentEntryWindow(
            target.position, (0., 1.), -.2, 3.6, .2,
            64.-1.e-7, 64.+1.e-7, 0., 4.4, math.radians(5.),
            frozenset({'standing'}), frozenset({MovementMode.WALK}),
            None, None, 'long-jump-successor'), MovementMode.WALK, 'following-walk')
    tick = anchor.movement_tick_id + 1
    request = AirTransitionSolveRequest(
        'long_jump', geometry.direction, geometry.landing, CandidateExecutionWindow(tick, tick+1),
        max_candidates=3, max_ticks=40,
        exit_direction=(0, 1) if moving_exit else None,
        exit_motion_ticks=1 if moving_exit else 0, continuation=continuation,
        policy=DEFAULT_AIR_TRANSITION_POLICIES['long_jump'])
    return segment, anchor, world, request


def maze_08_takeoff():
    """The t47 anchor and known jump column observed by the T292 replay."""
    anchor, _, _, _ = gap_fixture()
    state = replace(anchor.physics_state, movement_tick_id=47,
        position=(7.51497004290506, -60., 4.465922171623804),
        velocity_blocks_per_tick=(.0020008782758249117, -.0784000015258789,
                                  .002662859470052064),
        pitch_radians=2.6645352591003745e-15, body_width=.5999999999999996)
    anchor = replace(anchor, observation_sequence_id=46, movement_tick_id=47,
                     physics_state=state, health_points=20., absorption_points=0.)
    knowledge = WorldKnowledge(anchor.session)
    stamp = ObservationStamp(anchor.session, 46, 46, 'test', 0)
    knowledge.confirm_air(stamp, tuple(
        (7, y, z) for y, start, stop in (
            (-63, 6, 8), (-62, 5, 8), (-61, 5, 8),
            (-60, 4, 12), (-59, 4, 12), (-58, 4, 12),
            (-57, 3, 12), (-56, 3, 12), (-55, 3, 12))
        for z in range(start, stop)))
    knowledge.observe_blocks(stamp, {
        **{(7, -64, z): BlockGeometry.full_cube('minecraft:hay_block') for z in (6, 7)},
        **{(7, y, z): BlockGeometry.full_cube('minecraft:grass_block')
           for y, z in ((-63, 8), (-62, 8), (-61, 4),
                        (-61, 8), (-61, 9), (-61, 10), (-61, 11))},
        **{(7, y, 3): BlockGeometry.full_cube('minecraft:stone') for y in (-60, -59, -58)},
    })
    window = SegmentEntryWindow(
        (7.5, -60., 8.5), (0., 1.), -.2, .6, .2, -60.-1.e-7, -60.+1.e-7,
        0., 4.370969732409911, math.radians(5.), frozenset({'standing'}),
        frozenset({MovementMode.WALK}), None, None, 'd053-ordinary-successor-entry-v1')
    recovery = replace(window, minimum_longitudinal_offset_blocks=-.71,
                       maximum_lateral_offset_blocks=.71, minimum_feet_y=-60.1,
                       maximum_feet_y=-59.9, maximum_velocity_direction_error_radians=math.pi)
    continuation = MotionContinuationRequirement(window, MovementMode.WALK, 'following-walk', recovery)
    request = AirTransitionSolveRequest(
        'long_jump', (0, 1), LandingRegion(7.3, 7.7, 8.3, 9.7, -60.),
        CandidateExecutionWindow(48, 48), max_candidates=3, max_ticks=40,
        exit_direction=(0, 1), exit_motion_ticks=1, continuation=continuation,
        policy=DEFAULT_AIR_TRANSITION_POLICIES['long_jump'])
    return anchor, PhysicsWorldView(knowledge.view(), JAVA_1_21_RULESET), request


class Maze08TakeoffTests(unittest.TestCase):
    def test_deferred_support_rejects_two_candidates_and_the_third_proves_the_jump(self):
        anchor, world, request = maze_08_takeoff()
        result = solve_air_transition(anchor, world, request)
        self.assertIs(result.status, SolveStatus.SOLVED, result)
        self.assertEqual(result.candidates_evaluated, 3)
        self.assertEqual(result.proof.preloaded_tail.jump_command_index, 2)
        self.assertAlmostEqual(result.proof.exit_state.position[2], 8.543358663858843)
        self.assertEqual(len(result.proof.fallback_tails), len(result.proof.trajectory))

    def test_failed_search_preserves_each_deferred_support_contact_reason(self):
        anchor, world, request = maze_08_takeoff()
        request = replace(request, policy=replace(request.policy,
                          templates=request.policy.templates[:2]))
        result = solve_air_transition(anchor, world, request)
        self.assertIs(result.status, SolveStatus.NO_SOLUTION_WITHIN_SEARCH, result)
        self.assertEqual(result.candidates_evaluated, 2)
        self.assertEqual(result.reasons, (
            'validated_candidates_failed',
            'candidate_1:contact_material_motion_rule_not_supported',
            'candidate_2:contact_material_motion_rule_not_supported',
        ))

    def test_unsupported_anchor_mode_and_effect_still_stop_the_search(self):
        anchor, world, request = maze_08_takeoff()
        unsupported_states = (
            (replace(anchor.physics_state, flying=True, allow_flying=True),
             'entry_movement_mode', 0),
            (replace(anchor.physics_state,
                     status_effects=(PhysicsEffect('minecraft:levitation', 0, 40),)),
             'status_effect_motion_rule_not_supported', 1),
        )
        for state, reason, count in unsupported_states:
            with self.subTest(reason=reason):
                result = solve_air_transition(replace(anchor, physics_state=state), world, request)
                self.assertIs(result.status, SolveStatus.UNSUPPORTED, result)
                self.assertEqual(result.reasons, (reason,))
                self.assertEqual(result.candidates_evaluated, count)


class LongJumpSolverTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.proved = {}
        for gap in (2, 3):
            segment, anchor, world, request = long_jump_fixture(gap)
            result = solve_air_transition(anchor, world, request)
            if result.status is not SolveStatus.SOLVED:
                raise AssertionError(result)
            cls.proved[gap] = segment, anchor, world, request, result.proof

    def test_long_jump_is_registered_without_planner_edges(self):
        self.assertIs(ACTION_REGISTRY.for_type(LongJumpSegment), LONG_JUMP_SPEC)
        self.assertEqual(LONG_JUMP_SPEC.search_offsets(None), ())
        self.assertEqual(LONG_JUMP_SPEC.build_edges(None, None, None), ())
        self.assertEqual(DEFAULT_AIR_TRANSITION_POLICIES['long_jump'].kind, 'long_jump')

    def test_long_jump_tail_can_only_release_to_neutral(self):
        request = AirTransitionSolveRequest(
            'long_jump', (0, 1), LandingRegion(.3, .7, 3.3, 3.7, 64.),
            CandidateExecutionWindow(11, 12),
            policy=DEFAULT_AIR_TRANSITION_POLICIES['long_jump'])
        reverse = FallbackCandidate('reverse', TickInput(-1., 0., False, False, False, 0.))
        with self.assertRaisesRegex(ContractViolation, 'neutral'):
            replace(request, fallback_candidates=(reverse,))

    def test_policy_can_disable_preloading_for_the_same_registered_kind(self):
        for gap, (_, anchor, world, request, proof) in self.proved.items():
            with self.subTest(gap=gap):
                selected = next(template for template in request.policy.templates
                    if template.pre_action_forward_ticks == proof.preloaded_tail.jump_command_index)
                enabled = replace(request, policy=replace(request.policy, templates=(selected,)))
                self.assertIs(solve_air_transition(anchor, world, enabled).status, SolveStatus.SOLVED)
                disabled = replace(enabled, policy=replace(enabled.policy, preloaded_air_tail=False))
                reverse = FallbackCandidate('reverse', TickInput(-1., 0., False, False, False, 0.))
                self.assertEqual(replace(disabled, fallback_candidates=(reverse,)).fallback_candidates,
                                 (reverse,))
                solved = solve_air_transition(anchor, world, disabled)
                self.assertIs(solved.status, SolveStatus.NO_SOLUTION_WITHIN_SEARCH)
                self.assertIn('release_recovery_not_safe', solved.reasons)
                with self.assertRaises(ContractViolation):
                    replace(proof, solver_policy=disabled.policy)

    def test_policy_can_enable_preloading_for_another_registered_kind(self):
        _, anchor, world, request, _ = self.proved[2]
        policy = replace(request.policy, kind='jump_gap', preloaded_air_tail=True)
        request = replace(request, kind='jump_gap', policy=policy)
        solved = solve_air_transition(anchor, world, request)
        self.assertIs(solved.status, SolveStatus.SOLVED, solved)
        self.assertEqual(solved.proof.kind, 'jump_gap')
        self.assertEqual(solved.proof.preloaded_tail.tick_count, 11)
        revalidated = revalidate_air_transition(solved.proof, anchor, world, request.execution_window)
        self.assertIs(revalidated.status, SolveStatus.SOLVED, revalidated)
        self.assertEqual(revalidated.proof.preloaded_tail, solved.proof.preloaded_tail)
        self.assertTrue(all(variant.preloaded_tail is not None
                            for variant in revalidated.proof.delayed_start_variants))

    def test_policy_preloading_requires_boolean_and_survives_pickle(self):
        policy = DEFAULT_AIR_TRANSITION_POLICIES['long_jump']
        for value in (None, 0, 1, 'true'):
            with self.subTest(value=value), self.assertRaises(ContractViolation):
                replace(policy, preloaded_air_tail=value)
        for enabled in (False, True):
            with self.subTest(enabled=enabled):
                changed = replace(policy, preloaded_air_tail=enabled)
                restored = pickle.loads(pickle.dumps(changed))
                self.assertEqual(restored, changed)
                self.assertIs(restored.preloaded_air_tail, enabled)
                self.assertEqual(len(changed.__getstate__()), 7 if enabled else 6)

    def test_only_the_new_policy_declares_a_preloaded_airborne_tail(self):
        self.assertEqual({kind for kind, policy in DEFAULT_AIR_TRANSITION_POLICIES.items()
                          if policy.preloaded_air_tail}, {'long_jump'})

    def test_independent_policy_keeps_the_existing_entry_limits(self):
        gap = DEFAULT_AIR_TRANSITION_POLICIES['jump_gap']
        long = DEFAULT_AIR_TRANSITION_POLICIES['long_jump']
        self.assertIsNot(gap, long)
        for name in ('maximum_entry_speed_blocks_per_second',
                     'direction_check_minimum_speed_blocks_per_second',
                     'maximum_velocity_heading_error_degrees'):
            self.assertEqual(getattr(gap, name), getattr(long, name))
        self.assertEqual(tuple(t.pre_action_forward_ticks for t in long.templates), (0, 1, 2))
        self.assertTrue(all(t.post_action_until_landing and t.post_action_sprint
                            and t.post_action_axis == 1 for t in long.templates))

    def test_each_boundary_proves_remaining_tail_then_neutral(self):
        for gap, (_, _, _, _, proof) in self.proved.items():
            for variant in (proof, *proof.delayed_start_variants):
                with self.subTest(gap=gap, tick=variant.trajectory[0].movement_tick_id):
                    preload = variant.preloaded_tail
                    self.assertEqual(preload.start_tick_offset, 1)
                    self.assertEqual(preload.tick_count, 11)
                    self.assertEqual(preload.movement, MovementV1(forward=1, sprint=True))
                    self.assertFalse(variant.trajectory[preload.jump_command_index + 1].on_ground)
                    self.assertTrue(variant.trajectory[preload.end_boundary_index].on_ground)
                    for tail in variant.fallback_tails:
                        b = tail.boundary_index
                        if b <= preload.jump_command_index or b >= preload.end_boundary_index:
                            remaining = 0
                            self.assertEqual(tail.preloaded_inputs, ())
                        else:
                            remaining = preload.end_boundary_index - b
                            self.assertEqual(len(tail.preloaded_inputs), remaining)
                        self.assertEqual(tail.preloaded_inputs,
                                         variant.tick_inputs[b:b + remaining])
                        self.assertTrue(all(value.forward == 0. and value.strafe == 0.
                            and not value.jump and not value.sprint and not value.sneak
                            for value in tail.inputs[remaining:]))
                    self.assertEqual(proof.commands[preload.end_boundary_index].movement,
                                     MovementV1(forward=1))

    def test_the_old_immediate_neutral_rule_rejects_both_long_jumps(self):
        for gap, (_, _, world, request, proof) in self.proved.items():
            with self.subTest(gap=gap):
                evidence = _release_recovery_evidence(proof.trajectory, world, request)
                self.assertIs(evidence.status, SolveStatus.NO_SOLUTION_WITHIN_SEARCH)
                self.assertEqual(len(evidence.fallback_tails), proof.preloaded_tail.jump_command_index + 1)

    def test_preloaded_ticks_are_bounded_and_cannot_jump(self):
        for count in (0, 21, True):
            with self.subTest(count=count), self.assertRaises(ContractViolation):
                PreloadedMotionTail(MovementV1(forward=1, sprint=True), 0, count, 0.)
        for count in (1, 20):
            self.assertEqual(PreloadedMotionTail(MovementV1(forward=1, sprint=True),
                                                0, count, 0.).tick_count, count)
        with self.assertRaises(ContractViolation):
            PreloadedMotionTail(MovementV1(forward=1, jump=True, sprint=True), 0, 11, 0.)

    def test_tampered_tail_and_fallback_prefix_are_rejected(self):
        proof = self.proved[3][-1]
        with self.assertRaises(ContractViolation):
            replace(proof, preloaded_tail=replace(proof.preloaded_tail, tick_count=10))
        with self.assertRaises(ContractViolation):
            replace(proof, preloaded_tail=None)
        with self.assertRaises(ContractViolation):
            replace(proof, preloaded_tail=replace(proof.preloaded_tail, jump_command_index=0))
        with self.assertRaises(ContractViolation):
            replace(proof, preloaded_tail=replace(proof.preloaded_tail, movement_yaw_radians=.1))
        index = proof.preloaded_tail.jump_command_index + 1
        tail = proof.fallback_tails[index]
        with self.assertRaises(ContractViolation):
            replace(tail, preloaded_inputs=None)
        with self.assertRaises(ContractViolation):
            replace(tail, preloaded_inputs=tail.preloaded_inputs[:-1])
        with self.assertRaises(ContractViolation):
            replace(proof, fallback_tails=(*proof.fallback_tails[:index], object(),
                                         *proof.fallback_tails[index + 1:]))

    def test_revalidation_and_pickle_keep_each_start_variants_tail(self):
        for gap, (_, anchor, world, request, proof) in self.proved.items():
            with self.subTest(gap=gap):
                restored = pickle.loads(pickle.dumps(proof))
                self.assertEqual(restored, proof)
                self.assertEqual(len(proof.delayed_start_variants), 1)
                self.assertIsNot(proof.preloaded_tail, proof.delayed_start_variants[0].preloaded_tail)
                self.assertEqual(proof.start_variant(request.execution_window.earliest_start_tick).preloaded_tail,
                                 proof.preloaded_tail)
                revalidated = revalidate_air_transition(proof, anchor, world, request.execution_window)
                self.assertIs(revalidated.status, SolveStatus.SOLVED)
                self.assertEqual(revalidated.proof.preloaded_tail, proof.preloaded_tail)
                self.assertEqual(revalidated.proof.delayed_start_variants,
                                 proof.delayed_start_variants)

    def test_without_successor_landing_input_ends_before_neutral_stop(self):
        _, anchor, world, request = long_jump_fixture(2, moving_exit=False, walking=True)
        solved = solve_air_transition(anchor, world, request)
        self.assertIs(solved.status, SolveStatus.SOLVED, solved)
        proof = solved.proof
        self.assertIsNone(proof.continuation)
        self.assertTrue(all(command.movement == MovementV1()
                            for command in proof.commands[proof.preloaded_tail.end_boundary_index:]))
        self.assertTrue(proof.exit_state.on_ground)
        self.assertLessEqual(math.hypot(*proof.exit_state.velocity_blocks_per_tick[::2]), .01 + 1.e-9)

    def test_turning_walk_owns_only_the_forward_landing_boundary(self):
        _, anchor, world, request = long_jump_fixture(2)
        anchor = replace(anchor, physics_state=replace(anchor.physics_state, position=(.66, 64., .5)))
        continuation = turn_exit_window((0, 1), ((.5, 64., 3.5), (1.5, 64., 3.5)), 4.4)
        turning = replace(request, exit_direction=(1, 0), continuation=continuation)
        solved = solve_air_transition(anchor, world, turning)
        self.assertIs(solved.status, SolveStatus.SOLVED, solved)
        proof = solved.proof
        self.assertGreater(proof.exit_state.position[0], request.landing.max_x)
        self.assertTrue(continuation.accepts(proof.exit_state))
        self.assertEqual(len(proof.fallback_tails), len(proof.trajectory))
        revalidated = revalidate_air_transition(proof, anchor, world, turning.execution_window)
        self.assertIs(revalidated.status, SolveStatus.SOLVED, revalidated)

        terminal = replace(turning, exit_direction=None, exit_motion_ticks=0, continuation=None)
        for position, current_request, expected in (
                ((.25, 64., 3.5), turning, ('successor_entry',)),
                ((.758, 64., 3.2), turning, ('landing_recovery_margin',)),
                ((1.2, 64., 3.5), turning, ('successor_entry',)),
                ((.758, 64., 3.5), terminal, ('landing_recovery_margin',)),
                ((.6, 64., 3.5), terminal, ())):
            with self.subTest(position=position, terminal=current_request is terminal):
                state = replace(proof.exit_state, position=position)
                if current_request is terminal:
                    state = replace(state, velocity_blocks_per_tick=(0., 0., 0.))
                validation = validate_gap_trajectory(
                    (*proof.trajectory[:-1], state), proof.step_events, current_request)
                self.assertEqual(validation.reasons, expected)
                self.assertEqual(validation.accepted, not expected)

    def test_long_jump_keeps_the_existing_movement_mode(self):
        from mc2p.motion_nav.movement_transition import (
            MovementTransition, MovementStateClass, ResourceChange, CancellationMode,
        )
        segment = self.proved[2][0]
        state_class = MovementStateClass(MovementMode.WALK, 'standing', 0., 3.)
        transition = MovementTransition('long-jump', 'test', MovementMode.JUMP_GAP,
            state_class, (state_class,), .7, (), ResourceChange(),
            CancellationMode.SAFE_LANDING, CancellationMode.SAFE_LANDING)
        self.assertIs(replace(segment.edge, transition=transition).transition.mode,
                      MovementMode.JUMP_GAP)
        with self.assertRaises(ContractViolation):
            replace(segment.edge, transition=replace(transition, mode=MovementMode.SPRINT))

    def test_planning_variants_participate_in_the_heuristic_lower_bound(self):
        from pathlib import Path
        from mc2p.motion_nav.actions.profiles import ActionProfiles
        from mc2p.motion_nav.known_map_planner import _SurfaceExpander, KnownMapBounds
        from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
        from tests.motion_nav.test_b07_surface_planning import flat_surface_world, ordinary_profile
        profiles = NavigationSessionProfiles.load(Path('config/motion-navigation')).action_profiles
        self.assertEqual(tuple(p.horizontal_cells for p in profiles['long_jump']), (3, 4))
        without_long_jump = ActionProfiles(tuple((name, value) for name, value in profiles.items()
                                                if name != 'long_jump'))
        world = flat_surface_world(2).view()
        args = (world, KnownMapBounds(0, 1, 1, 1, 0, 0, True), ordinary_profile())
        old = _SurfaceExpander(*args, without_long_jump)
        new = _SurfaceExpander(*args, profiles)
        self.assertEqual(new.horizontal_cost_lower_bound(), min(
            old.horizontal_cost_lower_bound(),
            *(p.cost_seconds / p.horizontal_cells for p in profiles['long_jump'])))
        self.assertEqual(new.horizontal_cost_lower_bound_ticks(), 3)


if __name__ == '__main__':
    unittest.main()
