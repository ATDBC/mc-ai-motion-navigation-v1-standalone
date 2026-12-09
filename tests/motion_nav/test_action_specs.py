"""Action rules are explicit, immutable, and reject unregistered action types."""
from dataclasses import FrozenInstanceError, replace
import hashlib
from types import SimpleNamespace
import unittest

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.action_route import (
    ControlledDropSegment, JumpGapSegment, JumpUpSegment, StepSegment, WalkSegment,
)
from mc2p.motion_nav.actions.contracts import BodyCommitment, StopHold
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY, ActionRegistry
from mc2p.motion_nav.actions.long_jump import LongJumpSegment


class ActionSpecContractTests(unittest.TestCase):
    def test_entry_permissions_are_required_and_immutable(self):
        spec = ACTION_REGISTRY.for_type(ControlledDropSegment)
        for member in ('entry_poses', 'requires_sprint_food',
                       'checks_entry_velocity_direction', 'allows_wall_contact_while_preparing',
                       'can_settle_on_ground_before_start', 'may_start_from_own_entry_window'):
            with self.subTest(member=member), self.assertRaises(ContractViolation):
                ActionRegistry((replace(spec, **{member: None}),))
        for poses in (set(), frozenset(), frozenset({'standing'}),
                      frozenset({('crouching', 'yes')})):
            with self.subTest(poses=poses), self.assertRaises(ContractViolation):
                ActionRegistry((replace(spec, entry_poses=poses),))

    def test_route_entry_keeps_window_and_transition_state_contracts_separate(self):
        spec = ACTION_REGISTRY.for_type(WalkSegment)
        entry, window = object(), object()
        action = SimpleNamespace(transition=SimpleNamespace(entry=entry), traversal_plan=None)
        self.assertEqual(spec.route_entry_window(action), (None, entry))
        action.traversal_plan = SimpleNamespace(entry_window=window)
        self.assertEqual(spec.route_entry_window(action), (window, None))
        action.traversal_plan = action.transition = None
        self.assertEqual(spec.route_entry_window(action), (None, None))
        for spec in ACTION_REGISTRY.specs:
            if spec.segment_type is not WalkSegment:
                self.assertEqual(spec.route_entry_window(SimpleNamespace(entry_window=window)),
                                 (window, None))

    def test_moving_handoff_and_direct_continuation_keep_distinct_mode_rules(self):
        from mc2p.motion_nav.movement_transition import MovementMode
        for spec in ACTION_REGISTRY.specs:
            for mode in (None, *MovementMode):
                for plan in (None, object()):
                    action = SimpleNamespace(
                        transition=None if mode is None else SimpleNamespace(mode=mode),
                        traversal_plan=plan,
                    )
                    with self.subTest(kind=spec.kind_name, mode=mode, plan=plan):
                        ordinary = spec.segment_type is WalkSegment and plan is None
                        self.assertEqual(spec.accepts_moving_handoff(action),
                                         ordinary and mode in (None, MovementMode.WALK))
                        for traversal_ready in (False, True):
                            with self.subTest(traversal_ready=traversal_ready):
                                self.assertEqual(
                                    spec.may_continue_during_direct(action, traversal_ready),
                                    spec.segment_type is WalkSegment and (plan is None or traversal_ready),
                                )

    def test_execution_and_view_declarations_are_explicit_and_validated(self):
        from mc2p.motion_nav.actions.contracts import ExecutionMode
        for spec in ACTION_REGISTRY.specs:
            self.assertIs(spec.execution_mode, ExecutionMode.PYTHON_PER_TICK)
            self.assertTrue(callable(spec.create_controller))
            self.assertTrue(callable(spec.accepts_route_look_binding))
            self.assertIs(spec.tracking_activity, spec.segment_type is WalkSegment)
            for member in ('execution_mode', 'create_controller',
                           'accepts_route_look_binding', 'tracking_activity'):
                with self.subTest(kind=spec.kind_name, member=member):
                    with self.assertRaises(ContractViolation):
                        ActionRegistry((replace(spec, **{member: None}),))

    def test_route_look_binding_keeps_walk_mode_and_traversal_behavior(self):
        from mc2p.motion_nav.movement_transition import MovementMode
        spec = ACTION_REGISTRY.for_type(WalkSegment)
        for mode in (None, *MovementMode):
            for traversal in (None, object()):
                action = SimpleNamespace(
                    transition=None if mode is None else SimpleNamespace(mode=mode),
                    traversal_plan=traversal,
                )
                self.assertEqual(spec.accepts_route_look_binding(action),
                                 mode in (None, MovementMode.WALK))
        for spec in ACTION_REGISTRY.specs:
            if spec.segment_type is not WalkSegment:
                self.assertFalse(spec.accepts_route_look_binding(object()))

    def test_all_actions_are_registered_with_explicit_safety(self):
        self.assertEqual(ACTION_REGISTRY.registered_types, frozenset({
            WalkSegment, JumpUpSegment, StepSegment, JumpGapSegment, ControlledDropSegment,
            LongJumpSegment,
        }))
        for spec in ACTION_REGISTRY.specs:
            self.assertIsInstance(spec.body_commitment, BodyCommitment)
            self.assertIs(type(spec.requires_verified_motion), bool)
            self.assertIs(type(spec.needs_background_solving), bool)
            self.assertIs(type(spec.stop_hold), StopHold)
            self.assertTrue(callable(spec.expected_damage_points))

    def test_duplicate_or_unknown_action_is_rejected(self):
        with self.assertRaises(ContractViolation):
            ActionRegistry(ACTION_REGISTRY.specs + (ACTION_REGISTRY.specs[0],))
        with self.assertRaises(ContractViolation):
            ACTION_REGISTRY.require(object())

    def test_edge_lookup_is_exact_and_rejects_unknown_or_duplicate_declarations(self):
        spec = ACTION_REGISTRY.for_type(WalkSegment)
        self.assertIs(ACTION_REGISTRY.for_edge(spec.edge_type), spec)
        class UnregisteredWalkEdge(spec.edge_type):
            pass
        for edge_type in (object, UnregisteredWalkEdge):
            with self.subTest(edge_type=edge_type):
                with self.assertRaises(ContractViolation):
                    ACTION_REGISTRY.for_edge(edge_type)
        with self.assertRaisesRegex(ContractViolation, 'duplicate action edge'):
            ActionRegistry((spec, replace(spec, kind_name='duplicate_edge', segment_type=object)))

    def test_geometry_and_identity_declarations_are_required(self):
        spec = ACTION_REGISTRY.for_type(WalkSegment)
        for member in ('kind_name', 'edge_type', 'segment_end_position',
                       'following_motion_base_position', 'segment_path_length',
                       'edge_route_profile_id', 'edge_identity_profile_id',
                       'progress_fingerprint', 'initial_connection_fixed_route_id',
                       'terminal_path_length_override'):
            with self.subTest(member=member):
                with self.assertRaises(ContractViolation):
                    ActionRegistry((replace(spec, **{member: None}),))

    def test_walk_keeps_polyline_length_and_distinct_route_identity_profiles(self):
        spec = ACTION_REGISTRY.for_type(WalkSegment)
        points = tuple(SimpleNamespace(x=x, y=64., z=z)
                       for x,z in ((0.,0.), (3.,0.), (3.,4.)))
        action = SimpleNamespace(fixed_route=SimpleNamespace(points=points, route_id='tail-route'),
                                 traversal_plan=None)
        edge = SimpleNamespace(transition=SimpleNamespace(trajectory_profile_id='walk-profile'))
        self.assertEqual(spec.segment_path_length(action), 7.)
        self.assertEqual(spec.segment_end_position(action), (3.,64.,4.))
        self.assertEqual(spec.initial_connection_fixed_route_id(action), 'tail-route')
        self.assertIsNone(spec.edge_route_profile_id(edge))
        self.assertEqual(spec.edge_identity_profile_id(edge), 'walk-profile')
        self.assertEqual(spec.edge_identity_profile_id(SimpleNamespace(transition=None)), '')
        expected = hashlib.sha256(b'((0.0, 64.0, 0.0), (3.0, 64.0, 4.0))').hexdigest()[:24]
        self.assertEqual(spec.progress_fingerprint(action), expected)
        self.assertEqual(spec.terminal_path_length_override(action, 12., 2.), 10.)
        action.traversal_plan = object()
        self.assertIsNone(spec.terminal_path_length_override(action, 12., 2.))

    def test_jump_up_preserves_integer_goal_and_centered_following_base(self):
        spec = ACTION_REGISTRY.for_type(JumpUpSegment)
        action = SimpleNamespace(edge=SimpleNamespace(start=(0,64,0), end=(1,65,0)))
        self.assertEqual(spec.segment_end_position(action), (1,65,0))
        self.assertEqual(spec.following_motion_base_position(action), (1.5,65.,.5))
        self.assertAlmostEqual(spec.segment_path_length(action), 2. ** .5)
        expected = hashlib.sha256(b'((0, 64, 0), (1, 65, 0))').hexdigest()[:24]
        self.assertEqual(spec.progress_fingerprint(action), expected)

    def test_missing_safety_declarations_are_rejected_at_registration(self):
        spec = ACTION_REGISTRY.for_type(ControlledDropSegment)
        for member in ('body_commitment', 'requires_verified_motion',
                       'expected_damage_points', 'stop_hold', 'solve_timing',
                       'tracks_damage', 'damage_committed'):
            with self.subTest(member=member):
                with self.assertRaises(ContractViolation):
                    ActionRegistry((replace(spec, **{member: None}),))

    def test_background_solving_must_have_a_kind_and_geometry(self):
        spec = ACTION_REGISTRY.for_type(ControlledDropSegment)
        for changes in ({'solve_kind': None}, {'solve_geometry': None}):
            with self.subTest(changes=changes):
                with self.assertRaises(ContractViolation):
                    ActionRegistry((replace(spec, **changes),))


    def test_spec_and_stop_declarations_cannot_store_execution_state(self):
        spec = ACTION_REGISTRY.for_type(ControlledDropSegment)
        with self.assertRaises(FrozenInstanceError):
            spec.body_commitment = BodyCommitment.GROUND
        with self.assertRaises((FrozenInstanceError, AttributeError, TypeError)):
            spec.owner_id = 'one-run-owner'
        with self.assertRaises(FrozenInstanceError):
            spec.stop_hold.same_frame_protection = False
        self.assertFalse(hasattr(spec, '__dict__'))




    def test_collected_geometry_and_safety_facts_match_the_frozen_corpus(self):
        import json
        from dataclasses import asdict
        from pathlib import Path
        from types import SimpleNamespace
        from mc2p.motion_nav.actions.common import air_entry_limits
        from mc2p.motion_nav.actions.registry import action_spec
        from mc2p.contracts.action_v1 import MovementV1
        from tests.motion_nav.action_spec_fixtures import geometry_action
        corpus = json.loads(Path('evidence/motion_navigation/redesign-m1/controlled-drop-corpus.json').read_text())
        self.assertEqual(len(corpus), 9)
        anchor = SimpleNamespace(physics_state=SimpleNamespace(body_width=.6))
        for record in corpus:
            action = geometry_action(record['action'])
            expected, spec = record['expected'], action_spec(action)
            self.assertEqual(spec.expected_damage_points(action), expected['damage_points'])
            self.assertIs(spec.body_commitment, BodyCommitment.TRANSITION)
            self.assertIs(spec.entry_limits, air_entry_limits)
            self.assertTrue(spec.requires_verified_motion)
            self.assertTrue(spec.stop_hold.same_frame_protection)
            self.assertEqual(spec.stop_hold.information_movement, MovementV1(sneak=True))
            self.assertEqual(spec.stop_hold.dependency_movement, MovementV1(sneak=True))
            self.assertEqual(spec.solve_kind, expected['solve_kind'])
            self.assertEqual(spec.entry_observation(action, None, require_landing_sight=True).needs_acquisition_before_solve,
                             expected['requires_acquisition'])
            geometry = spec.solve_geometry(action, anchor)
            self.assertEqual(geometry.direction, tuple(expected['direction']))
            self.assertEqual(asdict(geometry.landing), expected['landing'])
            for case in expected['completion_cases']:
                frame = SimpleNamespace(body=SimpleNamespace(
                    position=case['position'], is_on_ground=case['grounded']))
                self.assertEqual(spec.completed(action, frame), case['completed'])


if __name__ == '__main__':
    unittest.main()
