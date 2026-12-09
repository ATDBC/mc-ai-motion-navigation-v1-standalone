"""An unrelated controller and result plug into the fixed action interface."""
from dataclasses import replace
import unittest

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY, ActionRegistry
from mc2p.motion_nav.action_route import ControlledDropSegment








class ControllerAdapterTests(unittest.TestCase):
    def test_verified_controller_exposes_protocol_without_ground_tracking(self):
        from mc2p.motion_nav.actions.common import VerifiedMotionExecutor
        from mc2p.motion_nav.actions.contracts import ActionController
        from mc2p.motion_nav.motion_candidate import VerifiedMotionExecutorState
        controller = VerifiedMotionExecutor()
        self.assertIsInstance(controller, ActionController)
        controller.set_handoff_target(object())
        controller.request_cancel()
        self.assertIs(controller.state, VerifiedMotionExecutorState.IDLE)
        self.assertTrue(controller.discard_unstarted_proof())
        self.assertFalse(controller.requires_safe_handoff(True))

    def test_feedback_controllers_explicitly_omit_proof_operations(self):
        from mc2p.motion_nav.actions.walk import FixedRouteController
        from mc2p.motion_nav.actions.step import StepController
        from mc2p.motion_nav.actions.contracts import ActionController
        from tests.motion_nav.test_b07_step_transition import profile as step_profile
        from tests.motion_nav.test_fixed_route_walk import profile as ground_profile
        for controller in (FixedRouteController(ground_profile()), StepController(step_profile())):
            with self.subTest(controller=type(controller).__name__):
                self.assertIsInstance(controller, ActionController)
                if isinstance(controller, FixedRouteController):
                    self.assertIsNone(controller.register_submission(
                        0, control_sequence=1, requested_movement_tick=1))
                else:
                    with self.assertRaisesRegex(ContractViolation, 'not verified motion'):
                        controller.register_submission(0, control_sequence=1, requested_movement_tick=1)
                self.assertIsNone(controller.predicted_exit_state())
                self.assertIsNone(controller.entry_state())
                self.assertIsNone(controller.predicted_exit_hold_input())
                self.assertFalse(controller.has_started())
                self.assertIsNone(controller.can_start_from(None))
                self.assertFalse(controller.discard_unstarted_proof())
                self.assertFalse(controller.can_reprepare_grounded(None, True))
                self.assertFalse(controller.retain_landing_after_input_loss(None))
                self.assertFalse(controller.requires_safe_handoff(False))
                self.assertTrue(controller.requires_safe_handoff(True))
                with self.assertRaisesRegex(ContractViolation, 'current air action'):
                    controller.stop_protection(None, None, None)

    def test_entry_limits_must_be_callable(self):
        spec = ACTION_REGISTRY.for_type(ControlledDropSegment)
        with self.assertRaises(ContractViolation):
            ActionRegistry((replace(spec, entry_limits=object()),))

    def test_entry_and_handoff_functions_are_required(self):
        spec = ACTION_REGISTRY.for_type(ControlledDropSegment)
        for member in ('entry_limits', 'accepts_moving_handoff', 'route_entry_window',
                       'ground_continuation', 'may_continue_during_direct',
                       'allows_forward_route_entry', 'edge_requires_ground_traversal_proof',
                       'requires_height_traversal_proof', 'accepts_ground_continuation'):
            with self.subTest(member=member), self.assertRaises(ContractViolation):
                ActionRegistry((replace(spec, **{member: None}),))
