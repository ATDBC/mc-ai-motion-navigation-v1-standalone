"""Ground recovery checks straight clearance and any positive support."""
from dataclasses import replace
import unittest
import math
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.action_route_executor import ActionRouteState
from mc2p.motion_nav.async_work import AsyncComputationScope
from mc2p.motion_nav.geometry import QueryStatus, SupportResult, SweepResult, query_support
from mc2p.motion_nav.motion_candidate import (
    MotionCandidateAdmitter, MotionCandidateStatus, VerifiedMotionExecutorState,
)
from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.retry_ledger import RetryLedger
from mc2p.motion_nav.world_model import BlockGeometry
from tests.motion_nav import test_b10_motion_candidate as candidates
from tests.motion_nav.test_navigation_session import _known_world
from tests.motion_nav.test_r27_async_admission import DeferredMotionWorker


class GroundedEntryUnconnectedReanchorTests(unittest.TestCase):
    def gap_owner(self):
        anchor, world, route, executor = (
            candidates.VerifiedMotionRouteIntegrationTests().coordinator_fixture())
        _, reusable = candidates.solved_candidate()
        context = replace(reusable.context,
            planning_request_id=route.source_request_id,
            planning_generation=route.planning_generation,
            goal_id=route.goal_id, goal_revision=route.goal_revision,
            route_id=route.route_id, route_revision=route.route_revision,
            action_index=0)
        reusable = replace(reusable, context=context)
        admitted = MotionCandidateAdmitter().admit(
            reusable, anchor,
            planning_request_id=context.planning_request_id,
            planning_generation=context.planning_generation,
            goal_id=context.goal_id, goal_revision=context.goal_revision,
            route_id=context.route_id, route_revision=context.route_revision,
            action_index=0, candidate_revision=context.candidate_revision,
            damage_budget=context.damage_budget, intended_start_tick=11,
            changed_cells=())
        self.assertIs(admitted.status, MotionCandidateStatus.ACCEPTED)
        retries = RetryLedger(route.goal_id)
        owner = MotionRouteCoordinator(route, executor, DeferredMotionWorker(),
            retry_ledger=retries,
            computation_scope=AsyncComputationScope(route.world_session, retries.task_id, 1))
        frame = candidates.VerifiedMotionRouteIntegrationTests.frame(world._world, anchor.physics_state, 1)
        owner.start(frame)
        owner.executor.install_verified_motion(admitted.candidate)
        self.addCleanup(owner.result_inbox.close)
        fixture = owner, frame, anchor, world, InputApplicationLedger(), None
        self.decide(fixture)
        return fixture

    def lost_on_ground(self, fixture, position=(.5, 64., .65)):
        owner, _, anchor, world, ledger, worker = fixture
        controller = owner.executor._controller
        controller.state = VerifiedMotionExecutorState.INPUT_LOST
        controller._command_index = 1
        owner.executor.state = ActionRouteState.INPUT_LOST
        physics = replace(anchor.physics_state, movement_tick_id=11,
            position=position, velocity_blocks_per_tick=(0., -.0784000015258789, -.05))
        frame = candidates.VerifiedMotionRouteIntegrationTests.frame(world._world, physics, 2)
        anchor = replace(anchor, physics_state=physics, movement_tick_id=11,
                         observation_sequence_id=frame.body.sequence_id)
        return owner, frame, anchor, world, ledger, worker

    def decide(self, fixture):
        owner, frame, anchor, world, ledger, _ = fixture
        return owner.decide(frame, anchor, ledger, world,
                            changed_cells=(), current_scope=owner.computation_scope)

    def assert_reanchor(self, fixture, status):
        with patch('mc2p.motion_nav.motion_coordination.verified_ground_target_movement',
                   side_effect=AssertionError('unconnected entry must not be pursued')), \
                patch.object(fixture[0].executor, 'cancel', wraps=fixture[0].executor.cancel) as cancel:
            decision = self.decide(fixture)
        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
        self.assertEqual(decision.reason_code,
                         f'grounded_entry_unconnected_requires_reanchor:{status}')
        cancel.assert_called_once_with()
        self.assertFalse(fixture[0].retry_ledger.active_waits())
        self.assertFalse(decision.movement.sneak)
        return decision

    def test_same_height_after_gap_reanchors_without_pursuing_old_entry(self):
        fixture = self.lost_on_ground(self.gap_owner(), (.5, 64., 3.5))
        self.assert_reanchor(fixture, 'blocked')

    def test_connected_platform_keeps_the_existing_recovery_input(self):
        fixture = self.lost_on_ground(self.gap_owner())
        decision = self.decide(fixture)
        self.assertEqual(decision.reason_code, 'recovering_grounded_verified_entry')
        self.assertEqual(decision.movement, MovementV1(forward=-1, sneak=True))
        self.assertIs(decision.state, ActionRouteState.RUNNING)
        self.assertFalse(fixture[0].executor._cancel_requested)

    def test_connection_missing_information_is_reported(self):
        fixture = self.lost_on_ground(self.gap_owner())
        with patch('mc2p.motion_nav.motion_coordination.query_support',
                   return_value=SupportResult(QueryStatus.NEEDS_INFORMATION, (), 0., 0.), create=True):
            self.assert_reanchor(fixture, 'needs_information')

    def test_first_unsupported_or_blocked_support_is_reported(self):
        for status in (QueryStatus.UNSUPPORTED, QueryStatus.BLOCKED):
            with self.subTest(status=status):
                fixture = self.lost_on_ground(self.gap_owner())
                with patch('mc2p.motion_nav.motion_coordination.query_support',
                           side_effect=[SupportResult(status, (), 0., 0.),
                                        AssertionError('stop after the first non-feasible sample')],
                           create=True) as support:
                    self.assert_reanchor(fixture, status.name.lower())
                support.assert_called_once()

    def test_small_positive_support_can_connect_back_to_the_platform(self):
        fixture = self.lost_on_ground(self.gap_owner(), (.5, 64., 1.29))
        owner, frame, _, _, _, _ = fixture
        support = query_support(frame.body.body_box, frame.world, vertical_tolerance=.10)
        self.assertIs(support.status, QueryStatus.FEASIBLE)
        self.assertGreater(support.support_fraction, 0.)
        self.assertLess(support.support_fraction, .05)
        status = owner._grounded_entry_connection_status(frame.world, frame.body.body_box, 0., -.10)
        self.assertIs(status, QueryStatus.FEASIBLE)

    def test_every_frame_checks_the_connection_again(self):
        fixture = self.lost_on_ground(self.gap_owner())
        feasible = SupportResult(QueryStatus.FEASIBLE, (), .01, .01)
        missing = SupportResult(QueryStatus.NEEDS_INFORMATION, (), 0., 0.)
        with patch('mc2p.motion_nav.motion_coordination.query_support',
                   side_effect=[feasible, feasible, missing], create=True) as support:
            decision = self.decide(fixture)
            self.assertEqual(decision.reason_code, 'recovering_grounded_verified_entry')
            self.assert_reanchor(fixture, 'needs_information')
        self.assertEqual(support.call_count, 3)

    def test_samples_exclude_start_include_end_and_use_at_most_point_one_spacing(self):
        fixture = self.gap_owner()
        owner, frame, _, _, _, _ = fixture
        body = frame.body.body_box
        dx, dz = .31, .17
        checked = []
        def support(sample, world, *, vertical_tolerance):
            self.assertIs(world, frame.world)
            self.assertEqual(vertical_tolerance, .10)
            self.assertNotEqual(sample, body)
            checked.append(sample)
            return SupportResult(QueryStatus.FEASIBLE, (), .01, .01)
        with patch('mc2p.motion_nav.motion_coordination.query_support', support, create=True):
            status = owner._grounded_entry_connection_status(frame.world, body, dx, dz)
        self.assertIs(status, QueryStatus.FEASIBLE)
        self.assertEqual(len(checked), math.ceil(math.hypot(dx, dz) / .10))
        self.assertEqual(checked[-1], body.moved(dx, 0., dz))
        previous = body
        for sample in checked:
            self.assertLessEqual(math.hypot(sample.min_x - previous.min_x,
                                           sample.min_z - previous.min_z), .10 + 1.e-12)
            previous = sample

    def test_wall_clearance_rejects_before_support_sampling(self):
        owner, frame, _, _, _, _ = self.gap_owner()
        stone = BlockGeometry.full_cube('minecraft:stone')
        world = _known_world({(0, 64, 1): stone, (0, 65, 1): stone}).view()
        with patch('mc2p.motion_nav.motion_coordination.query_support',
                   side_effect=AssertionError('blocked sweep must return first'), create=True):
            status = owner._grounded_entry_connection_status(world, frame.body.body_box, 0., 2.)
        self.assertIs(status, QueryStatus.BLOCKED)

    def test_zero_displacement_still_sweeps_without_sampling_the_start(self):
        owner, frame, _, _, _, _ = self.gap_owner()
        with patch('mc2p.motion_nav.motion_coordination.sweep',
                   return_value=SweepResult(QueryStatus.FEASIBLE, ()), create=True) as sweep, \
                patch('mc2p.motion_nav.motion_coordination.query_support',
                      side_effect=AssertionError('the start must not be sampled'), create=True):
            status = owner._grounded_entry_connection_status(frame.world, frame.body.body_box, 0., 0.)
        self.assertIs(status, QueryStatus.FEASIBLE)
        sweep.assert_called_once_with(frame.body.body_box, (0., 0., 0.), frame.world)


if __name__ == '__main__':
    unittest.main()
