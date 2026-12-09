
from mc2p.motion_nav.actions.profiles import ActionProfiles
"""Formal product cases retain body responsibility while recovering an entry."""
import json
from pathlib import Path
import unittest
import math
from unittest.mock import patch

from dataclasses import replace
from mc2p.motion_nav import motion_coordination
from mc2p.motion_nav.action_route import ActionRoute, WalkSegment
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor, ActionRouteState
from mc2p.motion_nav.fixed_route import FixedRoute, RoutePoint
from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.hazards import HazardGrade
from mc2p.motion_nav.online_motion import ProjectionStatus, project_movement_command
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.recovery import choose_recovery
from mc2p.motion_nav.safety import evaluate_body_release_state
from mc2p.motion_nav.geometry import query_support
from mc2p.motion_nav.world_model import BlockGeometry
from tests.motion_nav.test_b07_step_route import frame
from tests.motion_nav.test_b07_surface_planning import ordinary_profile
from tests.motion_nav.test_jump_up import jump_profile
from tests.motion_nav.test_navigation_session import _ground_anchor, _known_world

from tests.sim.product_cases import product_scenario
from tests.motion_nav.test_action_continuity_formal import observed_walk_view
from tests.sim.runner import run


class MotionBaselineRecoveryTests(unittest.TestCase):
    def scenario(self, seed, *, strict_drop=False):
        manifest = json.loads(Path(
            'tests/sim/manifests/navigation-product-r28-v4.json'
        ).read_text(encoding='utf-8'))
        group = next(x for x in manifest['groups'] if x['id'] == 'drop-late')
        if strict_drop:
            # The five-block fixture exceeds the Walk promotion limit.
            # Keep the case count so the seed keeps its approach and input timing.
            group = {**group, 'cases': ['drop_5'] * len(group['cases'])}
        return product_scenario(manifest, group, seed)[0]

    @observed_walk_view()
    def test_changed_heading_during_background_revalidation_can_realign(self):
        from mc2p.motion_nav.motion_worker import MotionJobOperation
        from mc2p.motion_nav.motion_solver import SolveStatus
        from mc2p.contracts.action import ActionPriorityV0
        from mc2p.contracts.action_v1 import ActionIntentV1, LookV1
        from mc2p.contracts.behavior import BehaviorProfileV0
        from mc2p.contracts.intent_source import ControlFrameProposalV1, OrderedIntentV1, ordered_intent_id
        from tests.motion_nav.test_action_continuity_formal import _DeliveryWorker
        from tests.sim.backend import Perturbations
        class LateRevalidation(_DeliveryWorker):
            delayed = None
            delayed_submission_tick = None
            def submit(self, job):
                self.delivery_polls = 3 if job.operation is MotionJobOperation.SOLVE else 1
                if job.operation is MotionJobOperation.REVALIDATE and self.delayed is None:
                    self.delivery_polls += 1
                    self.delayed = job
                    self.delayed_submission_tick = self.observed_movement_tick
                return super().submit(job)
        worker = LateRevalidation()
        stolen = []
        source = None
        def turn_before_delivery(context):
            nonlocal source
            runtime, driver = context.driver.runtime, context.driver
            deadline = context.clock[0] + 500_000_000
            if source is not None:
                runtime.cancel_source(source.source_id)
            proposals = driver.prepare_proposals(deadline)
            external = ()
            if (len(worker.jobs) == 1 and worker._pending
                    and worker.observed_movement_tick == worker._pending[0][0] - 1
                    and not stolen):
                source = runtime.register_ordered_source('conditioned-revalidation-look')
                intent = ActionIntentV1(ordered_intent_id(source, 1), source.source_id,
                    source.episode_id, runtime.observation.sequence_id, ActionPriorityV0.SAFETY,
                    context.clock[0], deadline, look=LookV1(15., 0.))
                proposals += (ControlFrameProposalV1((OrderedIntentV1(source, 1, intent),)),)
                stolen.append(context.backend.movement_tick + 1)
                external = (intent.intent_id,)
            result = runtime.control_frame(
                driver._task(deadline), BehaviorProfileV0(), deadline, proposals=proposals,
            )
            driver.adopt_result(result)
            return external
        result = run(replace(self.scenario(72, strict_drop=True), perturbations=Perturbations()),
                     motion_factory=lambda: worker, control_step=turn_before_delivery)
        self.assertEqual(len(stolen), 1)
        self.assertIsNotNone(worker.delayed)
        self.assertIs(worker.delayed.operation, MotionJobOperation.REVALIDATE)
        delivered = next(r for r in worker.results if r.work_identity == worker.delayed.work_identity)
        self.assertIs(delivered.solve_result.status, SolveStatus.NEEDS_STATE)
        delivered_tick = next(tick for tick, job in worker.observed_deliveries
                              if job.work_identity == worker.delayed.work_identity)
        self.assertEqual(delivered_tick - worker.delayed_submission_tick, 2)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertFalse(result.violations)
        self.assertFalse(result.trace[-1]['source_bound'])

    @observed_walk_view()
    def test_proved_ground_recovery_retains_body_and_completes(self):
        recovered = []
        choose = motion_coordination.verified_ground_target_movement

        def observe_ground_recovery(frame, state, target_position):
            movement = choose(frame, state, target_position)
            if movement is not None:
                recovered.append((frame.body.position, movement))
            return movement

        with patch.object(
                motion_coordination, "verified_ground_target_movement",
                observe_ground_recovery):
            # Exercises the edge-probe fallback timing that reaches this recovery path.
            result = run(replace(self.scenario(166, strict_drop=True), require_landing_sight=True))

        self.assertTrue(recovered, "the proved grounded recovery path was not entered")
        self.assertTrue(all(movement.sneak for _, movement in recovered))
        applied_recovery = [
            row for row in result.trace
            if row['applied_movement']['sneak']
            and (row['applied_movement']['forward']
                 or row['applied_movement']['strafe'])
        ]
        self.assertTrue(applied_recovery)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertFalse(result.violations)
        self.assertFalse(result.trace[-1]['source_bound'])

    @observed_walk_view()
    def test_unavailable_entry_retreat_uses_recovery_before_repreparing(self):
        from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator
        observed = []
        decide = MotionRouteCoordinator.decide
        def observe_landing_recovery(owner, frame, anchor, *args, **kwargs):
            decision = decide(owner, frame, anchor, *args, **kwargs)
            if decision.reason_code == "settling_grounded_verified_entry":
                self.assertTrue(anchor.physics_state.on_ground)
                observed.append(anchor.movement_tick_id)
            return decision
        recovery_attempted = []

        def unavailable_ground_recovery(*args, **kwargs):
            recovery_attempted.append(args[0].body.position)
            return None

        with (patch.object(
                    motion_coordination, 'verified_ground_target_movement',
                    unavailable_ground_recovery),
              patch.object(
                    MotionRouteCoordinator, 'decide',
                    observe_landing_recovery)):
            result = run(replace(self.scenario(166, strict_drop=True), require_landing_sight=True))
        self.assertTrue(recovery_attempted)
        # The new query can stop safely before the old neutral fallback loses
        # support. The owner must remain until the replacement proof is ready.
        self.assertTrue(observed, "the queried ground-settling path was not entered")
        recovery = [row for row in result.trace
                    if row['session_reason'] == 'settling_grounded_verified_entry']
        self.assertTrue(recovery)
        self.assertTrue(all(row['source_bound'] for row in recovery))
        self.assertTrue(any(row['session_reason'] == 'repreparing_grounded_verified_motion'
                            for row in result.trace))
        airborne = [row for row in result.trace if not row['on_ground']]
        self.assertTrue(airborne)
        self.assertTrue(all(row['session_state'] != 'failed' for row in airborne))
        self.assertTrue(all(row['source_bound'] for row in airborne))
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertFalse(result.violations)
        self.assertFalse(result.trace[-1]['source_bound'])

    def test_grounded_input_loss_retreats_from_tiny_support_before_release(self):
        result = run(self.scenario(56))
        self.assertIn(result.outcome, {'success', 'failed'})
        self.assertFalse(result.violations)
        self.assertFalse(result.trace[-1]['source_bound'])
        self.assertTrue(result.trace[-1]['on_ground'])
        self.assertGreaterEqual(result.trace[-1]['support_fraction'], .01)
        self.assertEqual(result.trace[-1]['damage'], 0)

    def terminal_fixture(self, terminal):
        world = _known_world({(0, 0, 0): BlockGeometry.full_cube('minecraft:stone')})
        initial = frame(world, 0, (.5, 1., .5))
        executor = ActionRouteExecutor(ordinary_profile(), ActionProfiles({'jump_up': jump_profile()}))
        executor.start(ActionRoute('edge-terminal', (WalkSegment(
            FixedRoute('edge-walk', (RoutePoint(.5, 1., .5), RoutePoint(.5, 1., .6))),
            ((0, 1, 0),), ((0, 0, 0),)),)), initial)
        executor.state = terminal
        current = frame(world, 1, (.5, 1., 1.297))
        current = replace(current, body=replace(current.body, health_points=20.))
        return executor, current, _ground_anchor(current)

    def advance_recovery(self, current, anchor, movement, look):
        yaw = current.body.yaw_radians + (0. if look is None
                                         else math.radians(look.yaw_delta_degrees))
        projection = project_movement_command(anchor.physics_state, movement,
                                              movement_yaw_radians=yaw)
        self.assertIs(projection.status, ProjectionStatus.READY)
        result = step(anchor.physics_state, projection.tick_input,
                      PhysicsWorldView(current.world, JAVA_1_21_RULESET), JAVA_1_21_RULESET)
        self.assertIsNotNone(result.next_state, result)
        actual = result.next_state
        sequence = current.body.sequence_id + 1
        body = replace(current.body, sequence_id=sequence,
                       stamp=replace(current.body.stamp, sequence_id=sequence,
                                     world_tick=actual.movement_tick_id),
                       position=actual.position,
                       velocity_blocks_per_second=tuple(v * 20 for v in actual.velocity_blocks_per_tick),
                       yaw_radians=actual.yaw_radians, pitch_radians=actual.pitch_radians,
                       pose=actual.pose, body_box=actual.body_box, is_on_ground=actual.on_ground,
                       is_sneaking=actual.sneaking, is_sprinting=actual.sprinting,
                       horizontal_collision=actual.horizontal_collision,
                       vertical_collision=actual.vertical_collision,
                       fall_distance_blocks=actual.fall_distance_blocks,
                       movement_tick_id=actual.movement_tick_id)
        return replace(current, body=body), replace(
            anchor, observation_sequence_id=sequence, movement_tick_id=actual.movement_tick_id,
            physics_state=actual)

    def test_each_terminal_result_retains_only_calculator_proved_retreat(self):
        for terminal in (ActionRouteState.COMPLETE, ActionRouteState.CANCELLED,
                         ActionRouteState.FAILED, ActionRouteState.UNSUPPORTED,
                         ActionRouteState.INPUT_LOST):
            with self.subTest(terminal=terminal):
                executor, current, anchor = self.terminal_fixture(terminal)
                decision = executor.decide(current, state_anchor=anchor)
                self.assertEqual(decision.state, terminal)
                self.assertTrue(decision.submit_input)
                self.assertEqual(decision.input_lease_ticks, 1)
                self.assertNotEqual(decision.movement, MovementV1())
                selected = choose_recovery(anchor.physics_state, current.world,
                                           remaining_damage_points=0., current_health_points=20.)
                self.assertTrue(selected.acceptable)
                self.assertIs(selected.selected.grade, HazardGrade.SAFE)
                self.assertTrue(selected.selected.evaluation.completed)
                initial_z = current.body.position[2]
                # Replay the public executor's newly queried first input at
                # every tick, rather than replaying a private saved program.
                for _ in range(60):
                    current, anchor = self.advance_recovery(
                        current, anchor, decision.movement, decision.look)
                    self.assertEqual(current.body.position[1], 1.)
                    self.assertTrue(current.body.is_on_ground)
                    self.assertEqual(current.body.fall_distance_blocks, 0.)
                    if evaluate_body_release_state(current, anchor.physics_state).can_release:
                        break
                    decision = executor.decide(current, state_anchor=anchor)
                    self.assertEqual(decision.state, terminal)
                self.assertTrue(evaluate_body_release_state(current, anchor.physics_state).can_release)
                self.assertEqual(current.body.pose, 'standing')
                self.assertLess(current.body.position[2], initial_z)

    def test_missing_current_anchor_cannot_authorize_recovery(self):
        executor, current, anchor = self.terminal_fixture(ActionRouteState.INPUT_LOST)
        for body, state in ((current, None),
                            (current, replace(anchor, observation_sequence_id=0))):
            with self.subTest(body=body.body.is_on_ground, anchor=state is not None):
                decision = executor.decide(body, state_anchor=state)
                self.assertFalse(decision.submit_input)

    def test_actual_airborne_terminal_retains_recovery_responsibility(self):
        executor, current, _ = self.terminal_fixture(ActionRouteState.INPUT_LOST)
        current = replace(current, body=replace(current.body, is_on_ground=False,
                                                position=(.5, 1.2, .9),
                                                body_box=current.body.body_box.moved(0., .2, .9-1.297),
                                                velocity_blocks_per_second=(0., -1., 0.)))
        anchor = _ground_anchor(current)
        decision = executor.decide(current, state_anchor=anchor)
        self.assertEqual(decision.state, ActionRouteState.INPUT_LOST)
        self.assertTrue(decision.submit_input)
        self.assertEqual(decision.input_lease_ticks, 1)

    def test_terminal_recovery_supplies_its_movement_yaw_for_same_tick(self):
        for yaw in (0., math.pi / 2, math.pi):
            with self.subTest(yaw=yaw):
                executor, current, anchor = self.terminal_fixture(ActionRouteState.INPUT_LOST)
                decision = executor.decide(current, state_anchor=anchor, movement_yaw_radians=yaw)
                self.assertTrue(decision.submit_input)
                following, _ = self.advance_recovery(current, anchor, decision.movement, decision.look)
                before = query_support(current.body.body_box, current.world)
                after = query_support(following.body.body_box, current.world)
                self.assertGreater(after.support_fraction, before.support_fraction + .001)


if __name__ == '__main__':
    unittest.main()
