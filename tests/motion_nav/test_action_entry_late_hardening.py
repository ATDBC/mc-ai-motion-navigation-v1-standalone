"""D093: stopping and strict-input loss must remain distinct from arrival."""
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteConfig, FixedRouteController, FixedRouteState, RoutePoint
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.ground_route_execution import GroundCompletionRegion, GroundRouteExecutionContract
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.segment_entry import SegmentEntryWindow
from mc2p.motion_nav.world_model import Aabb
from mc2p.motion_nav.body_control import StopCause
from tests.motion_nav.test_fixed_route_walk import FlatFixture, profile
from scripts.action_entry_late_hardening import run_case


def _replay_gap_with_outside_window_receipt(test, *, stop_at_landing=False):
    """Replay real physics and an explicit late receipt through the public executor."""
    from mc2p.contracts.action_v1 import MovementV1
    from mc2p.motion_nav import motion_solver as solver
    from mc2p.motion_nav.action_route_executor import ActionRouteState
    from mc2p.motion_nav.motion_candidate import MotionCandidateStatus
    from mc2p.motion_nav.online_motion import InputApplicationLedger
    from mc2p.motion_nav.physics_1_21 import step
    from mc2p.motion_nav.physics_types import CalculationStatus, JAVA_1_21_RULESET
    from tests.motion_nav import test_b10_motion_candidate as candidates
    from tests.motion_nav import test_navigation_session as sessions
    from tests.motion_nav.test_r27_async_admission import DeferredMotionWorker, gap_owner

    anchor, reusable = candidates.solved_candidate()
    reusable = replace(reusable, context=replace(reusable.context, action_index=0))
    admitted = candidates.MotionCandidateAdmissionTests().admit(anchor, reusable, action_index=0)
    test.assertIs(admitted.status, MotionCandidateStatus.ACCEPTED)
    candidate = admitted.candidate
    worker = DeferredMotionWorker()
    owner, _, _, world, _ = gap_owner(worker)
    test.addCleanup(owner.result_inbox.close)
    executor = candidates.ActionRouteExecutor(owner.executor.ground_profile,
                                              owner.executor.action_profiles)
    goal = sessions._goal((.5, 64., 2.9))
    route = replace(owner.route.action_route, route_id='route-1', goal_state=goal)

    def frame():
        return candidates.VerifiedMotionRouteIntegrationTests.frame(
            world._world, anchor.physics_state, anchor.observation_sequence_id)

    executor.start(route, frame(), verified_motion=(candidate,))
    ledger = InputApplicationLedger(max_records=128)
    trace = []

    def apply(movement, *, requested=None):
        nonlocal anchor
        tick = anchor.movement_tick_id + 1
        candidates.VerifiedMotionExecutorTests.applied(ledger, anchor, 1000 + tick, tick,
                                                      movement, requested_tick=requested)
        projected = solver.project_movement_command(anchor.physics_state, movement,
            movement_yaw_radians=anchor.physics_state.yaw_radians)
        calculated = step(anchor.physics_state, projected.tick_input, world, JAVA_1_21_RULESET)
        test.assertIs(calculated.status, CalculationStatus.OK)
        anchor = replace(anchor, movement_tick_id=tick,
            observation_sequence_id=anchor.observation_sequence_id + 1,
            physics_state=calculated.next_state)
        trace.append((tick, anchor.physics_state, movement))

    for index in range(2):
        decision = executor.decide(frame(), state_anchor=anchor, input_ledger=ledger)
        test.assertEqual(decision.verified_command_index, index)
        requested = decision.expected_movement_tick
        actual = requested + (2 if index == 1 else 0)
        executor.register_verified_submission(index, control_sequence=1000 + actual,
            requested_movement_tick=requested,
            requested_latest_movement_tick=decision.latest_movement_tick)
        if index == 1:
            apply(MovementV1())
            apply(MovementV1())
        apply(decision.movement, requested=requested)
    late = ledger.record(1000 + anchor.movement_tick_id)
    test.assertEqual(late.status.value, 'applied_outside_window')

    advance = executor._advance
    observed = []
    verified_states = []
    verified_decide = executor._controller.decide
    def record_verified(*args, **kwargs):
        result = verified_decide(*args, **kwargs)
        verified_states.append(result.state)
        return result
    def at_landing(current, started, **kwargs):
        if kwargs.get('completed_after_input_loss'):
            # Exit confirmation may mark the controller COMPLETE after its
            # actual INPUT_LOST return; retain that return as fault evidence.
            observed.append(verified_states[-1])
            test.assertTrue(current.body.is_on_ground)
            if stop_at_landing:
                return replace(executor._result(started, MovementV1(), 1,
                    'input_lost_after_safe_landing_before_goal'),
                    state=ActionRouteState.FAILED, failure_cause=StopCause.INPUT_LOST)
        result = advance(current, started, **kwargs)
        if kwargs.get('completed_after_input_loss'):
            observed.append(result.state)
        return result
    with patch.object(executor, '_advance', at_landing), patch.object(
            executor._controller, 'decide', record_verified):
        for _ in range(80):
            decision = executor.decide(frame(), state_anchor=anchor, input_ledger=ledger)
            if decision.state in {ActionRouteState.NEEDS_REPLAN, ActionRouteState.FAILED}:
                break
            apply(decision.movement)
    test.assertTrue(observed, decision)
    test.assertEqual(solver._trajectory_damage_points(tuple(row[1] for row in trace)), 0.)
    return decision, observed, trace, anchor, world


class ActionEntryLateHardeningTests(unittest.TestCase):
    def test_red_collector_accepts_legacy_terminal_report_without_failure_cause(self):
        old_report = SimpleNamespace(terminal=True)
        ticks = []

        def legacy_run(scenario, *, control_step):
            context = SimpleNamespace(
                driver=SimpleNamespace(tick=lambda *args: ticks.append(args)),
                clock=[0], session=SimpleNamespace(report=old_report),
            )
            control_step(context)
            return SimpleNamespace(outcome='success', reason='goal_state_satisfied',
                ticks=1, final_position=scenario.start, damage=0., violations=(), trace=())

        with patch('scripts.action_entry_late_hardening.run', side_effect=legacy_run):
            result = run_case('column_outer_turn', None)
        self.assertFalse(hasattr(old_report, 'failure_cause'))
        self.assertEqual(len(ticks), 1)
        self.assertIsNone(result['task_failure_cause'])
        self.assertEqual(result['outcome'], 'success')

    def fixture(self, **entry_changes):
        fixture = FlatFixture()
        body = PlanarBodyState(.5, 2.55, 0., .6, 0.)
        window = SegmentEntryWindow((.5, 1., 2.5), (0., 1.), -.16, .16, .16,
            .99, 1.01, 0., .1, 3.141592653589793, frozenset({'standing'}),
            frozenset({MovementMode.WALK}), 0., .035, 'entry-test')
        window = replace(window, **entry_changes)
        completion = GroundCompletionRegion(Aabb(.34, .99, 2.34, .66, 1.01, 2.66),
            (.5, 1., 2.5), 1., (0, 0, 2, 0), ())
        route = FixedRoute('entry-brake', (RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 2.5)),
            execution_contract=GroundRouteExecutionContract.for_completion(completion, (), profile().profile_id))
        controller = FixedRouteController(profile(), FixedRouteConfig(handoff_entry_window=window))
        controller.start(route, fixture.frame(0, body))
        return controller, fixture.frame(1, body)

    def test_stopping_into_entry_brakes_instead_of_tracking_endpoint(self):
        controller, frame = self.fixture()
        decision = controller.decide(frame)
        self.assertIs(decision.state, FixedRouteState.BRAKING)
        self.assertEqual(decision.reason, 'goal_braking')
        self.assertNotEqual(decision.state, FixedRouteState.SUCCEEDED)

    def test_wrong_yaw_or_minimum_entry_speed_does_not_acquire_stopping_permission(self):
        for changes in ({'required_yaw_radians': 1.}, {'minimum_speed_blocks_per_second': .05}):
            with self.subTest(changes=changes):
                controller, frame = self.fixture(**changes)
                decision = controller.decide(frame)
                self.assertNotEqual(decision.reason, 'goal_braking')

    def test_random_late_outer_corner_finishes(self):
        result = run_case('column_outer_turn', 1)
        self.assertEqual(result['outcome'], 'success', result['reason'])
        self.assertFalse(result['violations'])

    def test_final_jump_safe_landing_short_of_goal_reports_input_loss(self):
        from mc2p.motion_nav.action_route_executor import ActionRouteState
        from mc2p.motion_nav.motion_candidate import VerifiedMotionExecutorState
        decision, observed, _, anchor, _ = _replay_gap_with_outside_window_receipt(self)
        self.assertEqual(observed, [VerifiedMotionExecutorState.INPUT_LOST, ActionRouteState.NEEDS_REPLAN])
        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
        self.assertIs(decision.failure_cause, StopCause.INPUT_LOST)
        self.assertEqual(decision.reason_code, 'input_lost_landing_requires_replan')
        self.assertTrue(anchor.physics_state.on_ground)

    def test_input_loss_recovery_preserves_the_original_safe_landing_prefix(self):
        from mc2p.contracts.action_v1 import MovementV1
        from mc2p.motion_nav.action_route_executor import ActionRouteState
        from mc2p.motion_nav import motion_solver as solver
        from mc2p.motion_nav.physics_1_21 import step
        from mc2p.motion_nav.physics_types import CalculationStatus, JAVA_1_21_RULESET
        control, _, control_trace, _, _ = _replay_gap_with_outside_window_receipt(
            self, stop_at_landing=True)
        result, _, trace, anchor, world = _replay_gap_with_outside_window_receipt(self)
        self.assertIs(control.state, ActionRouteState.FAILED)
        self.assertIs(control.failure_cause, StopCause.INPUT_LOST)
        self.assertIs(result.state, ActionRouteState.NEEDS_REPLAN)
        self.assertEqual(trace, control_trace)
        self.assertTrue(trace[-1][1].on_ground)
        self.assertTrue(any(not row[1].on_ground for row in trace))
        self.assertTrue(any(row[2].jump for row in trace))

        # Resume ordinary ground control from the actual settled landing.
        controller = FixedRouteController(profile())
        x, y, z = anchor.physics_state.position
        route = FixedRoute('walk-after-input-loss',
            (RoutePoint(x, y, z), RoutePoint(.5, y, 2.9)))
        from tests.motion_nav import test_b10_motion_candidate as candidates
        states, movements = [], []
        for offset in range(80):
            current = candidates.VerifiedMotionRouteIntegrationTests.frame(
                world._world, anchor.physics_state, anchor.observation_sequence_id)
            if offset == 0:
                controller.start(route, current)
            decision = controller.decide(current)
            if decision.state is FixedRouteState.SUCCEEDED:
                break
            self.assertFalse(decision.movement.jump)
            projected = solver.project_movement_command(anchor.physics_state, decision.movement,
                movement_yaw_radians=anchor.physics_state.yaw_radians)
            calculated = step(anchor.physics_state, projected.tick_input, world, JAVA_1_21_RULESET)
            self.assertIs(calculated.status, CalculationStatus.OK)
            self.assertTrue(calculated.next_state.on_ground)
            movements.append(decision.movement)
            states.append(calculated.next_state)
            anchor = replace(anchor, physics_state=calculated.next_state,
                movement_tick_id=calculated.next_state.movement_tick_id,
                observation_sequence_id=anchor.observation_sequence_id + 1)
        self.assertIs(decision.state, FixedRouteState.SUCCEEDED)
        self.assertTrue(any(movement != MovementV1() for movement in movements))
        self.assertEqual(solver._trajectory_damage_points(tuple(states)), 0.)

    def test_normal_final_jump_can_still_succeed(self):
        result = run_case('column_landing_turn', None)
        self.assertEqual(result['outcome'], 'success', result['reason'])

    def test_normal_goal_mismatch_does_not_become_input_loss(self):
        from mc2p.motion_nav.goal_observation import ObservedGoal, ObservedGoalStatus
        with patch('mc2p.motion_nav.action_route_executor.evaluate_observed_goal',
                   return_value=ObservedGoal(ObservedGoalStatus.NOT_SATISFIED)):
            result = run_case('column_landing_turn', None)
        self.assertEqual(result['reason'], 'goal_state_not_satisfied')

    def test_entry_permission_does_not_replace_walk_completion(self):
        controller, frame = self.fixture(maximum_lateral_offset_blocks=.4)
        frame = replace(frame, body=replace(frame.body, position=(.75, 1., 2.55)))
        decision = controller.decide(frame)
        self.assertNotEqual(decision.reason, 'goal_braking')

    def test_fabric_entry_late_gate_reaches_typed_walk_braking_and_rejects_air(self):
        from scripts.f2_ground_route_runtime import _entry_late_walk_gate
        from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
        from tests.motion_nav.test_action_continuity_formal import _gap_case
        from tests.sim.runner import run
        gates=[]
        prepare=RuntimeNavigationDriver.prepare_proposals

        def inspect(driver,*args,**kwargs):
            proposals=prepare(driver,*args,**kwargs)
            frame=driver.runtime.navigation_observation_adapter.latest_frame
            gate=_entry_late_walk_gate(driver.session,frame,proposals)
            if gate is not None:
                gates.append(gate)
                self.assertGreater(gate['speed_blocks_per_second'],gate['maximum_entry_speed_blocks_per_second'])
                self.assertIsNone(_entry_late_walk_gate(driver.session,
                    replace(frame,body=replace(frame.body,is_on_ground=False)),proposals))
                self.assertIsNone(_entry_late_walk_gate(driver.session,frame,()))
            return proposals

        with patch.object(RuntimeNavigationDriver,'prepare_proposals',inspect):
            result=run(_gap_case())
        self.assertTrue(gates)
        self.assertEqual(result.outcome,'success')

    def test_fabric_entry_late_matrix_is_four_directions_and_changes_only_condition(self):
        from scripts.f2_ground_route_runtime import frozen_plan
        rows=frozen_plan(handoff_entry_late=True)
        baseline={r['frozen_v9_id']:r for r in frozen_plan(handoff=True)}
        self.assertEqual({r['direction'] for r in rows},{0,1,2,3})
        self.assertEqual(len(rows),4)
        for row in rows:
            self.assertEqual(row['condition'],'late_entry')
            for field in ('scene_sha256','goal_bounds','start_position'):
                self.assertEqual(row[field],baseline[row['frozen_v9_id']][field])


if __name__ == '__main__':
    unittest.main()
