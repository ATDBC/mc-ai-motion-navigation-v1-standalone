"""A proved ordinary Walk lease survives one missing Python frame."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, AttackEntityV1, LookV1, MovementV1
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.actions import walk
from mc2p.motion_nav.fixed_route import FixedRoute, RoutePoint
from mc2p.motion_nav.actions.contracts import ControllerTickContext
from mc2p.motion_nav.action_route import (
    ActionRoute, ControlledDropSegment, JumpGapSegment, JumpUpSegment, StepSegment, WalkSegment,
)
from mc2p.motion_nav.controlled_drop import ControlledDropEdge
from mc2p.motion_nav.jump_gap import JumpGapEdge
from mc2p.motion_nav.jump_up import JumpUpEdge
from mc2p.motion_nav.step_transition import StepEdge
from mc2p.motion_nav.body_control import BodyControlPhase
from mc2p.motion_nav.ground_motion import GroundControl, PlanarBodyState, predict_ground
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.runtime.arbiter_v1 import ActionArbiterV1
from tests.motion_nav import test_b08_ground_modes as b08
from tests.motion_nav import test_ground_route_heading as heading
from tests.motion_nav import test_navigation_session as sessions
from tests.motion_nav import test_f2_ground_start_window as starts
from tests.motion_nav.test_fixed_route_walk import FlatFixture, profile
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp


class WalkLeaseProofTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        b08.B08GroundModeTests.setUpClass.__func__(cls)

    context = heading.GroundRouteHeadingTests.context

    def test_straight_and_turn_prove_the_sent_second_tick_with_one_look(self):
        for yaw in (0., .7):
            with self.subTest(yaw=yaw):
                controller, context = self.context(((.5, .5), (.5, 8.5)),
                    PlanarBodyState(.5, .5, 0., 0., yaw))
                proofs = []
                original = controller._prepare_candidate_rollout

                def capture(body, movement, target, *, braking):
                    rollout = original(body, movement, target, braking=braking)
                    proofs.append((controller._frame_lease_ticks, body, movement, rollout))
                    return rollout

                with patch.object(controller, '_prepare_candidate_rollout', capture):
                    decision = controller.decide_tick(context)
                self.assertEqual(decision.input_lease_ticks, 2)
                sent_yaw = yaw + (0. if decision.look is None else
                    math.radians(decision.look.yaw_delta_degrees))
                selected = [(body, rollout) for ticks, body, movement, rollout in proofs
                    if ticks == 2 and movement == decision.movement]
                self.assertTrue(selected)
                for body, rollout in selected:
                    self.assertAlmostEqual(body.yaw_radians, sent_yaw)
                    expected = predict_ground(body, (GroundControl(decision.movement.forward,
                        -decision.movement.strafe, sent_yaw),) * 2, controller.profile)[-1]
                    self.assertEqual(rollout.tracking_end, expected)
                    self.assertGreater(len(rollout.states), 3, 'release tail must also be proved')

    def test_external_final_yaw_is_used_for_both_leased_ticks(self):
        controller, context = self.context(((.5, .5), (.5, 8.5)),
            PlanarBodyState(.5, .5, 0., 0., 0.), external_yaw=math.pi/2)
        decision = controller.decide_tick(context)
        self.assertEqual(decision.input_lease_ticks, 2)
        self.assertIsNone(decision.look)
        self.assertEqual(decision.movement, MovementV1(strafe=1))

    def test_wall_rejects_the_second_tick_and_keeps_the_proved_short_input(self):
        fixture = FlatFixture()
        fixture.world.observe_blocks(ObservationStamp(fixture.session, 1, 1, 'test-clock', 0),
            {(x, y, 2): BlockGeometry.full_cube('minecraft:stone')
             for x in range(-3, 4) for y in (1, 2)})
        frame = fixture.frame(0, PlanarBodyState(.5, 1.3, 0., 0., .7))
        route = FixedRoute('short-wall-input',
            (RoutePoint(.5, 1., 1.3), RoutePoint(.5, 1., 8.5)))
        controller = walk.FixedRouteController(profile())
        controller.start(route, frame)
        action = WalkSegment(route, ((0, 1, 1), (0, 1, 8)), ())
        context = ControllerTickContext(action, 0, frame, True, None, None,
            False, None, None, None, None, None, None, profile())
        proofs = []
        original = controller._evaluate_candidate

        def capture(*args, **kwargs):
            candidate = original(*args, **kwargs)
            proofs.append((controller._frame_lease_ticks, candidate))
            return candidate

        with patch.object(controller, '_evaluate_candidate', capture):
            decision = controller.decide_tick(context)
        self.assertEqual(decision.movement, MovementV1(forward=1))
        self.assertEqual(decision.input_lease_ticks, 1)
        self.assertTrue(any(ticks == 1 and candidate.movement == decision.movement
            and not candidate.blocked and not candidate.missing for ticks, candidate in proofs))
        self.assertTrue(any(ticks == 2 and candidate.movement == decision.movement
            and candidate.blocked for ticks, candidate in proofs))
        self.assertEqual(controller._frame_lease_ticks, 1)

    def test_strict_entry_config_and_unanchored_sprint_keep_their_one_tick(self):
        for mode in (MovementMode.WALK, MovementMode.SPRINT):
            with self.subTest(mode=mode):
                controller, context = self.context(((.5, .5), (.5, 8.5)),
                    PlanarBodyState(.5, .5, 0., 0., .7), mode=mode)
                if mode is MovementMode.WALK:
                    controller.config = replace(controller.config, input_lease_ticks=1)
                else:
                    context = replace(context, action=replace(context.action,
                        transition=b08.B08GroundModeTests.transition(self, mode)))
                self.assertEqual(controller.decide_tick(context).input_lease_ticks, 1)

    def test_aligned_walk_keeps_the_original_two_tick_candidate_selection(self):
        fixture = FlatFixture()
        fixture.world.observe_blocks(ObservationStamp(fixture.session, 1, 1, 'test-clock', 0),
            {(x, y, 2): BlockGeometry.full_cube('minecraft:stone')
             for x in range(-3, 4) for y in (1, 2)})
        frame = fixture.frame(0, PlanarBodyState(.5, 1.4, 0., 0., 0.))
        route = FixedRoute('aligned-short-wall-input',
            (RoutePoint(.5, 1., 1.4), RoutePoint(.5, 1., 8.5)))
        controller = walk.FixedRouteController(profile())
        controller.start(route, frame)
        action = WalkSegment(route, ((0, 1, 1), (0, 1, 8)), ())
        context = ControllerTickContext(action, 0, frame, True, None, None,
            False, None, None, None, None, None, None, profile())
        reference = walk.FixedRouteController(profile())
        reference.start(route, frame)
        selected = reference.decide(frame)
        decision = controller.decide_tick(context)
        self.assertIsNone(decision.look)
        self.assertEqual(decision.input_lease_ticks, selected.input_lease_ticks)
        self.assertEqual(decision.movement, selected.movement)
        self.assertIs(controller.state, selected.state)

    def test_recovery_still_uses_one_tick(self):
        controller, context = self.context(((.5, .5), (.5, 8.5)),
            PlanarBodyState(.5, .5, 0., 0., .7))
        context = replace(context, frame=replace(context.frame,
            body=replace(context.frame.body, position=(.5, 2., .5), is_on_ground=False)))
        self.assertEqual(controller.decide_tick(context).input_lease_ticks, 1)


class WalkLeaseArbitrationTests(unittest.TestCase):
    def intent(self, name, **kwargs):
        return ActionIntentV1(name, kwargs.pop('source_id', name), 'episode',
            kwargs.pop('observation_sequence_id', 0),
            kwargs.pop('priority', ActionPriorityV0.TASK), 1, 100, **kwargs)

    def resolve(self, *intents, observation=0):
        arbiter = ActionArbiterV1()
        for intent in intents:
            arbiter.submit(intent)
        return arbiter.resolve(10, 'episode', observation, 1, 100)

    def test_own_look_and_exact_conditioned_look_preserve_two_ticks(self):
        movement = MovementV1(forward=1)
        own = self.intent('own', movement=movement, look=LookV1(45., 0.),
            movement_requires_look=True, valid_for_ticks=2)
        self.assertEqual(self.resolve(own).action.valid_for_ticks, 2)
        conditioned = self.intent('conditioned', movement=movement,
            movement_conditioned_look_intent_id='combat', valid_for_ticks=2)
        paired = self.intent('combat', look=LookV1(45., 0.), priority=ActionPriorityV0.PLAYER)
        result = self.resolve(conditioned, paired)
        self.assertEqual(result.action.valid_for_ticks, 2)
        self.assertEqual(result.action.movement, movement)
        self.assertEqual(result.action.look, paired.look)

    def test_view_takeover_rejects_or_shortens_the_old_heading(self):
        movement = MovementV1(forward=1)
        for yaw, expected in ((2., movement), (90., MovementV1())):
            for binding in ('own', 'observed', 'conditioned'):
                with self.subTest(yaw=yaw, binding=binding):
                    kwargs = ({'look': LookV1(), 'movement_requires_look': True,
                        'movement_look_tolerance_degrees': 5.} if binding == 'own' else
                        {'movement_observed_yaw_limit_degrees': 5.} if binding == 'observed'
                        else {'movement_conditioned_look_intent_id': 'missing'})
                    bound = self.intent('bound', movement=movement, valid_for_ticks=2, **kwargs)
                    other = self.intent('human', look=LookV1(yaw, 0.),
                        priority=ActionPriorityV0.PLAYER, valid_for_ticks=2)
                    result = self.resolve(bound, other)
                    self.assertEqual(result.action.movement,
                        MovementV1() if binding == 'conditioned' else expected)
                    if result.action.movement != MovementV1():
                        self.assertEqual(result.action.valid_for_ticks, 1)

    def test_binding_contracts_reject_three_ticks_and_stale_conditioned_look(self):
        for kwargs in ({'look': LookV1(), 'movement_requires_look': True},
                {'movement_observed_yaw_limit_degrees': 5.},
                {'movement_conditioned_look_intent_id': 'combat'}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ContractViolation):
                self.intent('invalid', movement=MovementV1(forward=1), valid_for_ticks=3, **kwargs)
        movement = self.intent('bound', movement=MovementV1(forward=1), valid_for_ticks=2,
            movement_conditioned_look_intent_id='combat')
        stale = self.intent('combat', look=LookV1(90., 0.), observation_sequence_id=1)
        self.assertEqual(self.resolve(movement, stale, observation=1).action.movement, MovementV1())

    def test_two_tick_binding_is_consumed_once_and_still_respects_forbidden_look(self):
        for forbidden in ((), ('look',)):
            with self.subTest(forbidden=forbidden):
                arbiter = ActionArbiterV1()
                arbiter.submit(self.intent('bound', movement=MovementV1(forward=1),
                    look=LookV1(45., 0.), movement_requires_look=True, valid_for_ticks=2))
                first = arbiter.resolve(10, 'episode', 0, 1, 100, forbidden_actions=forbidden)
                self.assertEqual(first.action.movement,
                    MovementV1() if forbidden else MovementV1(forward=1))
                second = arbiter.resolve(11, 'episode', 1, 2, 100)
                self.assertEqual(second.action.movement, MovementV1())
                self.assertEqual(second.action.look, LookV1())

    def test_unrelated_operation_still_limits_the_combined_request(self):
        bound = self.intent('bound', movement=MovementV1(forward=1),
            look=LookV1(45., 0.), movement_requires_look=True, valid_for_ticks=2)
        operation = self.intent('attack', operation=AttackEntityV1('target'), valid_for_ticks=1)
        result = self.resolve(bound, operation)
        self.assertEqual(result.action.movement, bound.movement)
        self.assertEqual(result.action.operation, operation.operation)
        self.assertEqual(result.action.valid_for_ticks, 1)


class WalkSessionLeaseTests(unittest.TestCase):
    profiles = sessions.NavigationSessionTests.profiles
    _walk_axis_intents = sessions.NavigationSessionTests._walk_axis_intents

    def test_session_passes_two_ticks_for_own_observed_and_conditioned_views(self):
        for conditioned in (False, True):
            for index, (yaw, expected, intent) in enumerate(self._walk_axis_intents(conditioned=conditioned)):
                with self.subTest(conditioned=conditioned, yaw=yaw):
                    self.assertEqual(intent.valid_for_ticks, 2)
                    if conditioned:
                        self.assertEqual(intent.movement, expected)
                        self.assertIsNone(intent.look)
                        self.assertFalse(intent.movement_requires_look)
                        self.assertIsNone(intent.movement_observed_yaw_limit_degrees)
                        self.assertEqual(intent.movement_conditioned_look_intent_id,
                            f'external-axis-{index}')
                    else:
                        self.assertEqual(intent.movement, MovementV1(forward=1))
                        final_yaw = yaw + (0. if intent.look is None else
                            math.radians(intent.look.yaw_delta_degrees))
                        self.assertAlmostEqual(math.sin(final_yaw), -1.)
                        self.assertAlmostEqual(math.cos(final_yaw), 0.)
                        if intent.look is None:
                            self.assertFalse(intent.movement_requires_look)
                            self.assertEqual(intent.movement_observed_yaw_limit_degrees, 5.)
                        else:
                            self.assertTrue(intent.movement_requires_look)
                            self.assertIsNone(intent.movement_observed_yaw_limit_degrees)

    def make_session(self):
        world = sessions._known_world({(x, 0, 0): BlockGeometry.full_cube('minecraft:stone')
            for x in (-1, 0, 1)})
        start, _, goal = sessions._nodes(world, (-1, 0, 1))
        initial = sessions.frame(world, 0, start.position)
        session = sessions.NavigationSession('lease-phases', self.profiles(),
            planner_worker=sessions._InlinePlanner(), clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close_resources_only)
        session.bind_source(sessions._source())
        request = sessions.SurfacePlanningRequest(1, 'lease-phase-request', 'lease-phase-goal',
            1, world.session.value, start.node_id, goal.node_id,
            goal_state=sessions._goal(goal.position))
        session.start(request, initial)
        initial_proposal = session.propose(initial, None, 2_000_000_000)
        return session, initial_proposal, start, goal

    def test_stopping_recovery_and_safety_guard_stay_one_tick(self):
        session, initial_proposal, _, _ = self.make_session()
        for phase, guard in ((BodyControlPhase.ENTRY_RECOVERY, False),
                (BodyControlPhase.STOPPING, False), (None, True)):
            for look in (None, LookV1(2., 0.)):
                with self.subTest(phase=phase, guard=guard, look=look):
                    proposal = session._proposal(MovementV1(forward=1), look, 2, 2_000_000_000,
                        route_decision=replace(initial_proposal.route_decision, body_phase=phase),
                        safety_guard=guard)
                    self.assertEqual(proposal.control_frame.intents[0].intent.valid_for_ticks, 1)

    def test_step_jump_and_drop_heading_leases_keep_the_original_one_tick(self):
        session, initial_proposal, start, goal = self.make_session()
        actions = (
            StepSegment(StepEdge(start.node_id, goal.node_id, 'step', 'up', 1., ()), start, goal, ()),
            JumpUpSegment(JumpUpEdge((0, 0, 0), (1, 1, 0), 'jump', (1, 0), 1., ()), ()),
            JumpGapSegment(JumpGapEdge(start.node_id, goal.node_id, 'gap', 1., ()), start, goal, ()),
            ControlledDropSegment(ControlledDropEdge(start.node_id, goal.node_id, 'drop', 1., ()),
                start, goal, ()),
        )
        for action in actions:
            with self.subTest(action=type(action).__name__):
                session._executor.route = ActionRoute('nonwalk-lease', (action,))
                proposal = session._proposal(MovementV1(forward=1), LookV1(2., 0.), 2,
                    2_000_000_000, route_decision=initial_proposal.route_decision)
                self.assertEqual(proposal.control_frame.intents[0].intent.valid_for_ticks, 1)

    def test_real_runtime_selects_and_applies_the_two_tick_walk_request(self):
        from mc2p.contracts.behavior import BehaviorProfileV0
        from mc2p.motion_nav.ground_modes import NavigationUrgency
        from tests.sim.backend import Scene
        from tests.sim.runner import Scenario, run
        from tests.sim.transport import production_transport
        floor = {(x, 63, z): 'minecraft:stone'
            for x in range(-2, 13) for z in range(-2, 13)}
        scenario = Scenario('two-tick-heading', Scene(floor, ((-2, 12), (61, 67), (-2, 12))),
            (.5, 64., .5), (8.5, 64., 10.5), max_ticks=300)
        records = {}

        def control(context):
            context.driver.tick(BehaviorProfileV0(), context.clock[0] + 500_000_000)
            records.update((record.control_sequence, record)
                for record in context.driver.runtime.input_ledger.snapshot())
            return ()

        result = run(scenario, urgency=NavigationUrgency.UNHURRIED,
            transport=production_transport, control_step=control)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertFalse(result.violations)
        selected = [record for record in records.values()
            if abs(record.action.look.yaw_delta_degrees) > 5.
            and record.action.movement != MovementV1()]
        self.assertTrue(selected)
        self.assertEqual(selected[0].action.valid_for_ticks, 2)
        self.assertTrue(selected[0].applied_ticks)


class WalkStartWindowLeaseTests(unittest.TestCase):
    def test_longer_movement_keeps_the_proved_start_window_and_losing_look_rejection(self):
        for late, look_wins in ((0, True), (1, True), (2, True), (0, False)):
            with self.subTest(late=late, look_wins=look_wins):
                clock = [100_000_000]
                scene = starts.Scene({(x, 63, z): 'minecraft:stone'
                    for x in range(-3, 4) for z in range(-2, 14)},
                    ((-4, 4), (60, 68), (-3, 15)))
                backend = starts.CalculatorBackend(clock, scene, (.73, 64., .67))
                backend.advance(MovementV1())
                runtime = starts.PlayerRuntimeV1(backend, starts._RecordingTrace(), lambda: clock[0])
                self.addCleanup(runtime.close)
                self.assertTrue(runtime.reset(starts.ResetRequestV0('lease-start-reset',
                    backend.episode, 'test', 1, 10_000_000_000)).succeeded)
                starts.seed_memory(runtime, scene)
                session = starts.NavigationSession('lease-start-chain',
                    starts.NavigationSessionProfiles.load(starts.ROOT / 'config/motion-navigation'),
                    planner_worker=starts.InlinePlannerWorker(), motion_worker=starts.InlineMotionWorker(),
                    clock_ns=lambda: clock[0])
                self.addCleanup(session.close_resources_only)
                driver = starts.RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
                driver.start('lease-start-goal', 1, starts._goal((.73, 64., 10.33)), clock[0],
                    urgency=starts.NavigationUrgency.UNHURRIED)
                deadline = clock[0] + 500_000_000
                source = runtime.register_ordered_source('lease-planned-look')
                intent = ActionIntentV1(starts.ordered_intent_id(source, 1), source.source_id,
                    source.episode_id, runtime.observation.sequence_id, ActionPriorityV0.TASK,
                    clock[0], deadline, look=LookV1(15., 0.))
                look = starts.OrderedIntentV1(source, 1, intent)
                proposals = driver.prepare_proposals(deadline, conditioned_look=look)
                movement = next(row.intent for proposal in proposals for row in proposal.intents
                    if row.intent.movement is not None and row.intent.movement != MovementV1())
                window = movement.movement_tick_window
                self.assertIsNotNone(window)
                self.assertEqual(window.latest_tick, window.earliest_tick + 1)
                self.assertEqual(movement.valid_for_ticks, 2)
                extras = (starts.ControlFrameProposalV1(intents=(look,)),)
                if not look_wins:
                    other = runtime.register_ordered_source('lease-player-look')
                    stolen = ActionIntentV1(starts.ordered_intent_id(other, 1), other.source_id,
                        other.episode_id, runtime.observation.sequence_id, ActionPriorityV0.PLAYER,
                        clock[0], deadline, look=LookV1(-20., 0.))
                    extras += (starts.ControlFrameProposalV1(intents=(starts.OrderedIntentV1(other, 1, stolen),)),)
                for _ in range(late):
                    backend.free_tick()
                result = runtime.control_frame(starts._task(deadline), starts.BehaviorProfileV0(),
                    deadline, proposals=proposals + extras)
                driver.adopt_result(result)
                self.assertIsNone(result.report.failure)
                record = runtime.input_ledger.record(result.decision.action.request_sequence_id)
                if look_wins:
                    self.assertEqual(record.action.valid_for_ticks, 2)
                    self.assertEqual(result.decision.movement_tick_window, window)
                    self.assertEqual(record.applied_ticks, (window.earliest_tick + late,))
                    self.assertIs(record.status, starts.InputApplicationStatus.APPLIED_OUTSIDE_WINDOW
                        if late == 2 else starts.InputApplicationStatus.PARTIALLY_APPLIED)
                else:
                    self.assertEqual(record.action.movement, MovementV1())
                    self.assertIsNone(result.decision.movement_tick_window)
                    self.assertIn((movement.intent_id, 'conditioned_look_not_selected'),
                        result.decision.suppressed_intents)
                session.close_resources_only()
                runtime.close()


if __name__ == '__main__':
    unittest.main()
