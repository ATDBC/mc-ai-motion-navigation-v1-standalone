"""Flat Sprint leases bind the sent heading and prove the released physics tail."""
from dataclasses import replace
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, LookV1, MovementV1
from mc2p.motion_nav import fixed_route
from mc2p.motion_nav.action_route import WalkSegment
from mc2p.motion_nav.actions import walk
from mc2p.motion_nav.actions.contracts import ControllerTickContext
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteState, RoutePoint
from mc2p.motion_nav.ground_motion import GroundControl, predict_ground
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.online_motion import MotionTickPhase, StateAnchor, project_movement_command
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor
from mc2p.motion_nav.route_body_controller import RouteControl
from mc2p.contracts.intent_source import OrderedIntentV1, ordered_intent_id
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.runtime.arbiter_v1 import ActionArbiterV1
from scripts.f2_ground_route_evidence import _frame
from tests.motion_nav import test_b08_ground_modes as b08
from tests.motion_nav import test_navigation_session as sessions
from tests.motion_nav import test_short_direct_sprint as short_sprint
from tests.motion_nav.test_d064_ground_direct_handoff import _request
from tests.sim.runner import CONFIG
from tests.sim.backend import CalculatorBackend, Scene


class SprintLeaseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        b08.B08GroundModeTests.setUpClass.__func__(cls)

    def context(self, *, yaw=0., start_z=.5, wall=False, speed=0., goal_z=10.5):
        solids = {(x, 63, z): 'minecraft:stone'
            for x in range(-4, 5) for z in range(-3, 17)}
        if wall:
            solids.update({(x, y, 2): 'minecraft:stone'
                for x in range(-4, 5) for y in (64, 65)})
        backend = CalculatorBackend([0], Scene(solids, ((-5, 5), (61, 68), (-4, 18))),
            (.5, 64., start_z), math.degrees(yaw))
        backend.advance(MovementV1())
        if speed:
            backend.state = replace(backend.state,
                velocity_blocks_per_tick=(0., backend.state.velocity_blocks_per_tick[1], speed/20.),
                sprinting=True)
        state = backend.state
        frame = _frame(state, backend.world._world, state.movement_tick_id)
        frame = replace(frame, body=replace(frame.body, is_sprinting=state.sprinting,
            food_points=state.food_points, health_points=20.))
        anchor = StateAnchor(state.session, frame.body.sequence_id, state.movement_tick_id,
            MotionTickPhase.AFTER_MOVEMENT, None, None, JAVA_1_21_RULESET.ruleset_id,
            JAVA_1_21_RULESET.state_schema, 'mc2p.input-projection.v1', state)
        route = FixedRoute('sprint-lease', (RoutePoint(.5, 64., start_z), RoutePoint(.5, 64., goal_z)))
        transition = b08.B08GroundModeTests.transition(self, MovementMode.SPRINT)
        action = WalkSegment(route, ((0, 64, 0), (0, 64, 10)), (), transition)
        profile = self.profiles.require(MovementMode.SPRINT)
        controller = walk.FixedRouteController(profile.motion, mode_profile=profile)
        controller.start(route, frame)
        context = ControllerTickContext(action, 0, frame, True, anchor, None, False,
            None, None, None, None, None, None, self.profiles.require(MovementMode.WALK).motion)
        return controller, context, backend

    def test_initial_horizon_and_extension_preserve_the_existing_two_tick_selection(self):
        for yaw, expected in ((0., 2), (.7, 1)):
            with self.subTest(yaw=yaw):
                controller, context, _ = self.context(yaw=yaw)
                horizons, extensions = [], []
                prepare = controller._prepare_candidate_rollout
                extend = controller._extend_ordinary_input_lease

                def prepared(*args, **kwargs):
                    horizons.append(controller._frame_lease_ticks)
                    return prepare(*args, **kwargs)

                def extended(frame, initial, state, cache):
                    before = len(horizons)
                    result = extend(frame, initial, state, cache)
                    extensions.append(initial.input_lease_ticks)
                    if initial.input_lease_ticks == 2:
                        self.assertIs(result, initial)
                        self.assertEqual(len(horizons), before)
                        self.assertEqual(result.movement, initial.movement)
                    return result

                with patch.object(controller, '_prepare_candidate_rollout', prepared), \
                        patch.object(controller, '_extend_ordinary_input_lease', extended):
                    decision = controller.decide_tick(context)
                self.assertTrue(horizons)
                self.assertEqual(horizons[0], expected)
                self.assertEqual(extensions, [expected])
                self.assertEqual(decision.input_lease_ticks, 2)

    def test_extension_changes_only_the_selected_lease_and_restores_proof_state(self):
        controller, context, _ = self.context(yaw=.7)
        extend = controller._extend_ordinary_input_lease

        def checked(frame, initial, state, cache):
            before = (controller._frame_lease_ticks, controller._full_candidates,
                controller._physics_steps, controller._ordinary_replays)
            result = extend(frame, initial, state, cache)
            self.assertEqual(result.input_lease_ticks, 2)
            self.assertEqual(result, replace(initial, input_lease_ticks=2))
            self.assertEqual((controller._frame_lease_ticks, controller._full_candidates,
                controller._physics_steps, controller._ordinary_replays), before)
            self.assertIs(controller._ordinary_replays, before[-1])
            return result

        with patch.object(controller, '_extend_ordinary_input_lease', checked):
            controller.decide_tick(context)

    def test_straight_and_turn_prove_actual_two_tick_sprint_and_released_tail(self):
        for yaw, speed in ((0., 0.), (.7, 4.)):
            with self.subTest(yaw=yaw, speed=speed):
                controller, context, backend = self.context(yaw=yaw, speed=speed)
                evaluations = []
                planar = []
                original = fixed_route.evaluate_ground_rollout
                prepare = controller._prepare_candidate_rollout

                def prepared(body, movement, target, *, braking):
                    result = prepare(body, movement, target, braking=braking)
                    planar.append((body, movement, controller._frame_lease_ticks, result))
                    return result

                def evaluate(frame, state, command, **kwargs):
                    result = original(frame, state, command, **kwargs)
                    evaluations.append((state, command, kwargs, result))
                    return result

                with patch.object(fixed_route, 'evaluate_ground_rollout', evaluate), \
                        patch.object(controller, '_prepare_candidate_rollout', prepared):
                    decision = controller.decide_tick(context)
                self.assertEqual(decision.input_lease_ticks, 2)
                self.assertTrue(decision.movement.sprint)
                sent_yaw = yaw + (0. if decision.look is None else
                    math.radians(decision.look.yaw_delta_degrees))
                proofs = [item for item in evaluations if item[2]['control_ticks'] == 2
                    and item[1] == decision.movement and item[3].completed]
                if decision.look is None:
                    selected = [(body, result) for body, movement, ticks, result in planar
                        if ticks == 2 and (movement.forward, movement.strafe)
                            == (decision.movement.forward, decision.movement.strafe)]
                    self.assertTrue(selected, 'aligned Sprint keeps its existing two-tick rollout')
                    for body, result in selected:
                        control = GroundControl(decision.movement.forward,
                            -decision.movement.strafe, body.yaw_radians)
                        self.assertEqual(result.tracking_end,
                            predict_ground(body, (control, control), controller.profile)[-1])
                    options = dict(control_ticks=2, tail_ticks=controller.config.maximum_recovery_ticks,
                        minimum_support=controller.config.minimum_support_fraction)
                    state = context.state_anchor.physics_state
                    replay = original(context.frame, state, decision.movement, **options)
                    self.assertTrue(replay.completed, replay.failure)
                    proofs.append((state, decision.movement, options, replay))
                self.assertTrue(proofs, 'two leased ticks and release must use real Sprint physics')
                for state, command, options, result in proofs:
                    self.assertAlmostEqual(state.yaw_radians, sent_yaw)
                    current = state
                    for _ in range(2):
                        projected = project_movement_command(current, command)
                        current = step(current, projected.tick_input, backend.world,
                            JAVA_1_21_RULESET).next_state
                    self.assertEqual(result.trajectory[2], current)
                    self.assertTrue(result.trajectory[2].sprinting)
                    self.assertFalse(result.trajectory[3].sprinting)
                    self.assertGreater(options['tail_ticks'], 0)
                    self.assertEqual(result.trajectory[-1].velocity_blocks_per_tick[0], 0.)
                    self.assertEqual(result.trajectory[-1].velocity_blocks_per_tick[2], 0.)

    def test_wall_keeps_a_safe_one_tick_sprint(self):
        controller, context, _ = self.context(yaw=.7, start_z=1.2, wall=True)
        evaluated = []
        original = controller._evaluate_candidate

        def evaluate(*args, **kwargs):
            candidate = original(*args, **kwargs)
            evaluated.append((controller._frame_lease_ticks, candidate))
            return candidate

        with patch.object(controller, '_evaluate_candidate', evaluate):
            decision = controller.decide_tick(context)
        self.assertEqual(decision.input_lease_ticks, 1)
        self.assertGreater(decision.movement.forward, 0)
        self.assertTrue(decision.movement.sprint)
        self.assertTrue(any(ticks == 2 and candidate.blocked for ticks, candidate in evaluated))
        self.assertTrue(any(ticks == 1 and not candidate.blocked and not candidate.unsupported
            and not candidate.missing
            and (candidate.movement.forward, candidate.movement.strafe)
                == (decision.movement.forward, decision.movement.strafe)
            for ticks, candidate in evaluated))
        sent_yaw = context.frame.body.yaw_radians + (0. if decision.look is None else
            math.radians(decision.look.yaw_delta_degrees))
        proved_frame = replace(context.frame,
            body=replace(context.frame.body, yaw_radians=sent_yaw))
        state = replace(context.state_anchor.physics_state, yaw_radians=sent_yaw)
        short = fixed_route.evaluate_ground_rollout(proved_frame, state, decision.movement,
            control_ticks=1, tail_ticks=controller.config.maximum_recovery_ticks,
            minimum_support=controller.config.minimum_support_fraction)
        self.assertTrue(short.completed, short.failure)

    def test_braking_keeps_the_existing_lease_and_skips_extension(self):
        controller, context, _ = self.context(speed=4., start_z=10.3, goal_z=10.5)
        extend = controller._extend_ordinary_input_lease

        def unchanged(frame, initial, state, cache):
            result = extend(frame, initial, state, cache)
            self.assertIs(result, initial)
            return result

        with patch.object(controller, '_extend_ordinary_input_lease', unchanged):
            decision = controller.decide_tick(context)
        self.assertIs(controller.state, FixedRouteState.BRAKING)
        self.assertEqual(decision.input_lease_ticks, controller.config.input_lease_ticks)
        self.assertFalse(decision.movement.sprint)

    def test_missing_anchor_and_strict_entry_stay_one_tick(self):
        for anchored in (False, True):
            with self.subTest(anchored=anchored):
                controller, context, _ = self.context(yaw=.7)
                if anchored:
                    controller.config = replace(controller.config, input_lease_ticks=1)
                else:
                    context = replace(context, state_anchor=None)
                self.assertEqual(controller.decide_tick(context).input_lease_ticks, 1)

    def admitted_sprint(self):
        profiles = NavigationSessionProfiles.load(CONFIG)
        result, frame = short_sprint.ShortDirectSprintTests.admit(SimpleNamespace(profiles=profiles))
        self.assertIs(result.route.action_route.actions[0].transition.mode, MovementMode.SPRINT)
        return profiles, result.route, frame

    def test_sprint_route_yaw_ignores_external_conditioning(self):
        profiles, route, frame = self.admitted_sprint()
        executor = ActionRouteExecutor(profiles.ground, profiles.action_profiles, profiles.ground_modes)
        executor.start(route.action_route, frame)
        control = RouteControl(route, executor)
        anchor = sessions._ground_anchor(frame)
        reference_executor = ActionRouteExecutor(profiles.ground, profiles.action_profiles,
            profiles.ground_modes)
        reference_executor.start(route.action_route, frame)
        reference = RouteControl(route, reference_executor).advance(frame, None, anchor).decision
        evaluations = []
        original = fixed_route.evaluate_ground_rollout

        def evaluate(frame, state, command, **kwargs):
            result = original(frame, state, command, **kwargs)
            evaluations.append((state, command, kwargs, result))
            return result

        with patch.object(fixed_route, 'evaluate_ground_rollout', evaluate):
            advance = control.advance(frame, None, anchor,
                conditioned_yaw_delta_degrees=math.degrees(.2))
        self.assertFalse(advance.conditioned_ordinary_walk)
        decision = advance.decision
        self.assertEqual(decision.input_lease_ticks, 2)
        self.assertEqual(decision.look, reference.look)
        self.assertEqual(decision.movement, reference.movement)
        self.assertTrue(decision.movement.sprint)
        proofs = [item for item in evaluations if item[1] == decision.movement
            and item[2]['control_ticks'] == 2 and item[3].completed]
        self.assertTrue(proofs)
        sent_yaw = frame.body.yaw_radians + (0. if decision.look is None else
            math.radians(decision.look.yaw_delta_degrees))
        self.assertTrue(any(abs(math.remainder(state.yaw_radians - sent_yaw, math.tau)) < 1.e-9
            for state, _, _, _ in proofs))

    def test_sprint_lease_extension_accepts_only_the_flat_nontraversal_scope(self):
        _, context, _ = self.context()
        self.assertFalse(walk.accepts_route_look_binding(context.action))
        self.assertTrue(walk.extends_ordinary_input_lease(context.action))
        points = (context.action.fixed_route.points[0], RoutePoint(.5, 65., 10.5))
        changing = replace(context.action, fixed_route=replace(context.action.fixed_route, points=points))
        self.assertFalse(walk.extends_ordinary_input_lease(changing))
        traversing = SimpleNamespace(transition=context.action.transition,
            fixed_route=context.action.fixed_route, traversal_plan=object())
        self.assertFalse(walk.extends_ordinary_input_lease(traversing))

    def test_preferred_pitch_keeps_the_sprint_route_look_and_movement(self):
        def trial(preferred):
            profiles, _, frame = self.admitted_sprint()
            session = NavigationSession('sprint-view', profiles,
                planner_worker=sessions._InlinePlanner(), clock_ns=lambda: 1_000_000_000)
            self.addCleanup(session.close_resources_only)
            arbiter = ActionArbiterV1()
            source = arbiter.register_ordered_source('navigation', episode_id='sprint-view')
            session.bind_source(source)
            session.start_goal('sprint-view-goal', 1, _request(frame.world).goal_state, frame,
                planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)
            view_source = arbiter.register_ordered_source('preferred', episode_id='sprint-view')
            view = ActionIntentV1(ordered_intent_id(view_source, 1), view_source.source_id,
                view_source.episode_id, frame.body.sequence_id, ActionPriorityV0.TASK,
                1_000_000_000, 2_000_000_000, look=LookV1(0., -36.))
            proposal = session.propose(frame, sessions._ground_anchor(frame), 2_000_000_000,
                **(dict(conditioned_yaw_delta_degrees=0.,
                    conditioned_look_intent_id=view.intent_id,
                    conditioned_look_priority='preferred') if preferred else {}))
            self.assertIs(session.active_route.action_route.actions[0].transition.mode, MovementMode.SPRINT)
            intents = [row.intent for row in proposal.control_frame.intents if row.intent.movement is not None]
            self.assertEqual(len(intents), 1)
            for envelope in proposal.control_frame.intents:
                arbiter.submit_ordered_intent(envelope)
            if preferred and proposal.caller_look_accepted:
                arbiter.submit_ordered_intent(OrderedIntentV1(view_source, 1, view))
            action = arbiter.resolve(1_000_000_010, 'sprint-view', frame.body.sequence_id,
                1, 2_000_000_000).action
            return proposal, intents[0], action

        _, _, reference = trial(False)
        proposal, intent, action = trial(True)
        self.assertFalse(proposal.caller_look_accepted)
        self.assertEqual(action.look, reference.look)
        self.assertEqual(action.movement, reference.movement)
        self.assertTrue(action.movement.sprint)
        self.assertIn(action.valid_for_ticks, (1, 2))
        self.assertEqual(intent.movement_look_tolerance_degrees, 0.)
        self.assertIsNone(intent.movement_conditioned_look_intent_id)
        self.assertIsNone(intent.movement_observed_yaw_limit_degrees)

    def test_alternate_view_cannot_keep_the_old_sprint_heading_for_two_ticks(self):
        for turn in (2., 90.):
            with self.subTest(turn=turn):
                arbiter = ActionArbiterV1()
                arbiter.submit(ActionIntentV1('sprint', 'navigation', 'episode', 0,
                    ActionPriorityV0.TASK, 1, 100, movement=MovementV1(forward=1, sprint=True),
                    look=LookV1(), valid_for_ticks=2, movement_requires_look=True,
                    movement_look_tolerance_degrees=0.))
                arbiter.submit(ActionIntentV1('view', 'human', 'episode', 0,
                    ActionPriorityV0.PLAYER, 1, 100, look=LookV1(turn, 0.), valid_for_ticks=2))
                result = arbiter.resolve(10, 'episode', 0, 1, 100)
                self.assertEqual(result.action.movement, MovementV1())


if __name__ == '__main__':
    unittest.main()
