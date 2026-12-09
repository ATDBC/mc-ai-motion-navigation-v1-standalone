"""Regression checks for direction, actual approach displacement and same-frame starts."""
from dataclasses import replace
import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.actions.contracts import ControllerTickResult
from mc2p.motion_nav.action_route_executor import ActionRouteState
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteController, RoutePoint, _Candidate
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.motion_solver import SolveResult, SolveStatus
from mc2p.motion_nav.geometry import QueryStatus
from tests.motion_nav.test_fixed_route_walk import FlatFixture, profile
from tests.motion_nav import test_sync_takeoff_prototype as prototype
from tests.motion_nav import test_b10_motion_candidate as candidates
from mc2p.motion_nav import motion_coordination as coordination


class SyncTakeoffRound2Tests(unittest.TestCase):
    def owner(self, **kwargs):
        return prototype.SyncTakeoffTests.owner(self, **kwargs)

    def test_turn_keeps_old_endpoint_but_checks_each_moving_observation(self):
        state = self.owner(with_walk=True, speed=4.)
        owner, frame, anchor, world, ledger, worker = state
        walk, air = owner.route.action_route.actions
        x,y,z = anchor.physics_state.position
        walk = replace(walk, fixed_route=replace(walk.fixed_route, points=(
            RoutePoint(x-2,y,z), RoutePoint(x,y,z), RoutePoint(x,y,z))))
        owner.route = replace(owner.route, action_route=replace(owner.route.action_route, actions=(walk,air)))
        owner.executor.state = ActionRouteState.CANCELLED
        owner.start(frame)
        controller = owner.executor._controller
        goal = controller._geometry.goal
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NO_SOLUTION_WITHIN_SEARCH)) as solve, patch.object(
                       controller, '_brake', wraps=controller._brake) as brake:
            first = owner.decide(frame, anchor, ledger, world, changed_cells=(), current_scope=owner.computation_scope)
            self.assertIsNone(controller._sync_takeoff_target)
            self.assertEqual(controller._geometry.goal, goal)
            self.assertEqual(brake.call_args.kwargs['reason'], 'goal_braking')
            self.assertFalse(brake.call_args.kwargs['hold_position'])
            anchor = replace(anchor, movement_tick_id=11,
                physics_state=replace(anchor.physics_state, movement_tick_id=11),
                observation_sequence_id=anchor.observation_sequence_id+1)
            frame = candidates.VerifiedMotionRouteIntegrationTests.frame(world._world,anchor.physics_state,2)
            owner.decide(frame, anchor, ledger, world, changed_cells=(), current_scope=owner.computation_scope)
        self.assertEqual(solve.call_count,2)
        self.assertEqual(worker.jobs,[])

    def test_aligned_walk_still_hands_off_without_goal_braking(self):
        state = self.owner(with_walk=True)
        owner, frame, anchor, world, ledger, _ = state
        decision = owner.decide(frame, anchor, ledger, world, changed_cells=(), current_scope=owner.computation_scope)
        self.assertTrue(decision.movement.jump)
        self.assertEqual(decision.verified_command_index,0)
        self.assertEqual(owner.executor.action_index,1)

    def test_lateral_projection_gain_is_not_forward_and_stop_is_latched(self):
        fixture,motion=FlatFixture(),profile()
        body=PlanarBodyState(.5,.5,0.,0.,0.)
        controller=FixedRouteController(motion)
        controller.start(FixedRoute('lateral', (RoutePoint(.5,1.,.5),RoutePoint(.5,1.,2.5))),fixture.frame(0,body))
        controller.set_sync_takeoff_approach((.5,3.5), (0,1))
        lateral=MovementV1(strafe=1)
        fake=_Candidate(lateral,-100.,(),False,False,.1)
        with patch.object(controller,'_ranked_tracking_candidates',return_value=[fake]), patch.object(
                controller,'_replay_rejected_candidates',side_effect=lambda values,*args: values):
            decision=controller.decide(fixture.frame(1,body))
        self.assertEqual(decision.reason,'sync_takeoff_no_safe_approach')
        self.assertEqual(decision.movement,MovementV1())
        with patch.object(controller,'_ranked_tracking_candidates',side_effect=AssertionError('lateral retry')):
            later=controller.decide(fixture.frame(2,body))
        self.assertEqual(later.movement,MovementV1())

    def test_safe_forward_is_selected_over_cheaper_lateral_projection(self):
        fixture,motion=FlatFixture(),profile()
        body=PlanarBodyState(.5,.5,0.,0.,0.)
        controller=FixedRouteController(motion)
        controller.start(FixedRoute('choice',(RoutePoint(.5,1.,.5),RoutePoint(.5,1.,2.5))),fixture.frame(0,body))
        controller.set_sync_takeoff_approach((.5,3.5), (0,1))
        lateral=_Candidate(MovementV1(strafe=1),-100.,(),False,False,.1)
        forward=_Candidate(MovementV1(forward=1),10.,(),False,False,.1)
        with patch.object(controller,'_ranked_tracking_candidates',return_value=[lateral,forward]), patch.object(
                controller,'_replay_rejected_candidates',side_effect=lambda values,*args: values):
            decision=controller.decide(fixture.frame(1,body))
        self.assertEqual(decision.movement,forward.movement)

    def test_completed_air_starts_next_sync_air_in_the_same_observation_once(self):
        state=self.owner()
        owner,frame,anchor,world,ledger,worker=state
        air=owner.route.action_route.actions[0]
        owner.route=replace(owner.route,action_route=replace(owner.route.action_route,actions=(air,air)))
        owner.executor.state=ActionRouteState.CANCELLED
        owner.start(frame)
        previous_controller=SimpleNamespace(
            has_started=lambda:True,
            decide_tick=Mock(return_value=ControllerTickResult(advance=True)),
            can_start_from=lambda observed:True)
        owner.executor._controller=previous_controller
        completion_epoch=owner.executor._completion_epoch
        ledger_before=ledger.snapshot()
        with patch.object(owner.executor,'has_verified_motion',side_effect=lambda index:index==0), patch(
                'mc2p.motion_nav.motion_coordination.solve_air_transition',
                wraps=coordination.solve_air_transition) as solve:
            decision=owner.decide(frame,anchor,ledger,world,changed_cells=(),current_scope=owner.computation_scope)
        self.assertEqual(owner.executor.action_index,1)
        self.assertTrue(decision.movement.jump)
        self.assertEqual(decision.verified_command_index,0)
        self.assertEqual((decision.expected_movement_tick,decision.latest_movement_tick),(11,11))
        self.assertEqual(solve.call_count,1)
        previous_controller.decide_tick.assert_called_once()
        self.assertEqual(owner.executor._completion_epoch,completion_epoch+1)
        self.assertEqual(ledger.snapshot(),ledger_before)
        self.assertEqual(worker.jobs,[])

    def test_walk_completion_does_not_check_same_action_twice_in_one_tick(self):
        state=self.owner(with_walk=True,speed=0.)
        owner,frame,anchor,world,ledger,worker=state
        walk,air=owner.route.action_route.actions
        x,y,z=anchor.physics_state.position
        walk=replace(walk,fixed_route=replace(walk.fixed_route,points=(
            RoutePoint(x-2,y,z),RoutePoint(x,y,z))))
        owner.route=replace(owner.route,action_route=replace(owner.route.action_route,actions=(walk,air)))
        owner.executor.state=ActionRouteState.CANCELLED
        owner.start(frame)
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NO_SOLUTION_WITHIN_SEARCH)) as solve:
            owner.decide(frame,anchor,ledger,world,changed_cells=(),current_scope=owner.computation_scope)
        self.assertEqual(owner.executor.action_index,1)
        self.assertEqual(solve.call_count,1)
        self.assertEqual(len(owner.sync_takeoff_checks),1)
        self.assertEqual(worker.jobs,[])

    def test_safe_neutral_inertia_counts_as_actual_forward_displacement(self):
        fixture,motion=FlatFixture(),profile()
        body=PlanarBodyState(.5,.5,0.,1.5,0.)
        controller=FixedRouteController(motion)
        controller.start(FixedRoute('neutral',(RoutePoint(.5,1.,.5),RoutePoint(.5,1.,2.5))),fixture.frame(0,body))
        controller.set_sync_takeoff_approach((.5,3.5),(0,1))
        neutral=_Candidate(MovementV1(),0.,(),False,False,0.)
        with patch.object(controller,'_ranked_tracking_candidates',return_value=[neutral]), patch.object(
                controller,'_replay_rejected_candidates',side_effect=lambda values,*args:values):
            decision=controller.decide(fixture.frame(1,body))
        self.assertEqual(decision.reason,'tracking_fixed_route')
        self.assertEqual(decision.movement,MovementV1())
        self.assertFalse(controller._sync_takeoff_stopped)

    def test_aligned_rejected_solve_extends_target_and_skips_old_goal_braking(self):
        state=self.owner(with_walk=True)
        owner,frame,anchor,world,ledger,worker=state
        controller=owner.executor._controller
        goal=controller._geometry.goal
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NO_SOLUTION_WITHIN_SEARCH)), patch.object(
                       controller,'_brake',wraps=controller._brake) as brake:
            owner.decide(frame,anchor,ledger,world,changed_cells=(),current_scope=owner.computation_scope)
        self.assertIsNotNone(controller._sync_takeoff_target)
        self.assertGreater(controller._geometry.goal.z,goal.z)
        self.assertFalse(any(call.kwargs.get('reason')=='goal_braking' for call in brake.call_args_list))
        self.assertEqual(worker.jobs,[])

    def replay_choice(self, movement, include_lateral):
        fixture,motion=FlatFixture(),profile()
        body=PlanarBodyState(.5,.5,0.,0.,0.)
        controller=FixedRouteController(motion)
        controller.start(FixedRoute('replay-choice',(
            RoutePoint(.5,1.,.5),RoutePoint(.5,1.,2.5))),fixture.frame(0,body))
        controller.set_sync_takeoff_approach((.5,3.5),(0,1))
        state=replace(self.owner()[2].physics_state,position=(.5,1.,.5))
        trajectory=tuple(replace(state,position=(.5,1.,.5+offset)) for offset in (0.,.03,.06))
        reviewed=SimpleNamespace(status=QueryStatus.FEASIBLE,tracking_end=trajectory[-1],
            trajectory=trajectory,physics_steps=3,minimum_support=1.)
        rejected=_Candidate(movement,10.,(),True,False,.1,full_replay_eligible=True)
        candidates_list=[rejected]
        if include_lateral:
            candidates_list.insert(0,_Candidate(MovementV1(strafe=1),-100.,(),False,False,.1))
        with patch.object(controller,'_ranked_tracking_candidates',return_value=candidates_list), patch(
                'mc2p.motion_nav.fixed_route.ground_route_state_matches',return_value=True), patch(
                'mc2p.motion_nav.fixed_route.verified_ground_route_candidate',return_value=reviewed) as replay:
            decision=controller.decide(fixture.frame(1,body),physics_state=state)
        return decision,replay

    def test_cheap_lateral_cannot_hide_forward_full_replay_candidate(self):
        decision,replay=self.replay_choice(MovementV1(forward=1),True)
        replay.assert_called_once()
        self.assertEqual(decision.movement,MovementV1(forward=1))

    def test_actual_replay_tracking_end_takes_priority_over_planar_lateral_rollout(self):
        decision,replay=self.replay_choice(MovementV1(strafe=1),False)
        replay.assert_called_once()
        self.assertEqual(decision.reason,'tracking_fixed_route')
        self.assertEqual(decision.movement,MovementV1(strafe=1))


if __name__=='__main__':
    unittest.main()
