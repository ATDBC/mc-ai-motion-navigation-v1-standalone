
from mc2p.motion_nav.actions.profiles import ActionProfiles
"""D094 same-support recovery and input-loss cause on the formal chain."""
from dataclasses import replace
import sys
import unittest
from unittest.mock import patch

from mc2p.motion_nav.body_control import StopCause
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.known_map_planner import SurfacePlanningRequest
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
from mc2p.motion_nav.route_admission import AdmissionStatus, RouteAdmitter
from mc2p.motion_nav.fixed_route import FixedRouteConfig
from mc2p.motion_nav.route_validation import GroundCapabilityIdentity, replay_walk_validation_recipe
from mc2p.motion_nav.support_surfaces import query_support_surfaces, SurfaceNodeId
from mc2p.motion_nav.world_model import Aabb, BlockGeometry
from scripts.action_entry_late_hardening import run_case
from tests.motion_nav.test_b07_support_surfaces import surface_world
from tests.motion_nav.test_b07_step_transition import frame
from tests.motion_nav.test_b07_surface_planning import ordinary_profile


def _run_recovery_consumer(test, *, control_step=None, stop_old_route=False):
    """Feed one real Gap result to the session; Runtime and its invariant checks remain real."""
    import math
    from mc2p.contracts.behavior import BehaviorProfileV0
    from mc2p.motion_nav.execution_supervisor import ExecutionSupervisor
    from tests.motion_nav.test_action_entry_late_hardening import _replay_gap_with_outside_window_receipt
    from tests.motion_nav import test_navigation_session as sessions
    from tests.sim.backend import Scene
    from tests.sim.runner import Scenario, run

    lost, _, _, anchor, _ = _replay_gap_with_outside_window_receipt(test)
    scene = Scene({(x, 63, z): 'minecraft:grass_block'
        for x in range(-4, 5) for z in range(-4, 5) if (x, z) != (0, 1)},
        ((-4, 4), (40, 70), (-4, 4)))
    scenario = Scenario('actual-gap-landing-consumer', scene, anchor.physics_state.position,
        (.5, 64., 2.9), yaw_degrees=math.degrees(anchor.physics_state.yaw_radians),
        start_velocity_blocks_per_tick=anchor.physics_state.velocity_blocks_per_tick)
    selected = ExecutionSupervisor.select_body
    injected = []

    def select(supervisor, *args, **kwargs):
        body = selected(supervisor, *args, **kwargs)
        if not injected:
            observed_frame, observed_anchor = args[2], args[4]
            test.assertEqual(observed_frame.session, observed_anchor.session)
            test.assertEqual(observed_frame.world.session, observed_anchor.session)
            test.assertEqual(observed_frame.body.position, anchor.physics_state.position)
            test.assertEqual(observed_frame.body.is_on_ground, anchor.physics_state.on_ground)
            for actual, expected in zip(observed_frame.body.velocity_blocks_per_second,
                                        anchor.physics_state.velocity_blocks_per_tick):
                test.assertAlmostEqual(actual / 20., expected, places=12)
            injected.append(lost)
            if stop_old_route:
                # The planning-failure case must release the placeholder Walk
                # instead of allowing it to reach the goal before replanning.
                body.controller.request_stop(StopCause.INPUT_LOST)
            return replace(body, decision=lost,
                route_advance=replace(body.route_advance, decision=lost))
        return body

    def control(context):
        if control_step is not None:
            return control_step(context)
        context.driver.tick(BehaviorProfileV0(), context.clock[0] + 500_000_000)
        return ()

    # Keep the exact narrow goal used by the real Gap executor, rather than
    # silently replacing it with the simulator's broader default goal box.
    with patch.object(ExecutionSupervisor, 'select_body', select), patch(
            'tests.sim.runner._goal', lambda position, *_args, **_kwargs: sessions._goal(position)):
        result = run(scenario, control_step=control)
    test.assertEqual(len(injected), 1)
    return result


class PostInputLossLandingRecoveryTests(unittest.TestCase):
    def local(self, start=-.18, *, grounded=True, material="minecraft:stone", goal_x=.5):
        world=surface_world({(0,0,0): BlockGeometry.full_cube(material)})
        profile=ordinary_profile()
        goal=GoalState(Aabb(goal_x-.1,.99,.4,goal_x+.1,1.01,.6),GoalSupport.SOLID,
            frozenset({MovementMode.WALK}),frozenset({"standing"}),.6)
        request=SurfacePlanningRequest(1,"d094-local","d094-goal",0,world.session.value,
            SurfaceNodeId(0,0,1,0),SurfaceNodeId(0,0,1,0),goal_state=goal)
        result=RouteAdmitter().admit_ground_direct(request,frame(world,1,(start,1.,.5),on_ground=grounded),
            ground_profile=profile,capability_identity=GroundCapabilityIdentity.from_profile(profile),
            observed_start_minimum_support=(FixedRouteConfig().minimum_support_fraction
                                            if grounded else None))
        return world,result

    def test_grounded_twenty_percent_support_walks_inward_and_replays(self):
        world,result=self.local()
        self.assertIs(result.status,AdmissionStatus.ACCEPTED)
        route=result.route
        status,_=replay_walk_validation_recipe(route.validation_plan.recipes[0],world.view())
        self.assertIs(status,QueryStatus.FEASIBLE)
        self.assertEqual(route.fixed_route.points[0].x,-.18)

    def test_below_execution_minimum_and_airborne_start_reject(self):
        for start,grounded in ((-.22,True),(-.18,False)):
            with self.subTest(start=start,grounded=grounded):
                _,result=self.local(start,grounded=grounded)
                self.assertIsNot(result.status,AdmissionStatus.ACCEPTED)

    def test_unsupported_material_is_not_granted_low_support_entry(self):
        _,result=self.local(material="minecraft:cactus")
        self.assertIsNot(result.status,AdmissionStatus.ACCEPTED)

    def test_unknown_start_neighbor_requires_information_before_movement(self):
        from mc2p.motion_nav.world_model import ObservationStamp
        world,result=self.local()
        world.invalidate(ObservationStamp(world.session,2,2,"test-clock",100_000_000),((-1,1,0),))
        profile=ordinary_profile()
        goal=GoalState(Aabb(.4,.99,.4,.6,1.01,.6),GoalSupport.SOLID,
            frozenset({MovementMode.WALK}),frozenset({"standing"}),.6)
        request=SurfacePlanningRequest(2,"d094-unknown","d094-goal",0,world.session.value,
            SurfaceNodeId(0,0,1,0),SurfaceNodeId(0,0,1,0),goal_state=goal)
        result=RouteAdmitter().admit_ground_direct(request,frame(world,2,(-.18,1.,.5)),
            ground_profile=profile,capability_identity=GroundCapabilityIdentity.from_profile(profile),
            observed_start_minimum_support=.15)
        self.assertIsNot(result.status,AdmissionStatus.ACCEPTED)
        self.assertIsNone(result.route)
        self.assertTrue(result.missing_cells)

    def test_same_support_caller_reads_execution_minimum_from_ground_config(self):
        from types import SimpleNamespace
        with patch.object(sys.modules[__name__], "FixedRouteConfig",
                   return_value=SimpleNamespace(minimum_support_fraction=.25)):
            _,result=self.local()
        self.assertIsNot(result.status,AdmissionStatus.ACCEPTED)

    def test_landing_input_loss_replans_on_the_formal_path(self):
        from scripts.action_entry_late_hardening import scenario_for
        result=_run_recovery_consumer(self)
        self.assertEqual(result.outcome,"success",result.reason)
        self.assertEqual(result.damage,0)
        self.assertFalse(result.violations)
        # The recovery must contain a second request, followed by grounded Walk.
        self.assertGreater(max(row["recovery_total_starts"] for row in result.trace),0)

    def test_support_cannot_decrease_before_margin_or_dip_after_it(self):
        from mc2p.motion_nav.geometry import query_support
        for dip_after in (False,True):
            def support(box,world,**kwargs):
                result=query_support(box,world,**kwargs)
                x=(box.min_x+box.max_x)/2
                if dip_after:
                    fraction=.6 if x<.2 else .45 if x<.35 else 1.
                else:
                    fraction=.2 if x<-.1 else .18 if x<0. else 1.
                return replace(result,support_fraction=fraction)
            with self.subTest(dip_after=dip_after), patch(
                    "mc2p.motion_nav.support_surfaces.query_support",side_effect=support):
                _,result=self.local()
            self.assertIsNot(result.status,AdmissionStatus.ACCEPTED)

    def test_default_connection_stays_strict_and_outward_is_rejected(self):
        from mc2p.motion_nav.support_surfaces import query_standable_connection
        world,_=self.local()
        surface=query_support_surfaces(world.view(),0,0,1.,1.).surfaces[0]
        self.assertIs(query_standable_connection(world.view(),surface,(.5,1.,.5),(-.18,1.,.5)).status,
                      QueryStatus.BLOCKED)
        self.assertIs(query_standable_connection(world.view(),surface,(-.18,1.,.5),(.5,1.,.5),
                      observed_start_minimum_support=.15).status,QueryStatus.BLOCKED)


    def test_recovery_owner_keeps_input_loss_after_release_and_budget_exhaustion(self):
        from mc2p.motion_nav.navigation_handoff import NavigationHandoffCoordinator,HandoffDestination
        from mc2p.motion_nav.retry_ledger import RetryLedger,RecoveryBudgetPolicy,RecoveryIdentity,TaskDemandState
        from tests.motion_nav.test_navigation_handoff import _quiescent
        from tests.motion_nav.test_r27_async_admission import DeferredMotionWorker,gap_owner
        _,current,_,_,_=gap_owner(DeferredMotionWorker())
        owner=NavigationHandoffCoordinator()
        budget=RetryLedger("d094-budget",policy=RecoveryBudgetPolicy.finite(maximum_recoveries=1))
        permit=owner.observe_task_activity(budget=budget,observation_sequence=1,demand_state=TaskDemandState.UNMET)
        self.assertTrue(owner.request_recovery(request_id="lost",destination=HandoffDestination.REPLAN,
            reason="any-report-text",budget=budget,cause=StopCause.INPUT_LOST,
            activity_permit=permit,recovery_identity=RecoveryIdentity(1,"lost")))
        handoff=replace(_quiescent(),world_session=current.session,observation_sequence_id=current.body.sequence_id)
        owner.advance(current,handoff=handoff,goal_ready=True,start_ready=True,missing_cells=(),
            unavailable_reason="unavailable",budget=budget)
        self.assertIsNone(owner.stop_request)
        self.assertIs(owner.recovery_cause,StopCause.INPUT_LOST)
        permit=owner.observe_task_activity(budget=budget,observation_sequence=2,demand_state=TaskDemandState.UNMET)
        result=owner.request_recovery(request_id="lost-again",destination=HandoffDestination.REPLAN,
            reason="different-text",budget=budget,cause=StopCause.INPUT_LOST,
            activity_permit=permit,recovery_identity=RecoveryIdentity(2,"lost-again"))
        self.assertFalse(result)
        self.assertTrue(owner.ending)
        self.assertIs(owner.stop_request.cause,StopCause.INPUT_LOST)
        owner.finish_ending(budget=budget,handoff=handoff,frame=current)
        self.assertIs(owner.recovery_cause,StopCause.INPUT_LOST)

    def test_session_reports_input_loss_during_replan_even_when_last_decision_changes(self):
        from mc2p.contracts.behavior import BehaviorProfileV0
        from tests.sim.runner import run
        from scripts.action_entry_late_hardening import scenario_for
        reports=[]
        def step(context):
            context.driver.tick(BehaviorProfileV0(),context.clock[0]+500_000_000)
            report=context.session.report
            if report.failure_cause is StopCause.INPUT_LOST:
                reports.append(report)
            return ()
        result=_run_recovery_consumer(self,control_step=step)
        self.assertEqual(result.outcome,"success")
        self.assertTrue(reports)
        self.assertTrue(any(r.state.value in {"planning","stopping","executing"} for r in reports))

    def test_recovery_cause_does_not_pollute_a_later_unrelated_failure(self):
        from mc2p.motion_nav.navigation_handoff import NavigationHandoffCoordinator,HandoffDestination
        from mc2p.motion_nav.retry_ledger import RetryLedger,RecoveryIdentity,TaskDemandState
        from tests.motion_nav.test_navigation_handoff import _quiescent
        from tests.motion_nav.test_r27_async_admission import DeferredMotionWorker,gap_owner
        _,current,_,_,_=gap_owner(DeferredMotionWorker())
        owner=NavigationHandoffCoordinator();budget=RetryLedger("later-failure")
        permit=owner.observe_task_activity(budget=budget,observation_sequence=1,demand_state=TaskDemandState.UNMET)
        owner.request_recovery(request_id="lost",destination=HandoffDestination.REPLAN,
            reason="arbitrary-text",budget=budget,cause=StopCause.INPUT_LOST,
            activity_permit=permit,recovery_identity=RecoveryIdentity(1,"lost"))
        handoff=replace(_quiescent(),world_session=current.session,observation_sequence_id=current.body.sequence_id)
        owner.advance(current,handoff=handoff,goal_ready=True,start_ready=True,missing_cells=(),
            unavailable_reason="unavailable",budget=budget)
        owner.complete_replanning()
        self.assertIsNone(owner.recovery_cause)
        owner.request_recovery(request_id="unrelated",destination=HandoffDestination.FAIL,
            reason="new-failure",budget=budget,cause=StopCause.CANCELLED)
        self.assertIs(owner.stop_request.cause,StopCause.CANCELLED)
        self.assertIs(owner.recovery_cause,StopCause.CANCELLED)
        owner.clear_goal()
        self.assertIsNone(owner.recovery_cause)
        self.assertIsNone(NavigationHandoffCoordinator().recovery_cause)

    def test_airborne_final_mismatch_keeps_failed_input_loss_fallback(self):
        from types import SimpleNamespace
        from mc2p.motion_nav.action_route_executor import ActionRouteExecutor,ActionRouteState
        from mc2p.motion_nav.goal_observation import ObservedGoal,ObservedGoalStatus
        from tests.motion_nav.test_jump_up import jump_profile
        world=surface_world({(0,0,0):BlockGeometry.full_cube("minecraft:stone")})
        executor=ActionRouteExecutor(ordinary_profile(), ActionProfiles({'jump_up': jump_profile()}))
        executor.route=SimpleNamespace(goal_state=SimpleNamespace())
        executor._final_action_failure_cause=StopCause.INPUT_LOST
        with patch("mc2p.motion_nav.action_route_executor.evaluate_observed_goal",
                   return_value=ObservedGoal(ObservedGoalStatus.NOT_SATISFIED)):
            decision=executor._finish_goal(frame(world,1,(.5,1.,.5),on_ground=False),0)
        self.assertIs(decision.state,ActionRouteState.FAILED)
        self.assertIs(decision.failure_cause,StopCause.INPUT_LOST)

    def test_planning_failure_keeps_initiating_cause_in_session_report(self):
        from mc2p.contracts.behavior import BehaviorProfileV0
        from mc2p.motion_nav.route_admission import AdmissionResult,AdmissionReason
        from tests.sim.runner import run
        from scripts.action_entry_late_hardening import scenario_for
        reports=[]
        current_session=[]
        admit_local = RouteAdmitter.admit_ground_direct
        rejected=[]
        def reject_recovery(owner, *args, **kwargs):
            if current_session and current_session[0].report.failure_cause is StopCause.INPUT_LOST:
                rejected.append(True)
                return AdmissionResult(AdmissionStatus.REJECTED,
                                       AdmissionReason.CURRENT_BODY_CANNOT_CONNECT)
            return admit_local(owner, *args, **kwargs)
        def step(context):
            current_session[:] = [context.session]
            context.driver.tick(BehaviorProfileV0(),context.clock[0]+500_000_000)
            reports.append(context.session.report)
            return ()
        with patch.object(RouteAdmitter,"admit_ground_direct",reject_recovery):
            result=_run_recovery_consumer(self,control_step=step,stop_old_route=True)
        self.assertTrue(rejected)
        self.assertEqual(result.outcome,"failed")
        self.assertEqual(result.reason,"same_support_local_path_unavailable")
        self.assertIs(reports[-1].failure_cause,StopCause.INPUT_LOST)
        self.assertTrue(reports[-1].terminal)
        self.assertFalse(result.violations)

    def test_cancel_during_input_loss_replan_reports_cancellation(self):
        from mc2p.contracts.behavior import BehaviorProfileV0
        from tests.sim.runner import run
        from scripts.action_entry_late_hardening import scenario_for
        reports=[];cancelled=False
        def step(context):
            nonlocal cancelled
            context.driver.tick(BehaviorProfileV0(),context.clock[0]+500_000_000)
            if not cancelled and context.session.report.failure_cause is StopCause.INPUT_LOST:
                context.session.cancel("cancel_after_input_loss")
                cancelled=True
            reports.append(context.session.report)
            return ()
        result=_run_recovery_consumer(self,control_step=step)
        self.assertTrue(cancelled)
        self.assertEqual(result.outcome,"cancelled")
        self.assertIs(reports[-1].failure_cause,StopCause.CANCELLED)
        self.assertTrue(reports[-1].terminal)
        self.assertFalse(result.violations)

    def test_duplicate_recovery_does_not_replace_the_owned_cause(self):
        from mc2p.motion_nav.navigation_handoff import NavigationHandoffCoordinator,HandoffDestination,RecoveryRequestStatus
        from mc2p.motion_nav.retry_ledger import RetryLedger,RecoveryIdentity,TaskDemandState,RecoveryStartRegistration,RecoveryLimitStatus
        from tests.motion_nav.test_navigation_handoff import _quiescent
        from tests.motion_nav.test_r27_async_admission import DeferredMotionWorker,gap_owner
        _,current,_,_,_=gap_owner(DeferredMotionWorker())
        owner=NavigationHandoffCoordinator();budget=RetryLedger("duplicate")
        permit=owner.observe_task_activity(budget=budget,observation_sequence=1,demand_state=TaskDemandState.UNMET)
        owner.request_recovery(request_id="lost",destination=HandoffDestination.REPLAN,
            reason="initial",budget=budget,cause=StopCause.INPUT_LOST,
            activity_permit=permit,recovery_identity=RecoveryIdentity(1,"lost"))
        handoff=replace(_quiescent(),world_session=current.session,observation_sequence_id=current.body.sequence_id)
        owner.advance(current,handoff=handoff,goal_ready=True,start_ready=True,missing_cells=(),
            unavailable_reason="unavailable",budget=budget)
        permit=owner.observe_task_activity(budget=budget,observation_sequence=2,demand_state=TaskDemandState.UNMET)
        with patch.object(budget,"begin_recovery",return_value=RecoveryStartRegistration(
                RecoveryLimitStatus.ALLOWED,False)):
            duplicate=owner.request_recovery(request_id="completed-identity",destination=HandoffDestination.REPLAN,
                reason="duplicate-report",budget=budget,cause=StopCause.CANCELLED,
                activity_permit=permit,recovery_identity=RecoveryIdentity(2,"completed-identity"))
        self.assertIs(duplicate.status,RecoveryRequestStatus.DUPLICATE)
        self.assertIs(owner.recovery_cause,StopCause.INPUT_LOST)
        self.assertIsNone(owner.stop_request)

    def test_internal_failure_during_input_loss_replan_has_its_own_cause(self):
        from mc2p.contracts.behavior import BehaviorProfileV0
        from tests.sim.runner import run
        from scripts.action_entry_late_hardening import scenario_for
        reports=[];injected=False
        def step(context):
            nonlocal injected
            context.driver.tick(BehaviorProfileV0(),context.clock[0]+500_000_000)
            if not injected and context.session.report.failure_cause is StopCause.INPUT_LOST:
                context.session.handle_internal_contract_failure("tp0_internal_fault")
                injected=True
            reports.append(context.session.report)
            return ()
        result=_run_recovery_consumer(self,control_step=step)
        self.assertTrue(injected)
        self.assertEqual(result.outcome,"failed")
        self.assertEqual(result.reason,"tp0_internal_fault")
        self.assertIs(reports[-1].failure_cause,StopCause.CANCELLED)
        self.assertFalse(result.violations)

    def test_failed_goal_revision_does_not_report_goal_revised_as_failure(self):
        from mc2p.contracts.behavior import BehaviorProfileV0
        from tests.sim.runner import run
        from scripts.action_entry_late_hardening import scenario_for
        reports=[];accepted=False
        inaccessible=GoalState(Aabb(3.4,63.99,9.4,3.6,64.01,9.6),GoalSupport.SOLID,
            frozenset({MovementMode.WALK}),frozenset({"standing"}),.6)
        def step(context):
            nonlocal accepted
            context.driver.tick(BehaviorProfileV0(),context.clock[0]+500_000_000)
            report=context.session.report
            if not accepted and report.state.value=="executing":
                accepted=context.driver.replace_goal(report.goal_id,report.goal_revision+1,inaccessible,context.clock[0])
            reports.append(context.session.report)
            return ()
        result=run(scenario_for("column_landing_turn",None),control_step=step)
        self.assertTrue(accepted)
        self.assertEqual(result.outcome,"failed")
        self.assertEqual(result.reason,"goal_surface_unavailable")
        self.assertIsNone(reports[-1].failure_cause)
        self.assertFalse(result.violations)

    def test_invalidated_air_proof_is_not_reenabled_by_later_cancel(self):
        from mc2p.motion_nav.action_route import ActionRoute,JumpGapSegment
        from mc2p.motion_nav.action_route_executor import ActionRouteExecutor
        from mc2p.motion_nav.jump_gap import JumpGapEdge
        from mc2p.motion_nav.motion_candidate import MotionCandidateAdmitter,MotionCandidateStatus
        from mc2p.motion_nav.motion_risk import TaskDamageBudget
        from mc2p.motion_nav.online_motion import InputApplicationLedger
        from mc2p.motion_nav.support_surfaces import SupportSurface,HorizontalRegion
        from tests.motion_nav.test_b10_gap_solver import fixture
        from tests.motion_nav.test_b10_motion_candidate import (
            solved_candidate, VerifiedMotionRouteIntegrationTests, VerifiedMotionExecutorTests,
        )
        from mc2p.motion_nav.action_route_executor import ActionRouteState
        from tests.motion_nav.test_fixed_route_walk import profile as ground_profile
        from tests.motion_nav.test_jump_up import jump_profile
        from tests.motion_nav.test_b09_air_transitions import air_profile
        anchor,reusable=solved_candidate()
        reusable=replace(reusable,context=replace(reusable.context,action_index=0))
        admitted=MotionCandidateAdmitter().admit(reusable,anchor,planning_request_id="request-1",
            planning_generation=4,goal_id="goal-1",goal_revision=2,route_id="route-1",
            route_revision=3,action_index=0,candidate_revision=5,damage_budget=TaskDamageBudget(),
            intended_start_tick=11,changed_cells=())
        self.assertIs(admitted.status,MotionCandidateStatus.ACCEPTED)
        start_id=SurfaceNodeId(0,0,64,0);end_id=SurfaceNodeId(0,2,64,0)
        surfaces=[SupportSurface(node,(.5,64.,z+.5),HorizontalRegion(0,z,1,z+1),
            1.,("minecraft:grass_block",),()) for node,z in ((start_id,0),(end_id,2))]
        route=ActionRoute("route-1",(JumpGapSegment(
            JumpGapEdge(start_id,end_id,"test-jump-gap",.9,()),*surfaces,()),))
        _,physics_world,_,_=fixture();world=physics_world._world
        executor=ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        frame_for=VerifiedMotionRouteIntegrationTests.frame
        executor.start(route,frame_for(world,anchor.physics_state,anchor.observation_sequence_id),
            verified_motion=(admitted.candidate,))
        ledger = InputApplicationLedger()
        first = executor.decide(frame_for(world,anchor.physics_state,anchor.observation_sequence_id),
            state_anchor=anchor,input_ledger=ledger)
        self.assertIs(first.state, ActionRouteState.RUNNING)
        self.assertEqual(first.verified_command_index, 0)
        self.assertTrue(first.movement.jump)
        executor.register_verified_submission(0, control_sequence=100, requested_movement_tick=11)
        VerifiedMotionExecutorTests.applied(ledger,anchor,100,11,first.movement)
        airborne=replace(anchor,movement_tick_id=11,observation_sequence_id=anchor.observation_sequence_id+1,
            physics_state=admitted.candidate.proof.trajectory[1])
        self.assertFalse(airborne.physics_state.on_ground)
        changed=(admitted.candidate.proof.world_dependencies[0],)
        current=replace(frame_for(world,airborne.physics_state,airborne.observation_sequence_id),changed_cells=changed)
        discarded=executor.decide(current,state_anchor=airborne,input_ledger=ledger)
        self.assertIs(discarded.state, ActionRouteState.CANCELLING)
        self.assertIsNone(discarded.verified_command_index)
        from mc2p.contracts.action_v1 import MovementV1
        self.assertEqual(discarded.movement, MovementV1())
        executor.request_stop(StopCause.DEPENDENCY_CHANGED)
        executor.request_stop(StopCause.CANCELLED)
        later=replace(airborne,movement_tick_id=12,observation_sequence_id=airborne.observation_sequence_id+1,
            physics_state=replace(airborne.physics_state,movement_tick_id=12))
        stopped=executor.decide(frame_for(world,later.physics_state,later.observation_sequence_id),
            state_anchor=later,input_ledger=ledger)
        self.assertIsNone(stopped.verified_command_index)
        self.assertFalse(stopped.movement.jump)
        self.assertEqual(stopped.movement,discarded.movement)

    def test_session_dependency_change_and_activity_exhaustion_do_not_refine_ending(self):
        from tests.motion_nav.test_navigation_session import (
            NavigationSessionTests, _InlinePlanner, _known_world, _nodes, _source, _goal, _ground_anchor,
        )
        from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionState
        from mc2p.motion_nav.navigation_handoff import HandoffDestination
        from mc2p.motion_nav.retry_ledger import RecoveryBudgetPolicy
        from mc2p.motion_nav.online_motion import InputApplicationLedger
        from mc2p.motion_nav.world_model import ObservationStamp
        from mc2p.motion_nav.route_validation import ActiveRouteValidationDisposition
        world = _known_world({(x,0,0):BlockGeometry.full_cube("minecraft:stone") for x in range(4)})
        start, goal = _nodes(world, (0,3))
        now = [1_000_000_000]
        policy = RecoveryBudgetPolicy.persistent(maximum_no_progress_ns=3_000_000_000)
        with patch.object(NavigationSession, "_recovery_budget_policy", return_value=policy):
            session = NavigationSession("tp0-same-frame-limit", NavigationSessionTests().profiles(),
                planner_worker=_InlinePlanner(), clock_ns=lambda: now[0])
            try:
                session.bind_source(_source())
                session.start_goal("tp0-task",1,_goal(goal.position),frame(world,0,start.position))
                initial = frame(world,1,start.position)
                proposal = session.propose(initial,_ground_anchor(initial),now[0]+500_000_000,
                    input_ledger=InputApplicationLedger())
                self.assertIsNotNone(session.active_route)
                changed_cell = (2,1,0)
                self.assertIn(changed_cell,session.active_route.action_route.dependencies)
                now[0] += 3_000_000_000
                world.observe_blocks(ObservationStamp(world.session,2,2,"test-clock",now[0]),
                    {changed_cell:BlockGeometry.full_cube("minecraft:stone")})
                current = replace(frame(world,2,start.position),changed_cells=(changed_cell,))
                with patch.object(session._handoff,"request_recovery",wraps=session._handoff.request_recovery) as requests, \
                     patch.object(session._supervisor,"request_route_stop",wraps=session._supervisor.request_route_stop) as stops:
                    proposal = session.propose(current,_ground_anchor(current),now[0]+500_000_000,
                        input_ledger=InputApplicationLedger())
                self.assertIs(session.diagnostics.route_validation.incumbent.disposition,ActiveRouteValidationDisposition.STOP)
                self.assertIs(proposal.report.state,NavigationSessionState.FAILED)
                self.assertEqual(proposal.report.reason,"task_no_progress_deadline_exhausted")
                self.assertIsNone(proposal.report.failure_cause)
                self.assertIs(stops.call_args_list[-1].args[0], StopCause.MOTION_UNSOLVABLE)
                self.assertTrue(any(call.kwargs.get("destination") is HandoffDestination.FAIL
                    for call in requests.call_args_list))
                self.assertFalse(any(call.kwargs.get("destination") is HandoffDestination.REPLAN
                    for call in requests.call_args_list))
            finally:
                session.close()

    def test_normal_goal_mismatch_without_position_only_evidence_still_fails(self):
        from mc2p.motion_nav.goal_observation import ObservedGoal,ObservedGoalStatus
        with patch("mc2p.motion_nav.action_route_executor.evaluate_observed_goal",
                   return_value=ObservedGoal(ObservedGoalStatus.NOT_SATISFIED)):
            result=run_case("column_landing_turn",None)
        self.assertEqual(result["reason"],"goal_state_not_satisfied")

    def _recovered_boundary(self, position, velocity, *, pending=False):
        import math
        import time
        from mc2p.motion_nav.action_route import ActionRoute, JumpUpSegment, WalkSegment
        from mc2p.motion_nav.action_route_executor import ActionRouteExecutor
        from mc2p.motion_nav.fixed_route import FixedRoute, RoutePoint
        from mc2p.motion_nav.jump_up import JumpUpEdge
        from mc2p.motion_nav.online_motion import InputApplicationLedger
        from mc2p.motion_nav.world_model import ObservationStamp
        from tests.motion_nav.test_b10_online_motion import action
        from tests.motion_nav.test_navigation_session import _ground_anchor

        stone = BlockGeometry.full_cube("minecraft:stone")
        world = surface_world({})
        stamp = ObservationStamp(world.session, 2, 2, "test-clock", 100_000_000)
        world.confirm_air(stamp, tuple((x, y, z) for x in range(-1, 3)
                                      for y in range(65, 71) for z in range(1, 7)))
        world.observe_blocks(stamp, {(x, 66, z): stone for x in range(0, 2)
                                     for z in range(2, 6)})
        current = frame(world, 53, position, velocity=velocity, yaw=math.pi / 2)
        anchor = _ground_anchor(current)
        ledger = InputApplicationLedger()
        if pending:
            ledger.submit(world.session, action(1), requested_first_tick=54)
        jump = JumpUpSegment(JumpUpEdge((1, 66, 3), (0, 67, 3), "jump", (-1, 0), 1., ()), ())
        walk = WalkSegment(FixedRoute("old-walk", (RoutePoint(.5, 67, 3.5), RoutePoint(.5, 67, 4.5))),
                           ((0, 3), (0, 4)), ())
        executor = ActionRouteExecutor(ordinary_profile(), ActionProfiles({}))
        executor.start(ActionRoute("recovery-boundary", (jump, walk)), current)
        decision = executor._advance(current, time.perf_counter_ns(), state_anchor=anchor,
                                     input_ledger=ledger, completed_after_input_loss=True)
        return executor, decision

    def test_disturbed_landing_cannot_activate_old_walk_outside_entry(self):
        # Real T142 recovery exits and successor centerline, on a continuous
        # support strip so no unrelated missing fact can explain the refusal.
        from mc2p.motion_nav.action_route_executor import ActionRouteState
        cases = (
            ("light-fwd", (1.1496766407644785, 67., 3.6999999999999997), (-.1240523, -1.568, 0.)),
            ("light-back", (.9078721209907562, 67., 2.7780984590893305), (-.0672513, -1.568, -.1556843)),
            ("late", (1.1846327726806332, 67., 3.579269003225662), (-.1106034, -1.568, .0554311)),
        )
        for label, position, velocity in cases:
            with self.subTest(perturbation=label):
                executor, decision = self._recovered_boundary(position, velocity)
                self.assertEqual(executor.action_index, 0)
                self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
                self.assertIs(decision.failure_cause, StopCause.INPUT_LOST)
                self.assertFalse(decision.submit_input)

    def test_recovered_landing_checks_input_responsibility_before_valid_entry(self):
        from mc2p.motion_nav.action_route_executor import ActionRouteState
        for pending in (False, True):
            with self.subTest(pending=pending):
                executor, decision = self._recovered_boundary(
                    (.5, 67., 3.5), (0., -1.568, 0.), pending=pending)
                if pending:
                    self.assertEqual(executor.action_index, 0)
                    self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
                    self.assertFalse(decision.submit_input)
                else:
                    self.assertEqual(executor.action_index, 1)
                    self.assertIs(decision.state, ActionRouteState.RUNNING)
                    self.assertTrue(decision.submit_input)


if __name__=="__main__": unittest.main()
