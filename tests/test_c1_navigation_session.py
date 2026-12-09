"""C1 uses the formal navigation session without reviving legacy navigation."""
from __future__ import annotations

from pathlib import Path
import unittest

from mc2p.contracts.action_v1 import MovementV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.motion_nav.navigation_session import NavigationSessionState
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.action_route_executor import (
    ActionRouteDecision, ActionRouteState,
)
from mc2p.skills.fixed_melee import COMBAT_GOAL_RADIUS_BLOCKS, COMBAT_STAND_DISTANCE_BLOCKS
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver, RuntimeNavigationDriverState
from mc2p.skills.standoff import StandoffHeight, standoff_point, standoff_region
from tests.melee_backend_fixtures import MeleeBackend
from tests.test_player_runtime import _RecordingTrace, _task
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.contracts.reset import ResetRequestV0
from tests.navigation_session_fixtures import FakeNavigationSession


class C1NavigationSessionTests(unittest.TestCase):
    def test_observation_request_is_read_only_and_survives_parent_queries(self):
        request = ObservationRequestV3("interaction_v1", entity_track_id="entity-zombie-1")
        driver = RuntimeNavigationDriver(
            self.runtime, FakeNavigationSession(), observation_request=request,
        )
        driver.set_parent_air_positions(((1, 64, 1),))
        self.assertIs(driver.observation_request, request)
        with self.assertRaises(AttributeError):
            driver.observation_request = ObservationRequestV3("navigation_v1")

    def test_parent_air_keeps_session_cells_and_selects_parent_priority_before_clipping(self):
        from tests.motion_nav.test_navigation_session import _goal
        session = FakeNavigationSession()
        session.request_positions = tuple((index, 62, 0) for index in range(120))
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
            observation_request=ObservationRequestV3(
                "interaction_v1", entity_track_id="entity-zombie-1",
            ),
        )
        driver.start("goal", 1, _goal((.5, 64., 5.5)), self.clock[0])
        parent = tuple((index, 62, 0) for index in range(300, 160, -1))
        driver.set_parent_air_positions(parent)
        expected = set(session.request_positions) | set(parent[:8])
        request = driver._current_observation_request()
        self.assertEqual(set(request.air_positions), expected)
        self.assertEqual(len(request.air_positions), 128)
        self.assertEqual(request.field_profile, "interaction_v1")
        self.assertEqual(request.entity_track_id, "entity-zombie-1")
        proposals = driver.prepare_proposals(self.clock[0] + 500_000_000)
        self.assertEqual(set(proposals[0].observation_request.air_positions), expected)
        driver.discard_prepared()

    def test_parent_air_never_displaces_a_full_session_batch(self):
        session = FakeNavigationSession()
        session.request_positions = tuple((index, 62, 0) for index in range(128))
        driver = RuntimeNavigationDriver(self.runtime, session, clock_ns=lambda: self.clock[0])
        driver.set_parent_air_positions(tuple((index, 62, 0) for index in range(128, 256)))
        self.assertEqual(driver._current_observation_request().air_positions,
                         session.request_positions)

    def test_replace_goal_forwards_scope_columns(self):
        from tests.motion_nav.test_navigation_session import _goal
        session = FakeNavigationSession()
        driver = RuntimeNavigationDriver(self.runtime, session, clock_ns=lambda: self.clock[0])
        driver.start("goal", 1, _goal((.5, 64., 5.5)), self.clock[0])
        self.assertTrue(driver.replace_goal("goal", 2, _goal((1.5, 64., 5.5)),
            self.clock[0], scope_columns=(-3, 7, -8, 10)))
        self.assertEqual(session.update_options[-1]["scope_columns"], (-3, 7, -8, 10))

    def setUp(self):
        self.clock = [100_000_000]
        self.backend = MeleeBackend(self.clock, distance=5.0)
        self.runtime = PlayerRuntimeV1(
            self.backend, _RecordingTrace(), lambda: self.clock[0],
        )
        self.assertTrue(self.runtime.reset(ResetRequestV0(
            "reset", "episode-1", "test", 1, 2_000_000_000,
        )).succeeded)

    def tearDown(self):
        self.runtime.close()

    def test_bridge_submits_one_session_proposal_and_tracks_target(self):
        session = FakeNavigationSession()
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
            observation_request=ObservationRequestV3(
                "navigation_v1", entity_track_id="entity-zombie-1",
            ),
        )
        own = Vec3V0(.5, 64, .5)
        stand = standoff_point(own, Vec3V0(0, 0, 5), COMBAT_STAND_DISTANCE_BLOCKS)
        goal = standoff_region(
            stand, own, half_extent_blocks=COMBAT_GOAL_RADIUS_BLOCKS,
            height=StandoffHeight.SPAN_SELF_AND_STAND,
        )

        driver.start("combat-goal", 1, goal, self.clock[0])
        before = self.backend.sequence
        result = driver.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)

        self.assertEqual(self.backend.sequence, before + 1)
        self.assertEqual(result.decision.action.movement, MovementV1(forward=1))
        self.assertEqual(self.backend.query_track, "entity-zombie-1")
        self.assertEqual(session.starts, [("combat-goal", 1, goal)])

    def test_bridge_forwards_the_task_damage_budget_at_goal_start(self):
        session = FakeNavigationSession()
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
        from mc2p.motion_nav.world_model import Aabb
        goal = GoalState(
            Aabb(0, 60, 1, 1, 60.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
            risk_policy_id="allow_one_point",
        )
        budget = TaskDamageBudget("allow_one_point", 1.0)

        driver.start(
            "drop-goal", 1, goal, self.clock[0], damage_budget=budget,
        )

        self.assertEqual(
            session.start_options[0]["damage_budget"], budget,
        )

    def test_bridge_forwards_damage_budget_when_reusing_a_session(self):
        session = FakeNavigationSession()
        session.goal_id = "drop-goal"
        session.goal_revision = 1
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
        from mc2p.motion_nav.world_model import Aabb
        goal = GoalState(
            Aabb(0, 60, 1, 1, 60.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
            risk_policy_id="allow_one_point",
        )
        budget = TaskDamageBudget("allow_one_point", 1.0)

        driver.start(
            "drop-goal", 2, goal, self.clock[0], damage_budget=budget,
        )

        self.assertEqual(session.update_options[0]["damage_budget"], budget)

    def test_bridge_passes_current_anchor_and_runtime_owned_input_ledger(self):
        session = FakeNavigationSession()
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
        from mc2p.motion_nav.world_model import Aabb
        goal = GoalState(
            Aabb(0, 64, 1, 1, 64.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
        )
        driver.start("combat-goal", 1, goal, self.clock[0])

        driver.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)

        self.assertEqual(len(session.execution_anchor_requests), 1)
        self.assertIs(session.execution_anchor_requests[0][1], self.runtime.input_ledger)
        self.assertIs(session.proposal_anchors[-1], session.execution_anchor_token)
        self.assertIs(session.proposal_ledgers[-1], self.runtime.input_ledger)

    def test_bridge_registers_selected_verified_command_with_runtime_sequence(self):
        session = FakeNavigationSession()
        session.movement = MovementV1(forward=1, jump=True, sprint=True)
        session.route_decision = ActionRouteDecision(
            ActionRouteState.RUNNING, session.movement, None,
            1, 0, "submit_verified_command", (), 0, True,
            0, 1, 2,
        )
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
        from mc2p.motion_nav.world_model import Aabb
        goal = GoalState(
            Aabb(0, 64, 1, 1, 64.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
        )
        driver.start("combat-goal", 1, goal, self.clock[0])

        result = driver.tick(
            BehaviorProfileV0(), self.clock[0] + 500_000_000,
        )

        self.assertEqual(len(session.verified_submissions), 1)
        proposal, control_sequence = session.verified_submissions[0]
        self.assertIs(proposal.route_decision, session.route_decision)
        self.assertEqual(
            control_sequence, result.decision.action.request_sequence_id,
        )

    def test_bridge_ingests_each_runtime_observation_only_when_it_is_needed(self):
        session = FakeNavigationSession()
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        self.assertIs(
            session.observation_adapter,
            self.runtime.navigation_observation_adapter,
        )
        from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
        from mc2p.motion_nav.world_model import Aabb
        goal = GoalState(
            Aabb(0, 64, 1, 1, 64.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
        )
        driver.start("combat-goal", 1, goal, self.clock[0])
        frames_before_tick = tuple(session.frames)

        driver.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)

        self.assertEqual(
            tuple(session.frames[len(frames_before_tick):]),
            (frames_before_tick[-1],),
            "the returned observation is consumed at the start of the next public tick",
        )

    def test_bridge_merges_session_world_queries_with_entity_tracking(self):
        session = FakeNavigationSession()
        session.request_positions = ((0, 62, 0),)
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
            observation_request=ObservationRequestV3(
                "navigation_v1", entity_track_id="entity-zombie-1",
            ),
        )
        from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
        from mc2p.motion_nav.world_model import Aabb
        goal = GoalState(
            Aabb(0, 64, 1, 1, 64.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
        )

        driver.start("combat-goal", 1, goal, self.clock[0])
        driver.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)

        self.assertEqual(self.backend.query_track, "entity-zombie-1")
        self.assertEqual(self.backend.query_air, ((0, 62, 0),))

    def test_bridge_does_not_fetch_a_second_changed_world_query_for_one_frame(self):
        class ChangingRequestSession(FakeNavigationSession):
            def __init__(inner):
                super().__init__()
                inner.request_calls = 0

            def observation_request(inner, *, max_positions=128):
                start = inner.request_calls * max_positions
                inner.request_calls += 1
                return ObservationRequestV3(
                    "navigation_v1",
                    tuple((index, 62, 0)
                          for index in range(start, start + max_positions)),
                )

        session = ChangingRequestSession()
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
            observation_request=ObservationRequestV3(
                "navigation_v1", entity_track_id="entity-zombie-1",
            ),
        )
        from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
        from mc2p.motion_nav.world_model import Aabb
        goal = GoalState(
            Aabb(0, 64, 1, 1, 64.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
        )

        driver.start("combat-goal", 1, goal, self.clock[0])
        driver.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)

        self.assertEqual(session.request_calls, 1)
        self.assertEqual(
            self.backend.query_air,
            tuple((index, 62, 0) for index in range(128)),
        )
        self.assertEqual(self.backend.query_track, "entity-zombie-1")

    def test_same_goal_uses_a_new_revision_and_cancel_releases_owner(self):
        session = FakeNavigationSession()
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
        from mc2p.motion_nav.world_model import Aabb
        goal = GoalState(
            Aabb(0, 64, 1, 1, 64.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
        )
        driver.start("combat-goal", 1, goal, self.clock[0])
        driver.replace_goal("combat-goal", 2, goal, self.clock[0])
        self.assertEqual(session.updates[0][:2], ("combat-goal", 2))

        driver.stop(BehaviorProfileV0(), "cancelled")
        self.assertEqual(session.state, NavigationSessionState.CANCELLED)
        self.assertIsNone(session.source)
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 0)

    def test_terminal_driver_rejects_late_goal_revision(self):
        session = FakeNavigationSession()
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
        from mc2p.motion_nav.world_model import Aabb
        goal = GoalState(
            Aabb(0, 64, 1, 1, 64.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
        )
        driver.start("combat-goal", 1, goal, self.clock[0])
        session.state, session.reason = NavigationSessionState.FAILED, "test_terminal"
        driver._sync_report()

        accepted = driver.replace_goal(
            "combat-goal", 2, goal, self.clock[0],
        )

        self.assertFalse(accepted)
        self.assertEqual(driver.goal_revision, 1)
        self.assertFalse(session.updates)
        self.assertTrue(driver.release("test_cleanup"))

    def test_stop_keeps_input_owner_until_session_finishes_safe_cancellation(self):
        session = FakeNavigationSession(cancel_steps=2)
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
        from mc2p.motion_nav.world_model import Aabb
        goal = GoalState(
            Aabb(0, 64, 1, 1, 64.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
        )
        driver.start("combat-goal", 1, goal, self.clock[0])

        driver.stop(BehaviorProfileV0(), "cancelled")

        self.assertEqual(driver.state, RuntimeNavigationDriverState.STOPPING)
        self.assertIsNotNone(driver.source)
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 1)

        driver.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)

        self.assertEqual(driver.state, RuntimeNavigationDriverState.CANCELLED)
        self.assertIsNone(driver.source)
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 0)

    def test_expired_owner_deadline_becomes_a_bounded_safe_stop(self):
        session = FakeNavigationSession()
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        from mc2p.motion_nav.movement_transition import (
            GoalState, GoalSupport, MovementMode,
        )
        from mc2p.motion_nav.world_model import Aabb
        goal = GoalState(
            Aabb(0, 64, 1, 1, 64.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
        )
        driver.start("combat-goal", 1, goal, self.clock[0])

        result = driver.tick(BehaviorProfileV0(), self.clock[0])

        self.assertIsNone(result.report.failure)
        self.assertEqual(driver.state, RuntimeNavigationDriverState.CANCELLED)
        self.assertEqual(driver.reason, "owner_heartbeat_lost")
        self.assertIsNone(driver.source)
        self.assertEqual(self.runtime.state.value, "ready")
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 0)

    def test_stop_with_terminal_task_waits_for_current_body_evidence(self):
        from mc2p.motion_nav.movement_transition import (
            GoalState, GoalSupport, MovementMode,
        )
        from mc2p.motion_nav.world_model import Aabb
        session = FakeNavigationSession()
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        goal = GoalState(
            Aabb(0, 64, 1, 1, 64.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
        )
        driver.start("combat-goal", 1, goal, self.clock[0])
        session.state = NavigationSessionState.CANCELLED
        session.movement = MovementV1()
        session.handoff_ready = False

        driver.stop(BehaviorProfileV0(), "cancelled")
        self.assertEqual(driver.state, RuntimeNavigationDriverState.STOPPING)
        self.assertIsNotNone(driver.source)

        session.handoff_ready = True
        driver.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        self.assertIsNone(driver.source)
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 0)

    def test_stop_reports_control_unavailable_without_claiming_release(self):
        from mc2p.motion_nav.movement_transition import (
            GoalState, GoalSupport, MovementMode,
        )
        from mc2p.motion_nav.world_model import Aabb
        from mc2p.contracts.common import ContractViolation
        session = FakeNavigationSession()
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        goal = GoalState(
            Aabb(0, 64, 1, 1, 64.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
        )
        driver.start("combat-goal", 1, goal, self.clock[0])
        session.state = NavigationSessionState.CANCELLED
        session.handoff_ready = False
        self.runtime.close()

        with self.assertRaisesRegex(ContractViolation, "CONTROL_UNAVAILABLE"):
            driver.stop(BehaviorProfileV0(), "cancelled")
        self.assertEqual(driver.reason, "control_unavailable")
        self.assertIsNotNone(driver.source)

    def test_duplicate_adoption_cannot_repeat_a_route_handoff(self):
        from mc2p.motion_nav.movement_transition import (
            GoalState, GoalSupport, MovementMode,
        )
        from mc2p.motion_nav.world_model import Aabb
        from mc2p.contracts.common import ContractViolation
        session = FakeNavigationSession()
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        goal = GoalState(
            Aabb(0, 64, 1, 1, 64.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
        )
        driver.start("combat-goal", 1, goal, self.clock[0])
        deadline = self.clock[0] + 500_000_000
        proposals = driver.prepare_proposals(deadline)
        result = self.runtime.control_frame(
            _task(deadline), BehaviorProfileV0(), deadline,
            proposals=proposals,
        )
        driver.adopt_result(result)
        submissions = len(session.verified_submissions)

        with self.assertRaises(ContractViolation):
            driver.adopt_result(result)
        with self.assertRaises(ContractViolation):
            driver.discard_prepared()
        self.assertEqual(len(session.verified_submissions), submissions)

    def test_material_proof_is_forwarded_only_for_selected_navigation_movement(self):
        from unittest.mock import sentinel
        from mc2p.contracts.action import ActionPriorityV0
        from mc2p.contracts.action_v1 import ActionIntentV1
        from mc2p.contracts.intent_source import (
            ControlFrameProposalV1, OrderedIntentV1, ordered_intent_id,
        )
        from tests.motion_nav.test_navigation_session import _goal

        session = FakeNavigationSession()
        session.route_decision = ActionRouteDecision(
            ActionRouteState.RUNNING, MovementV1(forward=1), None, 1, 0,
            "ground_tracking", (), 0, material_proof=sentinel.ground_material_proof,
        )
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        driver.start("material-goal", 1, _goal((.5, 64., 5.5)), self.clock[0])
        deadline = self.clock[0] + 500_000_000
        proposals = driver.prepare_proposals(deadline)
        override = self.runtime.register_ordered_source("material-proof-test-safety")
        stop = ActionIntentV1(
            ordered_intent_id(override, 1), override.source_id, override.episode_id,
            self.runtime.observation.sequence_id, ActionPriorityV0.SAFETY,
            self.clock[0], deadline, movement=MovementV1(),
        )
        result = self.runtime.control_frame(
            _task(deadline), BehaviorProfileV0(), deadline,
            proposals=proposals + (ControlFrameProposalV1((OrderedIntentV1(override, 1, stop),)),),
        )
        driver.adopt_result(result)
        self.assertEqual(result.decision.action.movement, MovementV1())
        self.assertEqual(session.verified_submissions, [])

        self.runtime.unregister_ordered_source(override)
        result = driver.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        (proposal, sequence), = session.verified_submissions
        self.assertIs(proposal.route_decision.material_proof, sentinel.ground_material_proof)
        self.assertEqual(sequence, result.decision.action.request_sequence_id)

    def test_external_transfer_requires_started_registered_successor(self):
        from dataclasses import replace
        from mc2p.motion_nav.movement_transition import (
            GoalState, GoalSupport, MovementMode,
        )
        from mc2p.motion_nav.world_model import Aabb
        from mc2p.contracts.common import ContractViolation
        from mc2p.skills.external_motion_recovery_driver import (
            ExternalMotionRecoveryDriver,
        )
        from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
        from tests.sim.approach_follow_scenes import _motion_delivery_barrier
        from tests.sim.backend import Scene
        from tests.sim.native_vision import NativeVisionBackend
        from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
        from tests.test_external_motion_recovery_driver import damage_event
        self.runtime.close()
        self.clock = [100_000_000]
        scene = Scene({}, ((-3, 12), (63, 68), (-3, 12))).with_floor()
        backend = NativeVisionBackend(self.clock, scene, (.5, 64., .5), full_view_air=True)
        self.runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: self.clock[0])
        self.addCleanup(self.runtime.close)
        self.assertTrue(self.runtime.reset(ResetRequestV0(
            "transfer-reset", backend.episode, "test", 1, 10_000_000_000)).succeeded)
        seed_memory(self.runtime, backend.scene)
        profiles = NavigationSessionProfiles.load(CONFIG)
        session = NavigationSession(
            "transfer-session", profiles, planner_worker=InlinePlannerWorker(),
            motion_worker=InlineMotionWorker(), planning_margin_cells=1,
            clock_ns=lambda: self.clock[0],
        )
        self.addCleanup(session.close)
        _motion_delivery_barrier(session)
        driver = RuntimeNavigationDriver(self.runtime, session, clock_ns=lambda: self.clock[0])
        goal = GoalState(
            Aabb(0, 64, 1, 1, 64.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
        )
        driver.start("combat-goal", 1, goal, self.clock[0])
        recovery = ExternalMotionRecoveryDriver(
            self.runtime, task_deadline_ns=10_000_000_000,
            clock_ns=lambda: self.clock[0],
        )
        with self.assertRaises(ContractViolation):
            driver.transfer_to_successor(recovery, "external_recovery")
        self.assertIsNotNone(driver.source)

        recovery.start(replace(damage_event(), episode_id=self.runtime.observation.episode_id))
        self.assertTrue(self.runtime.has_ordered_source(recovery.source))
        driver.transfer_to_successor(recovery, "external_recovery")
        self.assertIsNone(driver.source)
        self.assertTrue(self.runtime.has_ordered_source(recovery.source))

    def test_external_transfer_rejects_unregistered_successor(self):
        from mc2p.motion_nav.movement_transition import (
            GoalState, GoalSupport, MovementMode,
        )
        from mc2p.motion_nav.world_model import Aabb
        from mc2p.contracts.common import ContractViolation
        from mc2p.skills.external_motion_recovery_driver import (
            ExternalMotionRecoveryDriver,
        )
        from tests.test_external_motion_recovery_driver import damage_event
        session = FakeNavigationSession()
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        goal = GoalState(
            Aabb(0, 64, 1, 1, 64.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
        )
        driver.start("combat-goal", 1, goal, self.clock[0])
        recovery = ExternalMotionRecoveryDriver(
            self.runtime, task_deadline_ns=10_000_000_000,
            clock_ns=lambda: self.clock[0],
        )
        recovery.start(damage_event())
        self.runtime.unregister_ordered_source(recovery.source)

        with self.assertRaises(ContractViolation):
            driver.transfer_to_successor(recovery, "external_recovery")
        self.assertIsNotNone(driver.source)

    def test_stop_reanchors_session_to_latest_runtime_observation_before_cancel(self):
        session = FakeNavigationSession()
        driver = RuntimeNavigationDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
        from mc2p.motion_nav.world_model import Aabb
        goal = GoalState(
            Aabb(0, 64, 1, 1, 64.2, 2), GoalSupport.SOLID,
            frozenset({MovementMode.WALK}), frozenset({"standing"}), .6,
        )
        driver.start("combat-goal", 1, goal, self.clock[0])
        driver.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        latest_sequence = self.runtime.observation.sequence_id
        self.assertNotEqual(session.frames[-1], latest_sequence)

        driver.stop(BehaviorProfileV0(), "cancelled")

        self.assertEqual(session.frames[-1], latest_sequence)

    def test_formal_c1_modules_do_not_import_legacy_navigation(self):
        root = Path(__file__).resolve().parents[1]
        names = (
            "mc2p/skills/fixed_melee.py",
            "mc2p/skills/moving_melee_driver.py",
            "mc2p/skills/external_motion_recovery_driver.py",
            "scripts/c1_moving_melee_runtime.py",
            "scripts/c1_external_motion_runtime.py",
        )
        forbidden = (
            "skills.navigation_state", "skills.point_goal_driver",
            "skills.point_goal_policy",
        )
        for name in names:
            text = (root / name).read_text("utf-8")
            for token in forbidden:
                self.assertNotIn(token, text, f"{name} imports {token}")

    def test_b10_formal_coordinator_uses_the_same_navigation_session(self):
        root = Path(__file__).resolve().parents[1]
        text = (root / "scripts/b10_gap_solver_runtime.py").read_text("utf-8")

        self.assertIn("NavigationSession(", text)
        self.assertNotIn("MotionRouteCoordinator(", text)
        self.assertNotIn("ActiveRoute(", text)


if __name__ == "__main__":
    unittest.main()
