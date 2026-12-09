"""Shared one-strike core has no navigation and preserves causal attack evidence."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, AttackEntityV1, LookV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.contracts.intent_source import (
    ControlFrameProposalV1, OrderedIntentV1, ordered_intent_id,
)
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v3 import TargetingStateV3
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.runtime.player_runtime_v1 import RuntimeStateV1
from mc2p.skills.attack_evidence import (
    AttackAttemptOutcome, AttackAttemptPhase, AttackEvidenceGrade,
)
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.melee_strike_driver import (
    MAX_AIM_ATTEMPTS, MeleeStrikeDriver, MeleeStrikeOutcome, MeleeStrikeYield,
)
from tests.follow_v3_fixtures import observed_block
from tests.melee_backend_fixtures import MeleeBackend, TRACK
from tests.test_player_runtime import _RecordingTrace


class MeleeStrikeDriverTests(unittest.TestCase):
    def setUp(self):
        self.clock = [100_000_000]
        self.backend = MeleeBackend(self.clock)
        self.trace = _RecordingTrace()
        self.runtime = PlayerRuntimeV1(self.backend, self.trace, lambda: self.clock[0])
        self.assertTrue(self.runtime.reset(
            ResetRequestV0("reset", "episode-1", "test", 1, 2_000_000_000)
        ).succeeded)
        self.profile = BehaviorProfileV0()
        self.target = CombatTargetV1(
            "combat-task", "combat-goal", 1, "episode-1", TRACK,
        )

    def tearDown(self):
        self.runtime.close()

    def driver(self):
        return MeleeStrikeDriver(self.runtime, clock_ns=lambda: self.clock[0])

    def test_attack_supplies_current_target_look_in_the_same_envelope(self):
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        supplied = []

        def supplier(envelope):
            if envelope is not None and isinstance(envelope.intent.operation, AttackEntityV1):
                supplied.append(envelope)
            return ()

        with patch('mc2p.skills.melee_strike_driver.combat_aim_angles',
                   return_value=(5., 2.)) as aim:
            for _ in range(6):
                driver.tick(self.profile, self.clock[0] + 2_000_000_000,
                            additional_proposal_supplier=supplier)
                if driver.report.attack_submitted:
                    break
        self.assertEqual(len(supplied), 1)
        self.assertIsInstance(supplied[0].intent.look, LookV1)
        self.assertGreater(supplied[0].intent.look.yaw_delta_degrees, 0.)
        self.assertGreater(supplied[0].intent.look.pitch_delta_degrees, 0.)
        self.assertEqual(supplied[0].intent.operation, AttackEntityV1(TRACK))
        self.assertTrue(aim.called)
        self.assertEqual(driver.report.attack_submissions, 1)

    def test_navigation_yield_does_not_consume_aim_attempts(self):
        self.backend.targeted = False
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        driver.tick(self.profile, self.clock[0] + 2_000_000_000)
        state = (driver.report.state, driver.report.reason, driver._phase,
                 driver._generation, driver._gate.pending)
        for _ in range(MAX_AIM_ATTEMPTS + 3):
            before = len(self.backend.actions)
            result = driver.tick(self.profile, self.clock[0] + 2_000_000_000,
                                 additional_proposal_supplier=lambda _: MeleeStrikeYield(()))
            self.assertEqual(len(self.backend.actions), before + 1)
            self.assertNotIn('look', dict(result.decision.selected_intents))
            self.assertIsNone(self.backend.actions[-1].operation)
        self.assertEqual(driver._aim_attempts, 0)
        self.assertFalse(driver.report.terminal)
        self.assertEqual(driver.strike_yield_frames, MAX_AIM_ATTEMPTS + 3)
        self.assertEqual((driver.report.state, driver.report.reason, driver._phase,
                          driver._generation, driver._gate.pending), state)

    def test_navigation_yield_defers_attack_and_confirmation_state(self):
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        driver.tick(self.profile, self.clock[0] + 2_000_000_000)
        phase = driver._attempt_phase
        for _ in range(3):
            driver.tick(self.profile, self.clock[0] + 2_000_000_000,
                        additional_proposal_supplier=lambda _: MeleeStrikeYield(()))
            self.assertIsNone(self.backend.actions[-1].operation)
            self.assertIsNone(driver._confirmation_deadline_ns)
            self.assertEqual(driver._attempt_phase, phase)
            self.assertEqual(driver.report.attack_submissions, 0)
        self.assertEqual(driver.strike_yield_frames, 3)
        driver.tick(self.profile, self.clock[0] + 2_000_000_000)
        self.assertEqual(driver.report.attack_submissions, 1)

    def test_cancel_runtime_failure_stops_without_writing_task_events(self):
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        while not driver.report.attack_submitted:
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)
        with patch.object(self.backend, 'step', side_effect=ConnectionError('cancel transport lost')), \
                patch.object(self.runtime, 'record_task_event', wraps=self.runtime.record_task_event) as record:
            result = driver.cancel(self.profile, 'cancel')
        self.assertEqual(self.runtime.state, RuntimeStateV1.FAILED)
        self.assertIsNotNone(result.report.failure)
        self.assertEqual(record.call_count, 0)

    def test_far_target_requests_approach_without_creating_navigation(self):
        self.runtime.close()
        self.backend = MeleeBackend(self.clock, distance=5.0)
        self.runtime = PlayerRuntimeV1(self.backend, self.trace, lambda: self.clock[0])
        self.assertTrue(self.runtime.reset(
            ResetRequestV0("reset-far", "episode-1", "test", 1, 2_000_000_000)
        ).succeeded)
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        self.assertEqual(driver.report.state, "needs_approach")
        self.assertFalse(driver.report.terminal)
        self.assertFalse(hasattr(driver, "approach_driver"))
        self.assertEqual(self.backend.actions, [])

    def test_explicit_death_completes_without_submitting_attack(self):
        self.backend.dead = True
        self.backend.health = 0.0
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        for _ in range(3):
            if driver.report.terminal:
                break
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)
        self.assertEqual((driver.report.state, driver.report.reason),
                         ("complete", "target_dead"))
        self.assertFalse(any(type(action.operation) is AttackEntityV1
                             for action in self.backend.actions))

    def test_cancel_during_aim_releases_combat_source_without_attack(self):
        self.backend.targeted = False
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        for _ in range(2):
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)
        self.assertEqual(driver.report.state, "aligning")
        self.assertIsNotNone(self.backend.actions[-1].look)
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 1)

        result = driver.cancel(self.profile, "test_cancel")

        self.assertEqual((driver.report.state, driver.report.reason),
                         ("cancelled", "cancelled_before_submit"))
        self.assertEqual(driver.report.attack_submissions, 0)
        self.assertFalse(any(isinstance(action.operation, AttackEntityV1)
                             for action in self.backend.actions))
        self.assertEqual(result.decision.selected_intents, ())
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 0)

    def test_submitted_attack_cancel_keeps_actual_hit_result_without_resend(self):
        self.backend.confirm_hit = False
        self.backend.damage_event_source = "self"
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        while not driver.report.attack_submitted:
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)
        self.assertEqual(self.runtime.observation.damage_events, ())

        step = self.backend.step

        def step_with_hit_evidence(*args, **kwargs):
            self.backend.hurt = 10
            self.backend.health = 15.0
            return step(*args, **kwargs)

        with patch.object(self.backend, "step", side_effect=step_with_hit_evidence):
            result = driver.cancel(self.profile, "test_cancel")

        attacks = [action for action in self.backend.actions
                   if type(action.operation) is AttackEntityV1]
        self.assertEqual(len(attacks), 1)
        self.assertEqual((driver.report.state, driver.report.reason),
                         ("cancelled", "cancelled_after_submit"))
        self.assertTrue(driver.report.hit_observed)
        self.assertIs(driver.attempt_report.outcome, AttackAttemptOutcome.SOURCE_CONFIRMED_HIT)
        self.assertIs(driver.attempt_report.evidence_grade, AttackEvidenceGrade.SOURCE_CONFIRMED)
        self.assertEqual(driver.attempt_report.receipt_status, "pending_confirmation")
        self.assertEqual(result.decision.selected_intents, ())
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 0)

    def test_target_revision_before_submit_cannot_attack_the_previous_entity(self):
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        driver.tick(self.profile, self.clock[0] + 2_000_000_000)
        self.assertEqual(self.runtime.observation.targeting.value.entity_ref, TRACK)

        driver.replace_target(replace(self.target, revision=2, track_id="entity-other"),
                              self.clock[0])
        driver.tick(self.profile, self.clock[0] + 2_000_000_000)

        self.assertEqual(driver.attempt_report.key.target_revision, 2)
        self.assertEqual(driver.attempt_report.key.track_id, "entity-other")
        self.assertEqual(driver.report.attack_submissions, 0)
        self.assertFalse(any(isinstance(action.operation, AttackEntityV1)
                             for action in self.backend.actions))

    def test_target_revision_after_submit_closes_old_attempt_without_reusing_hit(self):
        self.backend.confirm_hit = False
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        while not driver.report.attack_submitted:
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)

        driver.replace_target(CombatTargetV1(
            self.target.task_id, self.target.goal_id, 2,
            self.target.episode_id, self.target.track_id,
        ), self.clock[0])

        self.assertTrue(driver.report.terminal)
        self.assertEqual((driver.report.state, driver.report.reason),
                         ("failed", "target_revised_after_submit"))
        self.assertIs(
            driver.attempt_report.outcome,
            AttackAttemptOutcome.TARGET_REVISED,
        )
        self.assertFalse(driver.report.hit_observed)

    def test_external_recovery_cannot_erase_a_confirmed_hit(self):
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        while not driver.report.attack_submitted:
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)

        driver.interrupt_for_external_motion(self.profile, "damage_knockback")
        driver.observe_after_external_motion(self.runtime.observation)
        self.assertEqual((driver.report.state, driver.report.reason),
                         ("complete", "hit_confirmed"))

        self.backend.hurt = 0
        self.backend.sequence += 1
        self.clock[0] += 50_000_000
        driver.observe_after_external_motion(self.backend.observation())

        self.assertEqual((driver.report.state, driver.report.reason),
                         ("complete", "hit_confirmed"))

    def test_confirmation_timeout_returns_typed_unconfirmed_outcome(self):
        self.backend.confirm_hit = False
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        for _ in range(40):
            if driver.report.terminal:
                break
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)
        self.assertEqual(driver.report.state, "unconfirmed")
        self.assertEqual(driver.report.outcome, MeleeStrikeOutcome.UNCONFIRMED)
        self.assertEqual(driver.report.attack_submissions, 1)

    def test_wrong_entity_and_block_crosshair_never_submit_attack(self):
        hit_position = Vec3V0(.5, 65., 2.)
        for target in (
            TargetingStateV3("entity", None, "entity-other", None, hit_position, 1.5),
            TargetingStateV3("block", (0, 65, 2), None, "north", hit_position, 1.5),
        ):
            with self.subTest(hit_kind=target.hit_kind):
                observation = self.backend.observation

                def wrong_crosshair():
                    snapshot = observation()
                    perception = snapshot.perception.value
                    if target.hit_kind == "entity":
                        entity, = perception.visible_entities
                        decoy = replace(entity, track_id=target.entity_ref,
                                        relative_position=Vec3V0(0., 0., 1.5))
                        perception = replace(perception, visible_entities=(decoy, entity))
                    else:
                        block = observed_block(target.block_position, sources=("current_target",))
                        blocks = sorted((*perception.blocks, block), key=lambda item: item.position)
                        perception = replace(perception, blocks=tuple(blocks))
                    return replace(snapshot,
                                   perception=replace(snapshot.perception, value=perception),
                                   targeting=replace(snapshot.targeting, value=target))

                driver = self.driver()
                driver.start(self.target, self.clock[0])
                with patch.object(self.backend, "observation", wrong_crosshair):
                    for _ in range(MAX_AIM_ATTEMPTS + 2):
                        if driver.report.terminal:
                            break
                        result = driver.tick(self.profile, self.clock[0] + 2_000_000_000)
                        if result is not None:
                            self.assertIsNone(result.report.failure)

                self.assertEqual(self.runtime.observation.targeting.value, target)
                self.assertEqual((driver.report.state, driver.report.reason),
                                 ("failed", "aim_not_confirmed"))
                self.assertEqual(driver.report.attack_submissions, 0)
                self.assertFalse(any(isinstance(action.operation, AttackEntityV1)
                                     for action in self.backend.actions))
                self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 0)

    def test_operation_rejection_is_retryable_without_failing_runtime(self):
        self.backend.operation_reject_reason = "entity_target_mismatch"
        driver = self.driver()
        driver.start(self.target, self.clock[0])

        for _ in range(12):
            if driver.report.terminal:
                break
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)

        self.assertEqual(driver.report.state, "operation_rejected")
        self.assertEqual(
            driver.report.outcome,
            MeleeStrikeOutcome.RETRYABLE_OPERATION_REJECTION,
        )
        self.assertEqual(driver.report.attack_submissions, 1)
        self.assertEqual(self.runtime.state.value, "ready")

    def test_confirmed_hit_carries_command_bound_attempt_evidence(self):
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        for _ in range(12):
            if driver.report.terminal:
                break
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)

        attempt = driver.attempt_report
        self.assertIs(attempt.phase, AttackAttemptPhase.TERMINAL)
        self.assertIs(attempt.outcome, AttackAttemptOutcome.COMMAND_CORRELATED_HIT)
        self.assertIs(attempt.evidence_grade, AttackEvidenceGrade.COMMAND_CORRELATED)
        self.assertIsNotNone(attempt.intent_id)
        self.assertIsNotNone(attempt.action_request_sequence_id)
        self.assertIsNotNone(attempt.attack_observation_sequence_id)
        self.assertEqual(attempt.receipt_status, "pending_confirmation")

    def test_self_sourced_damage_packet_upgrades_hit_evidence(self):
        self.backend.damage_event_source = "self"
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        for _ in range(12):
            if driver.report.terminal:
                break
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)

        attempt = driver.attempt_report
        self.assertIs(
            attempt.outcome, AttackAttemptOutcome.SOURCE_CONFIRMED_HIT,
        )
        self.assertIs(
            attempt.evidence_grade, AttackEvidenceGrade.SOURCE_CONFIRMED,
        )
        self.assertIsNotNone(attempt.source_damage_event_sequence_id)
        self.assertEqual(attempt.source_damage_type, "minecraft:player_attack")

    def test_explicit_other_source_blocks_hurt_animation_attribution(self):
        self.backend.damage_event_source = "other"
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        for _ in range(40):
            if driver.report.terminal:
                break
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)

        self.assertIs(
            driver.attempt_report.outcome,
            AttackAttemptOutcome.CONFIRMATION_TIMEOUT,
        )
        self.assertIs(
            driver.attempt_report.evidence_grade,
            AttackEvidenceGrade.TARGET_STATE_ONLY,
        )
        self.assertFalse(driver.report.hit_observed)

    def test_health_decline_alone_stays_unattributed_until_timeout(self):
        self.backend.confirm_hit = False
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        while not driver.report.attack_submitted:
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)

        self.backend.health = 18.0
        driver.tick(self.profile, self.clock[0] + 2_000_000_000)
        self.assertFalse(driver.report.terminal)
        self.assertTrue(driver.attempt_report.target_damaged_unattributed)
        self.assertIs(
            driver.attempt_report.evidence_grade,
            AttackEvidenceGrade.TARGET_STATE_ONLY,
        )

        for _ in range(30):
            if driver.report.terminal:
                break
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)
        self.assertIs(
            driver.attempt_report.outcome,
            AttackAttemptOutcome.CONFIRMATION_TIMEOUT,
        )
        self.assertFalse(driver.report.hit_observed)

    def test_unattributed_death_completes_task_without_confirming_hit(self):
        self.backend.confirm_hit = False
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        while not driver.report.attack_submitted:
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)
        self.backend.dead = True
        self.backend.health = 0.0
        for _ in range(3):
            if driver.report.terminal:
                break
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)

        self.assertEqual(driver.report.outcome, MeleeStrikeOutcome.TARGET_DEAD)
        self.assertIs(
            driver.attempt_report.outcome,
            AttackAttemptOutcome.TARGET_DEAD_UNATTRIBUTED,
        )
        self.assertIs(
            driver.attempt_report.evidence_grade,
            AttackEvidenceGrade.TARGET_STATE_ONLY,
        )
        self.assertFalse(driver.report.hit_observed)

    def test_client_input_failure_is_not_a_gate_rejection(self):
        self.backend.reject_reason = "backend_rejected"
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        for _ in range(12):
            if driver.report.terminal:
                break
            driver.tick(self.profile, self.clock[0] + 2_000_000_000)

        self.assertEqual(driver.report.outcome, MeleeStrikeOutcome.FAILED)
        self.assertIs(
            driver.attempt_report.outcome,
            AttackAttemptOutcome.INPUT_FAILED,
        )
        self.assertEqual(driver.attempt_report.receipt_status, "rejected")

    def test_attack_losing_arbitration_is_deferred_without_submission(self):
        self.backend.confirm_hit = False
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        driver.tick(self.profile, self.clock[0] + 2_000_000_000)

        source = self.runtime.register_ordered_source("competing-operation")
        observation = self.runtime.observation
        intent = ActionIntentV1(
            ordered_intent_id(source, 1), source.source_id, source.episode_id,
            observation.sequence_id, ActionPriorityV0.PLAYER,
            self.clock[0], self.clock[0] + 250_000_000,
            operation=AttackEntityV1("entity-zombie-other"),
        )
        proposal = ControlFrameProposalV1((OrderedIntentV1(source, 1, intent),))
        driver.tick(
            self.profile, self.clock[0] + 2_000_000_000,
            additional_proposals=(proposal,),
        )

        self.assertIs(
            driver.attempt_report.outcome,
            AttackAttemptOutcome.DEFERRED_BY_ARBITRATION,
        )
        self.assertEqual(driver.report.attack_submissions, 0)


if __name__ == "__main__":
    unittest.main()
