"""D174 danger and strike authority for targets outside the current view."""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import FieldStatusV0
from mc2p.contracts.server_aggro import SERVER_AGGRO_MAX_AGE_NS, ServerAggroReasonV1
from mc2p.skills.fixed_melee import MeleeEncounterV1
from mc2p.skills.gaze_arbiter import GazeKind
from mc2p.skills.threat_assessment import load_species_profiles
from tests.motion_nav.test_d174_two_zombie_combat import _build_encounter_harness
from tests.server_aggro_fixtures import entity_fact, with_aggro
from tests.sim.hostile_mobs import ZombieSpawn


class UnseenThreatIntegrationTests(unittest.TestCase):
    def setUp(self):
        self.clock, self.backend, self.runtime, session, self.driver, start = _build_encounter_harness((
            ZombieSpawn("zombie-a", (0.5, 64.0, 3.8)),
            ZombieSpawn("zombie-b", (1.5, 64.0, 4.0)),
        ))
        self.addCleanup(self.runtime.close)
        self.addCleanup(session.close)
        self.addCleanup(self.driver.close_resources_only)
        encounter = MeleeEncounterV1(frozenset({"minecraft:zombie"}), start, 24.0)
        self.driver.start_encounter(encounter, self.clock[0])
        self.assertEqual(self.driver.current_target_track_id, "zombie-a")
        self.assertIsNotNone(self.driver._record_by_track_id("zombie-b").track.estimate.position)
        # Move B behind the robot, inside melee range, while A remains in view.
        self.backend._mobs[1].position = (0.5, 64.0, -1.6)
        self._observe(aggro=with_aggro(
            self.runtime.observation,
            (entity_fact("zombie-b", position=self.backend._mobs[1].position, track="zombie-b"),),
        ).server_aggro)

    def _observe(self, *, aggro, client_elapsed_ns=0):
        self.backend.sequence += 1
        self.backend.movement_tick += 1
        self.clock[0] += 50_000_000
        obs = self.backend.observation()
        sample = obs.client_sample
        self.runtime._observation = replace(
            obs, observation_revision=1, server_aggro=aggro,
            client_sample=replace(
                sample,
                started_at_monotonic_ns=sample.started_at_monotonic_ns + client_elapsed_ns,
                completed_at_monotonic_ns=sample.completed_at_monotonic_ns + client_elapsed_ns,
            ),
        )
        self.driver._observe(update_distance=False)
        self.assertIsNone(self.driver._record_by_track_id("zombie-b").fact)

    def _other_danger(self):
        stand = self.driver.stand
        contacts = []

        def capture(nominal, body, **kwargs):
            contacts.append(kwargs["contacts"](body.position)[1])
            return score(nominal, body, **kwargs)

        score = stand.score_threat_stands
        with patch.object(stand, "score_threat_stands", side_effect=capture):
            self.driver._update_distance(self.runtime.observation)
        return tuple(contacts)

    def _candidates(self):
        return {
            candidate.track_id: candidate
            for candidate in self.driver._encounter_candidates(self.runtime.observation, self.clock[0])
        }

    def _expire_aggro(self):
        self._observe(
            aggro=replace(
                self.runtime.observation.server_aggro, status=FieldStatusV0.STALE,
                reason_code=ServerAggroReasonV1.STALE, value=None,
            ),
            client_elapsed_ns=SERVER_AGGRO_MAX_AGE_NS,
        )

    def test_fresh_server_position_contributes_to_danger_without_becoming_a_choice(self):
        self.assertEqual(self._other_danger(), (6.0,))
        self.assertNotIn("zombie-b", self._candidates())

    def test_expired_server_position_leaves_danger_without_guessing(self):
        self._expire_aggro()
        record = self.driver._record_by_track_id("zombie-b")
        self.assertIsNotNone(record.track.estimate.last_seen_position)
        self.assertEqual(record.track.estimate.position, record.track.estimate.last_seen_position)
        self.assertIsNone(self.driver._valid_sample_for(record.identity, "server_aggro", record.track_id))
        self.assertEqual(self._other_danger(), ())
        self.assertNotIn("zombie-b", self._candidates())

    def test_aggro_only_current_target_cannot_start_a_swing(self):
        record = self.driver._record_by_track_id("zombie-b")
        self.assertIsNotNone(self.driver._valid_sample_for(record.identity, "server_aggro", record.track_id))
        self.driver._switch_encounter_target(
            record.identity, "more_urgent", self.runtime.observation, self.clock[0],
        )
        with patch.object(self.driver, "_start_strike") as start_strike:
            self.driver.tick(BehaviorProfileV0(), self.clock[0] + 3_000_000_000)
        start_strike.assert_not_called()

    def test_never_seen_threat_cannot_become_focus_or_opportunity(self):
        rear = (0.5, 64.0, -3.0)
        self.backend._mobs[0].position = (0.5, 64.0, 9.5)
        self._observe(aggro=with_aggro(
            self.runtime.observation,
            (entity_fact("unregistered-zombie", position=rear, velocity=(0.0, 0.0, 0.0)),),
        ).server_aggro)
        observation = self.runtime.observation
        self.assertNotIn(None, self._candidates())
        self.driver._evaluate_targets(observation, self.clock[0])
        self.assertEqual(self.driver.current_target_track_id, "zombie-a")
        self.assertIsNone(self.driver._opportunistic_target(observation))

    def test_expired_unseen_threat_does_not_request_an_information_look(self):
        self.backend._mobs[0].position = (0.5, 64.0, 5.0)
        self._expire_aggro()
        with patch.object(self.driver.gaze, "choose", wraps=self.driver.gaze.choose) as choose:
            self.driver.tick(BehaviorProfileV0(), self.clock[0] + 3_000_000_000)
        self.assertGreater(choose.call_count, 0, self.driver.report.reason)
        self.assertIsNot(self.driver.gaze.last_kind, GazeKind.INFO)
        self.assertFalse(hasattr(self.driver.gaze, "want_info"))

    def test_species_names_absent_from_gaze_arbiter_stand_policy_and_reach(self):
        species_names = {p.entity_type for p in load_species_profiles()} | {
            p.entity_type.split(":", 1)[-1] for p in load_species_profiles()
        }
        root = Path(__file__).resolve().parents[2]
        for rel in (
            "mc2p/skills/gaze_arbiter.py",
            "mc2p/skills/stand_policy.py",
            "mc2p/skills/reach.py",
        ):
            text = (root / rel).read_text(encoding="utf-8").lower()
            for name in species_names:
                self.assertNotIn(name, text, f"species name {name!r} leaked into {rel}")


if __name__ == "__main__":
    unittest.main()
