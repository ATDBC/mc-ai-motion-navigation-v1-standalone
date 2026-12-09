import unittest
from dataclasses import replace

from mc2p.contracts.action_v1 import MovementV1
from mc2p.contracts.observation import Vec3V0
from mc2p.motion_nav.hand import default_weapon_profiles
from mc2p.skills.combat_tactics import ExplosionSignal, decide_tactics, species_profile_for
from mc2p.skills.target_track import GroundStatus, TargetTrack
from mc2p.skills.threat_assessment import explosion_damage
from mc2p.skills.threat_facts import ThreatFact
from mc2p.skills.threat_reaction import (
    evaluate_earliest_attacks_by_identity, evaluate_reaction, prepare_attack_evaluation,
    stationary_contact_ticks,
)
from tests.sim.backend import Scene
from tests.sim.hostile_mobs import CreeperSpawn, HostileMobBackend
from tests.test_threat_reaction import BODY, facts, sample


class D175ExplosionTests(unittest.TestCase):
    def test_natural_ignition_and_defuse_boundaries_are_profiled(self):
        profile = species_profile_for("minecraft:creeper")
        self.assertEqual(20.0, profile.max_health_points)
        self.assertEqual(3.0, profile.explosion.ignition_distance)
        self.assertEqual(7.0, profile.explosion.defuse_distance)
        self.assertEqual(30, profile.explosion.fuse_ticks)
        self.assertEqual(6.0, profile.explosion.radius(False))
        self.assertEqual(12.0, profile.explosion.radius(True))

    def test_full_exposure_damage_and_late_observation(self):
        blast = species_profile_for("minecraft:creeper").explosion
        self.assertEqual(43.0, explosion_damage(0, blast.radius(False)))
        self.assertEqual(0.0, explosion_damage(6.01, blast.radius(False)))
        self.assertLess(blast.remaining_ticks(.9), 3)
        self.assertEqual(0, blast.remaining_ticks(1.0))

    def test_blast_uses_predicted_position_and_joins_sources_by_identity(self):
        vision = replace(sample(1.), entity_type="minecraft:creeper",
                         creeper_swell_direction=1, creeper_swell_progress=.5,
                         creeper_charged=False)
        aggro = replace(vision, source="server_aggro", creeper_swell_direction=None)
        snapshot = replace(facts(vision), entries=(ThreatFact("blast", None, ("z1",), (aggro, vision)),))
        prepared = prepare_attack_evaluation(snapshot, BODY)
        self.assertEqual({"blast": 12}, evaluate_earliest_attacks_by_identity(prepared))
        self.assertEqual((12,), stationary_contact_ticks(prepared, (0., 64., 0.), ("blast",)))
        self.assertEqual((float("inf"),), stationary_contact_ticks(prepared, (-6., 64., 0.), ("blast",)))
        route = ((0, BODY.position), (12, (-6., 64., 0.)))
        self.assertEqual({"blast": None}, evaluate_earliest_attacks_by_identity(prepared, trajectory=route))
        self.assertIsNone(evaluate_reaction(snapshot, BODY, trajectory=route).earliest_attack_tick)
        charged = facts(replace(vision, creeper_charged=True))
        self.assertEqual(12, evaluate_reaction(charged, BODY, trajectory=route).earliest_attack_tick)

    def test_finish_requires_health_cooldown_and_turn_to_fit_fuse(self):
        species = species_profile_for("minecraft:creeper")
        weapon = default_weapon_profiles().profile_for("minecraft:stone_sword")
        estimate = replace(TargetTrack().estimate, position=Vec3V0(0, 64, 2.8),
                           visible=True, ground_status=GroundStatus.STANDING)
        inputs = dict(estimate=estimate, own_position=Vec3V0(0, 64, 0),
                      species=species, weapon=weapon, attack_cooldown=.8,
                      target_hurt_ticks=0, explosion_signal=ExplosionSignal(1, .6, False),
                      visible_aim_ticks=3, confirmed_hits=3)
        self.assertEqual("finish_before_blast", decide_tactics(**inputs).reason)
        for changes in (dict(confirmed_hits=2), dict(visible_aim_ticks=8),
                        dict(attack_cooldown=.2), dict(explosion_signal=ExplosionSignal(1, .95, False))):
            with self.subTest(changes=changes):
                result = decide_tactics(**(inputs | changes))
                self.assertFalse(result.attack_allowed)
                self.assertGreater(result.escape_distance, 7)

    def test_simulation_ignition_at_three_and_defuse_past_seven(self):
        scene = Scene({(x, 63, z): "minecraft:stone" for x in range(-10, 11)
                       for z in range(-10, 11)}, ((-10, 10), (63, 68), (-10, 10)))
        backend = HostileMobBackend([1], scene, (0.5, 64., 0.5),
                                    mobs=(CreeperSpawn("mob", (0.5, 64., 3.5)),))
        mob = backend._mobs[0]
        backend.advance(MovementV1())
        self.assertEqual((0, -1), (mob.fuse, mob.swell_direction))
        before = mob.position
        backend.advance(MovementV1())
        self.assertEqual((1, 1), (mob.fuse, mob.swell_direction))
        self.assertEqual(before, mob.position)
        backend._apply_player_hit(mob, 1., 1., backend.state.position, 1, 2)
        self.assertEqual(1, mob.fuse)
        backend.advance(MovementV1())
        self.assertEqual((2, 1), (mob.fuse, mob.swell_direction))
        mob.position = (0.5, 64., 7.5)
        backend.advance(MovementV1())
        self.assertEqual((3, 1), (mob.fuse, mob.swell_direction))
        mob.position = (0.5, 64., 7.51)
        backend.advance(MovementV1())
        self.assertEqual((2, -1), (mob.fuse, mob.swell_direction))
