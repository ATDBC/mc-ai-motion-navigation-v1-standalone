"""Read-only threat estimates from lawful observations and explicit geometry."""
from dataclasses import FrozenInstanceError
import unittest

from mc2p.skills.threat_assessment import KnownGeometry, evaluate_threats as assess
from tests.server_aggro_fixtures import entity_fact, with_aggro
from tests.follow_fixtures import player_value
from tests.follow_v3_fixtures import follow_snapshot, observed_block


def evaluate_threats(observation, **kwargs):
    return assess(observation, now_ns=observation.received_at_monotonic_ns, **kwargs)


def zombie(ref="z1", relative=(0, 0, 3), velocity=(0, 0, -.1)):
    value = player_value(ref, relative, entity_type="minecraft:zombie")
    value["relative_velocity"] = dict(zip("xyz", velocity))
    value["bounding_box_size"]["y"] = 1.95
    return value


def flat_geometry(wall=False):
    blocked = {(x, 63, z) for x in range(-5, 6) for z in range(-8, 9)}
    if wall:
        blocked |= {(x, y, 2) for x in range(-5, 6) for y in (64, 65, 66)}
    empty = {(x, y, z) for x in range(-5, 6) for z in range(-8, 9)
             for y in (64, 65, 66)} - blocked
    return KnownGeometry(frozenset(empty), frozenset(blocked))


def observation(entities=None, **kwargs):
    return follow_snapshot(position=(.5, 64, .5),
                           entities=[zombie()] if entities is None else entities,
                           self_changes={"velocity": dict(x=0, y=0, z=0)}, **kwargs)


class ThreatAssessmentTests(unittest.TestCase):
    def test_server_filtered_adults_keep_scaled_bodies_supported(self):
        small = zombie()
        small["bounding_box_size"]["y"] = .975
        for visible, track in (([], None), ([small], "z1")):
            with self.subTest(track=track):
                entity = entity_fact(size=(.3, .975, .3), track=track)
                result = evaluate_threats(with_aggro(observation(visible), (entity,)))
                self.assertEqual(1, len(result.threats))
                self.assertEqual((), result.unsupported_entities)
        visual_only = evaluate_threats(observation([small]))
        self.assertEqual((), visual_only.threats)
        self.assertEqual(("z1",), visual_only.unsupported_entities)
        unsupported = evaluate_threats(with_aggro(observation([small]),
            (entity_fact(track="z1"),)), species=())
        self.assertEqual(1, len(unsupported.unsupported_entities))

    def test_server_identity_survives_leaving_and_reentering_view(self):
        identities = []
        for visible, track in (([zombie()], "z1"), ([], None),
                               ([zombie(ref="new-track")], "new-track")):
            entity = entity_fact("same-zombie", track=track)
            threat, = evaluate_threats(with_aggro(observation(visible), (entity,))).threats
            identities.append(threat.entity_id)
            self.assertEqual(track, threat.visual_track_id)
        self.assertEqual(1, len(set(identities)))
        self.assertTrue(identities[0].endswith(entity.key.entity_uuid))
        visual_only, = evaluate_threats(observation()).threats
        self.assertEqual("z1", visual_only.entity_id)
        self.assertEqual("z1", visual_only.visual_track_id)

    def test_server_predictions_advance_with_contract_age_and_preserve_sample(self):
        obs = with_aggro(observation([]), (entity_fact(),))
        results = []
        for elapsed_ns in (50_000_000, 150_000_000):
            now = obs.request_started_at_monotonic_ns + elapsed_ns
            result = assess(obs, now_ns=now, geometry=flat_geometry(), prediction_ticks=(0, 5))
            threat, = result.threats
            age = obs.client_sample.completed_at_monotonic_ns - 8900 + elapsed_ns
            self.assertEqual(age, threat.sample_age_upper_ns)
            self.assertEqual(320, threat.sample_server_tick)
            self.assertEqual((.5, 64., 3.5), threat.position)
            expected_z = 3.5 - .1 * age / 50_000_000
            self.assertAlmostEqual(expected_z, threat.prediction_origin.position[2])
            self.assertEqual(threat.prediction_origin, threat.predictions[0])
            self.assertAlmostEqual(expected_z-.5, threat.predictions[1].position[2])
            results.append(threat)
        self.assertNotEqual(results[0].prediction_origin, results[1].prediction_origin)
        self.assertEqual(results[0].position, results[1].position)
        self.assertGreater(results[0].contact_ticks, results[1].contact_ticks)
        self.assertEqual(3.5, obs.server_aggro.value.entities[0].position.z)
        self.assertFalse(assess(obs, now_ns=obs.request_started_at_monotonic_ns+500_000_000).aggro_available)

    def test_linked_visual_position_is_not_advanced_by_server_sample_age(self):
        obs = with_aggro(observation(), (entity_fact(track="z1", position=(.5, 64, 6.5)),))
        threat, = assess(obs, now_ns=obs.request_started_at_monotonic_ns+150_000_000,
                         geometry=flat_geometry(), prediction_ticks=(0,)).threats
        self.assertEqual((.5, 64, 3.5), threat.position)
        self.assertEqual(threat.position, threat.prediction_origin.position)
        self.assertIsNone(threat.sample_age_upper_ns)
        self.assertIsNone(threat.sample_server_tick)

    def test_age_advance_retains_known_wall_and_unknown_geometry_limits(self):
        obs = with_aggro(observation([]), (entity_fact(),))
        now = obs.request_started_at_monotonic_ns+450_000_000
        threat, = assess(obs, now_ns=now, geometry=flat_geometry(True)).threats
        self.assertEqual((.5, 64., 3.5), threat.position)
        self.assertGreaterEqual(threat.prediction_origin.position[2], 3.3)
        self.assertEqual("blocked", threat.prediction_origin.reachability)
        self.assertTrue(all(p.reachability == "blocked" for p in threat.predictions))
        unknown, = assess(obs, now_ns=now).threats
        self.assertEqual("unknown", unknown.prediction_origin.reachability)
        self.assertIsNone(unknown.contact_ticks)

    def test_contact_time_predictions_and_segment_middle_blocks_route(self):
        result = evaluate_threats(observation(), geometry=flat_geometry(),
                                 route=((-3, 64, 3.5), (3, 64, 3.5)))
        threat, = result.threats
        self.assertEqual(24, threat.contact_ticks)
        self.assertEqual((.5, 64., 3.), threat.predictions[1].position)
        self.assertTrue(threat.blocks_route)
        self.assertEqual("clear", threat.reachability)
        self.assertFalse(threat.has_aggro)

    def test_receding_or_stationary_entity_has_no_predicted_contact(self):
        for speed in (0, .1):
            result = evaluate_threats(observation([zombie(velocity=(0, 0, speed))]),
                                     geometry=flat_geometry())
            self.assertIsNone(result.threats[0].contact_ticks)

    def test_wall_blocks_contact_predictions_route_and_cost(self):
        result = evaluate_threats(observation(), geometry=flat_geometry(True),
                                 route=((.5, 64, .5), (.5, 64, 1.5)),
                                 prediction_ticks=(1, 5, 20))
        threat, = result.threats
        self.assertEqual("blocked", threat.reachability)
        self.assertIsNone(threat.contact_ticks)
        self.assertFalse(threat.blocks_route)
        self.assertGreaterEqual(threat.predictions[-1].position[2], 3.3)
        self.assertEqual(0., result.cost_snapshot.cost_at((.5, 64, .5)).value)
        self.assertEqual("blocked", result.cost_snapshot.cost_at((.5, 64, .5)).reachability)

    def test_lower_floor_is_not_dangerous_on_upper_floor(self):
        result = evaluate_threats(observation([zombie(relative=(0, -4, 0))]),
                                 geometry=flat_geometry(),
                                 route=((.5, 64, .5), (.5, 64, 4.5)))
        self.assertFalse(result.threats[0].blocks_route)
        self.assertEqual("blocked", result.threats[0].reachability)
        self.assertEqual(0., result.cost_snapshot.cost_at((.5, 64, .5)).value)

    def test_unknown_geometry_does_not_become_clear_or_zero_cost(self):
        result = evaluate_threats(observation())
        self.assertEqual("unknown", result.threats[0].reachability)
        self.assertIsNone(result.threats[0].contact_ticks)
        self.assertIsNone(result.cost_snapshot.cost_at((.5, 64, .5)).value)
        self.assertEqual("unknown", result.threats[0].predictions[0].reachability)

    def test_geometry_defaults_to_observed_blocks(self):
        geometry = flat_geometry()
        blocks = tuple(observed_block(c, "minecraft:air", kind="empty")
                       for c in geometry.empty_cells) + tuple(
                           observed_block(c) for c in geometry.blocked_cells)
        result = evaluate_threats(observation(blocks=blocks))
        self.assertEqual(24, result.threats[0].contact_ticks)

    def test_empty_unknown_and_valid_aggro_empty_are_distinct(self):
        unknown = evaluate_threats(observation([]))
        empty = evaluate_threats(with_aggro(observation([])))
        self.assertEqual((), empty.threats)
        self.assertFalse(unknown.aggro_available)
        self.assertTrue(empty.aggro_available)
        self.assertEqual(0., empty.cost_snapshot.cost_at((.5, 64, .5)).value)
        self.assertEqual("clear", empty.cost_snapshot.cost_at((.5, 64, .5)).reachability)

    def test_zero_cost_outside_horizon_does_not_claim_path_blocked(self):
        result = evaluate_threats(observation(), geometry=flat_geometry(), horizon_ticks=0)
        self.assertEqual("clear", result.threats[0].reachability)
        danger = result.cost_snapshot.cost_at((.5, 64, .5))
        self.assertEqual(0., danger.value)
        self.assertEqual("clear", danger.reachability)

    def test_unseen_aggro_is_included_without_modifying_visuals(self):
        obs = observation([])
        entity = entity_fact("server-z")
        result = evaluate_threats(with_aggro(obs, (entity,)), geometry=flat_geometry())
        self.assertEqual((), obs.perception.value.visible_entities)
        self.assertTrue(result.threats[0].entity_id.endswith(entity.key.entity_uuid))
        self.assertTrue(result.threats[0].has_aggro)
        self.assertEqual("server_aggro", result.threats[0].source)
        self.assertEqual(24, result.threats[0].contact_ticks)

    def test_explicit_identity_link_deduplicates_but_position_does_not(self):
        entities = (entity_fact("server-z", track="z1"),)
        result = evaluate_threats(with_aggro(observation(), entities),
                                 geometry=flat_geometry())
        self.assertEqual(1, len(result.threats))
        self.assertEqual("visible_and_server_aggro", result.threats[0].source)
        no_link = entity_fact("server-z")
        result = evaluate_threats(with_aggro(observation(), (no_link,)))
        self.assertEqual(2, len(result.threats))

    def test_multiple_zombies_baby_and_other_species(self):
        baby = zombie("baby", (0, 0, 1))
        baby["bounding_box_size"]["y"] = .975
        entities = [baby, zombie("z1", (0, 0, 3)), zombie("z2", (0, 0, 4)),
                    player_value("player", (0, 0, 5))]
        result = evaluate_threats(observation(entities), geometry=flat_geometry())
        self.assertEqual(("z1", "z2"), tuple(t.entity_id for t in result.threats))

    def test_relative_velocity_is_converted_for_world_predictions(self):
        obs = follow_snapshot(position=(.5, 64, .5), entities=[zombie()],
                              self_changes={"velocity": dict(x=0, y=0, z=.2)})
        result = evaluate_threats(obs, geometry=flat_geometry())
        self.assertEqual((.5, 64., 4.), result.threats[0].predictions[1].position)
        self.assertEqual(24, result.threats[0].contact_ticks)

    def test_grounded_negative_vertical_velocity_does_not_predict_falling(self):
        # The calculator retains gravity velocity while support keeps feet at y=64.
        entity = zombie(velocity=(0, .0784, -.1))
        obs = follow_snapshot(position=(.5, 64, .5), entities=[entity],
                              self_changes={"is_on_ground": True,
                                            "velocity": dict(x=0, y=-.0784, z=0)})
        result = evaluate_threats(obs, geometry=flat_geometry())
        self.assertEqual(24, result.threats[0].contact_ticks)

    def test_grounded_zombie_and_player_keep_height_with_raw_gravity_velocity(self):
        # Raw Java velocities retain gravity for both grounded bodies; their
        # relative vertical velocity is therefore zero, not +0.0784.
        obs = follow_snapshot(position=(.5, 64, .5),
                              entities=[zombie(velocity=(0, 0, -.1))],
                              self_changes={"is_on_ground": True,
                                            "velocity": dict(x=0, y=-.0784, z=0)})
        result = evaluate_threats(obs, geometry=flat_geometry())
        threat, = result.threats
        self.assertEqual((0, -.0784, -.1), threat.velocity)
        self.assertEqual((.5, 64., 3.), threat.predictions[1].position)
        self.assertEqual("clear", threat.predictions[1].reachability)
        self.assertEqual(24, threat.contact_ticks)

    def test_snapshot_is_frozen_and_independent_of_later_calls(self):
        obs = observation()
        result = evaluate_threats(obs, geometry=flat_geometry())
        before = result.cost_snapshot.cost_at((.5, 64, 3.5))
        evaluate_threats(observation([]), geometry=flat_geometry(True))
        self.assertEqual(before, result.cost_snapshot.cost_at((.5, 64, 3.5)))
        with self.assertRaises(FrozenInstanceError):
            result.threats = ()
        self.assertEqual(["z1"], [e.track_id for e in obs.perception.value.visible_entities])

    def test_aggro_snapshot_copies_mutable_caller_vectors(self):
        position, velocity, size = [.5, 64, 3.5], [0, 0, -.1], [.6, 1.95, .6]
        entity = entity_fact("server-z", position=position, velocity=velocity, size=size)
        result = evaluate_threats(with_aggro(observation([]), (entity,)),
                                 geometry=flat_geometry())
        before = result.cost_snapshot.cost_at((.5, 64, 3.5))
        position[2], velocity[2], size[0] = 100., 10., 100.
        self.assertEqual((.5, 64, 3.5), result.threats[0].position)
        self.assertEqual(before, result.cost_snapshot.cost_at((.5, 64, 3.5)))


if __name__ == "__main__":
    unittest.main()
