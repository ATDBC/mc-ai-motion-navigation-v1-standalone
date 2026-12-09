"""D146 reaction behavior; simulator truth is used only for scoring."""
from dataclasses import FrozenInstanceError, replace
import unittest

from mc2p.skills.threat_facts import (
    NOMINAL_GAME_TICK_NS, ThreatFact, ThreatFactsSnapshot, ThreatSourceSample,
)
from mc2p.skills.threat_reaction import (
    ReactionBody, ReactionEvidence, ThreatMotionBound, evaluate_reaction,
)


def sample(x=1., *, y=64., velocity=(0., 0., 0.), age=0, source="vision"):
    return ThreatSourceSample(source, (7, "sample-clock"), 0, age, "valid",
        ("test-coverage",), (x, y, 0.), velocity,
        (x-.3, y, -.3, x+.3, y+1.95, .3), "minecraft:zombie", True, "z1")


def facts(*samples):
    return ThreatFactsSnapshot(3, 0,
        tuple(ThreatFact(f"mob:{i}", None, (), (s,)) for i, s in enumerate(samples)),
        (("vision", "valid", ("complete",)),))


BODY = ReactionBody((0., 64., 0.), (0., 0., 0.), .3)
BOUNDS = (ThreatMotionBound("minecraft:zombie", .15, "test-only upper bound"),)


class ClearGeometry:
    def separation(self, sample, body, trajectory, horizon_ticks, *, now_ns):
        return ReactionEvidence(False, ("known open room",))

    def line_of_sight(self, start, end):
        return ReactionEvidence(True, ("known clear eye ray",))


class SealedWallGeometry(ClearGeometry):
    """Fixture certificate for two sealed rooms, divided by x=2..3 stone.

    This certifies full horizon separation, not just a blocked straight ray.
    """
    def separation(self, sample, body, trajectory, horizon_ticks, *, now_ns):
        separated = sample.bounding_box[0] >= 3 and body.position[0]+.3 <= 2
        separated &= all(p[0]+.3 <= 2 for _, p in trajectory)
        return ReactionEvidence(separated, ("sealed full-height stone partition",))

    def line_of_sight(self, start, end):
        return ReactionEvidence(False, ("opaque stone partition",))


def assess(snapshot, **kwargs):
    return evaluate_reaction(snapshot, BODY, motion_bounds=BOUNDS,
                             geometry=ClearGeometry(), **kwargs)


class ThreatReactionTests(unittest.TestCase):
    def test_stationary_one_block_is_imminent_without_body_contact(self):
        result = assess(facts(sample()))
        self.assertTrue(result.immediate_retreat)
        self.assertEqual(0, result.earliest_attack_tick)
        self.assertEqual("mob:0", result.most_urgent_identity)
        self.assertIs(result.threats[0].in_attack_box.value, True)
        self.assertIs(result.threats[0].line_of_sight.value, True)

    def test_far_threat_filtered_without_modifying_facts(self):
        snapshot = facts(sample(100.))
        result = assess(snapshot)
        self.assertEqual((), result.threats)
        self.assertEqual(1, result.summary.total_count)
        self.assertEqual(0, result.summary.selected_count)
        self.assertEqual(1, len(snapshot.entries))

    def test_missing_trusted_speed_cannot_exclude_far_threat(self):
        result = evaluate_reaction(facts(sample(100.)), BODY)
        self.assertEqual(1, result.summary.selected_count)
        self.assertIn("unknown_mob_speed_upper", result.screening[0].selected.uncertainties)
        self.assertEqual("uncertain", result.route_risk)

    def test_stationary_robot_uses_candidate_sprint_speed(self):
        result = assess(facts(sample(14.)))
        self.assertEqual(1, result.summary.selected_count)
        slow = evaluate_reaction(facts(sample(14.)), replace(BODY, candidate_speed_upper=0.),
                                motion_bounds=BOUNDS)
        self.assertEqual(0, slow.summary.selected_count)

    def test_known_sealed_wall_can_exclude_but_current_attack_box_overrides(self):
        result = evaluate_reaction(facts(sample(4.)), BODY,
            motion_bounds=BOUNDS, geometry=SealedWallGeometry())
        self.assertEqual(0, result.summary.selected_count)
        class AlwaysSeparated(SealedWallGeometry):
            def separation(self, *args, **kwargs):
                return ReactionEvidence(True, ("separation certificate",))
        near = evaluate_reaction(facts(sample()), BODY,
            motion_bounds=BOUNDS, geometry=AlwaysSeparated())
        self.assertEqual(1, near.summary.selected_count)
        self.assertFalse(near.immediate_retreat)  # Known blocked attack sight.

    def test_y_difference_alone_cannot_exclude(self):
        result = assess(facts(sample(2., y=80.)))
        self.assertEqual(1, result.summary.selected_count)
        self.assertIn("unsupported_vertical_motion", result.threats[0].earliest_attack.uncertainties)

    def test_timed_route_interpolates_and_reports_first_attack_overlap(self):
        snapshot = facts(sample(6.))
        route = ((0, BODY.position), (20, (6., 64., 0.)))
        result = evaluate_reaction(snapshot, BODY,
            motion_bounds=(ThreatMotionBound("minecraft:zombie", 0., "stationary fixture"),),
            trajectory=route, geometry=ClearGeometry())
        self.assertEqual(16, result.threats[0].route_overlap.value)
        self.assertEqual("exposed", result.route_risk)
        self.assertEqual(16, result.earliest_attack_tick)
        self.assertFalse(result.immediate_retreat)

    def test_attack_at_tick_four_is_imminent_between_checkpoints(self):
        result = assess(facts(sample(2.)))
        self.assertEqual(4, result.earliest_attack_tick)
        self.assertTrue(result.immediate_retreat)
        self.assertEqual((5, 10, 20), tuple(t for t, _ in result.threats[0].future_opportunities))

    def test_age_extrapolation_keeps_sample_basis_and_adds_screen_margin(self):
        old = sample(3., velocity=(-.1, 0., 0.), age=20*NOMINAL_GAME_TICK_NS)
        result = assess(facts(old))
        detail = result.threats[0]
        self.assertEqual((1., 64., 0.), detail.predicted_position)
        self.assertEqual(old.sampling_basis, detail.sampling_basis)
        self.assertEqual(20., detail.age_ticks)
        self.assertEqual((3., 64., 0.), old.position)
        self.assertTrue(result.immediate_retreat)
        fresh = assess(facts(sample(21.)))
        aged = assess(facts(sample(21., age=20*NOMINAL_GAME_TICK_NS)))
        self.assertEqual(0, fresh.summary.selected_count)
        self.assertEqual(1, aged.summary.selected_count)

    def test_separation_trend_uses_relative_motion(self):
        result = assess(facts(sample(4., velocity=(-.1, 0., 0.))))
        self.assertEqual("closing", result.threats[0].separation_trend.value)
        self.assertAlmostEqual(-.1, result.threats[0].separation_rate)

    def test_unknown_los_is_possible_attack_with_explicit_uncertainty(self):
        result = evaluate_reaction(facts(sample()), BODY, motion_bounds=BOUNDS)
        self.assertTrue(result.immediate_retreat)
        self.assertIsNone(result.threats[0].line_of_sight.value)
        self.assertIn("unknown_line_of_sight", result.threats[0].earliest_attack.uncertainties)

    def test_attack_box_strict_edges_diagonal_and_real_scaled_dimensions(self):
        from mc2p.skills.threat_assessment import load_species
        expansion = load_species()[0].melee_box_expansion_blocks
        boundary = assess(facts(sample(.6+expansion)))
        self.assertIs(boundary.threats[0].in_attack_box.value, False)
        diagonal = sample(1.3)
        diagonal = replace(diagonal, position=(1.3, 64., 1.3),
                           bounding_box=(1., 64., 1., 1.6, 65.95, 1.6))
        self.assertIs(assess(facts(diagonal)).threats[0].in_attack_box.value, True)
        large = replace(sample(2.), bounding_box=(.5, 64., -1.5, 3.5, 68., 1.5))
        self.assertIs(assess(facts(large)).threats[0].in_attack_box.value, True)

    def test_sources_are_independent_and_counts_use_stable_identity(self):
        snapshot = facts(sample(100.))
        entry = replace(snapshot.entries[0], sources=(sample(100.), sample(1., source="server_aggro")))
        result = assess(replace(snapshot, entries=(entry,)))
        self.assertEqual(1, result.summary.selected_count)
        self.assertEqual("server_aggro", result.threats[0].source)
        self.assertTrue(result.immediate_retreat)

    def test_unavailable_coverage_is_not_a_safe_empty_set(self):
        result = assess(replace(facts(), source_status=(("vision", "unavailable", ()),)))
        self.assertTrue(result.summary.observation_unavailable)
        self.assertTrue(result.summary.coverage_uncertain)
        self.assertEqual("uncertain", result.route_risk)

    def test_empty_route_differs_from_evaluated_clear_route(self):
        self.assertEqual("not_provided", assess(facts()).route_risk)
        self.assertEqual("clear", assess(facts(), trajectory=((0, BODY.position), (20, BODY.position))).route_risk)

    def test_result_and_nested_evidence_are_immutable(self):
        result = assess(facts(sample()))
        with self.assertRaises(FrozenInstanceError):
            result.immediate_retreat = False
        with self.assertRaises(FrozenInstanceError):
            result.threats[0].in_attack_box.value = False
        self.assertIsInstance(result.threats, tuple)

    def test_nonmonotonic_trajectory_and_future_snapshot_are_rejected(self):
        with self.assertRaises(ValueError):
            assess(facts(), trajectory=((3, BODY.position), (2, BODY.position)))
        with self.assertRaises(ValueError):
            assess(replace(facts(), decision_ns=10), now_ns=0)

    def test_blocked_ray_is_not_a_certificate_that_a_mob_cannot_go_around(self):
        class FiniteWall(ClearGeometry):
            def line_of_sight(self, *args):
                return ReactionEvidence(False, ("blocked current ray",))
        result = evaluate_reaction(facts(sample(4.)), BODY,
                                  motion_bounds=BOUNDS, geometry=FiniteWall())
        self.assertEqual(1, result.summary.selected_count)
        self.assertIsNotNone(result.earliest_attack_tick)

    def test_preview_prefix_is_not_extrapolated_as_a_known_future_route(self):
        result = assess(facts(sample(4.)), trajectory=((0, BODY.position), (3, BODY.position)))
        for _, opportunity in result.threats[0].future_opportunities:
            self.assertIsNone(opportunity.value)
            self.assertIn("outside_route_preview", opportunity.uncertainties)

    def test_unknown_player_bound_and_unsupported_species_are_retained(self):
        snapshot = facts(sample(100.))
        result = evaluate_reaction(snapshot, replace(BODY, candidate_speed_upper=None), motion_bounds=BOUNDS)
        self.assertEqual(1, result.summary.selected_count)
        unsupported = replace(sample(100.), entity_type="minecraft:skeleton")
        result = assess(facts(unsupported))
        self.assertEqual("uncertain", result.route_risk)
        self.assertIsNone(result.threats[0].in_attack_box.value)

    def test_ground_support_cancels_raw_downward_velocity_in_default_forecast(self):
        body = replace(BODY, velocity=(0., -.0784, 0.), on_ground=True)
        result = evaluate_reaction(facts(sample(4.)), body, motion_bounds=BOUNDS)
        self.assertNotIn("unsupported_vertical_motion", result.threats[0].earliest_attack.uncertainties)
        self.assertIsNotNone(result.earliest_attack_tick)

    def test_formal_facts_from_zombie_simulation_warn_before_every_attack(self):
        rows = run_zombie_comparison()
        self.assertGreater(sum(len(r["attack_ticks"]) for r in rows), 0)
        self.assertTrue(all(r["missed_attacks"] == 0 for r in rows))
        self.assertTrue(all(lead >= 1 for r in rows for lead in r["warning_lead_ticks"]))


def run_zombie_comparison():
    """Formal observations -> facts -> reaction. Oracle events only score it.

    The .15 bound is a test fixture bound on these two kinematic parameter
    sets, not a claim about Fabric. No cooldown/AI truth is passed to reaction.
    """
    from mc2p.contracts.action_v1 import MovementV1
    from mc2p.skills.threat_facts import ThreatFacts
    from tests.sim.backend import Scene
    from tests.sim.hostile_mobs import HostileMobBackend, NOMINAL, ROBUST, ZombieSpawn
    from tests.sim.server_aggro import ServerAggroMessageQueue

    cases = (("nominal-near", 1.5, NOMINAL, False, MovementV1()),
             ("nominal-chase", 5., NOMINAL, False, MovementV1()),
             ("nominal-far", 9., NOMINAL, False, MovementV1()),
             ("robust-chase", 5., ROBUST, False, MovementV1()),
             ("walk-toward", 5., NOMINAL, False, MovementV1(forward=1)),
             ("sprint-away", 5., NOMINAL, False, MovementV1(forward=-1, sprint=True)),
             ("wall-unknown-path", 5., NOMINAL, True, MovementV1()))
    rows = []
    for name, distance, parameters, wall, movement in cases:
        queue = ServerAggroMessageQueue()
        solids = {(x, 63, z): "minecraft:stone" for x in range(-5, 6) for z in range(-45, 46)}
        if wall:
            solids.update({(x, y, 3): "minecraft:stone" for x in range(-5, 6) for y in range(64, 68)})
        scene = Scene(solids, ((-5, 5), (60, 75), (-45, 45)))
        game = HostileMobBackend([100_000_000], scene, (.5, 64., .5),
            mobs=(ZombieSpawn("zombie-1", (.5, 64., distance)),),
            parameters=parameters, server_aggro_queue=queue)
        table, predictions, decisions = ThreatFacts(), [], []
        for _ in range(100):
            queue.send_probe(game.sequence, 8990+game.sequence*100)
            game.sample_server_aggro()
            observation = game.observation()
            now = observation.received_at_monotonic_ns
            table.update(observation, now_ns=now)
            own = observation.self_state.value
            position = (own.position.x, own.position.y, own.position.z)
            velocity = (own.velocity.x, own.velocity.y, own.velocity.z)
            body = ReactionBody(position, velocity, .3, on_ground=own.is_on_ground)
            # An inexpensive preview using current movement; it is not oracle motion.
            preview_velocity = (velocity[0], 0., velocity[2]) if own.is_on_ground and velocity[1] < 0 else velocity
            preview = ((0, position), (20, tuple(position[i]+preview_velocity[i]*20 for i in range(3))))
            result = evaluate_reaction(table.snapshot(now), body, trajectory=preview, motion_bounds=BOUNDS)
            predictions.append((game.movement_tick, result.earliest_attack_tick))
            decisions.append(dict(tick=game.movement_tick, estimated_tick=result.earliest_attack_tick,
                on_ground=own.is_on_ground, velocity=velocity, route_risk=result.route_risk,
                immediate_retreat=result.immediate_retreat,
                uncertainties=sorted({u for threat in result.threats for u in threat.earliest_attack.uncertainties})))
            game.advance(movement)
            game.sequence += 1
            game.clock[0] += NOMINAL_GAME_TICK_NS
        # TEST_ORACLE starts here, after all actor inputs have been computed.
        hits = [e["movement_tick"] for e in game.events if e["kind"] == "zombie_hit"]
        leads, misses = [], 0
        for hit in hits:
            warnings = [hit-t for t, opportunity in predictions
                        if 0 < hit-t <= 20 and opportunity is not None and opportunity <= hit-t]
            if warnings:
                leads.append(max(warnings))
            else:
                misses += 1
        # Decision-level false positives: warn <=20 but no actual attack in the
        # next 20 ticks. Exclude the final unobserved 20-tick outcome window.
        counts = dict(true_positive=0, false_positive=0, true_negative=0, false_negative=0)
        for decision, (tick, opportunity) in zip(decisions[:-20], predictions[:-20]):
            warned = opportunity is not None and opportunity <= 20
            attacked = any(0 < hit-tick <= 20 for hit in hits)
            key = ("true_positive" if attacked else "false_positive") if warned else (
                "false_negative" if attacked else "true_negative")
            counts[key] += 1
            decision["classification_20tick"] = key
        rows.append(dict(case=name, attack_ticks=hits, missed_attacks=misses,
                         warning_lead_ticks=leads, **counts, decisions=decisions))
    return rows


if __name__ == "__main__":
    unittest.main()
