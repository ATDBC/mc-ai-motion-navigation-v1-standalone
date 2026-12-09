"""Ordinary material leases admit a second first-effect tick only with proof."""

from dataclasses import replace
from itertools import product
import math
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts.action_receipt import ClientInputApplicationV1
from mc2p.contracts.action_v1 import (
    ActionSnapshotV1, LookV1, MovementTickWindowV1, MovementV1, SafeDefaultV1, SelectHotbarV1,
)
from mc2p.motion_nav.action_route import ActionRoute, WalkSegment
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor
from mc2p.motion_nav.actions.contracts import ControllerTickContext
from mc2p.motion_nav.actions.walk import FixedRouteController
from mc2p.motion_nav.block_motion_traits import default_block_motion_catalog
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteDecision, FixedRouteState, RoutePoint
from mc2p.motion_nav.motion_residual import MotionResidualStatus, calculate_motion_residual
from mc2p.motion_nav.motion_risk import landing_damage_points
from mc2p.motion_nav.movement_transition import (
    CancellationMode, MovementMode, MovementStateClass, MovementTransition, ResourceChange,
)
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.online_motion import (
    InputApplicationLedger, InputApplicationStatus, MotionTickPhase, StateAnchor,
    project_movement_command,
)
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.route_admission import ActiveRoute, ExecutableCorridor
from mc2p.motion_nav.route_body_controller import RouteControl
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, CellFact, CellKnowledge, WorldView
from tests.motion_nav.test_continuous_height_execution import frame_from_state
from tests.sim.backend import SLAB_ID, CalculatorBackend, Scene


NEUTRAL = MovementV1()
SPRINT = MovementV1(forward=1, sprint=True)
TICK = 20
HIDDEN_SEAM = ((0, 63, 1), (0, 63, 2))


def _anchor(state):
    return StateAnchor(
        state.session, state.movement_tick_id, state.movement_tick_id,
        MotionTickPhase.AFTER_MOVEMENT, None, None, state.ruleset_id,
        state.state_schema, "mc2p.input-projection.v1", state,
    )


def _submit(ledger, session, request, movement, first, *, latest=None, ticks=1, **kwargs):
    latest = first if latest is None else latest
    action = ActionSnapshotV1(
        "episode", request, 1, 500_000_000, movement=movement, valid_for_ticks=ticks,
        first_effect_window=MovementTickWindowV1(first, latest), **kwargs,
    )
    return ledger.submit(session, action, requested_first_tick=first,
                         latest_allowed_first_tick=latest)


def _sample(ledger, tick, request=None, movement=NEUTRAL, *, state="leased"):
    return ledger.observe_sample(ClientInputApplicationV1(
        "mc2p.input-application.v1", tick, None if request is None else "episode", request,
        50_000_000 * tick, state, movement.forward, movement.strafe,
        movement.jump, movement.sneak, movement.sprint,
    ))


def _hide_floor(world, hidden, bounds=(-4, 4, 58, 69, -4, 12)):
    facts = {position: fact for position, fact in world.known_cells(bounds)
             if position not in hidden}
    view = WorldView.detached(world.session, world.geometry_revision, world.evidence_revision, facts)
    return PhysicsWorldView(view, JAVA_1_21_RULESET)


class MaterialWindowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = NavigationSessionProfiles.load(Path("config/motion-navigation"))

    def _context(self, terrain="snow", *, yaw=0., velocity=(0., -.0784000015258789, 0.),
                 mode=MovementMode.SPRINT, pit_start_x=.72, snow_start_z=.5):
        solids = {(x, 63, z): "minecraft:stone" for x in range(-2, 3) for z in range(-2, 10)}
        hidden = {(x, 63, z) for x in range(-2, 3) for z in range(-1, 5)}
        start = (.5, 64., snow_start_z)
        points = [start, (.5, 64., 7.5)]
        if terrain in {"snow", "pit"}:
            solids.update({(x, 64, z): "minecraft:snow[layers=1]" for x, _, z in hidden})
        elif terrain == "snow-step":
            solids.update({(x, 64, z): f"minecraft:snow[layers={1 if z <= 1 else 2}]"
                           for x, _, z in hidden})
            points = [start, (.5, 64., 1.5), (.5, 64.125, 2.5), (.5, 64.125, 4.5)]
        elif terrain in {"five-layer-seam", "slab-seam", "slab-pit"}:
            deck = ("minecraft:snow[layers=5]" if terrain == "five-layer-seam"
                    else f"{SLAB_ID}[type=bottom]")
            solids.update({(x, 64, z): deck for x, _, z in solids})
            hidden = set(HIDDEN_SEAM)
            start = (.5, 64.5, 1.75)
            points = [(.5, 64.5, .5), (.5, 64.5, 7.5)]
        else:
            solids.update({(x, 64, z): f"{SLAB_ID}[type=bottom]"
                           for x, _, z in hidden if z >= 1})
            hidden = {position for position in hidden if position[2] >= 1}
            start = (.5, 64.5, 1.5)
            points = [start, (.5, 64.5, 4.5), (.5, 64., 5.5), (.5, 64., 7.5)]
        if terrain in {"pit", "slab-pit"}:
            solids = {position: block for position, block in solids.items() if position[0] <= 0}
            solids.update({(x, 58, z): "minecraft:stone"
                           for x in (1, 2) for z in range(-2, 10)})
            hidden = {position for position in hidden if position[0] <= 0}
            if terrain == "slab-pit":
                hidden = {(0, 63, 2), (0, 63, 3)}
            start = (pit_start_x, start[1], 2.5)
        backend = CalculatorBackend([0], Scene(solids, ((-4, 4), (58, 69), (-4, 12))),
                                    start, math.degrees(yaw))
        self.addCleanup(backend.close)
        state = replace(backend.state, movement_tick_id=TICK, velocity_blocks_per_tick=velocity,
                        sprinting=mode is MovementMode.SPRINT and velocity[2] > 0.)
        world = _hide_floor(backend.world._world, hidden)
        frame = frame_from_state(state, world, TICK)
        route = FixedRoute(terrain, tuple(RoutePoint(*point) for point in points))
        profile = self.profiles.ground_modes.require(mode)
        controller = FixedRouteController(profile.motion, mode_profile=profile)
        controller.start(route, frame)
        body_class = MovementStateClass(mode, "standing", 0., profile.motion.maximum_speed_blocks_per_second)
        transition = MovementTransition(
            f"b3-{mode.value}", profile.motion.environment_id, mode, body_class, (body_class,),
            1., (), ResourceChange(), CancellationMode.GROUND_STOP, CancellationMode.GROUND_STOP,
            trajectory_profile_id=profile.motion.profile_id,
        )
        nodes = tuple((math.floor(x), math.floor(y), math.floor(z)) for x, y, z in points)
        action = WalkSegment(route, nodes, (), transition)
        ledger = InputApplicationLedger(action_timing_v3=True)
        context = ControllerTickContext(
            action, 0, frame, True, _anchor(state), ledger, False, None,
            None, None, None, None, None, self.profiles.ground,
        )
        return controller, context, world, backend.world

    def _step(self, state, movement, world, *, yaw=None, sample_positions=None):
        if yaw is not None:
            state = replace(state, yaw_radians=yaw)
        projected = project_movement_command(state, movement)
        result = step(state, projected.tick_input, world, JAVA_1_21_RULESET,
                      sample_positions=sample_positions)
        self.assertIsNotNone(result.next_state, result)
        return result.next_state

    def _assert_window(self, result, latest):
        self.assertIsNotNone(result.material_proof, result)
        self.assertEqual((result.expected_movement_tick, result.latest_movement_tick),
                         (TICK + 1, latest))
        self.assertEqual(result.material_proof.latest_first_tick, latest)
        self.assertIsNone(result.safe_default)
        return result.material_proof

    def test_neutral_prior_widens_snow_and_micro_height_windows(self):
        for terrain, mode in (("snow", MovementMode.SPRINT), ("snow-step", MovementMode.SPRINT),
                              ("slab", MovementMode.WALK)):
            with self.subTest(terrain=terrain, mode=mode):
                controller, context, world, actual = self._context(
                    terrain, mode=mode, snow_start_z=1.5 if terrain == "snow-step" else .5)
                result = controller.decide_tick(context)
                proof = self._assert_window(result, TICK + 2)
                self.assertEqual(result.movement.sprint, mode is MovementMode.SPRINT)
                self.assertEqual(tuple(branch.prior_movement for branch in proof.delayed_branches),
                                 (NEUTRAL,))
                self.assertTrue(proof.matches(world))
                if terrain == "snow-step":
                    self.assertEqual(result.input_lease_ticks, 2)
                    prefix = self._step(context.state_anchor.physics_state, NEUTRAL, actual)
                    first = self._step(prefix, result.movement, actual)
                    second = self._step(first, result.movement, actual)
                    self.assertEqual((first.position[1], second.position[1]), (64., 64.125))
                    self.assertTrue(proof.delayed_branches[0].contains(second))

    def test_covered_partial_sprint_proves_both_prior_inputs_and_turns_at_activation(self):
        controller, context, _, actual_world = self._context(yaw=-.09, velocity=(0., -.0784, .15))
        initial, ledger = context.state_anchor.physics_state, context.input_ledger
        _submit(ledger, initial.session, 7, SPRINT, TICK, ticks=2)
        record = _sample(ledger, TICK, 7, SPRINT)
        self.assertIs(record.status, InputApplicationStatus.PARTIALLY_APPLIED)
        result = controller.decide_tick(context)
        proof = self._assert_window(result, TICK + 2)
        self.assertEqual(result.movement, SPRINT)
        self.assertIsNotNone(result.look)
        turned_yaw = initial.yaw_radians + math.radians(result.look.yaw_delta_degrees)
        self.assertNotAlmostEqual(turned_yaw, initial.yaw_radians)
        self.assertEqual({branch.prior_movement for branch in proof.delayed_branches},
                         {NEUTRAL, SPRINT})
        for prior in (NEUTRAL, SPRINT):
            with self.subTest(prior=prior):
                branch = proof.delayed_branch_for(prior, initial.yaw_radians)
                self.assertIsNotNone(branch)
                first = self._step(initial, prior, actual_world)
                self.assertTrue(branch.contains_prior(first))
                self.assertAlmostEqual(branch.prior_yaw_radians, initial.yaw_radians)
                self.assertTrue(all(prediction.yaw_radians == initial.yaw_radians
                                    for prediction in branch.prior_states))
                second = self._step(first, result.movement, actual_world, yaw=turned_yaw)
                self.assertTrue(branch.contains(second))
                self.assertAlmostEqual(branch.reference_state(TICK + 2).yaw_radians, turned_yaw)

    def test_in_flight_ground_input_has_a_branch_only_if_its_window_covers_prior_tick(self):
        controller, context, _, _ = self._context(yaw=-.09, velocity=(0., -.0784, .15))
        ledger, session = context.input_ledger, context.frame.session
        walk = MovementV1(forward=1)
        _submit(ledger, session, 7, walk, TICK, latest=TICK + 1)
        _submit(ledger, session, 8, MovementV1(jump=True), TICK + 2)
        proof = self._assert_window(controller.decide_tick(context), TICK + 2)
        self.assertEqual({branch.prior_movement for branch in proof.delayed_branches},
                         {NEUTRAL, walk})

    def _seam_state(self, state, movement, world, *, sample_positions=None):
        after = self._step(state, movement, world, sample_positions=sample_positions)
        self.assertEqual(landing_damage_points(state, after), 0.)
        self.assertTrue(after.on_ground)
        self.assertEqual(after.position[1], 64.5)
        return after

    def _assert_seam_release(self, state, world, *, branch=None):
        released_after = state.movement_tick_id
        for _ in range(60):
            state = self._seam_state(state, NEUTRAL, world)
            if branch is not None:
                self.assertTrue(branch.contains(state, last_active_tick=released_after), state)
            if state.velocity_blocks_per_tick[::2] == (0., 0.):
                return
        self.fail(f"Release did not settle at {state.position}")

    def test_hidden_material_seam_widens_two_tick_sprint_with_partial_prior_lease(self):
        materials = (
            BlockGeometry.full_cube("minecraft:stone"),
            BlockGeometry("minecraft:soul_sand", "boxes", (Aabb(0., 0., 0., 1., .875, 1.),)),
            BlockGeometry.full_cube("minecraft:slime_block"),
            BlockGeometry.full_cube("minecraft:ice"),
            BlockGeometry.full_cube("minecraft:blue_ice"),
        )
        catalog = default_block_motion_catalog()
        self.assertEqual(tuple(catalog.material_parameters(block)[:2] for block in materials),
                         ((.6, 1.), (.6, .4), (.8, 1.), (.98, 1.), (.989, 1.)))
        for terrain in ("five-layer-seam", "slab-seam"):
            with self.subTest(terrain=terrain):
                controller, context, hidden, actual = self._context(terrain, velocity=(0., -.0784, .153))
                ledger, session = context.input_ledger, context.frame.session
                _submit(ledger, session, 7, SPRINT, TICK, ticks=2)
                self.assertIs(_sample(ledger, TICK, 7, SPRINT).status,
                              InputApplicationStatus.PARTIALLY_APPLIED)
                result = controller.decide_tick(context)
                self.assertEqual(result.movement, SPRINT)
                self.assertEqual(result.input_lease_ticks, 2)
                self.assertIsNone(result.look)
                proof = self._assert_window(result, TICK + 2)
                self.assertEqual(set(proof.material_cells), set(HIDDEN_SEAM))
                self.assertTrue(proof.matches(hidden))
                self.assertEqual({branch.prior_movement for branch in proof.delayed_branches},
                                 {NEUTRAL, SPRINT})

                exact_facts = dict(actual._world.known_cells((-4, 4, 58, 69, -4, 12)))
                initial = context.state_anchor.physics_state
                exact_states = {prior: (set(), set(), set()) for prior in (NEUTRAL, SPRINT)}
                for first, second in product(materials, repeat=2):
                    facts = dict(exact_facts)
                    for cell, geometry in zip(HIDDEN_SEAM, (first, second)):
                        facts[cell] = replace(facts[cell], block=geometry)
                    actual_variant = PhysicsWorldView(WorldView.detached(session, 2, 2, facts),
                                                     JAVA_1_21_RULESET)
                    for prior in (NEUTRAL, SPRINT):
                        with self.subTest(c0=first.material_key, c1=second.material_key, prior=prior):
                            branch = proof.delayed_branch_for(prior, initial.yaw_radians)
                            samples = {}
                            seen = set()
                            state = self._seam_state(initial, prior, actual_variant,
                                                     sample_positions=samples)
                            exact_states[prior][0].add(state)
                            self.assertTrue(branch.contains_prior(state), state)
                            self.assertIn(state, branch.prior_states)
                            seen.update((samples["pre_velocity_affecting_pos"],
                                         samples["post_velocity_affecting_pos"]))
                            self._assert_seam_release(state, actual_variant)
                            for tick in (TICK + 2, TICK + 3):
                                state = self._seam_state(state, result.movement, actual_variant,
                                                         sample_positions=samples)
                                exact_states[prior][tick - TICK - 1].add(state)
                                self.assertEqual(state.movement_tick_id, tick)
                                self.assertTrue(branch.contains(state), state)
                                self.assertIn(state, branch.states[tick - (TICK + 2)])
                                seen.update((samples["pre_velocity_affecting_pos"],
                                             samples["post_velocity_affecting_pos"]))
                                self._assert_seam_release(state, actual_variant, branch=branch)
                            self.assertTrue(set(HIDDEN_SEAM).issubset(seen), seen)
                for prior, rows in exact_states.items():
                    branch = proof.delayed_branch_for(prior, initial.yaw_radians)
                    self.assertEqual(tuple(map(set, (branch.prior_states, *branch.states))), rows)

    def test_widened_proof_checks_snow_and_known_cells_used_only_by_delayed_branch(self):
        options = dict(snow_start_z=.6, yaw=-.09, velocity=(0., -.0784, .15))
        controller, context, _, _ = self._context(**options)
        exact = controller.decide_tick(replace(context, input_ledger=None)).material_proof
        controller, context, world, _ = self._context(**options)
        ledger = context.input_ledger
        _submit(ledger, context.frame.session, 7, SPRINT, TICK, ticks=2)
        _sample(ledger, TICK, 7, SPRINT)
        widened = self._assert_window(controller.decide_tick(context), TICK + 2)
        self.assertTrue(set(exact.dependencies) <= set(widened.dependencies))
        self.assertTrue(set(exact.facts) <= set(widened.facts))
        self.assertTrue(set(exact.thin_snow_foundations) <= set(widened.thin_snow_foundations))

        for cell in ((0, 64, 3), (0, 65, 3)):
            with self.subTest(cell=cell):
                self.assertIn(cell, widened.dependencies)
                self.assertNotIn(cell, exact.dependencies)
                facts = dict(world._world.known_cells((-4, 4, 58, 69, -4, 12)))
                fact = facts[cell]
                if fact.knowledge is CellKnowledge.AIR:
                    facts[cell] = facts[(0, 64, 3)]
                else:
                    facts[cell] = CellFact(CellKnowledge.AIR, fact.stamp, None)
                changed = WorldView.detached(world.session, 2, 2, facts)
                self.assertTrue(exact.matches(changed))
                self.assertFalse(widened.matches(changed))

    def test_uncertain_prior_input_keeps_the_original_window_and_lease(self):
        scenarios = (
            ("ambiguous", {}, MovementV1(forward=1)),
            ("safe_default", {"safe_default": SafeDefaultV1(TICK + 1, SPRINT, 1, 50_000_000)},
             SPRINT),
            ("in_flight_look", {"look": LookV1(3.)}, SPRINT),
            ("in_flight_pitch", {"look": LookV1(0., 3.)}, SPRINT),
            ("in_flight_operation", {"operation": SelectHotbarV1(1)}, SPRINT),
            ("in_flight_jump", {}, MovementV1(forward=1, jump=True)),
            ("in_flight_sneak", {}, MovementV1(forward=1, sneak=True)),
            ("partial_jump", {}, MovementV1(forward=1, jump=True)),
            ("partial_sneak", {}, MovementV1(forward=1, sneak=True)),
        )
        for reason, kwargs, prior in scenarios:
            with self.subTest(reason=reason):
                controller, context, _, _ = self._context()
                ledger = context.input_ledger
                is_partial = reason.startswith("partial_")
                first = TICK if is_partial or reason == "safe_default" else TICK + 1
                _submit(ledger, context.frame.session, 7, prior, first,
                        ticks=2 if is_partial else 1, **kwargs)
                if is_partial or reason == "safe_default":
                    _sample(ledger, TICK, 7, prior)
                if reason == "ambiguous":
                    ledger.mark_ambiguous(7, at_tick=TICK)
                result = controller.decide_tick(context)
                proof = self._assert_window(result, TICK + 1)
                self.assertEqual(result.movement, SPRINT)
                self.assertEqual(result.input_lease_ticks, 2)
                self.assertFalse(proof.delayed_branches)

    def test_absent_or_mismatched_anchor_and_missing_ledger_keep_original_proof(self):
        controller, context, _, _ = self._context()
        single = controller.decide_tick(replace(context, input_ledger=None))
        proof = self._assert_window(single, TICK + 1)
        state = context.state_anchor.physics_state
        already_proved = FixedRouteDecision(
            FixedRouteState.RUNNING, single.movement, 0., 0., (), 0, single.input_lease_ticks,
            single.reason, material_proof=proof,
        )
        for anchor in (None, _anchor(replace(state, movement_tick_id=TICK - 1))):
            with self.subTest(anchor_tick=None if anchor is None else anchor.movement_tick_id):
                # Without a matching anchor, the controller might not produce a proof
                # at all. Exercise publishing when a selected proof is already present.
                with patch.object(controller, "decide", return_value=already_proved):
                    result = controller.decide_tick(replace(context, state_anchor=anchor))
                self.assertIs(self._assert_window(result, TICK + 1), proof)

    def test_pit_side_release_keeps_the_safe_on_time_window_and_movement(self):
        self._assert_pit_side_release("pit", ground_height=64., lateral_speed=.015)

    def test_half_slab_pit_side_release_keeps_the_safe_on_time_window(self):
        self._assert_pit_side_release("slab-pit", ground_height=64.5, lateral_speed=.01)

    def _assert_pit_side_release(self, terrain, *, ground_height, lateral_speed):
        options = dict(pit_start_x=.56, yaw=-1.55, velocity=(lateral_speed, -.0784, .153))
        baseline, baseline_context, _, _ = self._context(terrain, **options)
        baseline.config = replace(baseline.config, maximum_cross_track_blocks=.3)
        wider = baseline.decide_tick(baseline_context)
        self._assert_window(wider, TICK + 2)

        controller, context, _, actual = self._context(terrain, **options)
        controller.config = baseline.config
        initial, ledger = context.state_anchor.physics_state, context.input_ledger
        _submit(ledger, initial.session, 7, SPRINT, TICK, ticks=2)
        self.assertIs(_sample(ledger, TICK, 7, SPRINT).status,
                      InputApplicationStatus.PARTIALLY_APPLIED)
        narrowed = controller.decide_tick(context)
        proof = self._assert_window(narrowed, TICK + 1)
        self.assertFalse(proof.delayed_branches)
        self.assertEqual((narrowed.movement, narrowed.input_lease_ticks, narrowed.look),
                         (wider.movement, wider.input_lease_ticks, wider.look))
        self.assertEqual(narrowed.input_lease_ticks, 1)

        yaw = initial.yaw_radians + math.radians(narrowed.look.yaw_delta_degrees)
        edge = .5 + controller.config.maximum_cross_track_blocks
        early = self._step(initial, narrowed.movement, actual, yaw=yaw)
        self.assertTrue(proof.contains(early))
        self.assertLess(early.position[0], edge)
        self.assertEqual(landing_damage_points(initial, early), 0.)
        for _ in range(20):
            after = self._step(early, NEUTRAL, actual)
            self.assertEqual(landing_damage_points(early, after), 0.)
            self.assertTrue(after.on_ground)
            self.assertEqual(after.position[1], ground_height)
            self.assertLess(after.position[0], edge)
            early = after
        self.assertEqual(early.velocity_blocks_per_tick[::2], (0., 0.))

        prior = self._step(initial, SPRINT, actual)
        late = self._step(prior, narrowed.movement, actual, yaw=yaw)
        self.assertLess(prior.position[0], edge)
        self.assertLess(late.position[0], edge)
        self.assertGreater(self._step(late, NEUTRAL, actual).position[0], edge)

    def _late_replay(self, *, ticks=1, prior=NEUTRAL, pin_start=False, first_active=TICK + 2,
                     admit_prior=True, release=False):
        options = {} if prior == NEUTRAL or not admit_prior else {
            "yaw": -.09, "velocity": (0., -.0784, .15),
        }
        controller, context, hidden, actual = self._context(**options)
        initial, ledger = context.state_anchor.physics_state, context.input_ledger
        if prior != NEUTRAL and admit_prior:
            _submit(ledger, initial.session, 7, prior, TICK, ticks=2)
            _sample(ledger, TICK, 7, prior)
        result = controller.decide_tick(context)
        proof = self._assert_window(result, TICK + 2)
        self.assertGreaterEqual(proof.control_ticks, ticks)
        if prior != NEUTRAL:
            if not admit_prior:
                _submit(ledger, initial.session, 7, prior, TICK + 1)
            _sample(ledger, TICK + 1, 7, prior)
        else:
            _sample(ledger, TICK + 1, state="lease_exhausted")
        first = TICK + 2 if pin_start else TICK + 1
        look = result.look or LookV1()
        _submit(ledger, initial.session, 8, result.movement, first, latest=TICK + 2,
                ticks=ticks, look=look)
        before = self._step(initial, prior, actual)
        observed = before
        for tick in range(TICK + 2, first_active):
            _sample(ledger, tick, state="lease_exhausted")
            observed = self._step(observed, NEUTRAL, actual)
        yaw = observed.yaw_radians + math.radians(look.yaw_delta_degrees)
        for tick in range(first_active, first_active + ticks):
            _sample(ledger, tick, 8, result.movement)
            observed = self._step(observed, result.movement, actual, yaw=yaw)
        if release:
            _sample(ledger, first_active + ticks, state="lease_exhausted")
            observed = self._step(observed, NEUTRAL, actual)
        return initial, before, observed, ledger, hidden, {8: proof}

    def _assert_residual(self, start, observed, ledger, world, proofs, *, matched):
        residual = calculate_motion_residual(_anchor(start), observed, ledger, world,
                                             material_proofs=proofs)
        if matched:
            self.assertIs(residual.status, MotionResidualStatus.MATCHED, residual)
            self.assertTrue(residual.material_uncertain)
        else:
            self.assertIn(residual.status, (MotionResidualStatus.NEEDS_WORLD,
                                            MotionResidualStatus.DEVIATION), residual)

    def test_delayed_neutral_prefix_with_each_lease_duration_and_release(self):
        for ticks in (1, 2):
            for release in (False, True):
                with self.subTest(ticks=ticks, release=release):
                    initial, before, observed, ledger, world, proofs = self._late_replay(
                        ticks=ticks, release=release)
                    self.assertEqual(observed.movement_tick_id, TICK + 1 + ticks + int(release))
                    self._assert_residual(initial, observed, ledger, world, proofs, matched=True)
                    self._assert_residual(before, observed, ledger, world, proofs, matched=True)

    def test_delayed_prior_sprint_matches_from_both_observation_anchors(self):
        for pinned in (False, True):
            with self.subTest(pinned=pinned):
                initial, before, observed, ledger, world, proofs = self._late_replay(
                    prior=SPRINT, pin_start=pinned)
                self._assert_residual(initial, observed, ledger, world, proofs, matched=True)
                self._assert_residual(before, observed, ledger, world, proofs, matched=True)

    def test_residual_rejects_unproved_prior_input_and_first_effect_outside_window(self):
        for case in ({"prior": SPRINT, "admit_prior": False}, {"first_active": TICK + 3}):
            with self.subTest(**case):
                initial, before, observed, ledger, world, proofs = self._late_replay(**case)
                self._assert_residual(initial, observed, ledger, world, proofs, matched=False)
                self._assert_residual(before, observed, ledger, world, proofs, matched=False)

    def test_residual_rejects_displaced_prefix_and_observation_and_unproved_prior_yaw(self):
        initial, before, observed, ledger, world, proofs = self._late_replay(prior=SPRINT)
        moved_before = replace(before, position=(before.position[0] + .025, *before.position[1:]))
        self._assert_residual(moved_before, observed, ledger, world, proofs, matched=False)
        moved_observed = replace(observed, position=(observed.position[0] + .025, *observed.position[1:]))
        self._assert_residual(initial, moved_observed, ledger, world, proofs, matched=False)
        turned_before = replace(before, yaw_radians=before.yaw_radians + .01)
        self._assert_residual(turned_before, observed, ledger, world, proofs, matched=False)

    def _walk_segment(self, route_id, points, mode):
        profile = self.profiles.ground_modes.require(mode)
        body_class = MovementStateClass(
            mode, "standing", 0., profile.motion.maximum_speed_blocks_per_second,
        )
        transition = MovementTransition(
            f"b3-{route_id}-{mode.value}", profile.motion.environment_id, mode,
            body_class, (body_class,), 1., (), ResourceChange(),
            CancellationMode.GROUND_STOP, CancellationMode.GROUND_STOP,
            trajectory_profile_id=profile.motion.profile_id,
        )
        route = FixedRoute(route_id, tuple(RoutePoint(*point) for point in points))
        nodes = tuple((math.floor(x), math.floor(y), math.floor(z)) for x, y, z in points)
        return WalkSegment(route, nodes, (), transition)

    def test_walk_to_sprint_advance_drops_conditioned_yaw_and_matches_material_proof(self):
        # Reaching the end of a WALK segment while holding a caller look advances
        # into SPRINT in the same frame. SPRINT owns route look, so it must not
        # prove a hidden-material window at the discarded caller yaw.
        _, context, hidden, actual = self._context(
            "slab-seam", yaw=-.85, velocity=(0., -.0784, 0.), mode=MovementMode.WALK,
        )
        initial = replace(context.state_anchor.physics_state, position=(.5, 64.5, 2.5), sprinting=False)
        frame = frame_from_state(initial, hidden, TICK)
        walk_seg = self._walk_segment("prefix-walk", ((.5, 64.5, 1.5), (.5, 64.5, 2.5)), MovementMode.WALK)
        sprint_seg = self._walk_segment("prefix-sprint", ((.5, 64.5, 2.5), (.5, 64.5, 7.5)), MovementMode.SPRINT)
        action_route = ActionRoute("walk-to-sprint", (walk_seg, sprint_seg))
        executor = ActionRouteExecutor(
            self.profiles.ground, self.profiles.action_profiles, self.profiles.ground_modes,
        )
        executor.start(action_route, frame)
        active = ActiveRoute(
            "walk-to-sprint", 1, "req-1", "goal-1", 1, initial.session.value,
            None, 6., 0., (), ExecutableCorridor((walk_seg.node_ids[0], sprint_seg.node_ids[-1]), (), 6., sprint_seg.node_ids[-1]),
            action_route,
        )
        control = RouteControl(active, executor)
        ledger = InputApplicationLedger(action_timing_v3=True)
        advance = control.advance(
            frame, ledger, _anchor(initial), conditioned_yaw_delta_degrees=-20.,
        )
        self.assertEqual(advance.decision.action_index, 1)
        self.assertFalse(advance.conditioned_ordinary_walk)
        proof = advance.decision.material_proof
        self.assertIsNotNone(proof)
        look = advance.decision.look or LookV1()
        self.assertNotAlmostEqual(look.yaw_delta_degrees, 0., places=2)
        sent_yaw = initial.yaw_radians + math.radians(look.yaw_delta_degrees)
        self.assertAlmostEqual(
            math.remainder(proof.movement_yaw_radians - sent_yaw, math.tau), 0., places=6,
        )
        _submit(ledger, initial.session, 1, advance.decision.movement, TICK + 1,
                latest=advance.decision.latest_movement_tick,
                ticks=advance.decision.input_lease_ticks, look=look)
        _sample(ledger, TICK + 1, 1, advance.decision.movement)
        observed = self._step(initial, advance.decision.movement, actual, yaw=sent_yaw)
        self._assert_residual(initial, observed, ledger, hidden, {1: proof}, matched=True)

    def test_walk_to_walk_advance_does_not_leak_unsent_route_heading_look(self):
        # Without an external conditioned look, an advancing Walk must not pass
        # its own unsent route-heading yaw to the successor as if it were caller-owned.
        _, context, hidden, actual = self._context(
            "slab-seam", yaw=-.85, velocity=(0., -.0784, .11), mode=MovementMode.WALK,
        )
        initial = replace(context.state_anchor.physics_state, position=(.5, 64.5, 2.5), sprinting=False)
        frame = frame_from_state(initial, hidden, TICK)
        first = self._walk_segment("walk-a", ((.5, 64.5, 1.5), (.5, 64.5, 4.5)), MovementMode.WALK)
        second = self._walk_segment("walk-b", ((.5, 64.5, 2.5), (.5, 64.5, 7.5)), MovementMode.WALK)
        action_route = ActionRoute("walk-to-walk", (first, second))
        executor = ActionRouteExecutor(
            self.profiles.ground, self.profiles.action_profiles, self.profiles.ground_modes,
        )
        executor.start(action_route, frame)
        executor._pending_action_boundary_index = 1
        ledger = InputApplicationLedger(action_timing_v3=True)
        decision = executor.decide(frame, state_anchor=_anchor(initial), input_ledger=ledger)
        self.assertEqual(decision.action_index, 1)
        proof = decision.material_proof
        self.assertIsNotNone(proof)
        look = decision.look or LookV1()
        self.assertNotAlmostEqual(look.yaw_delta_degrees, 0., places=2)
        sent_yaw = initial.yaw_radians + math.radians(look.yaw_delta_degrees)
        self.assertAlmostEqual(
            math.remainder(proof.movement_yaw_radians - sent_yaw, math.tau), 0., places=6,
        )
        _submit(ledger, initial.session, 1, decision.movement, TICK + 1,
                latest=decision.latest_movement_tick,
                ticks=decision.input_lease_ticks, look=look)
        _sample(ledger, TICK + 1, 1, decision.movement)
        observed = self._step(initial, decision.movement, actual, yaw=sent_yaw)
        self._assert_residual(initial, observed, ledger, hidden, {1: proof}, matched=True)

    def test_walking_deceleration_on_hidden_substrate_slab_avoids_buried_missing_cells(self):
        # High-speed Walk (e.g. Sprint->Walk tail or sliding on ice under bottom slabs)
        # must authorize via the hidden-material envelope rather than bare physics_step
        # reading the permanently buried substrate cell.
        solids = {(x, 63, z): "minecraft:blue_ice" for x in range(-2, 3) for z in range(-2, 12)}
        solids.update({(x, 64, z): f"{SLAB_ID}[type=bottom]" for x in range(-2, 3) for z in range(-2, 12)})
        hidden = {(x, 63, z) for x in range(-2, 3) for z in range(-1, 11)}
        start = (.5, 64.5, 1.5)
        backend = CalculatorBackend([0], Scene(solids, ((-4, 4), (58, 69), (-4, 14))), start, 0.)
        self.addCleanup(backend.close)
        # 3.6 b/s exceeds Walk inertia (~2.38 b/s) so _needs_walking_deceleration is True.
        state = replace(backend.state, movement_tick_id=TICK,
                        velocity_blocks_per_tick=(0., -.0784000015258789, .18), sprinting=False)
        hidden_world = _hide_floor(backend.world._world, hidden)
        frame = frame_from_state(state, hidden_world, TICK)
        route = FixedRoute("slab-decel", (RoutePoint(.5, 64.5, .5), RoutePoint(.5, 64.5, 10.5)))
        walk_profile = self.profiles.ground_modes.require(MovementMode.WALK)
        sprint_profile = self.profiles.ground_modes.require(MovementMode.SPRINT)
        controller = FixedRouteController(
            walk_profile.motion, mode_profile=walk_profile, entry_mode_profile=sprint_profile,
        )
        controller.start(route, frame)
        decision = controller.decide(frame, physics_state=state)
        self.assertIs(decision.state, FixedRouteState.RUNNING, decision)
        self.assertEqual(decision.missing_cells, (), decision)
        self.assertIsNotNone(decision.material_proof, decision)
        self.assertTrue(decision.material_proof.matches(hidden_world))

    def test_sprint_with_collinear_walk_handoff_tail_on_diagonal_slab_keeps_sprinting(self):
        # A diagonal Sprint segment followed by its collinear level Walk braking tail
        # shares the admitted corridor for its hidden-material release envelope,
        # while still rejecting a release tail that would enter a pit.
        solids = {(x, 63, z): "minecraft:stone" for x in range(-1, 13) for z in range(-1, 7)}
        solids.update({(x, 64, z): f"{SLAB_ID}[type=bottom]" for x in range(-1, 13) for z in range(-1, 7)})
        hidden = {(x, 63, z) for x in range(0, 12) for z in range(0, 6)}
        p0 = RoutePoint(.5, 64.5, .5)
        dx, dz = 9., 1.8
        split_t = 6. / 9.
        p_split = RoutePoint(p0.x + dx * split_t, 64.5, p0.z + dz * split_t)
        p_end = RoutePoint(p0.x + dx, 64.5, p0.z + dz)
        start_t = 4.9 / 9.
        start = (p0.x + dx * start_t, 64.5, p0.z + dz * start_t)
        heading = math.atan2(-dx, dz)
        speed_tick = .16
        length = math.hypot(dx, dz)
        velocity = (dx / length * speed_tick, -.0784000015258789, dz / length * speed_tick)

        def decide_for(scene_solids):
            backend = CalculatorBackend(
                [0], Scene(scene_solids, ((-2, 14), (58, 69), (-2, 8))), start, math.degrees(heading),
            )
            self.addCleanup(backend.close)
            state = replace(backend.state, movement_tick_id=TICK,
                            velocity_blocks_per_tick=velocity, sprinting=True)
            hidden_world = _hide_floor(backend.world._world, hidden, (-2, 14, 58, 69, -2, 8))
            frame = frame_from_state(state, hidden_world, TICK)
            sprint_profile = self.profiles.ground_modes.require(MovementMode.SPRINT)
            walk_profile = self.profiles.ground_modes.require(MovementMode.WALK)
            config = replace(FixedRouteController(sprint_profile.motion).config,
                             handoff_speed_blocks_per_second=sprint_profile.motion.maximum_speed_blocks_per_second)
            sprint_route = FixedRoute("diag-sprint", (p0, p_split))
            walk_tail = FixedRoute("diag-walk-tail", (p_split, p_end))
            controller = FixedRouteController(
                sprint_profile.motion, config, mode_profile=sprint_profile,
                fallback_mode_profile=walk_profile, handoff_route=walk_tail, successor_route=walk_tail,
            )
            controller.start(sprint_route, frame)
            return controller.decide(frame, physics_state=state), hidden_world

        safe_decision, safe_world = decide_for(solids)
        self.assertIs(safe_decision.state, FixedRouteState.RUNNING, safe_decision)
        self.assertEqual(safe_decision.movement, SPRINT, safe_decision)
        self.assertIsNotNone(safe_decision.material_proof, safe_decision)
        self.assertTrue(safe_decision.material_proof.matches(safe_world))

        pit_solids = {pos: block for pos, block in solids.items() if pos[0] < 7}
        pit_decision, _ = decide_for(pit_solids)
        self.assertNotEqual(pit_decision.movement, SPRINT, pit_decision)

    def test_prove_route_advice_attaches_forward_chord_on_half_slab_and_respects_pit_corner(self):
        from mc2p.motion_nav.ground_navigation import GroundNavigation, GroundRouteAdvice

        # Open slab corridor: body projects onto segment 0, so attach_walk_prefix
        # should attach directly to the forward vertex instead of pulling back to (4.5, 14.5).
        solids = {(x, 63, z): "minecraft:stone" for x in range(2, 13) for z in range(12, 19)}
        solids.update({(x, 64, z): f"{SLAB_ID}[type=bottom]" for x in range(2, 13) for z in range(12, 19)})
        body = (4.59, 64.5, 14.91)
        backend = CalculatorBackend([0], Scene(solids, ((0, 14), (60, 69), (10, 20))), body, -80.)
        self.addCleanup(backend.close)
        state = replace(backend.state, movement_tick_id=TICK)
        frame = frame_from_state(state, backend.world, TICK)
        ground = GroundNavigation()
        ground.set_route_advice(GroundRouteAdvice(
            1, ((4.32, 64.5, 14.90), (4.5, 64.5, 14.5), (10.5, 64.5, 15.7)), True,
        ))
        legs, status, missing = ground.prove_route_advice(frame, ground_profile=self.profiles.ground)
        self.assertEqual(status.value, "feasible", (legs, status, missing))
        self.assertEqual(missing, ())
        self.assertEqual(len(legs), 1, legs)
        self.assertEqual(legs[0][1], (10.5, 64.5, 15.7), legs)

        # L-turn pit corner at x >= 4, z <= 13: chord from (3.19, 13.85) to (10.5, 15.7)
        # would clip the pit corner, so attach_walk_prefix must NOT skip the safe corner (3.5, 14.5).
        corner_solids = {pos: block for pos, block in solids.items() if not (pos[0] >= 4 and pos[2] <= 13)}
        corner_body = (3.19, 64.5, 13.85)
        corner_backend = CalculatorBackend(
            [0], Scene(corner_solids, ((0, 14), (60, 69), (10, 20))), corner_body, -80.,
        )
        self.addCleanup(corner_backend.close)
        corner_state = replace(corner_backend.state, movement_tick_id=TICK)
        corner_frame = frame_from_state(corner_state, corner_backend.world, TICK)
        corner_ground = GroundNavigation()
        corner_ground.set_route_advice(GroundRouteAdvice(
            1, ((3.19, 64.5, 13.85), (3.5, 64.5, 13.5), (3.5, 64.5, 14.5), (10.5, 64.5, 15.7)), True,
        ))
        corner_legs, corner_status, _ = corner_ground.prove_route_advice(
            corner_frame, ground_profile=self.profiles.ground,
        )
        self.assertEqual(corner_status.value, "feasible", corner_legs)
        self.assertEqual(corner_legs[0][1], (3.5, 64.5, 14.5), corner_legs)
