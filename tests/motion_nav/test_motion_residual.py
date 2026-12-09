import math
import unittest
from dataclasses import replace
from unittest.mock import Mock, patch

from mc2p.contracts.action_receipt import ClientInputApplicationV1
from mc2p.contracts.action_v1 import ActionSnapshotV1, LookV1, MovementV1
from mc2p.contracts.common import FieldValueV0
from mc2p.contracts.observation import Vec3V0
from mc2p.motion_nav.motion_residual import (
    MotionResidualResult,
    MotionResidualStatus,
    MotionResidualTracker,
    calculate_motion_residual,
)
from mc2p.motion_nav.online_motion import (
    InputApplicationLedger,
    MotionTickPhase,
    StateAnchor,
)
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import (
    CalculationStatus,
    JAVA_1_21_RULESET,
    PhysicsState,
    StateBuildResult,
    StateBuildStatus,
    TickInput,
)
from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter
from mc2p.motion_nav.world_model import (
    Aabb,
    BlockGeometry,
    CellFact,
    CellKnowledge,
    ObservationStamp,
    WorldKnowledge,
    WorldSessionId,
    WorldView,
)
from tests.observation_v3_fixtures import valid_snapshot_v3


SESSION = WorldSessionId("fabric:residual-test:clock")
STAMP = ObservationStamp(SESSION, 1, 1, "clock", 1)


def state(*, tick=20, yaw=0.0):
    return PhysicsState(
        JAVA_1_21_RULESET.ruleset_id, JAVA_1_21_RULESET.state_schema,
        SESSION, tick, (0.5, 64.0, 0.5), (0.0, -0.0784000015258789, 0.0),
        yaw, 0.0, "standing", 0.6, 1.8, True, False, True,
        False, False, 0, 0.0, 0.1, 0.6, 0.08, 0.42, 20, 5.0,
        "survival", (), False, False, False, False, False, False,
    )


def anchor(physics_state):
    return StateAnchor(
        SESSION, 1, physics_state.movement_tick_id,
        MotionTickPhase.AFTER_MOVEMENT, None, None,
        JAVA_1_21_RULESET.ruleset_id,
        JAVA_1_21_RULESET.state_schema,
        "mc2p.input-projection.v1", physics_state,
    )


def application(sequence, tick, movement):
    return ClientInputApplicationV1(
        "mc2p.input-application.v1", tick, "episode", sequence, 100 + tick,
        "leased", float(movement.forward), float(movement.strafe),
        movement.jump, movement.sneak, movement.sprint,
    )


def observation(*, seq, tick):
    base = valid_snapshot_v3(sequence=seq)
    own = replace(
        base.self_state.value,
        movement_tick_id=tick,
        hurt_animation_ticks=0,
        health_points=20.0,
        velocity=Vec3V0(0.0, 0.0, 0.0),
        is_on_ground=True,
    )
    return replace(
        base,
        episode_id="episode-a",
        self_state=replace(base.self_state, value=own),
        health_points=FieldValueV0.valid(20.0),
        is_on_ground=FieldValueV0.valid(True),
    )


class MotionResidualTests(unittest.TestCase):
    def setUp(self):
        knowledge = WorldKnowledge(SESSION)
        known = tuple(
            (x, y, z)
            for x in range(-2, 3)
            for y in range(62, 68)
            for z in range(-2, 4)
        )
        knowledge.confirm_air(STAMP, known)
        knowledge.observe_blocks(STAMP, {
            (x, 63, z): BlockGeometry.full_cube("minecraft:stone")
            for x in range(-2, 3) for z in range(-2, 4)
        })
        self.world = PhysicsWorldView(knowledge.view(), JAVA_1_21_RULESET)

    def _ledger(self, movement, *, look=LookV1(), tick=21):
        action = ActionSnapshotV1(
            "episode", 7, 1, 1_000_000,
            movement=movement, look=look,
        )
        ledger = InputApplicationLedger(max_records=4)
        ledger.submit(SESSION, action, requested_first_tick=tick)
        ledger.observe_sample(application(7, tick, movement))
        return ledger

    @staticmethod
    def _slab_world(material=None, *, session=SESSION):
        knowledge = WorldKnowledge(session)
        stamp = replace(STAMP, session=session)
        hidden = (0, 63, 0)
        knowledge.confirm_air(stamp, tuple(
            (x, y, z) for x in range(-2, 3) for y in range(62, 68)
            for z in range(-2, 4) if (x, y, z) != hidden
        ))
        slab = BlockGeometry("minecraft:smooth_stone_slab", "boxes", (
            Aabb(0., 0., 0., 1., .5, 1.),
        ))
        knowledge.observe_blocks(stamp, {
            (x, 64, z): slab for x in range(-2, 3) for z in range(-2, 4)
        })
        if material is not None:
            knowledge.observe_blocks(stamp, {hidden: BlockGeometry.full_cube(material)})
        return knowledge.view()

    @staticmethod
    def _slab_states(*, session=SESSION):
        initial = replace(state(), session=session, position=(.5, 64.5, .5))
        controls = TickInput(1, 0, False, False, False, 0.)
        results = tuple(
            step(initial, controls, PhysicsWorldView(
                MotionResidualTests._slab_world(material, session=session), JAVA_1_21_RULESET,
            ), JAVA_1_21_RULESET)
            for material in ("minecraft:stone", "minecraft:blue_ice")
        )
        return (initial, *(result.next_state for result in results))

    @staticmethod
    def _accepted_slab_proof(initial, nominal, observed):
        proof = Mock(
            start_movement_tick=initial.movement_tick_id,
            latest_first_tick=initial.movement_tick_id + 1,
            control_ticks=1,
            command=MovementV1(forward=1),
            movement_yaw_radians=initial.yaw_radians,
            material_cells=((0, 63, 0),),
            dependencies=((0, 64, 0),),
            thin_snow_foundations=(),
        )
        proof.matches.return_value = True
        proof.reference_state.return_value = nominal
        proof.contains.side_effect = lambda candidate, **_: candidate in (nominal, observed)
        return proof

    def test_hidden_slab_needs_world_without_the_selected_movement_receipt(self):
        initial, nominal, observed = self._slab_states()
        proof = self._accepted_slab_proof(initial, nominal, observed)
        world = PhysicsWorldView(self._slab_world(), JAVA_1_21_RULESET)
        result = calculate_motion_residual(
            anchor(initial), observed, self._ledger(MovementV1(forward=1)),
            world, material_proofs={8: proof},
        )
        self.assertIs(result.status, MotionResidualStatus.NEEDS_WORLD)
        self.assertEqual(result.missing_cells, ((0, 63, 0),))
        proof.contains.assert_not_called()

    def test_hidden_slab_reanchors_to_the_measured_slide(self):
        adapter = NavigationObservationAdapter()
        snapshots = observation(seq=1, tick=20), observation(seq=2, tick=21)
        frames = tuple(adapter.ingest(item) for item in snapshots)
        session = frames[0].session
        world = self._slab_world(session=session)
        frames = tuple(replace(frame, world=world) for frame in frames)
        initial, nominal, observed = self._slab_states(session=session)
        self.assertNotEqual(nominal.velocity_blocks_per_tick, observed.velocity_blocks_per_tick)
        ledger = InputApplicationLedger()
        movement = MovementV1(forward=1)
        ledger.submit(session, ActionSnapshotV1(
            "episode", 7, 1, 1_000_000, movement=movement,
        ), requested_first_tick=21)
        ledger.observe_sample(application(7, 21, movement))
        tracker = MotionResidualTracker()
        with patch(
            "mc2p.motion_nav.motion_residual.build_physics_state",
            side_effect=tuple(StateBuildResult(StateBuildStatus.READY, item)
                              for item in (initial, observed)),
        ):
            self.assertIsNone(tracker.observe(snapshots[0], frames[0], ledger))
            tracker.register_ground_material_proof(7, self._accepted_slab_proof(
                initial, nominal, observed,
            ))
            residual = tracker.observe(snapshots[1], frames[1], ledger)
        self.assertIs(residual.status, MotionResidualStatus.MATCHED)
        self.assertTrue(residual.material_uncertain)
        self.assertEqual(tracker.anchor.physics_state, observed)
        self.assertEqual(tracker.anchor.movement_tick_id, 21)

    @staticmethod
    def _thin_snow_worlds(session):
        floor = (0, 63, 0)
        world = WorldKnowledge(session)
        stamp = replace(STAMP, session=session)
        world.confirm_air(stamp, tuple(
            (x, y, z) for x in range(-2, 3) for y in range(61, 69)
            for z in range(-2, 4) if (x, y, z) != floor
        ))
        world.observe_blocks(stamp, {
            **{(x, 63, z): BlockGeometry.full_cube("minecraft:stone")
               for x in range(-2, 3) for z in range(-2, 4) if (x, 63, z) != floor},
            (0, 64, 0): BlockGeometry.empty("minecraft:snow"),
        })
        hidden = world.view()
        facts = dict(hidden.known_cells((-2, 2, 61, 68, -2, 3)))
        facts[floor] = CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry(
            "minecraft:snow", "boxes", (Aabb(0., 0., 0., 1., .875, 1.),),
        ))
        actual = WorldView.detached(session, 1, 1, facts)
        return floor, PhysicsWorldView(hidden, JAVA_1_21_RULESET), PhysicsWorldView(actual, JAVA_1_21_RULESET)

    def test_received_thin_snow_window_reanchors_at_observed_lower_feet(self):
        from mc2p.motion_nav.safety import verify_ground_material_window
        from mc2p.motion_nav.thin_snow import thin_snow_foundation

        adapter = NavigationObservationAdapter()
        snapshots = observation(seq=1, tick=20), observation(seq=2, tick=21)
        frames = tuple(adapter.ingest(item) for item in snapshots)
        session = frames[0].session
        floor, hidden, actual = self._thin_snow_worlds(session)
        frames = tuple(replace(frame, world=hidden._world) for frame in frames)
        initial = replace(state(), session=session, position=(.5, 63.875, .5))
        movement = MovementV1(forward=1)
        proof = verify_ground_material_window(
            initial, movement, hidden,
            control_ticks=1, profile=None, allows_transition=lambda *_: True,
            allows_bounds=lambda *_: True,
            thin_snow_foundations=(thin_snow_foundation(hidden._world, floor),),
        ).material_proof
        self.assertIsNotNone(proof)
        observed = step(initial, TickInput(1, 0, False, False, False, 0.),
                        actual, JAVA_1_21_RULESET).next_state
        self.assertEqual(observed.position[1], 63.875)
        ledger = InputApplicationLedger()
        ledger.submit(session, ActionSnapshotV1("episode", 7, 1, 1_000_000,
                                               movement=movement), requested_first_tick=21)
        ledger.observe_sample(application(7, 21, movement))
        tracker = MotionResidualTracker()

        with patch("mc2p.motion_nav.motion_residual.build_physics_state", side_effect=(
            StateBuildResult(StateBuildStatus.READY, initial),
            StateBuildResult(StateBuildStatus.READY, observed),
        )):
            tracker.observe(snapshots[0], frames[0], ledger)
            tracker.register_ground_material_proof(7, proof)
            residual = tracker.observe(snapshots[1], frames[1], ledger)

        self.assertIs(residual.status, MotionResidualStatus.MATCHED)
        self.assertEqual(tracker.anchor.physics_state, observed)

    def test_stationary_thin_snow_anchor_requires_unchanged_pose_and_neutral_receipt(self):
        _, hidden, actual = self._thin_snow_worlds(SESSION)
        initial = replace(state(), position=(.5, 63.875, .5))
        observed = step(initial, TickInput(0, 0, False, False, False, 0.),
                        actual, JAVA_1_21_RULESET).next_state
        ledger = InputApplicationLedger()
        result = calculate_motion_residual(anchor(initial), observed, ledger, hidden)
        self.assertIs(result.status, MotionResidualStatus.NEEDS_INPUT)

        ledger.observe_sample(ClientInputApplicationV1(
            "mc2p.input-application.v1", 21, None, None, 121, "lease_exhausted",
            0., 0., False, False, False,
        ))
        result = calculate_motion_residual(anchor(initial), observed, ledger, hidden)
        self.assertIs(result.status, MotionResidualStatus.MATCHED)
        self.assertEqual(result.position_error_blocks, 0.)

        pushed = replace(observed, position=(.55, 63.875, .5))
        result = calculate_motion_residual(anchor(initial), pushed, ledger, hidden)
        self.assertIs(result.status, MotionResidualStatus.NEEDS_WORLD)
        result = calculate_motion_residual(anchor(initial), observed, self._ledger(MovementV1(forward=1)), hidden)
        self.assertIs(result.status, MotionResidualStatus.NEEDS_WORLD)

    def test_displacement_outside_hidden_slab_proof_is_external_motion(self):
        initial, nominal, observed = self._slab_states()
        proof = self._accepted_slab_proof(initial, nominal, observed)
        pushed = replace(observed, position=(1.5, *observed.position[1:]))
        result = calculate_motion_residual(
            anchor(initial), pushed, self._ledger(MovementV1(forward=1)),
            PhysicsWorldView(self._slab_world(), JAVA_1_21_RULESET), material_proofs={7: proof},
        )
        self.assertIs(result.status, MotionResidualStatus.DEVIATION)
        self.assertTrue(result.has_external_motion)
        self.assertTrue(result.material_uncertain)

    def test_hidden_slab_proof_leaves_changed_geometry_unexplained(self):
        initial, nominal, observed = self._slab_states()
        proof = self._accepted_slab_proof(initial, nominal, observed)
        proof.matches.return_value = False
        result = calculate_motion_residual(
            anchor(initial), observed, self._ledger(MovementV1(forward=1)),
            PhysicsWorldView(self._slab_world(), JAVA_1_21_RULESET), material_proofs={7: proof},
        )
        self.assertIs(result.status, MotionResidualStatus.NEEDS_WORLD)
        proof.contains.assert_not_called()

    def test_exhausted_lease_reanchors_only_after_a_received_neutral_release(self):
        initial, nominal, active = self._slab_states()
        actual_world = PhysicsWorldView(self._slab_world("minecraft:blue_ice"), JAVA_1_21_RULESET)
        released = step(active, TickInput(0, 0, False, False, False, 0.),
                        actual_world, JAVA_1_21_RULESET).next_state
        proof = self._accepted_slab_proof(initial, nominal, active)
        proof.reference_state.side_effect = lambda tick, *, last_active_tick: (
            replace(nominal, movement_tick_id=tick) if (tick, last_active_tick) == (22, 21) else None
        )
        proof.contains.side_effect = lambda candidate, *, last_active_tick: (
            candidate == released and last_active_tick == 21
        )
        ledger = self._ledger(MovementV1(forward=1))
        world = PhysicsWorldView(self._slab_world(), JAVA_1_21_RULESET)
        self.assertIs(calculate_motion_residual(
            anchor(initial), released, ledger, world, material_proofs={7: proof},
        ).status, MotionResidualStatus.NEEDS_INPUT)
        ledger.observe_sample(replace(
            application(7, 22, MovementV1()), state="lease_exhausted",
        ))
        result = calculate_motion_residual(
            anchor(initial), released, ledger, world, material_proofs={7: proof},
        )
        self.assertIs(result.status, MotionResidualStatus.MATCHED)
        self.assertTrue(result.material_uncertain)

    def test_exact_walk_prediction_has_no_external_motion_residual(self):
        initial = state()
        movement = MovementV1(forward=1)
        expected = step(
            initial, TickInput(1, 0, False, False, False, 0.0),
            self.world, JAVA_1_21_RULESET,
        )
        self.assertIs(expected.status, CalculationStatus.OK)

        result = calculate_motion_residual(
            anchor(initial), expected.next_state,
            self._ledger(movement), self.world,
        )

        self.assertIs(result.status, MotionResidualStatus.MATCHED)
        self.assertEqual(result.predicted_state, expected.next_state)
        self.assertAlmostEqual(result.position_error_blocks, 0.0)
        self.assertAlmostEqual(result.velocity_error_blocks_per_tick, 0.0)

    def test_unexplained_displacement_is_a_deviation(self):
        initial = state()
        movement = MovementV1(forward=1)
        expected = step(
            initial, TickInput(1, 0, False, False, False, 0.0),
            self.world, JAVA_1_21_RULESET,
        ).next_state
        observed = replace(
            expected,
            position=(expected.position[0] + 0.4, *expected.position[1:]),
            velocity_blocks_per_tick=(
                expected.velocity_blocks_per_tick[0] + 0.25,
                *expected.velocity_blocks_per_tick[1:],
            ),
        )

        result = calculate_motion_residual(
            anchor(initial), observed, self._ledger(movement), self.world,
        )

        self.assertIs(result.status, MotionResidualStatus.DEVIATION)
        self.assertGreater(result.position_error_blocks, 0.39)
        self.assertGreater(result.velocity_error_blocks_per_tick, 0.24)

    def test_missing_applied_tick_is_incomplete_evidence_not_neutral_input(self):
        result = calculate_motion_residual(
            anchor(state()), replace(state(), movement_tick_id=21),
            InputApplicationLedger(max_records=4), self.world,
        )

        self.assertIs(result.status, MotionResidualStatus.NEEDS_INPUT)
        self.assertEqual(result.missing_ticks, (21,))
        self.assertIsNone(result.predicted_state)

    def test_turn_and_jump_use_actual_one_shot_look_before_movement(self):
        initial = state(yaw=0.0)
        movement = MovementV1(forward=1, jump=True, sprint=True)
        yaw = math.pi / 2
        expected = step(
            initial, TickInput(1, 0, True, False, True, yaw),
            self.world, JAVA_1_21_RULESET,
        ).next_state

        result = calculate_motion_residual(
            anchor(initial), expected,
            self._ledger(movement, look=LookV1(yaw_delta_degrees=90)),
            self.world,
        )

        self.assertIs(result.status, MotionResidualStatus.MATCHED)
        self.assertAlmostEqual(result.predicted_state.yaw_radians, yaw)

    def test_tracker_keeps_original_anchor_until_missing_world_is_observed(self):
        adapter = NavigationObservationAdapter()
        snapshots = tuple(
            observation(seq=seq, tick=tick)
            for seq, tick in ((1, 20), (2, 21), (3, 22))
        )
        frames = tuple(adapter.ingest(item) for item in snapshots)
        states = tuple(
            replace(state(tick=tick), session=frame.session)
            for tick, frame in zip((20, 21, 22), frames)
        )
        missing = MotionResidualResult(
            MotionResidualStatus.NEEDS_WORLD, 20, 21,
            dependencies=((0, 62, 0),), missing_cells=((0, 62, 0),),
        )
        matched = MotionResidualResult(
            MotionResidualStatus.MATCHED, 20, 22, states[-1], 0.0, 0.0,
        )
        tracker = MotionResidualTracker()
        ledger = InputApplicationLedger(max_records=4)

        with patch(
            "mc2p.motion_nav.motion_residual.build_physics_state",
            side_effect=tuple(
                StateBuildResult(StateBuildStatus.READY, item) for item in states
            ),
        ), patch(
            "mc2p.motion_nav.motion_residual.calculate_motion_residual",
            side_effect=(missing, matched),
        ) as calculate:
            self.assertIsNone(tracker.observe(snapshots[0], frames[0], ledger))
            self.assertIs(
                tracker.observe(snapshots[1], frames[1], ledger).status,
                MotionResidualStatus.NEEDS_WORLD,
            )
            self.assertEqual(tracker.anchor.movement_tick_id, 20)
            self.assertIs(
                tracker.observe(snapshots[2], frames[2], ledger).status,
                MotionResidualStatus.MATCHED,
            )

        self.assertEqual(calculate.call_args_list[1].args[0].movement_tick_id, 20)
        self.assertEqual(tracker.anchor.movement_tick_id, 22)
        self.assertEqual(tracker.anchor.health_points, 20.0)
        self.assertEqual(tracker.anchor.absorption_points, 0.0)


if __name__ == "__main__":
    unittest.main()
