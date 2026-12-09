"""Event-relative perturbations use physical flight transitions and post-step velocity."""
import unittest

from mc2p.contracts.action_v1 import MovementV1
from tests.sim.backend import CalculatorBackend, Perturbations, Scene
from tests.sim.event_impulses import EventImpulse


def backend(perturbations=None):
    floor = {(x, 63, z): "minecraft:stone" for x in range(-2, 3) for z in range(-2, 3)}
    return CalculatorBackend([0], Scene(floor, ((-2, 2), (60, 72), (-2, 2))),
                             (.5, 64., .5), perturbations=perturbations)


class EventImpulseTests(unittest.TestCase):
    def test_takeoff_offsets_apply_after_exact_physical_step(self):
        for offset in (0, 2, 6):
            with self.subTest(offset=offset):
                trigger = EventImpulse(1, "takeoff", offset, (.15, 0., 0.),
                                       lambda: {"action_kind": "JumpUpSegment", "program_tick": 4})
                pushed = backend(Perturbations(event_impulses=trigger))
                plain = backend()
                takeoff_tick = None
                for _ in range(9):
                    movement = MovementV1(jump=True) if takeoff_tick is None else MovementV1()
                    before_ground = pushed.state.on_ground
                    pushed.advance(movement)
                    plain.advance(movement)
                    if before_ground and not plain.state.on_ground:
                        takeoff_tick = plain.movement_tick
                    if takeoff_tick is not None and pushed.movement_tick == takeoff_tick + offset:
                        self.assertEqual(trigger.status, "applied")
                        record = trigger.injections[0]
                        self.assertEqual(record["tick"], takeoff_tick + offset)
                        self.assertEqual(record["before"], plain.state.to_mapping())
                        self.assertEqual(record["current_action"]["program_tick"], 4)
                        self.assertAlmostEqual(pushed.state.velocity_blocks_per_tick[0],
                                               plain.state.velocity_blocks_per_tick[0] + .15)
                        break
                self.assertEqual(len(trigger.injections), 1)

    def test_landing_plus_one_and_single_fire(self):
        trigger = EventImpulse(1, "landing", 1, (0., .36, 0.),
                               lambda: {"motion_kind": "long_jump"})
        pushed = backend(Perturbations(event_impulses=trigger))
        pushed.advance(MovementV1(jump=True))
        while trigger.events[0]["landing_tick"] is None:
            pushed.advance(MovementV1())
        landing = pushed.movement_tick
        self.assertEqual(trigger.status, "pending")
        self.assertEqual(trigger.injections, [])
        pushed.advance(MovementV1())
        self.assertEqual(trigger.injections[0]["tick"], landing + 1)
        self.assertTrue(trigger.injections[0]["before"]["on_ground"])
        for _ in range(5):
            pushed.advance(MovementV1())
        self.assertEqual(len(trigger.injections), 1)

    def test_missing_target_and_guard_block_are_distinct(self):
        missing = EventImpulse(2, "takeoff", 0, (.4, .36, 0.),
                               lambda: {"action_kind": "JumpUpSegment"})
        pushed = backend(Perturbations(event_impulses=missing))
        pushed.advance(MovementV1(jump=True))
        for _ in range(20):
            pushed.advance(MovementV1())
        self.assertEqual(missing.status, "event_missing")
        self.assertEqual(missing.injections, [])
        blocked = EventImpulse(1, "takeoff", 0, (.4, .36, 0.),
                               lambda: {"action_kind": "LongJumpSegment"})
        pushed = backend(Perturbations(event_impulses=blocked))
        pushed.set_external_impulse_guard(lambda: False)
        pushed.advance(MovementV1(jump=True))
        self.assertEqual(blocked.status, "guard_blocked")
        self.assertFalse(blocked.injections[0]["applied"])
        self.assertEqual(blocked.injections[0]["before"], blocked.injections[0]["after"])
        pushed.set_external_impulse_guard(lambda: True)
        pushed.advance(MovementV1())
        self.assertEqual(blocked.status, "guard_blocked")
        self.assertEqual(pushed.applied_perturbations, [])

    def test_tick_impulse_legacy_behavior_is_unchanged(self):
        pushed = backend(Perturbations(impulses={3: (.4, .36, -.15)}))
        plain = backend()
        for tick in (2, 3):
            pushed.advance(MovementV1())
            plain.advance(MovementV1())
            if tick == 2:
                self.assertEqual(pushed.state, plain.state)
        self.assertEqual(pushed.state.position, plain.state.position)
        self.assertEqual(pushed.state.velocity_blocks_per_tick,
                         tuple(v + i for v, i in zip(plain.state.velocity_blocks_per_tick, (.4, .36, -.15))))
        self.assertEqual(pushed.applied_perturbations, [("external_push_backward", 3)])

    def test_action_reason_does_not_create_flight_and_gap_is_excluded(self):
        trigger = EventImpulse(action_context_provider=lambda: {
            "action_kind": "JumpGapSegment", "reason": "jump_up_takeoff"})
        pushed = backend(Perturbations(event_impulses=trigger))
        pushed.advance(MovementV1())
        self.assertEqual(trigger.events, [])
        pushed.advance(MovementV1(jump=True))
        self.assertFalse(pushed.state.on_ground)
        self.assertEqual(trigger.events, [])

    def test_second_jump_ordinal_and_action_change_before_landing(self):
        metadata = {"action_kind": "JumpUpSegment", "action_index": 1}
        trigger = EventImpulse(2, "landing", 1, (.15, 0., 0.), lambda: metadata)
        pushed = backend(Perturbations(event_impulses=trigger))
        for action_index in (1, 3):
            metadata = {"action_kind": "JumpUpSegment", "action_index": action_index}
            pushed.advance(MovementV1(jump=True))
            metadata = {"action_kind": "WalkSegment", "action_index": action_index + 1}
            while not pushed.state.on_ground:
                pushed.advance(MovementV1())
            pushed.advance(MovementV1())
        self.assertEqual(len(trigger.events), 2)
        self.assertEqual(trigger.events[1]["action"]["action_index"], 3)
        self.assertEqual(trigger.injections[0]["action"]["action_index"], 3)
        self.assertEqual(trigger.injections[0]["current_action"]["action_index"], 4)


if __name__ == "__main__":
    unittest.main()
