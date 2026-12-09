"""Release evidence at a known ledge and neutral safety control."""
from dataclasses import replace
from pathlib import Path
import unittest

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import CalculationStatus, JAVA_1_21_RULESET, TickInput
from mc2p.motion_nav.safety import released_ground_tail
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, CellKnowledge, ObservationStamp, WorldKnowledge, WorldSessionId,
)
from tests.motion_nav.test_b07_step_route import frame
from tests.motion_nav.test_navigation_session import _ground_anchor, _source

ROOT = Path(__file__).resolve().parents[2]


def ledge_frame(*, floor=True, height=-60., lower=None, missing=(7, -62, 5)):
    session = WorldSessionId('d153-ledge-release')
    world = WorldKnowledge(session)
    stamp = ObservationStamp(session, 1, 1, 'test-clock', 1)
    world.confirm_air(stamp, tuple(
        (x, y, z) for x in range(6, 11) for y in range(-63, -55)
        for z in range(3, 9) if (x, y, z) != missing))
    if floor:
        world.observe_blocks(stamp, {(8, -61, z): BlockGeometry.full_cube('minecraft:stone')
                                    for z in range(3, 9)})
    if lower is not None:
        world.observe_blocks(stamp, {missing: lower})
    current = frame(world, 1, (8.287405988505094, height, 5.700515165636314))
    return world, current, _ground_anchor(current).physics_state


class GroundReleaseTests(unittest.TestCase):
    def test_neutral_safety_proposal_retains_movement_control(self):
        _, current, _ = ledge_frame()
        session = NavigationSession('neutral-safety', NavigationSessionProfiles.load(
            ROOT / 'config/motion-navigation'), clock_ns=lambda: 100_000_000)
        self.addCleanup(session.close_resources_only)
        session.bind_source(_source())
        session._frame = current
        result = session._proposal(MovementV1(), None, 1, 1_000_000_000,
                                   safety_guard=True, retain_body_input=True)
        intent = result.control_frame.intents[0].intent
        self.assertEqual(intent.movement, MovementV1())
        self.assertIs(intent.priority, ActionPriorityV0.SAFETY)

    def test_known_ledge_releases_without_unrelated_lower_owner(self):
        world, current, state = ledge_frame()
        result = released_ground_tail(current, state)
        self.assertTrue(result.completed, (result.failure, result.missing_cells))
        self.assertEqual(result.final_state.position, state.position)
        self.assertIs(world.view().cell((7, -62, 5)).knowledge, CellKnowledge.UNKNOWN)

    def test_missing_lower_owner_still_blocks_a_fall_without_known_floor(self):
        _, current, state = ledge_frame(floor=False)
        result = step(state, TickInput(0, 0, False, False, False, 0),
                      PhysicsWorldView(current.world, JAVA_1_21_RULESET), JAVA_1_21_RULESET)
        self.assertIs(result.status, CalculationStatus.NEEDS_WORLD)
        self.assertIn((7, -62, 5), result.missing_cells)

    def test_known_extended_owner_can_land_a_falling_body(self):
        block = BlockGeometry('minecraft:stone', 'boxes', boxes=(Aabb(0, 0, 0, 1, 1.5, 1),))
        _, current, state = ledge_frame(floor=False, height=-60.46, lower=block)
        state = replace(state, on_ground=False, velocity_blocks_per_tick=(0., -.1, 0.))
        result = step(state, TickInput(0, 0, False, False, False, 0),
                      PhysicsWorldView(current.world, JAVA_1_21_RULESET), JAVA_1_21_RULESET)
        self.assertIs(result.status, CalculationStatus.OK)
        self.assertEqual(result.next_state.position[1], -60.5)
        self.assertTrue(result.next_state.on_ground)

    def test_direct_unknown_above_ledge_is_still_required(self):
        _, current, state = ledge_frame(missing=(7, -61, 5))
        result = step(state, TickInput(0, 0, False, False, False, 0),
                      PhysicsWorldView(current.world, JAVA_1_21_RULESET), JAVA_1_21_RULESET)
        self.assertIs(result.status, CalculationStatus.NEEDS_WORLD)
        self.assertIn((7, -61, 5), result.missing_cells)

    def test_step_up_preserves_unknown_lower_owner_irrelevance(self):
        results = []
        for lower in (None, BlockGeometry.full_cube('minecraft:stone'),
                      BlockGeometry('minecraft:stone', 'boxes', boxes=(Aabb(0, 0, 0, 1, 1.5, 1),))):
            world, current, state = ledge_frame(lower=lower)
            world.observe_blocks(current.body.stamp, {(8, -60, 6): BlockGeometry(
                'minecraft:smooth_stone_slab', 'boxes', boxes=(Aabb(0, 0, 0, 1, .5, 1),))})
            state = replace(state, position=(state.position[0], -60., 5.5),
                            velocity_blocks_per_tick=(0., -.0784, .35))
            result = step(state, TickInput(0, 0, False, False, False, 0),
                          PhysicsWorldView(world.view(), JAVA_1_21_RULESET), JAVA_1_21_RULESET)
            self.assertIs(result.status, CalculationStatus.OK, result)
            self.assertIn('step_up', result.events)
            self.assertEqual(result.next_state.position[1], -59.5)
            results.append(result.next_state)
        self.assertEqual(results[0], results[1])
        self.assertEqual(results[0], results[2])


if __name__ == '__main__':
    unittest.main()
