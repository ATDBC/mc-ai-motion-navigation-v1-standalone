"""D175 movement through the ordinary navigation and calculator backend."""
from dataclasses import replace
import unittest

from mc2p.motion_nav.ground_modes import NavigationUrgency
from tests.sim.backend import CalculatorBackend, Scene
from tests.sim.runner import Scenario, run


class HeldShieldBackend(CalculatorBackend):
    def _initial_state(self, position, yaw_degrees):
        return replace(super()._initial_state(position, yaw_degrees), is_using_item=True)

    def observation(self, **kwargs):
        observation = super().observation(**kwargs)
        own = replace(observation.self_state.value, is_using_item=True,
                      active_hand="off_hand", item_use_ticks_remaining=72000)
        return replace(observation, self_state=replace(observation.self_state, value=own))


def shield_route_scenarios():
    volume = ((-3, 13), (61, 69), (-3, 13))
    floor = {(x, 63, z): "minecraft:stone" for x in range(-2, 13) for z in range(-2, 13)}
    straight = Scenario("straight", Scene(floor, volume), (.5, 64., .5), (.5, 64., 9.5))
    # A solid obstacle blocks the straight chord. The two legs are both ordinary Walk.
    corner = dict(floor)
    corner.update({(x, y, z): "minecraft:stone"
                   for x in range(2, 8) for y in (64, 65) for z in range(-2, 5)})
    turn = Scenario("turn", Scene(corner, volume),
                    (.5, 64., .5), (9.5, 64., .5), max_ticks=600)
    return straight, turn


class ItemUseNavigationTests(unittest.TestCase):
    def test_walk_and_turn_with_held_shield(self):
        for scenario in shield_route_scenarios():
            with self.subTest(scenario=scenario.name):
                ordinary = run(scenario, urgency=NavigationUrgency.UNHURRIED, after_terminal_ticks=1)
                held = run(scenario, backend_factory=HeldShieldBackend, after_terminal_ticks=1)
                for result in (ordinary, held):
                    self.assertEqual(result.outcome, "success",
                                     (result.reason, result.ticks, result.final_position))
                    self.assertEqual(result.violations, [])
                self.assertGreater(held.ticks, ordinary.ticks * 3)
                self.assertLess(held.ticks, ordinary.ticks * 6)
                self.assertFalse(any(row["applied_movement"]["sprint"] for row in held.trace))
