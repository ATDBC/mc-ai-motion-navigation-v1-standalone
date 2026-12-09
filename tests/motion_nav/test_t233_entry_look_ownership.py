"""Strict successor entry keeps the optional exploration view from oscillating."""
from dataclasses import replace
import math
from types import SimpleNamespace
import unittest

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.motion_nav.actions.walk import FixedRouteController
from mc2p.motion_nav.action_route import JumpGapSegment, WalkSegment
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.skills.exploration_driver import ExplorationDriver
from tests.motion_nav.test_fixed_route_walk import FlatFixture, profile
from tests.sim.backend import Scene
from tests.sim.runner import Scenario, run
from tests.sim.transport import production_transport


class EntryLookOwnershipTests(unittest.TestCase):
    def test_entry_distance_and_required_heading_own_view_even_when_aligned(self):
        controller = FixedRouteController(profile())
        current = FlatFixture().frame(0, PlanarBodyState(.5, .5, 0., 0., 0.))
        radius = controller.config.lookahead_max_blocks
        for distance, required, yaw, expected in (
            (0., 0., 0., True),
            (radius, 0., 0., True),
            (radius, 0., math.radians(10.), True),
            (radius + .001, 0., 0., False),
            (radius + .001, 0., math.radians(10.), False),
            (0., None, 0., False),
        ):
            with self.subTest(distance=distance, required=required, yaw=yaw):
                frame = replace(current, body=replace(current.body, yaw_radians=yaw))
                successor = SimpleNamespace(entry_window=SimpleNamespace(
                    reference_point=(.5, 100., .5 + distance),
                    required_yaw_radians=required, maximum_yaw_error_radians=.01))
                self.assertEqual(controller.successor_requires_route_look(frame, successor), expected)
        self.assertFalse(controller.successor_requires_route_look(current, None))
        self.assertFalse(controller.successor_requires_route_look(
            current, SimpleNamespace(entry_window=None)))

    def test_exploration_preferred_ten_degree_view_stays_aligned_before_gap_and_jumps(self):
        floor = {(x, 63, z): 'minecraft:stone'
                 for x in range(-2, 3) for z in range(-2, 16) if z != 8}
        scenario = Scenario('t233-preferred-gap',
            Scene(floor, ((-2, 2), (60, 70), (-2, 15))),
            (.5, 64., .5), (.5, 64., 13.5), max_ticks=250)
        explorer = None
        approach = []
        preferred_yaws = []

        def control(context):
            nonlocal explorer
            if explorer is None:
                explorer = ExplorationDriver(context.driver, task_id='t233-explore',
                    goal_id='t233-goal', goal=context.goal_state,
                    profiles=context.session.profiles, clock_ns=lambda: context.clock[0])
                self.addCleanup(explorer.close)
            x, y, z = context.backend.state.position
            preferred_yaw = -math.radians(10.)
            # Exercise the real exploration look producer, preferred arbitration,
            # runtime input exit and calculator feedback on the navigation chain.
            own = context.driver.runtime.observation.self_state.value
            aim = (x - 10. * math.sin(preferred_yaw),
                   y + own.eye_height_blocks, z + 10. * math.cos(preferred_yaw))
            executor = context.session._executor
            if executor is not None:
                index = executor.action_index
                actions = executor.route.actions
                if (0 <= index < len(actions) - 1
                        and isinstance(actions[index], WalkSegment)
                        and isinstance(actions[index + 1], JumpGapSegment)):
                    window = actions[index + 1].entry_window
                    controller = executor._controller
                    if math.hypot(x - window.reference_point[0],
                                  z - window.reference_point[2]) <= controller.config.lookahead_max_blocks:
                        approach.append((context.backend.movement_tick,
                                         window.required_yaw_radians))
            explorer._control(BehaviorProfileV0(), context.clock[0] + 500_000_000, aim)
            preferred_yaws.append(context.backend.state.yaw_radians)
            return ()

        result = run(scenario, transport=production_transport, control_step=control)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertEqual(result.damage, 0.)
        self.assertFalse(result.violations)
        jumps = [row for row in result.trace if row['applied_movement']['jump']]
        self.assertTrue(jumps, 'the JumpGap must execute')
        self.assertGreaterEqual(len(approach), 3, 'exercise consecutive Walk approach frames')
        rows = {row['movement_tick']: row for row in result.trace}
        errors = []
        for tick, required in approach:
            row = rows[tick + 1]
            errors.append(abs(math.atan2(math.sin(row['yaw_radians'] - required),
                                         math.cos(row['yaw_radians'] - required))))
        self.assertTrue(all(error < 1.e-8 for error in errors), errors)
        self.assertTrue(any(abs(yaw + math.radians(10.)) < 1.e-8 for yaw in preferred_yaws),
                        'the preferred exploration view must be accepted away from entry')


if __name__ == '__main__':
    unittest.main()
