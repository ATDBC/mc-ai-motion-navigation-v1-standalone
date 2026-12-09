"""Information records do not select routes or replace active movement."""
from types import SimpleNamespace
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.world_model import CellKnowledge
from tests.motion_nav import test_t190b_exploration_driver as fixtures



class ExplorationGoalSegmentTests(unittest.TestCase):
    def explorer(self, **kwargs):
        explorer, navigation, current, best = fixtures.ExplorationHoldTests().explorer(**kwargs)
        frame = navigation.session.ingest.return_value
        missing = (4, 65, 2)
        view = replace(explorer._decisions._search.view, questions=((missing, best),))
        explorer._decisions._search.view = view
        explorer._decisions._search.observe.return_value = view
        frame.world.cell = lambda p: SimpleNamespace(knowledge=CellKnowledge.UNKNOWN
            if p == missing else CellKnowledge.AIR)
        return explorer, navigation, frame, current, best, missing

    def test_answered_information_does_not_select_another_distant_movement_goal(self):
        explorer, navigation, _, current, _, _ = self.explorer()
        explorer._decisions._information = current, ((9, 65, 1),)
        explorer.tick(None, 2_000_000_000)
        advice = navigation.update_route_advice.call_args.kwargs
        self.assertFalse(advice["reaches_destination"])
        self.assertIs(navigation.goal, explorer.goal)
        navigation.replace_goal.assert_not_called()

    def test_finished_information_keeps_destination_while_navigation_owns_prefix(self):
        explorer,navigation,_,current,_,_=self.explorer()
        explorer._decisions._information=current,((9,65,1),)
        explorer.tick(None,2_000_000_000)
        self.assertEqual(navigation.update_route_advice.call_args.args, ("hold-goal", 1))
        self.assertEqual(navigation.update_route_advice.call_args.kwargs["points"][-1],
                         (9.5, 64., .5))
        navigation.replace_goal.assert_not_called()


    def test_information_cache_does_not_add_air_requests_or_change_look(self):
        explorer, navigation, frame, current, _, _ = self.explorer()
        frozen = (9, 65, 1)
        live = (9, 65, 2)
        frame.world.cell = lambda p: SimpleNamespace(knowledge=CellKnowledge.UNKNOWN)
        view = replace(explorer._decisions._search.view, questions=((live, current),))
        explorer._decisions._search.observe.return_value = view
        explorer._decisions._information = current, (frozen,)
        explorer.tick(None, 2_000_000_000)
        self.assertEqual(explorer._request_air.call_args.args[2], ())
        self.assertEqual(explorer._control.call_args.args[2], (9.5, 65.5, 2.5))


    def test_final_destination_remains_stable_during_navigation_prefixes(self):
        explorer, navigation, _, current, best, _ = self.explorer(goal_reachable=True)
        explorer._decisions._current = explorer._decisions._submitted = 'G'
        explorer._decisions._current_position = explorer._decisions._submitted_position = explorer._decisions._goal_position
        explorer.tick(None, 2_000_000_000)
        self.assertEqual(explorer._decisions._current, 'G')
        navigation.replace_goal.assert_not_called()

    def test_exploration_does_not_own_execution_boundary(self):
        explorer,navigation,_,current,_,_=self.explorer()
        explorer.tick(None,2_000_000_000)
        self.assertFalse(hasattr(explorer,"_segment_boundary"))
        self.assertIsNone(explorer._decisions._current)
        self.assertTrue(navigation.update_route_advice.called)
        navigation.replace_goal.assert_not_called()

    def test_simulation_records_information_choices_before_the_next_observation(self):
        from mc2p.skills.exploration_driver import ExplorationDriver
        from tests.sim.backend import Scene
        from tests.sim.explore_runner import run_exploration
        from tests.sim.native_vision import NativeVisionBackend

        expected, previous = [], [None]
        original = ExplorationDriver._control

        def capture(explorer, *args, **kwargs):
            information = explorer._decisions._information
            origin = (None if information is None else
                      (information[0], explorer._decisions._current_position, information[1]))
            if origin is not None and origin != previous[0]:
                tick = explorer.navigation.session.ingest(
                    explorer.navigation.runtime.observation).body.movement_tick_id
                expected.append((tick, origin[1]))
            previous[0] = origin
            return original(explorer, *args, **kwargs)

        scene = Scene({(x,63,z): 'minecraft:stone' for x in range(40) for z in range(5)},
                      ((0,39),(63,68),(0,4)))
        with patch.object(ExplorationDriver, '_control', capture):
            result = run_exploration(scene, (.5,64.,.5), (37.5,64.,.5),
                                     max_ticks=24, backend_factory=NativeVisionBackend)
        self.assertTrue(expected)
        self.assertEqual([(e['tick'], e['position']) for e in result.exploration_targets
                          if e['status'] == 'selected'], expected)


if __name__ == '__main__':
    unittest.main()
