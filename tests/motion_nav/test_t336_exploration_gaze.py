"""Exploration owns the view only while it has an observation target."""

from dataclasses import replace
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts import observation_v3
from mc2p.skills.exploration_driver import ExplorationDriver
from mc2p.skills.exploration_step import ExplorationStep
from scripts.exploration_gauge import load_scene
from tests.motion_nav import test_t190b_exploration_driver as exploration_fixtures
from tests.sim.explore_runner import run_exploration


def run_native_vision_gaze(name):
    scene, start, goal, yaw, *_ = load_scene(name)
    gaze = {}
    original_look_target = ExplorationDriver._look_target
    original_control = ExplorationStep.control

    def look_target(explorer, cells, *, target=None):
        gaze["no_target"] = not cells and (target is None or not explorer._view.direct)
        gaze["leveling"] = gaze["no_target"] and target is not None
        return original_look_target(explorer, cells, target=target)

    def control(step, *args, **kwargs):
        outcome = original_control(step, *args, **kwargs)
        gaze["path"] = outcome.control_path
        return outcome

    def capture(row):
        row.update(gaze)
        gaze.clear()

    with (patch.object(observation_v3, "SIM_FULL_VIEW_AIR", True),
          patch.object(ExplorationDriver, "_look_target", look_target),
          patch.object(ExplorationStep, "control", control)):
        return run_exploration(scene, start, goal, yaw_degrees=yaw,
                               add_floor=False, trace_sink=capture)


def backward_gaze(row):
    if not row.get("no_target") or row["displacement"] <= 1e-6:
        return False
    dx = row["position"][0] - row["pre_position"][0]
    dz = row["position"][2] - row["pre_position"][2]
    heading = math.atan2(-dx, dz)
    angle = (row["yaw_radians"] - heading + math.pi) % math.tau - math.pi
    return abs(angle) > math.radians(120)


class ExplorationGazeTests(unittest.TestCase):
    def test_passed_prefix_point_releases_exploration_look(self):
        explorer, navigation, _ = exploration_fixtures.ExplorationLookTests().moving_explorer(
            position=(12.5, 64., .5), yaw=-90.)
        deadline = 2_000_000_000
        explicit_aim = explorer._look_target((), target=(15.5, 64., .5))
        explorer._control(None, deadline, explicit_aim)
        source = explorer._look_source
        self.assertIsNotNone(source)
        navigation.runtime.control_frame.reset_mock()
        navigation.prepare_proposals.reset_mock()

        explorer.tick(None, deadline)

        self.assertEqual(explorer._current_position, (9.5, 64., .5))
        self.assertIsNone(explorer._look_target(()))
        self.assertEqual(explorer._step._control_path, "no_look")
        self.assertIsNone(explorer._look_source)
        navigation.runtime.cancel_source.assert_called_once_with(source.source_id)
        navigation.runtime.unregister_ordered_source.assert_called_once_with(source)
        navigation.runtime.control_frame.assert_not_called()
        navigation.prepare_proposals.assert_not_called()
        navigation.tick.assert_called_once_with(None, deadline)

    def test_question_cells_take_priority_and_direct_goal_is_level(self):
        explorer, navigation, _ = exploration_fixtures.ExplorationLookTests().moving_explorer(
            goal_reachable=True, pitch=25.)
        deadline = 2_000_000_000
        explorer.tick(None, deadline)
        look = navigation.runtime.control_frame.call_args.kwargs["proposals"][0].intents[0].intent.look
        self.assertAlmostEqual(look.yaw_delta_degrees, -36.)
        self.assertAlmostEqual(look.pitch_delta_degrees, -25.)

        decisions = explorer._decisions
        frame = navigation.session.ingest.return_value
        cells = ((2, 60, 4), (4, 62, 6))
        with patch.object(decisions, "_route_questions", return_value=cells):
            questions, target = decisions.look_request(frame, (), ())
            self.assertEqual(target, (15.5, 64., .5))
            self.assertEqual(explorer._look_target(questions, target=target), (3.5, 61.5, 5.5))

            decisions._drop_observation = SimpleNamespace(cells=cells)
            questions, target = decisions.look_request(frame, (), ())
            self.assertEqual(questions, cells)
            self.assertIsNone(target)
            self.assertEqual(explorer._look_target(questions, target=target), (3.5, 61.5, 5.5))

    def test_near_explicit_target_keeps_yaw_and_levels_pitch(self):
        explorer, navigation, _ = exploration_fixtures.ExplorationLookTests().moving_explorer(
            position=(4.5, 64., .5), yaw=-90., pitch=25.)
        aim = explorer._look_target((), target=(4., 60., .5))
        explorer._control(None, 2_000_000_000, aim)
        look = navigation.runtime.control_frame.call_args.kwargs["proposals"][0].intents[0].intent.look
        self.assertAlmostEqual(look.yaw_delta_degrees, 0.)
        self.assertAlmostEqual(look.pitch_delta_degrees, -25.)

    def test_steep_pitch_uses_a_nearby_forward_point_on_a_folded_prefix(self):
        explorer, navigation, _ = exploration_fixtures.ExplorationLookTests().moving_explorer(
            position=(4.5, 64., .5), yaw=-90., pitch=50.)
        deadline = 2_000_000_000
        explorer.tick(None, deadline)
        decisions = explorer._decisions
        decisions._suggested_route = replace(decisions._suggested_route, known=(
            (.5, 64., .5), (9.5, 64., .5), (9.5, 64., 2.5), (.5, 64., 2.5)))
        frame = navigation.session.ingest.return_value
        cells, target = decisions.look_request(frame, (), ())
        self.assertEqual(cells, ())
        self.assertEqual(target, (5.5, 64., .5))
        explorer._control(None, deadline, explorer._look_target(cells, target=target))
        look = navigation.runtime.control_frame.call_args.kwargs["proposals"][0].intents[0].intent.look
        self.assertAlmostEqual(look.yaw_delta_degrees, 0.)
        self.assertAlmostEqual(look.pitch_delta_degrees, -36.)

        frame.body.position = (4.5, 64., -3.5)
        self.assertEqual(decisions.look_request(frame, (), ()), ((), None))

    def test_native_vision_ridge_does_not_look_back_without_a_target(self):
        result = run_native_vision_gaze("d169-ridge-over-start-goal")
        samples = result.trace
        self.assertEqual(result.result, "arrived", (result.reason, result.final_position))
        self.assertTrue(samples[-1]["released"])
        self.assertTrue(any(row.get("path") == "no_look" and row["displacement"] > 1e-6
                            for row in samples))
        self.assertEqual([row["loop_tick"] for row in samples if backward_gaze(row)], [])
        self.assertTrue(all(row["damage"] == 0. for row in samples))
        self.assertTrue(all(row["navigation_contract_violation"] is None for row in samples))
