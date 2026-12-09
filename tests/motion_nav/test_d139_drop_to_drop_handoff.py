"""D139：落点取证完成后，前一空中动作仍由执行器确认完成。"""
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.motion_nav.actions.registry import action_spec
from mc2p.motion_nav.ground_modes import NavigationUrgency
from mc2p.motion_nav.navigation_session import NavigationSession
from mc2p.motion_nav.landing_edge_probe import LandingEdgeProbe
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.runner import LatencyMotionWorker, Scenario, run


class _Captured(Exception):
    pass


class DropToDropHandoffTests(unittest.TestCase):
    def run_course(self, name, at_ready=None, *, landing_preview=True,
                   urgency=NavigationUrgency.DEFAULT):
        course = next(course for course in all_courses() if course.name == name)
        ready = []
        prepare = NavigationSession._prepare_route_action

        def observe_ready(session, frame, deadline_ns):
            probe = session._edge_probe
            if probe is not None and probe.ready:
                ready.append((frame.body.movement_tick_id,
                              session._executor.action_index, probe.action_index))
                if at_ready is not None:
                    at_ready(session, frame, deadline_ns, prepare)
                    raise _Captured
            return prepare(session, frame, deadline_ns)

        # Exercise the strict drop handoff when no continuous traversal was proved.
        with (patch.object(NavigationSession, '_prepare_route_action', observe_ready),
              patch('mc2p.motion_nav.actions.controlled_drop.prove_low_descent', return_value=None)):
            result = run(Scenario(name, course_scene(course), course.start, course.goal,
                                  yaw_degrees=course.yaw_degrees, max_ticks=600,
                                  damage_points=course.damage_budget,
                                  landing_preview=landing_preview, require_landing_sight=True),
                         motion_factory=LatencyMotionWorker, urgency=urgency)
        return result, ready

    def test_observed_second_drop_starts_after_the_first_drop_completes(self):
        result, ready = self.run_course('hill-descent')
        first_drop_ready = [tick for tick, current, following in ready
                            if current == 1 and following == 2]
        self.assertTrue(first_drop_ready, ready)
        second_drop_movement = [row['movement_tick'] for row in result.trace
                                if row.get('action_index') == 2
                                and row.get('sampled_input', {}).get('forward')]
        self.assertTrue(second_drop_movement, result.reason)
        self.assertGreater(second_drop_movement[0], first_drop_ready[0])
        self.assertNotEqual(result.reason, 'edge_probe_acquisition_timeout')

    def test_walk_to_observed_drop_keeps_the_existing_entry_path(self):
        # Exercises the edge-probe fallback; landing preview would supply ordinary evidence first.
        from mc2p.motion_nav import motion_coordination
        build_request = motion_coordination._planned_air_transition_request

        def legacy_request(*args, **kwargs):
            request, reason = build_request(*args, **kwargs)
            return replace(request, walk_off_first_all_drop_heights=False), reason

        # Keep the historical entry timing while testing the observation path.
        with patch.object(motion_coordination, "_planned_air_transition_request", legacy_request):
            result, ready = self.run_course('drop-2', landing_preview=False,
                                            urgency=NavigationUrgency.UNHURRIED)
        self.assertIn((39, 0, 1), ready)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertEqual(result.damage, 0.)
        # T122 compared this exact preview-disabled configuration against HEAD
        # with synchronous takeoff enabled: both preserve the same 121 ticks.
        self.assertEqual(result.ticks, 121)

    def test_default_preview_finishes_walk_to_drop_without_a_probe(self):
        created = []
        initialize = LandingEdgeProbe.__post_init__

        def capture(probe):
            initialize(probe)
            created.append(probe.landing_cell)

        with patch.object(LandingEdgeProbe, '__post_init__', capture):
            result, ready = self.run_course('drop-2')

        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertEqual(result.damage, 0.)
        self.assertEqual(result.violations, [])
        self.assertEqual(created, [])
        self.assertEqual(ready, [])

    def assert_unfinished_drop_stays_current(self, *, airborne):
        def check(session, frame, deadline_ns, prepare_action):
            executor = session._executor
            self.assertEqual(executor.action_index, 1)
            # 使用真实控制器和输入记录，只改变当前身体观察：尚在空中，
            # 或仍在上一层支撑上（不满足当前下落的出口）。
            position = (.5, 71.2, 3.5) if airborne else (.5, 72., 4.5)
            offset = tuple(new - old for new, old in zip(position, frame.body.position))
            frame = replace(frame, body=replace(frame.body, position=position,
                                                body_box=frame.body.body_box.moved(*offset),
                                                is_on_ground=not airborne))
            self.assertFalse(action_spec(executor.route.actions[1]).completed(
                executor.route.actions[1], frame))
            anchor = replace(session._control_anchor,
                             physics_state=replace(session._control_anchor.physics_state,
                                                   position=position, on_ground=not airborne))
            prepare = prepare_action(session, frame, deadline_ns)
            if prepare is None:
                executor.decide(frame, state_anchor=anchor,
                                input_ledger=session._control_ledger)
            self.assertEqual(executor.action_index, 1)
            self.assertIsNone(executor.pending_action_boundary_index)

        with self.assertRaises(_Captured):
            self.run_course('hill-descent', at_ready=check)

    def test_ready_probe_cannot_advance_an_airborne_drop(self):
        self.assert_unfinished_drop_stays_current(airborne=True)

    def test_ready_probe_cannot_advance_a_drop_without_its_exit(self):
        self.assert_unfinished_drop_stays_current(airborne=False)


if __name__ == '__main__':
    unittest.main()
