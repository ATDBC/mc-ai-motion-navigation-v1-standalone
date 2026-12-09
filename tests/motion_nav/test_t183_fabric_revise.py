"""D151 Fabric revision probe: fake worker ports and observations, no game."""
from contextlib import redirect_stderr
import io
import json
import math
import os
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from mc2p.motion_nav.ground_modes import MovementMode
from mc2p.motion_nav.planner_worker import PlannerWorkerPort, PlanningSubmissionStatus
from scripts import d138_continuity_fabric_runtime as probe
from scripts import run_action_continuity_fabric as launcher
from tests.sim.continuity_courses import all_courses, long_jump_courses, sprint_courses


class D151RevisionOptionsTests(unittest.TestCase):
    def test_repeated_specs_preserve_order_and_clear_stale_environment(self):
        specs = ['90:14', '180:0', '90:14']
        with patch.dict(os.environ, {}, clear=True), \
                patch.object(launcher, 'launcher_main', return_value=0) as launch:
            options = ['--d138', '--timeout-seconds', '600']
            for spec in specs:
                options += ['--d151-revise', spec]
            self.assertEqual(launcher.main(options), 0)
            self.assertEqual(json.loads(os.environ['MC2P_D151_REVISIONS']), specs)
            self.assertEqual([item['spec'] for item in probe.selected_revisions()], specs)
            launch.assert_called_once_with(['--r25-planning-information-probe', '--timeout-seconds', '600'])
            launcher.main(['--d138'])
            self.assertNotIn('MC2P_D151_REVISIONS', os.environ)
            launcher.main([])
            self.assertNotIn('MC2P_D151_REVISIONS', os.environ)

    def test_angles_and_nonnegative_delays(self):
        for angle in (90, 180):
            for delay in (0, 1, 14):
                spec = f'{angle}:{delay}'
                self.assertEqual(probe.parse_d151_revise(spec),
                                 dict(spec=spec, angle=angle, delay=delay))

    def test_invalid_and_conflicting_options_never_launch(self):
        invalid = ['90', '90:1:extra', '0:1', '270:1', '90:-1', '90:1.5',
                   '90:', '90:１', '90:abc', '090:1']
        cases = [['--d138', '--d151-revise', spec] for spec in invalid]
        cases += [['--d151-revise', '90:0'],
                  ['--d138', '--d138-course', 'flat', '--d151-revise', '90:0'],
                  ['--d138', '--d142-push', 'flat:0:damage:back', '--d151-revise', '90:0']]
        for options in cases:
            with self.subTest(options=options), patch.object(launcher, 'launcher_main') as launch, \
                    redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as error:
                    launcher.main(options)
                self.assertEqual(error.exception.code, 2)
                launch.assert_not_called()

    def test_runtime_conflicts_rejected_before_worker_construction(self):
        cases = [{'MC2P_D151_REVISIONS': '{}'},
                 {'MC2P_D151_REVISIONS': '["90:0"]', 'MC2P_D138_COURSES': '["flat"]'},
                 {'MC2P_D151_REVISIONS': '["90:0"]', 'MC2P_D142_PUSHES': '["flat:0:damage:back"]'}]
        for environment in cases:
            with self.subTest(environment=environment), patch.dict(os.environ, environment, clear=True):
                with self.assertRaises(ValueError):
                    probe.selected_revisions()


class D151RevisionFixtureTests(unittest.TestCase):
    def test_independent_field_has_requested_extent_and_is_not_a_frozen_course(self):
        course = probe.d151_revision_course()
        self.assertEqual(course.name, 'revise-field')
        self.assertEqual(course.start, (.5, 64., .5))
        self.assertEqual(course.goal, (.5, 64., 28.5))
        self.assertEqual(dict(course.heights),
                         {(x, z): 63 for x in range(-14, 15) for z in range(-4, 31)})
        self.assertNotIn(course.name, {item.name for item in all_courses() + sprint_courses()})
        self.assertNotIn(course.name, probe._FROZEN_FIXTURE_NAMES)

    def test_commands_and_known_map_cover_field_margin_with_legal_fill_sizes(self):
        course = probe.d151_revision_course()
        known = probe.known_course_fixture(course)
        commands = probe.course_fixture_commands(known)
        self.assertEqual(commands[0], 'forceload add -24 -14 24 40')
        for command in known['commands']:
            fields = command.split()
            x0, y0, z0, x1, y1, z1 = map(int, fields[1:7])
            self.assertLessEqual((x1-x0+1)*(y1-y0+1)*(z1-z0+1), 32768)
        facts = set(known['air']) | set(known['blocks'])
        self.assertTrue(all((x, y, z) in facts
            for x in range(-24, 25) for z in range(-14, 41) for y in range(99, 103)))
        for x, z in course.heights:
            self.assertIn((x, 99, z), known['blocks'])
            self.assertIn((x, 100, z), known['air'])
        original = next(item for item in all_courses() if item.name == 'flat')
        self.assertEqual(probe.course_fixture_commands(probe.known_course_fixture(original))[0],
                         'forceload add -16 -16 16 16')

    def test_new_goal_uses_observed_position_and_keeps_fabric_height(self):
        self.assertEqual(probe.d151_revision_goal((.75, 100., 11.25), 180), (.75, 100., 2.25))
        self.assertEqual(probe.d151_revision_goal((.75, 100., 11.25), 90), (10.75, 100., 11.25))


class T184RevisionTerrainTests(unittest.TestCase):
    def test_scene_specs_launch_and_preserve_flat_parse_contract(self):
        specs = [f'90:14:{scene}' for scene in sorted(probe.D151_REVISION_SCENES)]
        with patch.dict(os.environ, {}, clear=True), \
                patch.object(launcher, 'launcher_main', return_value=0) as launch:
            options = ['--d138']
            for spec in specs:
                options += ['--d151-revise', spec]
            self.assertEqual(launcher.main(options), 0)
            revisions = probe.selected_revisions()
            self.assertEqual([item['spec'] for item in revisions], specs)
            self.assertEqual([item['scene'] for item in revisions], sorted(probe.D151_REVISION_SCENES))
            launch.assert_called_once_with(['--r25-planning-information-probe'])
        for spec in ('90:14:', '90:14:flat', '90:14:air-gap:extra'):
            with self.subTest(spec=spec), self.assertRaises(ValueError):
                probe.parse_d151_revise(spec)

    def test_independent_terrain_has_sprint_runup_gap_and_goal_margin(self):
        existing = {item.name for item in all_courses() + long_jump_courses() + sprint_courses()}
        for scene in sorted(probe.D151_REVISION_SCENES):
            with self.subTest(scene=scene):
                course = probe.d151_revision_course(scene)
                self.assertNotIn(course.name, existing | probe._FROZEN_FIXTURE_NAMES)
                self.assertEqual(course.start, (.5, 64., .5))
                self.assertTrue(all(course.heights[0, z] == 63 for z in range(-14, 18)))
                if scene == 'edge-drop':
                    self.assertEqual(course.heights[0, 18], 60)
                    self.assertEqual(course.goal, (.5, 61., 42.5))
                else:
                    landing_start = 19 if scene == 'edge-jumpgap' else 21
                    self.assertTrue(all((0, z) not in course.heights for z in range(18, landing_start)))
                    self.assertEqual(course.heights[0, landing_start], 63)
                    self.assertEqual(course.goal, (.5, 64., 42.5))
                self.assertEqual(course.heights[14, 48], 60 if scene == 'edge-drop' else 63)

    def test_new_courses_forceload_all_fixture_commands_with_legal_fill_sizes(self):
        for scene in sorted(probe.D151_REVISION_SCENES):
            with self.subTest(scene=scene):
                known = probe.known_course_fixture(probe.d151_revision_course(scene))
                self.assertEqual(known['forceload_bounds'], (-24, -24, 24, 58))
                self.assertEqual(probe.course_fixture_commands(known)[0], 'forceload add -24 -24 24 58')
                for row in known['server_rows']:
                    self.assertTrue(-24 <= row['low'][0] <= row['high'][0] <= 24)
                    self.assertTrue(-24 <= row['low'][2] <= row['high'][2] <= 58)
                    self.assertLessEqual(math.prod(b-a+1 for a, b in zip(row['low'], row['high'])), 32768)
                self.assertIn((8, 96 if scene == 'edge-drop' else 99, 23), known['blocks'])
                self.assertIn((0, 99, 6), known['blocks'])

    def test_air_revision_triggers_on_first_observed_off_ground_frame(self):
        course = probe.d151_revision_course('air-gap')
        grounded = SimpleNamespace(position=(.5, 100., 16.5), is_on_ground=True)
        airborne = SimpleNamespace(position=(.5, 100.4, 16.8), is_on_ground=False)
        later = SimpleNamespace(position=(.5, 101., 17.2), is_on_ground=False)
        self.assertFalse(probe.d151_revision_ready(grounded, course, 'air-gap'))
        self.assertTrue(probe.d151_revision_ready(airborne, course, 'air-gap', grounded))
        self.assertFalse(probe.d151_revision_ready(later, course, 'air-gap', airborne))
        self.assertEqual(probe.d151_revision_goal(airborne.position, 90, 'air-gap'), (8.5, 100., 23.5))
        self.assertEqual(probe.d151_revision_goal(airborne.position, 180, 'air-gap'), (8.5, 100., 23.5))

    def test_edge_revision_uses_grounded_three_block_boundary_and_ignores_angle(self):
        for scene in ('edge-longjump', 'edge-jumpgap', 'edge-drop'):
            course = probe.d151_revision_course(scene)
            with self.subTest(scene=scene):
                for z, on_ground, ready in ((14.99, True, False), (15., True, True),
                                            (16.5, False, False), (18.1, True, False)):
                    body = SimpleNamespace(position=(.75, 100., z), is_on_ground=on_ground)
                    self.assertEqual(probe.d151_revision_ready(body, course, scene), ready)
                for angle in (90, 180):
                    self.assertEqual(probe.d151_revision_goal((.75, 100., 15.), angle, scene),
                                     (.75, 100., 6.))
        flat = probe.d151_revision_course()
        self.assertFalse(probe.d151_revision_ready(SimpleNamespace(position=(.5, 100., 10.49)), flat))
        self.assertTrue(probe.d151_revision_ready(SimpleNamespace(position=(.5, 100., 10.5)), flat))

    def test_analysis_lists_observed_takeoffs_after_revision_and_final_surface(self):
        rows = [dict(phase='initial', movement_tick=9, position=(0., 100., 0.), on_ground=True),
                dict(phase='navigation', movement_tick=10, position=(0., 100.4, .2), on_ground=False),
                dict(phase='navigation', movement_tick=11, position=(0., 100., .4), on_ground=True),
                dict(phase='navigation', movement_tick=12, position=(0., 100.4, .6), on_ground=False),
                dict(phase='navigation', movement_tick=13, position=(0., 97., .8), on_ground=True),
                dict(phase='navigation', movement_tick=15, position=(0., 97.4, 1.), on_ground=False),
                dict(phase='navigation', movement_tick=16, position=(0., 97., 1.2), on_ground=True),
                dict(phase='cleanup', movement_tick=17, position=(0., 89., 1.2), on_ground=True),
                dict(phase='cleanup', movement_tick=18, position=(0., 89.4, 1.2), on_ground=False),
                dict(phase='cleanup', movement_tick=20, position=(0., 89., 1.2), on_ground=True),
                dict(phase='cleanup', movement_tick=22, position=(0., 89.4, 1.2), on_ground=False),
                dict(phase='cleanup', movement_tick=23, position=(0., 89., 1.2), on_ground=True)]
        trial = dict(outcome='success', reason='arrived', damage=0., final_position=(0., 89., 1.2))
        result = probe.analyze_d151_revision(rows, [dict(kind='revision', movement_tick=10)], trial)
        self.assertEqual(result['takeoffs_after_revision'], [12, 18])
        self.assertEqual(result['final_support_y'], 89.)
        navigation_only = probe.analyze_d151_revision(rows[:7], [dict(kind='revision', movement_tick=10)], trial)
        self.assertEqual(result['stop_ticks_total'], navigation_only['stop_ticks_total'])
        self.assertEqual(result['stop_unknown_intervals'], navigation_only['stop_unknown_intervals'])
        result = probe.analyze_d151_revision(rows[:9], [dict(kind='revision', movement_tick=10)], trial)
        self.assertIsNone(result['final_support_y'])


class FakePlanner:
    def __init__(self):
        self.pid = 123
        self.outstanding_identities = ()
        self.deliveries = []
        self.closed = False
        self.submissions = []
        self.status = PlanningSubmissionStatus.ACCEPTED

    def submit_surface_snapshot(self, snapshot, ground_profile, action_profiles, request, **kwargs):
        self.submissions.append((snapshot, ground_profile, action_profiles, request, kwargs))
        return self.status

    def poll_available(self):
        result, self.deliveries = tuple(self.deliveries), []
        return result

    def is_alive(self):
        return not self.closed

    def close(self):
        self.closed = True


def request(sequence, revision):
    return SimpleNamespace(request_id=f'request-{sequence}', sequence=sequence,
                           goal_revision=revision, work_identity=f'work-{sequence}')


def candidate(source):
    return SimpleNamespace(request_id=source.request_id, request_sequence=source.sequence,
                           goal_revision=source.goal_revision, work_identity=source.work_identity)


class D151RevisionDelayTests(unittest.TestCase):
    def setUp(self):
        self.worker = FakePlanner()
        self.tick = 100
        self.events = []
        self.delayed = probe.D151DelayedPlannerWorker(self.worker, lambda: self.tick, 14, self.events.append)

    def submit(self, item):
        return self.delayed.submit_surface_snapshot('snapshot', 'ground', 'actions', item,
                                                     ground_mode_profile='mode')

    def test_protocol_forwarding_and_close_borrows_the_shared_worker(self):
        self.assertIsInstance(self.delayed, PlannerWorkerPort)
        self.assertEqual(self.delayed.pid, self.worker.pid)
        self.assertTrue(self.delayed.is_alive())
        item = request(1, 1)
        self.assertIs(self.submit(item), PlanningSubmissionStatus.ACCEPTED)
        self.assertEqual(self.worker.submissions[-1],
                         ('snapshot', 'ground', 'actions', item, {'ground_mode_profile': 'mode'}))
        self.delayed.close()
        self.assertFalse(self.worker.closed)

    def test_initial_route_and_its_retry_are_never_delayed(self):
        first, retry = request(1, 1), request(2, 1)
        for item in (first, retry):
            self.submit(item)
            result = candidate(item)
            self.worker.deliveries = [result]
            self.assertEqual(self.delayed.poll_available(), (result,))
        self.assertEqual([event['due_movement_tick'] for event in self.events if event['kind']=='planner_submit'],
                         [100, 100])

    def test_revised_result_held_until_submission_tick_plus_delay(self):
        item = request(2, 2)
        self.submit(item)
        result = candidate(item)
        self.worker.deliveries = [result]
        self.assertEqual(self.delayed.poll_available(), ())
        self.assertEqual(self.delayed.outstanding_identities, ('work-2',))
        self.tick = 113
        self.assertEqual(self.delayed.poll_available(), ())
        self.tick = 114
        self.assertEqual(self.delayed.poll_available(), (result,))
        self.assertEqual(self.delayed.poll_available(), ())

    def test_worker_must_really_deliver_result_even_after_delay_elapsed(self):
        item = request(2, 2)
        self.submit(item)
        self.tick = 130
        self.assertEqual(self.delayed.poll_available(), ())
        result = candidate(item)
        self.worker.deliveries = [result]
        self.assertIs(self.delayed.poll_latest(), result)
        self.assertIsNone(self.delayed.poll_latest())

    def test_held_revision_does_not_block_a_ready_initial_result(self):
        revised, first = request(2, 2), request(1, 1)
        self.submit(revised)
        self.submit(first)
        early, late = candidate(first), candidate(revised)
        self.worker.deliveries = [late, early]
        self.assertEqual(self.delayed.poll_available(), (early,))
        self.tick += 14
        self.assertEqual(self.delayed.poll_available(), (late,))

    def test_busy_submission_has_no_fake_accepted_submission_event(self):
        self.worker.status = PlanningSubmissionStatus.BUSY
        self.assertIs(self.submit(request(2, 2)), PlanningSubmissionStatus.BUSY)
        self.assertEqual(self.events, [])


class D151RevisionEvidenceTests(unittest.TestCase):
    def test_selector_observer_preserves_arguments_result_and_body_evidence(self):
        body = SimpleNamespace(movement_tick_id=25, sequence_id=40, position=(1.,100.,12.),
                               velocity_blocks_per_second=(0.,0.,5.), is_on_ground=True)
        frame = SimpleNamespace(body=body)
        route = SimpleNamespace(goal_revision=2)
        result = SimpleNamespace(path_index=0, following=SimpleNamespace(position=(1.,100.,8.)), length_blocks=4.)
        original = Mock(return_value=result)
        events = []
        observed = probe.observe_d151_selector(original, events.append)
        with patch.object(probe, 'observed_ground_mode', return_value=MovementMode.SPRINT):
            self.assertIs(observed(route, frame, preserve=True), result)
        original.assert_called_once_with(route, frame, preserve=True)
        self.assertEqual(events[0]['mode'], 'sprint')
        self.assertEqual(events[0]['movement_tick'], 25)
        self.assertEqual(events[0]['selected_node'], [1.,100.,8.])
        self.assertEqual(events[0]['path_index'], 0)
        self.assertTrue(events[0]['success'])

    def test_first_effective_input_and_stop_count_do_not_invent_skipped_ticks(self):
        rows = [dict(phase='initial', movement_tick=9, position=(0.,100.,0.)),
                dict(phase='navigation', movement_tick=10, position=(0.,100.,0.)),
                dict(phase='navigation', movement_tick=11, position=(0.,100.,.004)),
                dict(phase='navigation', movement_tick=14, position=(0.,100.,.004)),
                dict(phase='navigation', movement_tick=15, position=(0.,100.,.2)),
                dict(phase='cleanup', movement_tick=16, position=(0.,100.,.2))]
        events = [dict(kind='revision', movement_tick=10),
                  dict(kind='route_accepted', movement_tick=13, prepare_ns=123),
                  dict(kind='new_route_input', movement_tick=14)]
        trial = dict(outcome='success',reason='arrived',damage=0.,final_position=(0.,100.,.2))
        result = probe.analyze_d151_revision(rows, events, trial)
        self.assertEqual(result['first_new_input_tick'], 14)
        self.assertEqual(result['handoff_ticks'], 4)
        self.assertEqual(result['stopped_movement_ticks'], [10,11])
        self.assertEqual(result['stop_ticks_total'], 2)
        self.assertEqual(result['stop_unknown_intervals'], [[12,14]])
        self.assertEqual(result['acceptance_frames'][0]['prepare_ns'], 123)


if __name__ == '__main__':
    unittest.main()
