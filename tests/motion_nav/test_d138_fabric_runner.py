"""D138 Fabric runner checks; no game process or network connection is created."""
from contextlib import redirect_stderr
import io
import json
import math
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts.action_receipt import ClientInputApplicationV1
from mc2p.motion_nav.async_work import (
    AsyncAdmissionDisposition, AsyncAdmissionRecord, AsyncComputationScope,
    AsyncOwnerDiagnostics, AsyncWorkEvent, AsyncWorkIdentity, AsyncWorkKind, AsyncWorkWindow,
)
from mc2p.motion_nav.planning_coordinator import PlanningCoordinator
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.motion_nav.world_model import (
    BlockGeometry, COLLISION_OWNER_BELOW_REACH_CELLS, ObservationStamp,
    WorldKnowledge, WorldSessionId,
)
from scripts import d138_continuity_fabric_runtime as probe
from scripts import run_action_continuity_fabric as launcher
from scripts.d138_continuity_baseline import continuity_metrics
from tests.sim.continuity_courses import all_courses, course_scene


def sample(tick, sequence, **values):
    return dict(movement_tick_id=tick, request_sequence_id=sequence, state='default_active',
                forward=values.get('forward', 1.), strafe=0., jump=values.get('jump', False),
                sneak=False, sprint=False)


def row(tick, **values):
    result = dict(phase='navigation', movement_tick=tick, position=[.5, 100., float(tick)],
                  velocity=[0., 0., 2.], on_ground=True, pose='standing',
                  source_bound=True, controller_ids=['route'], body_control_activities=[],
                  planning_work_owned=False, action_kind='WalkSegment', controller_phase='tracking',
                  goal_satisfied=False, driver_state='running', input_samples=[sample(tick, tick)])
    result.update(values)
    return result


class D138OptionsTests(unittest.TestCase):
    def test_selection_environment_and_forwarded_launcher_options(self):
        with patch.dict(os.environ, {}, clear=True), patch.object(launcher, 'launcher_main', return_value=0) as execute:
            self.assertEqual(launcher.main(['--d138', '--d138-course', 'steps-up',
                '--d138-course', 'hill-pyramid', '--timeout-seconds', '600']), 0)
            self.assertEqual(os.environ['MC2P_D138_CONTINUITY_PROBE'], '1')
            self.assertEqual(json.loads(os.environ['MC2P_D138_COURSES']), ['steps-up', 'hill-pyramid'])
            self.assertEqual([c.name for c in probe.selected_courses()], ['steps-up', 'hill-pyramid'])
            execute.assert_called_once_with(['--r25-planning-information-probe', '--timeout-seconds', '600'])

    def test_default_runs_all_courses_and_legacy_invocation_clears_d138(self):
        with patch.dict(os.environ, {}, clear=True), patch.object(launcher, 'launcher_main', return_value=0):
            launcher.main(['--d138'])
            self.assertEqual(len(probe.selected_courses()), 17)
            self.assertEqual(os.environ['MC2P_D138_COURSES'], '[]')
            launcher.main([])
            self.assertNotIn('MC2P_D138_CONTINUITY_PROBE', os.environ)
            self.assertNotIn('MC2P_D138_COURSES', os.environ)

    def test_unknown_or_incompatible_selection_is_rejected_before_launcher(self):
        for args in (['--d138', '--d138-course', 'unknown'], ['--d138-course', 'flat'],
                     ['--d138', '--direction', '1'], ['--d138', '--start-delivery']):
            with self.subTest(args=args), patch.object(launcher, 'launcher_main') as execute, redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as raised:
                    launcher.main(args)
                self.assertEqual(raised.exception.code, 2)
                execute.assert_not_called()
        with patch.dict(os.environ, {'MC2P_D138_COURSES': '["unknown"]'}, clear=True):
            with self.assertRaises(ValueError):
                probe.selected_courses()


class D138FixtureTests(unittest.TestCase):
    def test_original_ten_fixture_hashes_remain_byte_identical(self):
        # Captured from the unmodified T35 checkout before extending courses.
        expected = {
            'flat': (
                '5d0311cc8340c9ea6e227f227188d03e8f65cd853e25076580e7af03762b52e3',
                'b0519aac4c212d7915d34d25c73a840c075712af5e9ecaac8bef9f91d3916cba'),
            'gap-walk-gap': (
                '88e101e3b75e64b54108eaebba478c4e72a915275ea1a67360319a1d36b04a8b',
                '7bc786b111fe530e2a682931954a9a22d5b8a88066c3044640dbf9f1e853181e'),
            'gap-gap-2': (
                '7206c4298deff38c2db4827eee7a8133b954d61b73a6b3103bed86acca0e280f',
                'e623d301465b13f2bf6ba7393c660920f13c07bd3d1b997b3f860e4d79ba3e10'),
            'gap-gap-1': (
                '624e7fab566328272b3e0cc11c8b5b2b0ff6f26aa4073f6cc45eae2eb9942a2c',
                'f3f179234796b706408d85139bd97e4e595a6e3895a15eaff0320cd4fa48ed51'),
            'steps-up': (
                '2910b45c9d988e579679f4f7b7aabfd996d301ce91458084e0064599b1df3da4',
                '902d7859732779cabdceb5ee11a4fdfbf56e4e66a9c21d432155375713db8215'),
            'gap-then-up': (
                '9cc2caa9de8e77580fcd3a9d2ed6f9d50b13dacea859d6c3f34e7a621bd31457',
                '3587353440f97ea46b917b19e33a5a0cc11babc85101f8412abd6df7e734a52e'),
            'up-then-gap': (
                'ef0d1d80ae9e8e4cd3eb804e02bffa3501d9e0fddae034045afa1e8478cac134',
                'e10b746982e9f15e2ac62c9787fd8af8e5bfad5bbbe25926e1058823ef7c8cfe'),
            'down-then-gap': (
                'e38424243ef7fe17f66b611e76f7511d3cdcafd1661de5152ebb3ef5cb5d191f',
                'e4606cb7361cee6730aaa47a6755fb5e7094a0e9f1ede69d6ad3906ea0ebc65d'),
            'hill-switchback': (
                'b36aea36051f62bc674104e86eccac96ab50bb4b464a85eafca683b31b137d5d',
                '68e4ebeb5f6f7e03c3f7d3de7ce44d6bb5b6dc06b565d5e256d8ec733b627c90'),
            'hill-pyramid': (
                '9401f3def44b98e1af1d14b8460b2f2bf84ca9e0be50b790b35a07ff508738db',
                '8d9202aa167d3bd4598f139fb50cf5092ca81f79a1f7709e70d33f852b37f3f1'),
        }
        self.assertEqual([c.name for c in all_courses()[:10]], list(expected))
        for course in all_courses()[:10]:
            with self.subTest(course=course.name):
                known = probe.known_course_fixture(course)
                self.assertEqual((known['rows_sha256'], known['facts_sha256']), expected[course.name])

    @staticmethod
    def expanded_bounds(course):
        profiles = probe.NavigationSessionProfiles.load(probe.ROOT / 'config/motion-navigation')
        owner = SimpleNamespace(capabilities=profiles, _planning_scope_expanded=True)
        owner._route_bounds = lambda request: PlanningCoordinator._route_bounds(owner, request)
        request = SimpleNamespace(
            start=SurfaceNodeId(math.floor(course.start[0]), math.floor(course.start[2]),
                                math.floor(course.start[1]) + 36, 0),
            goal=SurfaceNodeId(math.floor(course.goal[0]), math.floor(course.goal[2]),
                               math.floor(course.goal[1]) + 36, 0), cost_recipe=None,
            scope_columns=None)
        return PlanningCoordinator._bounds(owner, request)

    def test_switchback_expanded_snapshot_and_two_cell_vertical_margin_are_known(self):
        course = next(c for c in all_courses() if c.name == 'hill-switchback')
        known = probe.known_course_fixture(course)
        facts = set(known['air']) | set(known['blocks'])
        bounds = self.expanded_bounds(course)
        self.assertEqual((bounds.min_x, bounds.max_x, bounds.min_z, bounds.max_z), (-8, 8, -10, 13))
        self.assertEqual((bounds.min_feet_y, bounds.max_feet_y, bounds.extra_top_clearance_cells), (96, 112, 2))
        low = bounds.min_feet_y - 1 - COLLISION_OWNER_BELOW_REACH_CELLS
        high = bounds.max_feet_y + 1 + bounds.extra_top_clearance_cells
        self.assertEqual((low, high), (94, 115))
        missing = [(x, y, z)
                   for x in range(bounds.min_x, bounds.max_x + 1)
                   for y in range(low - 2, high + 3)
                   for z in range(bounds.min_z, bounds.max_z + 1)
                   if (x, y, z) not in facts]
        self.assertEqual(missing, [], 'expanded snapshot, body and top clearance must all be known')

    def check_fixture_replay(self, course):
        known = probe.known_course_fixture(course)
        replay = {}
        # Independently replay the actual commands, including overwrite order.
        for command in known['commands']:
            fields = command.split()
            self.assertEqual(fields[0], 'fill')
            x0, y0, z0, x1, y1, z1 = map(int, fields[1:7])
            self.assertLessEqual((x1-x0+1)*(y1-y0+1)*(z1-z0+1), 32768)
            for x in range(x0, x1+1):
                for y in range(y0, y1+1):
                    for z in range(z0, z1+1):
                        replay[x, y, z] = fields[7]
        actual = {p: (b.material_key + '[type=bottom]' if b.collision_kind == 'boxes'
                      else b.material_key) for p, b in known['blocks'].items()}
        actual.update({p: 'minecraft:air' for p in known['air']})
        self.assertEqual({p: actual[p] for p in known['blocks']},
                         {p: material for p, material in replay.items() if material != 'minecraft:air'})
        xs, zs = zip(*course.heights)
        bounds = self.expanded_bounds(course)
        air_low = bounds.min_feet_y - 1 - COLLISION_OWNER_BELOW_REACH_CELLS - 2
        air_high = bounds.max_feet_y + 1 + bounds.extra_top_clearance_cells + 2
        expected_air = {p for p, material in replay.items() if material == 'minecraft:air'
                        and min(xs)-10 <= p[0] <= max(xs)+10
                        and min(zs)-10 <= p[2] <= max(zs)+10
                        and air_low <= p[1] <= air_high}
        self.assertTrue(set(known['air']) == expected_air,
                        'known air must equal cleared air within the course bounds')
        self.assertTrue(all(replay[p] == material for p, material in actual.items()))
        self.assertEqual(len(known['server_rows']), len(known['commands']))
        clear_rows = [r for r in known['server_rows'] if r['phase'] == 'clear']
        if course.name in {c.name for c in all_courses()[:10]}:
            self.assertEqual(clear_rows[0]['low'], (-18, 88, -18))
            self.assertIn('fill -18 89 -18 18 89 18 minecraft:stone replace', known['commands'])
        self.assertGreaterEqual(clear_rows[-1]['high'][1], air_high)
        scene = course_scene(course)
        for (x, y, z), material in scene.solids.items():
            self.assertEqual(actual[x, y+36, z], material)
            self.assertEqual(known['blocks'][x, y+36, z], scene.geometry(material))
        return known, actual

    def test_new_course_air_covers_entire_horizontal_margin_and_expanded_snapshot(self):
        for course in all_courses()[10:]:
            with self.subTest(course=course.name):
                known = probe.known_course_fixture(course)
                xs, zs = zip(*course.heights)
                bounds = self.expanded_bounds(course)
                low = bounds.min_feet_y - 1 - COLLISION_OWNER_BELOW_REACH_CELLS - 2
                high = bounds.max_feet_y + 1 + bounds.extra_top_clearance_cells + 2
                facts = set(known['air']) | set(known['blocks'])
                self.assertTrue(all((x, y, z) in facts
                    for x in range(min(xs)-10, max(xs)+11)
                    for z in range(min(zs)-10, max(zs)+11)
                    for y in range(low, high+1)))

    def test_wide_fixture_splits_every_fill_including_floor_below_command_limit(self):
        rows = probe._fill_rows('floor', 'minecraft:stone', (-10, 89, -10), (10, 89, 1610))
        self.assertGreater(len(rows), 1)
        cells = set()
        for row in rows:
            self.assertLessEqual(math.prod(b-a+1 for a, b in zip(row['low'], row['high'])), 32768)
            cells.update((x, y, z)
                         for x in range(row['low'][0], row['high'][0]+1)
                         for y in range(row['low'][1], row['high'][1]+1)
                         for z in range(row['low'][2], row['high'][2]+1))
        self.assertEqual(cells, {(x, 89, z) for x in range(-10, 11) for z in range(-10, 1611)})

    def test_server_replay_preserves_all_solids_and_bounds_known_air_for_every_course(self):
        for course in all_courses():
            with self.subTest(course=course.name):
                self.check_fixture_replay(course)

    def test_switchback_air_includes_ten_block_margin_and_excludes_eleven(self):
        course = next(c for c in all_courses() if c.name == 'hill-switchback')
        known, actual = self.check_fixture_replay(course)
        air = set(known['air'])
        for p in ((-12, 100, 0), (14, 100, 0), (0, 100, -13), (0, 100, 17)):
            self.assertIn(p, air)
        for p in ((-13, 100, 0), (15, 100, 0), (0, 100, -14), (0, 100, 18)):
            self.assertNotIn(p, air)
        self.assertIn((0, 92, 0), air)
        self.assertNotIn((0, 91, 0), air)
        self.assertIn((0, 117, 0), air)
        self.assertNotIn((0, 118, 0), air)
        self.assertEqual(actual[2, 67+36, 1], 'minecraft:stone')
        self.assertEqual(actual[2, 68+36, 1], 'minecraft:air')
        self.assertEqual(actual[0, 111, 4], 'minecraft:air')
        self.assertEqual(actual[0, 89, 0], 'minecraft:stone')

    def test_flat_air_includes_expanded_snapshot_and_two_cell_margin(self):
        known = probe.known_course_fixture(all_courses()[0])
        self.assertIn((0, 92, 0), known['air'])
        self.assertNotIn((0, 91, 0), known['air'])
        self.assertIn((0, 109, 0), known['air'])
        self.assertNotIn((0, 110, 0), known['air'])


class D138TickTests(unittest.TestCase):
    def test_expands_ticks_converts_speed_and_retains_actual_inputs(self):
        initial = row(100, phase='initial', input_samples=[], velocity=[0., 0., 4.])
        first = row(101, input_samples=[sample(101, 1)], velocity=[0., 0., 2.])
        last = row(103, position=[.5, 101., 3.], velocity=[0., 0., .2], on_ground=False,
                   action_kind='JumpUpSegment', controller_phase='strict_execution',
                   input_samples=[sample(102, 2, jump=True), sample(103, 2, forward=0.)])
        trace = probe.frames_to_movement_ticks([initial, first, last])
        self.assertEqual([r['movement_tick'] for r in trace], [101, 102, 103])
        self.assertEqual([r['interpolated'] for r in trace], [False, True, False])
        self.assertEqual([r['velocity'][2] for r in trace], [.1, .1, .01])
        self.assertEqual(trace[1]['position'], first['position'])
        self.assertTrue(trace[1]['on_ground'])
        self.assertEqual(trace[1]['controller_phase'], first['controller_phase'])
        self.assertEqual(trace[1]['sampled_input'], last['input_samples'][0])
        self.assertEqual(trace[2]['position'], last['position'])
        self.assertFalse(trace[2]['on_ground'])
        self.assertFalse(any(r['input_sample_missing'] for r in trace))
        metrics = continuity_metrics(trace)
        self.assertEqual(metrics['total_jumps'], 1)
        self.assertEqual(metrics['jumps'][0]['takeoff_tick'], 102)
        self.assertIn('stall_ticks_by_category', metrics)

    def test_terminal_is_not_backdated_and_missing_input_is_explicit(self):
        trace = probe.frames_to_movement_ticks([
            row(5, phase='initial', input_samples=[]),
            row(7, driver_state='success', goal_satisfied=True, source_bound=False,
                input_samples=[sample(7, 9)])])
        self.assertEqual(trace[0]['driver_state'], 'running')
        self.assertTrue(trace[0]['input_sample_missing'])
        self.assertEqual(continuity_metrics(trace)['terminal_tick'], 7)

    def test_latency_matches_request_ids_across_rows_and_ignores_exhausted_input(self):
        rows = [row(11, action_request_sequence=70, basis_movement_tick=10,
                    input_samples=[sample(11, 69)]),
                row(13, action_request_sequence=71, basis_movement_tick=11,
                    input_samples=[sample(12, 70), {**sample(13, 71), 'state': 'lease_exhausted'}]),
                row(14, phase='cleanup', action_request_sequence=72, basis_movement_tick=13,
                    input_samples=[{**sample(14, 71, forward=0.), 'state': 'neutral'}]),
                row(15, action_request_sequence=73, basis_movement_tick=None,
                    input_samples=[{**sample(15, 72), 'state': 'leased'}])]
        result = probe.delivery_latency_metrics(rows)
        self.assertEqual(result['histogram_ticks'], {'2': 2, '3': 1})
        self.assertEqual(result['sample_count'], 3)
        self.assertEqual(result['missing_basis_requests'], [73])
        self.assertEqual(result['samples'][0]['first_application_tick'], 12)
        self.assertEqual(result['samples'][1]['first_application_tick'], 14)


class D138RunnerLifecycleTests(unittest.TestCase):
    def setUp(self):
        (probe.ROOT / '.tmp/codex-T37').mkdir(parents=True, exist_ok=True)

    def run_fake(self, directory, *, stuck=False, events=None, inconsistent_seeds=0,
                 async_diagnostics=(), courses=None, damage=0., succeed=False,
                 navigation_frames=1, control_tick_step=1, push_velocity=None, fixture_batches=None):
        """Exercise the whole runner with fake ports, not a simulated game."""
        state = probe.RuntimeNavigationDriverState
        body = SimpleNamespace(position=(.5, 100., .5), movement_tick_id=0, sequence_id=0,
            is_on_ground=True, velocity_blocks_per_second=(0., 0., 0.), pose='standing',
            yaw_radians=0., health_points=20., food_points=20,
            saturation_points=20., status_effects=())
        world = WorldKnowledge(WorldSessionId('d138-test'))
        runtime = SimpleNamespace(navigation_observation_adapter=SimpleNamespace(
            latest_frame=SimpleNamespace(body=body, world=world.view())),
            observation=SimpleNamespace(sequence_id=0))
        samples, sessions, commands = [], [], []
        events = [] if events is None else events
        client_tick, now_ns = 0, 1_000_000_000
        pushed = False

        def event(name):
            events.append((name, body.movement_tick_id))

        def advance():
            # Real observations replace their body object; retain the old basis.
            nonlocal body, client_tick, now_ns
            client_tick += 1
            now_ns += 50_000_000
            body = SimpleNamespace(**vars(body))
            body.movement_tick_id = client_tick
            body.sequence_id += 1
            runtime.navigation_observation_adapter.latest_frame.body = body
            runtime.observation.sequence_id = body.sequence_id

        def step(*args, **kwargs):
            advance()
            event('observe')
            return SimpleNamespace(report=SimpleNamespace(failure=None))

        def control_frame(*args, **kwargs):
            event('control_frame')
            basis = body.sequence_id
            for _ in range(control_tick_step):
                advance()
            if pushed and push_velocity is not None:
                body.velocity_blocks_per_second = push_velocity
                body.health_points = 19.
            if not samples:
                body.health_points -= damage
            samples.append(ClientInputApplicationV1('mc2p.input-application.v1', body.movement_tick_id,
                'episode', body.movement_tick_id, 0, 'neutral', 0., 0., False, False, False))
            return SimpleNamespace(report=SimpleNamespace(failure=None), decision=SimpleNamespace(
                action=SimpleNamespace(observation_sequence_id=basis)))

        runtime.step = step
        runtime.control_frame = control_frame
        runtime.input_ledger = SimpleNamespace(record=lambda sequence: None,
            samples_between=lambda first, last: tuple(s for s in samples if first <= s.movement_tick_id <= last))

        def fixture_writer(items):
            nonlocal pushed
            event('fixture')
            if fixture_batches is not None:
                fixture_batches.append(dict(movement_tick=body.movement_tick_id,
                    observation_sequence=body.sequence_id, commands=list(items)))
            commands.extend(items)
            for command in items:
                if command.startswith('damage '):
                    pushed = True
                if command.startswith('tp '):
                    pushed = False
                    body.position = tuple(map(float, command.split()[2:5]))
                    body.velocity_blocks_per_second = (0., 0., 0.)
                if command.startswith('effect give MC2PProbe minecraft:instant_health '):
                    body.health_points = 20.

        class Worker:
            def __init__(self, kind):
                self.kind, self.closed = kind, False
                event(f'{kind}_init')

            def is_alive(self):
                event(f'{self.kind}_alive')
                return not self.closed

            def close(self):
                event(f'{self.kind}_close')
                self.closed = True

        class Session:
            def __init__(self, name, *args, **kwargs):
                nonlocal now_ns
                event('session_init')
                now_ns += 150_000_000  # Session initialization is outside seed timing.
                self.name, self.closed = name, False
                self.workers = kwargs
                self.diagnostics = SimpleNamespace(action_kind='WalkSegment', controller_phase='tracking',
                    controller_ids=(), body_control_activities=(), planning_work_owned=False)
                self.async_work_diagnostics = async_diagnostics
                self.timing_rows = [dict(event='worker_submit', identity='test-request',
                                         monotonic_ns=123000, worker_submit_tick=42)]
                self.published_ticks = []
                sessions.append(self)

            def publish_motion_solve_diagnostic_tick(self, movement_tick):
                self.published_ticks.append(movement_tick)

            def drain_motion_solve_timing(self):
                rows, self.timing_rows = self.timing_rows, []
                return tuple(rows)

            def close(self):
                self.closed = True

        class Driver:
            def __init__(self, runtime, session):
                event('driver_init')
                self.session, self.source, self.releasing = session, None, False
                self.state, self.reason = state.STOPPED, 'fake driver'
                self.has_prepared_frame = False
                self.navigation_frames = 0

            def start(self, *args, **kwargs):
                event('start')
                self.session.damage_budget = kwargs['damage_budget']
                self.source = object()
                # Use a hashable nonterminal value with the driver's enum shape.
                self.state = SimpleRunning.RUNNING

            def prepare_proposals(self, *args):
                event('prepare')
                return ()

            def adopt_result(self, result):
                self.last_frame_diagnostics = SimpleNamespace(action_request_sequence=body.movement_tick_id,
                    movement_activity=None, selected_intents=(), suppressed_intents=())
                self.navigation_frames += 1
                if self.navigation_frames >= navigation_frames or self.releasing:
                    self.state = state.SUCCESS if succeed else state.FAILED
                if self.releasing and not stuck:
                    self.source = None

            def release(self, reason):
                self.releasing = True

        from enum import Enum
        class SimpleRunning(Enum):
            RUNNING = 'running'

        courses = all_courses()[:2] if courses is None else courses

        seed_calls = 0

        def seed_map(runtime, known):
            nonlocal client_tick, now_ns, seed_calls
            event('seed')
            seed_calls += 1
            stamp = ObservationStamp(world.session, body.sequence_id, body.movement_tick_id,
                                     'd138-test-clock', now_ns)
            if seed_calls <= inconsistent_seeds:
                # Reproduce real same-stamp BLOCK -> AIR retention at fixture switch.
                world.observe_blocks(stamp, {p: BlockGeometry.full_cube('minecraft:stone')
                                             for p in known['air'][:6]})
            world.observe_blocks(stamp, known['blocks'])
            world.confirm_air(stamp, known['air'])
            if seed_calls <= inconsistent_seeds:
                world.observe_blocks(stamp, {min(known['blocks']): BlockGeometry.full_cube('minecraft:dirt')})
            runtime.navigation_observation_adapter.latest_frame.world = world.view()
            # A slow seed leaves the body observation stale while the client ticks.
            client_tick += 5
            now_ns += 75_000_000
            return None, dict(source='TEST_ORACLE', block_count=len(known['blocks']),
                              air_count=len(known['air']))

        original_dumps = json.dumps

        def dumps(*args, **kwargs):
            event('serialize')
            return original_dumps(*args, **kwargs)

        profiles = probe.NavigationSessionProfiles.load(probe.ROOT / 'config/motion-navigation')
        with patch.object(probe, 'selected_courses', return_value=courses), \
                patch.object(probe.NavigationSessionProfiles, 'load', return_value=profiles), \
                patch.object(probe, 'PlannerWorker', side_effect=lambda: Worker('planner')), \
                patch.object(probe, 'MotionSolverWorker', side_effect=lambda **kw: Worker('motion')), \
                patch.object(probe, 'NavigationSession', Session), \
                patch.object(probe, 'RuntimeNavigationDriver', Driver), \
                patch.object(probe, 'seed_runtime_known_fixture_map', side_effect=seed_map) as seed, \
                patch.object(probe.time, 'perf_counter_ns', side_effect=lambda: now_ns), \
                patch.object(probe.json, 'dumps', side_effect=dumps):
            result = probe.run_d138_continuity_runtime(runtime, SimpleNamespace(last_diagnostics={}),
                'episode', directory, probe.time.perf_counter_ns()+60_000_000_000, fixture_writer)
        return result, sessions, commands, seed.call_count

    def test_workers_are_borrowed_across_courses_and_closed_after_all_trials(self):
        events = []
        with tempfile.TemporaryDirectory(dir=Path(probe.ROOT) / '.tmp/codex-T37') as directory:
            (summary, _, _), sessions, _, _ = self.run_fake(directory, events=events)
        first, second = sessions
        for key in ('planner_worker', 'motion_worker'):
            self.assertIs(first.workers[key], second.workers[key])
            self.assertTrue(first.workers[key].closed)
        self.assertFalse(first.workers['owns_planner_worker'])
        self.assertFalse(second.workers['owns_planner_worker'])
        names = [name for name, _ in events]
        for kind in ('planner', 'motion'):
            self.assertEqual(names.count(f'{kind}_init'), 1)
            self.assertEqual(names.count(f'{kind}_close'), 1)
            self.assertLess(names.index(f'{kind}_alive'), names.index('fixture'))
            self.assertGreater(names.index(f'{kind}_close'), max(
                i for i, name in enumerate(names) if name == 'control_frame'))
        self.assertTrue(summary['shared_workers'])
        self.assertEqual(summary['worker_readiness'], dict(method='is_alive',
            planner_alive_before_first_course=True, motion_alive_before_first_course=True,
            compute_readiness_verified=False))

    def test_uncaught_report_error_still_closes_both_workers(self):
        events = []
        with tempfile.TemporaryDirectory(dir=Path(probe.ROOT) / '.tmp/codex-T37') as directory, \
                patch.object(probe, 'frames_to_movement_ticks', side_effect=RuntimeError('report failed')):
            with self.assertRaisesRegex(RuntimeError, 'report failed'):
                self.run_fake(directory, events=events)
        self.assertEqual([name for name, _ in events][-2:], ['motion_close', 'planner_close'])

    def test_second_worker_construction_error_closes_planner(self):
        planner = SimpleNamespace(close=unittest.mock.Mock())
        with tempfile.TemporaryDirectory(dir=Path(probe.ROOT) / '.tmp/codex-T37') as directory, \
                patch.object(probe, 'PlannerWorker', return_value=planner), \
                patch.object(probe, 'MotionSolverWorker', side_effect=RuntimeError('spawn failed')):
            with self.assertRaisesRegex(RuntimeError, 'spawn failed'):
                runtime = SimpleNamespace(observation=SimpleNamespace(sequence_id=0),
                    navigation_observation_adapter=SimpleNamespace(
                        latest_frame=SimpleNamespace(body=SimpleNamespace(movement_tick_id=0))))
                probe.run_d138_continuity_runtime(runtime, SimpleNamespace(last_diagnostics={}), 'episode', directory,
                    probe.time.perf_counter_ns() + 60_000_000_000, None)
        planner.close.assert_called_once_with()

    def test_course_damage_budget_is_passed_to_driver_and_checked_in_result(self):
        by_name = {c.name: c for c in all_courses()}
        for name, damage, passed in (('drop-4-budget', 1., True),
                                     ('drop-4-budget', 3., False), ('drop-2', 1., False)):
            course = by_name[name]
            with self.subTest(course=name, damage=damage), tempfile.TemporaryDirectory(
                    dir=Path(probe.ROOT) / '.tmp/codex-T37') as directory:
                (summary, _, _), sessions, _, _ = self.run_fake(
                    directory, courses=(course,), damage=damage, succeed=True)
                trial, = summary['trials']
                self.assertEqual(sessions[0].damage_budget.maximum_expected_damage_points, course.damage_budget)
                self.assertEqual(trial['damage_budget'], course.damage_budget)
                self.assertEqual(trial['damage'], damage)
                self.assertEqual(trial['passed'], passed)
                self.assertEqual(summary['passed'], passed)

    def test_same_material_wrong_slab_geometry_is_a_fixture_mismatch(self):
        course = next(c for c in all_courses() if c.name == 'slab-steps')
        known = probe.known_course_fixture(course)
        world = WorldKnowledge(WorldSessionId('slab-test'))
        stamp = ObservationStamp(world.session, 1, 1, 'test-clock', 1)
        world.observe_blocks(stamp, known['blocks'])
        world.confirm_air(stamp, known['air'])
        x, z = min(course.top_slabs)
        position = (x, course.heights[x, z]+36, z)
        newer = ObservationStamp(world.session, 2, 2, 'test-clock', 2)
        world.observe_blocks(newer, {position: BlockGeometry.full_cube(known['blocks'][position].material_key)})
        self.assertEqual(probe._known_map_mismatches(world.view(), known), [position])

    def test_failed_trial_releases_and_next_course_runs(self):
        with tempfile.TemporaryDirectory(dir=Path(probe.ROOT) / '.tmp/codex-T37') as directory:
            (summary, diagnostics, checks), sessions, commands, seeds = self.run_fake(directory)
            self.assertEqual([t['outcome'] for t in summary['trials']], ['failed', 'failed'])
            self.assertTrue(all(t['source_released'] for t in summary['trials']))
            self.assertTrue(all(s.closed for s in sessions))
            self.assertEqual(seeds, 2)
            self.assertFalse(summary['stopped'])
            self.assertEqual(len(checks), 2)
            saved = json.loads((Path(directory) / 'd138-continuity-summary.json').read_text('utf-8'))
            self.assertEqual(saved, json.loads(json.dumps(summary)))
            raw = (Path(directory) / 'd138-continuity-frames.jsonl').read_bytes()
            self.assertNotIn(b'\r\n', raw)
            frames = [json.loads(line) for line in raw.splitlines()]
            self.assertEqual([f['phase'] for f in frames], ['initial', 'navigation', 'cleanup'] * 2)
            self.assertEqual(summary['trials'][0]['delivery_latency']['histogram_ticks'], {'1': 2})
            self.assertIn('tp MC2PProbe 0.5 100.0 0.5 0 0', commands)
            self.assertTrue(diagnostics)
            self.assertTrue(all(t['known_map_consistency'] == dict(
                attempts=1, mismatches_first=0, mismatches_last=0) for t in summary['trials']))
            self.assertTrue(all(f['motion_solve_diagnostics'] == [] for f in frames))

    def test_stale_air_and_wrong_material_retry_with_fresh_observation_before_start(self):
        events = []
        with tempfile.TemporaryDirectory(dir=Path(probe.ROOT) / '.tmp/codex-T37') as directory:
            (summary, _, _), _, _, seeds = self.run_fake(
                directory, inconsistent_seeds=1, events=events)
        self.assertEqual(summary['trials'][0]['known_map_consistency'], dict(
            attempts=2, mismatches_first=7, mismatches_last=0))
        self.assertEqual(seeds, 3)
        first_seed = next(i for i, (name, _) in enumerate(events) if name == 'seed')
        self.assertEqual([name for name, _ in events[first_seed:first_seed+3]],
                         ['seed', 'observe', 'seed'])
        self.assertGreater(events[first_seed+2][1], events[first_seed][1])
        self.assertEqual(len([e for e in events if e[0] == 'start']), 2)

    def test_ten_inconsistent_attempts_report_fixture_error_and_continue_without_start(self):
        events = []
        with tempfile.TemporaryDirectory(dir=Path(probe.ROOT) / '.tmp/codex-T37') as directory:
            (summary, _, _), sessions, _, seeds = self.run_fake(
                directory, inconsistent_seeds=10, events=events)
        first, second = summary['trials']
        self.assertEqual(first['outcome'], 'fixture_error')
        self.assertFalse(first['passed'])
        self.assertEqual(first['known_map_consistency'], dict(
            attempts=10, mismatches_first=7, mismatches_last=7))
        known = probe.known_course_fixture(all_courses()[0])
        mismatches = sorted([*known['air'][:6], min(known['blocks'])])
        self.assertIn('7', first['reason'])
        for position in mismatches[:5]:
            self.assertIn(str(position), first['reason'])
        for position in mismatches[5:]:
            self.assertNotIn(str(position), first['reason'])
        self.assertTrue(first['source_released'])
        self.assertEqual(second['outcome'], 'failed')
        self.assertEqual(seeds, 11)
        self.assertEqual(len(sessions), 1)
        self.assertEqual(len([e for e in events if e[0] == 'start']), 1)
        first_seed = next(i for i, (name, _) in enumerate(events) if name == 'seed')
        next_fixture = next(i for i in range(first_seed, len(events)) if events[i][0] == 'fixture')
        self.assertEqual([name for name, _ in events[first_seed:next_fixture] if name != 'serialize'],
                         ['seed', 'observe'] * 9 + ['seed'])
        self.assertFalse(summary['stopped'])

    def test_frames_preserve_motion_work_identity_windows_and_admissions_without_guessed_times(self):
        scope = AsyncComputationScope('world', 'task', 1)
        motion = AsyncWorkIdentity(scope, 'motion-owner', AsyncWorkKind.MOTION_SOLVE, 'request', 2)
        old = AsyncWorkIdentity(scope, 'motion-owner', AsyncWorkKind.MOTION_SOLVE, 'request', 1)
        planning = AsyncWorkIdentity(scope, 'planning-owner', AsyncWorkKind.PLANNING, 'plan', 1)
        window = AsyncWorkWindow(42, 123000, 999000)
        admitted = AsyncAdmissionRecord(old, 456000, 999000, True, True,
                                        AsyncAdmissionDisposition.APPLIED)
        motion_diagnostics = AsyncOwnerDiagnostics('motion-owner', motion, window,
            (AsyncWorkEvent(old, window, 'begin', 123000),
             AsyncWorkEvent(old, window, 'apply', 456000),
             AsyncWorkEvent(motion, window, 'begin', 123000)), (admitted,))
        planning_diagnostics = AsyncOwnerDiagnostics('planning-owner', planning, window,
            (AsyncWorkEvent(planning, window, 'begin', 123000),), ())
        with tempfile.TemporaryDirectory(dir=Path(probe.ROOT) / '.tmp/codex-T37') as directory:
            self.run_fake(directory, async_diagnostics=(planning_diagnostics, motion_diagnostics))
            frames = [json.loads(line) for line in
                      (Path(directory) / 'd138-continuity-frames.jsonl').read_text('utf-8').splitlines()]
        for frame in frames:
            diagnostics, = frame['motion_solve_diagnostics']
            self.assertEqual(diagnostics['active_identity']['subject_id'], 'request')
            self.assertEqual(diagnostics['active_identity']['revision'], 2)
            self.assertEqual(diagnostics['active_window']['started_movement_tick'], 42)
            self.assertEqual(diagnostics['active_window']['started_monotonic_ns'], 123000)
            self.assertEqual(diagnostics['events'][1]['operation'], 'apply')
            self.assertEqual(diagnostics['admissions'][0]['identity']['revision'], 1)
            self.assertEqual(diagnostics['admissions'][0]['accepted_monotonic_ns'], 456000)
            self.assertEqual(diagnostics['admissions'][0]['disposition'], 'applied')
            self.assertNotIn('accepted_movement_tick', diagnostics['admissions'][0])
            self.assertNotIn('worker_elapsed_ns', diagnostics)
            self.assertNotIn('inbox_received_monotonic_ns', diagnostics)

        # Completion clears the current work, but its actual timing survives.
        retired = AsyncOwnerDiagnostics('motion-owner', None, None,
                                        motion_diagnostics.events, (admitted,))
        evidence, = probe._motion_solve_diagnostics(SimpleNamespace(async_work_diagnostics=(retired,)))
        self.assertIsNone(evidence['active_identity'])
        self.assertIsNone(evidence['active_window'])
        self.assertEqual(evidence['events'][0]['window']['started_movement_tick'], 42)
        self.assertEqual(evidence['admissions'][0]['accepted_monotonic_ns'], 456000)

    def test_seed_and_initialization_precede_four_fresh_observations_then_start_and_tick(self):
        events = []
        with tempfile.TemporaryDirectory(dir=Path(probe.ROOT) / '.tmp/codex-T37') as directory:
            (summary, _, _), _, _, _ = self.run_fake(directory, events=events)
            frames = [json.loads(line) for line in
                      (Path(directory) / 'd138-continuity-frames.jsonl').read_text('utf-8').splitlines()]
        starts = [i for i, (name, _) in enumerate(events) if name == 'start']
        self.assertEqual(len(starts), 2)
        for trial, course, start, initial, first in zip(
                summary['trials'], all_courses(), starts, frames[::3], frames[1::3]):
            with self.subTest(course=course.name):
                seed = max(i for i in range(start) if events[i][0] == 'seed')
                self.assertEqual(events[seed-1][0], 'observe')  # Teleport settled first.
                self.assertEqual([name for name, _ in events[seed+1:start]],
                                 ['session_init', 'driver_init'] + ['observe'] * 4)
                self.assertEqual([name for name, _ in events[start:start+3]],
                                 ['start', 'prepare', 'control_frame'])
                self.assertEqual(initial['movement_tick'], events[start-1][1])
                self.assertEqual(first['basis_movement_tick'], initial['movement_tick'])
                self.assertEqual(first['movement_tick'], initial['movement_tick']+1)
                known = probe.known_course_fixture(course)
                self.assertEqual(trial['known_map']['block_count'], len(known['blocks']))
                self.assertEqual(trial['known_map']['air_count'], len(known['air']))
                self.assertEqual(trial['known_map_seed_ms'], 75.)

    def test_frames_contain_only_new_solve_timing_events(self):
        with tempfile.TemporaryDirectory(dir=Path(probe.ROOT) / '.tmp/codex-T37') as directory:
            (_, _, _), sessions, _, _ = self.run_fake(directory)
            frames = [json.loads(line) for line in
                      (Path(directory) / 'd138-continuity-frames.jsonl').read_text('utf-8').splitlines()]
        for session in sessions:
            # Each fake session returns one event, then its diagnostic queue is empty.
            self.assertTrue(session.published_ticks)
        self.assertEqual(sum(len(frame['motion_solve_timing']) for frame in frames), len(sessions))
        self.assertEqual(len(frames[0]['motion_solve_timing']), 1)
        self.assertEqual(frames[1]['motion_solve_timing'], [])

    def test_unreleased_source_stops_later_fixtures(self):
        with tempfile.TemporaryDirectory(dir=Path(probe.ROOT) / '.tmp/codex-T37') as directory:
            (summary, _, _), sessions, _, seeds = self.run_fake(directory, stuck=True)
            self.assertTrue(summary['stopped'])
            self.assertEqual(len(summary['trials']), 1)
            self.assertFalse(summary['trials'][0]['source_released'])
            self.assertIn('cleanup_error', summary['trials'][0])
            self.assertFalse(sessions[0].closed)
            self.assertEqual(seeds, 1)



class D138TakeoffTimingTests(unittest.TestCase):
    @staticmethod
    def start(sequence, expected, *, coordinator=1, jump=False, selected=True):
        return dict(phase='navigation', action_request_sequence=sequence,
            observation_to_dispatch_ns=38_000_000, input_samples=[],
            sync_takeoff_coordinator=coordinator,
            sync_takeoff_checks=[dict(movement_tick=expected-1, action_index=2,
                kind='jump_up', elapsed_ns=27_000_000, admission_status='ready')],
            program_input=dict(action_index=2, verified_command_index=0,
                expected_movement_tick=expected, jump=jump, request_matches_program=selected),
            selected_intents=[('movement', 'navigation')])

    def test_full_observation_dispatch_percentiles_and_missing_values(self):
        rows = [dict(action_request_sequence=i, observation_to_dispatch_ns=value)
                for i, value in enumerate([20, 10, 100, None])]
        rows.append(dict(action_request_sequence=None, observation_to_dispatch_ns=999))
        self.assertEqual(probe.observation_dispatch_metrics(rows), dict(
            sample_count=3, p50_ns=20, p95_ns=100, max_ns=100, missing_timing_requests=[3]))

    def test_late_receipt_pairs_program_prefix_without_claiming_jump(self):
        first = self.start(7, 11, jump=False)
        later = dict(input_samples=[sample(13, 7, jump=False), sample(14, 8, jump=True)],
                     client_input_applications=[sample(12, 7, jump=False)])
        result = probe.sync_takeoff_timing_metrics([first, later])[0]
        self.assertEqual(result['elapsed_ns'], 27_000_000)
        self.assertEqual(result['observation_to_dispatch_ns'], 38_000_000)
        self.assertEqual(result['actual_first_application_tick'], 12)
        self.assertFalse(result['program_input_jump'])
        self.assertEqual(result['delay_ticks'], 1)
        self.assertTrue(result['delayed'])

    def test_window_missed_retains_rejection_and_joins_recomputed_start(self):
        rejected, retried = self.start(7, 11), self.start(9, 14, jump=True)
        rejected['client_receipt'] = dict(status='rejected', reason='window_missed')
        later = dict(input_samples=[], client_timing_events=[
            dict(status='window_missed', request_sequence_id=7, movement_tick_id=12),
            dict(status='window_applied', request_sequence_id=9, movement_tick_id=14)])
        first, second = probe.sync_takeoff_timing_metrics([rejected, retried, later])
        self.assertTrue(first['client_window_expired'])
        self.assertIsNone(first['actual_first_application_tick'])
        self.assertEqual(first['eventual_first_application_tick'], 14)
        self.assertEqual(first['delay_ticks'], 3)
        self.assertEqual(second['delay_ticks'], 0)

    def test_missing_receipt_replanning_and_arbitration_never_become_success(self):
        missing = self.start(7, 11)
        different_route = self.start(9, 14, coordinator=2)
        missing['client_receipt'] = dict(status='rejected', reason='window_missed')
        suppressed = self.start(10, 15, selected=False)
        later = dict(input_samples=[sample(14, 9), sample(15, 10)])
        first, _, last = probe.sync_takeoff_timing_metrics([missing, different_route, suppressed, later])
        for item in (first, last):
            self.assertIsNone(item['actual_first_application_tick'])
            self.assertIsNone(item['delay_ticks'])
            self.assertIsNone(item['delayed'])

    def test_default_launcher_needs_no_takeoff_environment_option(self):
        with patch.dict(os.environ, {}, clear=True), patch.object(
                launcher, 'launcher_main', return_value=0) as execute:
            launcher.main(['--d138'])
            self.assertNotIn('MC2P_D138_SYNC_TAKEOFF', os.environ)
            execute.assert_called_once_with(['--r25-planning-information-probe'])

    def test_summary_reads_sync_capabilities_and_session_needs_no_option(self):
        from mc2p.motion_nav.actions.contracts import SolveTiming
        from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
        fixture = D138RunnerLifecycleTests()
        with tempfile.TemporaryDirectory() as directory, \
                patch.dict(os.environ, {}, clear=True):
            (summary, _, _), sessions, _, _ = fixture.run_fake(directory)
        self.assertEqual(summary['sync_takeoff_kinds'], sorted(
            spec.kind_name for spec in ACTION_REGISTRY.specs
            if spec.solve_timing is SolveTiming.SYNC_TAKEOFF))
        self.assertTrue(all('sync_takeoff_kinds' not in s.workers for s in sessions))
        self.assertTrue(all('observation_to_dispatch' in t and 'sync_takeoff_timing' in t
                            for t in summary['trials']))


if __name__ == '__main__':
    unittest.main()
