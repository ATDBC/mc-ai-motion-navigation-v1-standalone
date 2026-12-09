"""测量入口使用正式传输；检查不启动 Fabric 或网络。"""
from dataclasses import replace
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from scripts import d138_continuity_fabric_runtime as fabric
from scripts import probe_fabric_deployment_observation as deployment
from scripts import run_action_continuity_fabric as launcher
from tests.sim.backend import CalculatorBackend, Perturbations
from tests.sim.continuity_courses import all_courses, course_scene, long_jump_courses
from tests.sim.runner import Scenario, run


class SimulationTransportTests(unittest.TestCase):
    def test_production_passes_v3_and_long_owner_without_changing_backend_default(self):
        from tests.sim.transport import legacy_sim_transport, production_transport
        course = all_courses()[0]
        scenario = Scenario(course.name, course_scene(course), course.start, course.goal, max_ticks=100)
        captured, deadlines, frame_budgets = [], [], []

        class DeadlineBackend(CalculatorBackend):
            def step(self, action, deadline, **kwargs):
                if action.movement.forward or action.movement.strafe:
                    frame_budgets.append(action.deadline_monotonic_ns - self.clock[0])
                return super().step(action, deadline, **kwargs)

        def factory(*args, **kwargs):
            backend = DeadlineBackend(*args, **kwargs)
            captured.append(backend)
            return backend

        from tests.sim import runner
        original = runner.RuntimeNavigationDriver.tick

        def tick(driver, profile, deadline):
            deadlines.append(deadline - captured[-1].clock[0])
            return original(driver, profile, deadline)

        with patch.object(runner.RuntimeNavigationDriver, 'tick', tick):
            result = run(scenario, backend_factory=factory, transport=production_transport)
        self.assertEqual(result.outcome, 'success')
        self.assertEqual(captured[0].negotiated_action_schema, 'mc2p.client_action.v3')
        self.assertTrue(deadlines)
        self.assertEqual(set(deadlines), {5_000_000_000})
        # Driver still owns the ordinary 500 ms frame cap.
        self.assertTrue(frame_budgets)
        self.assertLessEqual(max(frame_budgets), 500_000_000)
        legacy = run(scenario, backend_factory=factory, transport=legacy_sim_transport)
        self.assertEqual(legacy.outcome, 'success')
        self.assertEqual(captured[-1].negotiated_action_schema, 'mc2p.client_action.v1')

    def test_response_hold_is_allowed_only_with_client_timing(self):
        from tests.sim.transport import production_transport
        course = all_courses()[0]
        scenario = Scenario(course.name, course_scene(course), course.start, course.goal,
                            max_ticks=100, perturbations=Perturbations(late_ticks=frozenset({5})))
        result = run(scenario, transport=production_transport)
        self.assertEqual(result.outcome, 'success')
        ticks = [row['movement_tick'] for row in result.trace]
        self.assertTrue(any(b > a + 1 for a, b in zip(ticks, ticks[1:])))

        class ExtraTickBackend(CalculatorBackend):
            def step(self, *args, **kwargs):
                result = super().step(*args, **kwargs)
                self.free_tick()
                return result

        with self.assertRaisesRegex(RuntimeError, 'multiple physical ticks'):
            run(replace(scenario, perturbations=Perturbations()), backend_factory=ExtraTickBackend)


class FabricTransportTests(unittest.TestCase):
    def test_only_d138_requests_action_v3(self):
        with patch.object(deployment, 'FabricBehaviorBackendV1') as backend:
            deployment.create_deployment_backend('transport', 'identity', 'a' * 64, 25597,
                                                 d138_continuity=True)
            self.assertEqual(backend.call_args.kwargs['requested_action_schema'], 'mc2p.client_action.v3')
            deployment.create_deployment_backend('transport', 'identity', 'a' * 64, 25597)
            self.assertNotIn('requested_action_schema', backend.call_args.kwargs)

    def test_every_long_jump_course_can_be_selected_and_defaults_stay_seventeen(self):
        for course in long_jump_courses():
            with self.subTest(course=course.name), patch.dict(os.environ, {}, clear=True), \
                    patch.object(launcher, 'launcher_main', return_value=0):
                self.assertEqual(launcher.main(['--d138', '--d138-course', course.name]), 0)
                self.assertEqual([c.name for c in fabric.selected_courses()], [course.name])
        with patch.dict(os.environ, {}, clear=True):
            self.assertEqual([c.name for c in fabric.selected_courses()], [c.name for c in all_courses()])

    def test_other_probe_families_keep_original_action_schema(self):
        for args in (['--start-delivery'], ['--start-delivery', '--kind', 'moving_gap'],
                     ['--start-delivery', '--r28-3-operation', 'revision']):
            with self.subTest(args=args), patch.dict(os.environ, {}, clear=True), \
                    patch.object(launcher, 'launcher_main', return_value=0), \
                    patch.object(deployment, 'FabricBehaviorBackendV1') as backend:
                launcher.main(args)
                deployment.create_deployment_backend('transport', 'identity', 'a' * 64, 25597)
                self.assertNotIn('requested_action_schema', backend.call_args.kwargs)

    def test_long_jump_fixture_commands_reproduce_all_simulated_solids_and_clear_space(self):
        for course in long_jump_courses():
            with self.subTest(course=course.name):
                scene = course_scene(course).with_floor()
                known = fabric.known_course_fixture(course)
                replay = {}
                for command in known['commands']:
                    fields = command.split()
                    x0, y0, z0, x1, y1, z1 = map(int, fields[1:7])
                    self.assertLessEqual((x1-x0+1)*(y1-y0+1)*(z1-z0+1), 32768)
                    for x in range(x0, x1+1):
                        for y in range(y0, y1+1):
                            for z in range(z0, z1+1):
                                replay[x, y-36, z] = fields[7]
                actual = {p: material for p, material in replay.items() if material != 'minecraft:air'}
                self.assertEqual(actual, scene.solids)
                self.assertEqual({(x, y-36, z) for x, y, z in known['blocks']}, set(scene.solids))
                for point in scene.air_cells():
                    self.assertEqual(replay[point], 'minecraft:air')
                with patch.dict(os.environ, {'MC2P_D138_COURSES': '["' + course.name + '"]'}, clear=True):
                    selected, = fabric.selected_courses()
                self.assertEqual((selected.start, selected.goal, selected.yaw_degrees),
                                 (course.start, course.goal, course.yaw_degrees))

    def test_runtime_uses_five_second_owner_and_reports_negotiated_schema(self):
        from tests.motion_nav.test_d138_fabric_runner import D138RunnerLifecycleTests
        from tests.motion_nav import test_d138_fabric_runner as existing
        original = fabric.run_d138_continuity_runtime
        calls = []

        def capture(runtime, backend, *args, **kwargs):
            backend.negotiated_action_schema = 'mc2p.client_action.v3'
            step = runtime.step

            def record_step(task, profile, deadline):
                calls.append(deadline - fabric.time.perf_counter_ns())
                return step(task, profile, deadline)

            runtime.step = record_step
            return original(runtime, backend, *args, **kwargs)

        with tempfile.TemporaryDirectory() as directory, \
                patch.object(existing.probe, 'run_d138_continuity_runtime', capture):
            (summary, _, _), _, _, _ = D138RunnerLifecycleTests().run_fake(directory)
        self.assertEqual(summary['action_schema'], 'mc2p.client_action.v3')
        self.assertTrue(calls)
        # run_fake fixes perf_counter_ns; no wall-clock tolerance is needed.
        self.assertEqual(set(calls), {5_000_000_000})


class MatrixTransportTests(unittest.TestCase):
    def test_cli_default_and_legacy_flag_are_carried_into_spawn_tasks(self):
        from scripts import d142_disturbance_matrix as matrix
        for flag in (False, True):
            tasks = []

            class Pool:
                def __enter__(self):
                    return self

                def __exit__(self, *args):
                    return False

                def map(self, function, items):
                    items = list(items)
                    tasks.extend(items)
                    # A short successful baseline creates no disturbance ticks.
                    return [(dict(course=t['course'], outcome='success', ticks=9), [], .01)
                            for t in items]

            with self.subTest(legacy=flag), tempfile.TemporaryDirectory() as directory, \
                    patch.object(matrix, 'ProcessPoolExecutor', return_value=Pool()):
                args = ['--course', 'flat', '--disturbance', 'late', '--workers', '1',
                        '--output', directory]
                if flag:
                    args.append('--legacy-sim-transport')
                self.assertEqual(matrix.main(args), 0)
                summary = json.loads((Path(directory) / 'summary.json').read_text('utf-8'))
            self.assertEqual(len(tasks), 1)
            self.assertIs(tasks[0]['legacy_sim_transport'], flag)
            self.assertEqual(summary['sim_transport'], 'legacy' if flag else 'production')

    def test_simulation_worker_receives_explicit_transport_in_task(self):
        from scripts import d142_disturbance_matrix as matrix
        from tests.sim.transport import legacy_sim_transport, production_transport
        task = dict(course='flat', disturbance='none', tick=None, phase='other',
                    t0=None, damage_budget=0.)
        result = SimpleNamespace(outcome='success', reason='done', ticks=1, damage=0.,
                                 violations=[], applied_perturbations=())
        for flag, expected in ((False, production_transport), (True, legacy_sim_transport)):
            with self.subTest(legacy=flag), patch('tests.sim.runner.run', return_value=result) as run_sim:
                matrix._simulate(dict(task, legacy_sim_transport=flag), SimpleNamespace(
                    send=lambda value: None, close=lambda: None))
            self.assertIs(run_sim.call_args.kwargs['transport'], expected)


if __name__ == '__main__':
    unittest.main()
