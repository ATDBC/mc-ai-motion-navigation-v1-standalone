"""Exact T129 shadow checks against a local, immutable HEAD source export.

Run through the project conda environment. No tolerance, field exclusions,
template filtering, or production scheduling modifications are used.
"""
from pathlib import Path
import atexit
import dataclasses
import importlib.util
import json
import os
import struct
import sys

ROOT = Path(os.environ.get('T129_REPO', str(Path(__file__).resolve().parents[2])))
sys.path.insert(0, str(ROOT))


def load_source(label, relative):
    path = Path(os.environ['T129_HEAD']) / relative
    spec = importlib.util.spec_from_file_location('_t129_old_' + label, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def exact(a, b, path=''):
    if type(a) is not type(b):
        return path + ':type'
    if dataclasses.is_dataclass(a) and not isinstance(a, type):
        for field in dataclasses.fields(a):
            diff = exact(getattr(a, field.name), getattr(b, field.name), path + '.' + field.name)
            if diff:
                return diff
        return None
    if type(a) in (tuple, list):
        if len(a) != len(b):
            return path + ':length'
        for i, (left, right) in enumerate(zip(a, b)):
            diff = exact(left, right, f'{path}[{i}]')
            if diff:
                return diff
        return None
    if type(a) is float:
        return None if struct.pack('!d', a) == struct.pack('!d', b) else path
    return None if a == b else path


def install():
    from tests.sim import runner  # Import aliases before replacing functions.
    from mc2p.motion_nav import motion_solver as solver, physics_1_21 as physics
    from mc2p.motion_nav import physics_adapter as adapter
    from mc2p.contracts import motion_activation as activation
    old_activation = load_source('activation', 'mc2p/contracts/motion_activation.py')
    old_adapter = load_source('adapter', 'mc2p/motion_nav/physics_adapter.py')
    old_physics = load_source('physics', 'mc2p/motion_nav/physics_1_21.py')
    old_solver = load_source('solver', 'mc2p/motion_nav/motion_solver.py')
    # The baseline functions receive the very same contract types. Only the
    # algorithm and world adapter come from HEAD. This avoids serialization,
    # float conversion, and conflating type identity with behavioral changes.
    for name, item in tuple(vars(old_solver).items()):
        if isinstance(item, type) and item.__module__ == old_solver.__name__:
            setattr(old_solver, name, getattr(solver, name))
    old_solver.PhysicsWorldView = old_adapter.PhysicsWorldView
    old_solver.step = old_physics.step
    counts = {'physics_step': 0, 'immutable_validation': 0, 'checks': {}, 'differences': 0}
    output = Path(os.environ['T129_SHADOW_OUT'])
    output.mkdir(parents=True, exist_ok=True)

    def dump():
        (output / f'counts-{os.getpid()}.json').write_text(
            json.dumps(counts, ensure_ascii=False, indent=2) + '\n', encoding='utf-8', newline='\n')

    def verify(a, b, label):
        difference = exact(a, b)
        if difference is not None:
            counts['differences'] += 1
            counts['first_difference'] = {'label': label, 'path': difference, 'new': repr(a), 'head': repr(b)}
            dump()
            raise AssertionError('T129 shadow difference: ' + label + ' ' + difference)

    def reference_world(world):
        return old_adapter.PhysicsWorldView(world._world, world.ruleset)

    original_step = physics.step

    def shadow_step(state, tick_input, world, ruleset):
        result = original_step(state, tick_input, world, ruleset)
        reference = old_physics.step(state, tick_input, reference_world(world), ruleset)
        counts['physics_step'] += 1
        verify(result, reference, 'physics_step')
        return result

    original_validate = activation.validate_frozen_value

    def shadow_validate(value):
        errors = []
        for validate in (original_validate, old_activation.validate_frozen_value):
            try:
                validate(value)
                errors.append(None)
            except Exception as error:
                errors.append((type(error).__name__, str(error)))
        counts['immutable_validation'] += 1
        verify(errors[0], errors[1], 'immutable_validation')
        if errors[0] is not None:
            original_validate(value)

    replacements = {original_step: shadow_step, original_validate: shadow_validate}
    for name in ('solve_air_transition', 'solve_prepared_air_transition',
                 'revalidate_gap_motion', 'revalidate_air_transition'):
        original = getattr(solver, name)
        reference = getattr(old_solver, name)

        def wrap(original=original, reference=reference, label=name):
            def call(*args, **kwargs):
                result = original(*args, **kwargs)
                old_args = tuple(reference_world(arg) if type(arg) is adapter.PhysicsWorldView else arg
                                 for arg in args)
                old_kwargs = {key: reference_world(arg) if type(arg) is adapter.PhysicsWorldView else arg
                              for key, arg in kwargs.items()}
                baseline = reference(*old_args, **old_kwargs)
                counts['checks'][label] = counts['checks'].get(label, 0) + 1
                verify(result, baseline, label)
                dump()
                return result
            return call
        replacements[original] = wrap()
    for name, module in tuple(sys.modules.items()):
        if module is not None and (name.startswith('mc2p.') or name.startswith('tests.sim')):
            for key, item in tuple(vars(module).items()):
                if callable(item):
                    try:
                        replacement = replacements.get(item)
                    except TypeError:
                        continue
                    if replacement is not None:
                        setattr(module, key, replacement)
    atexit.register(dump)
    from multiprocessing.util import Finalize
    Finalize(None, dump, exitpriority=0)
    return counts, dump


COUNTS = None
if os.environ.get('T129_HEAD'):
    COUNTS, DUMP = install()


def main():
    import argparse
    from dataclasses import asdict
    from tests.sim import runner
    from tests.sim.continuity_courses import all_courses, long_jump_courses, course_scene
    from tests.sim.backend import CalculatorBackend
    from scripts.d138_continuity_baseline import result_metrics
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--probe', action='store_true')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    if args.probe:
        from tests.sim.production_motion_probe import run_probe
        metrics = []
        for course in (*all_courses(), *long_jump_courses()):
            item = run_probe(course.name, args.output / course.name, mode='process-paced')
            metrics.append(item)
            print(course.name, item['outcome'], item['ticks'], flush=True)
        for mode, late in [('process-fast', None), ('latency', None), ('latency', 1), ('latency', 5)]:
            label = f'{mode}-late-{late}'
            metrics.append(run_probe('lj-gap2-then-up', args.output / label, mode=mode, late=late))
        (args.output / 'metrics.json').write_text(json.dumps(metrics, default=str, indent=2) + '\n',
                                                encoding='utf-8', newline='\n')
    else:
        results = []
        for course in (*all_courses(), *long_jump_courses()):
            issued = []

            class Backend(CalculatorBackend):
                def step(self, action, deadline, *, observation_request=None):
                    issued.append({'request_sequence_id': action.request_sequence_id,
                                   'movement': asdict(action.movement)})
                    return super().step(action, deadline, observation_request=observation_request)

            with (args.output / f'trace-{course.name}.jsonl').open('w', encoding='utf-8', newline='\n') as stream:
                def record(row):
                    row['issued_movement_v1'] = list(issued)
                    issued.clear()
                    stream.write(json.dumps(row, ensure_ascii=False) + '\n')

                result = runner.run(runner.Scenario(course.name, course_scene(course), course.start, course.goal,
                                     yaw_degrees=course.yaw_degrees, max_ticks=600, damage_points=course.damage_budget),
                                    trace_sink=record, backend_factory=Backend)
            results.append(result_metrics(result))
            print(course.name, result.outcome, result.ticks, flush=True)
        (args.output / 'summary.json').write_text(json.dumps({'courses': results}, indent=2) + '\n',
                                                encoding='utf-8', newline='\n')
    if COUNTS is not None:
        DUMP()


if __name__ == '__main__':
    main()
