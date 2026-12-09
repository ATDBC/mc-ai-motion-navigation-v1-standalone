"""T183: reversing inside a corridor and before a platform's open edge."""
from contextlib import ExitStack
import unittest
from unittest.mock import patch

from mc2p.motion_nav import route_docking
from tests.sim.backend import Scene
from tests.sim.handoff_scenarios import geometry, run_one


def revision_task(scenario, *, delay=5, variant='normal', urgency='default'):
    return dict(sample_id=f't183-test__{scenario}__{variant}__n{delay}',
        scenario=scenario, variant=variant, urgency=urgency, delay=delay,
        setting='off', reference=False, group='T183', family='T183')


def observed_revision(task):
    selected = []
    original = route_docking.select_connection_fallback_entry

    def select(candidate, frame, **kwargs):
        result = original(candidate, frame, **kwargs)
        if result is not None:
            selected.append((candidate.request_id, frame.body.movement_tick_id))
        return result

    with ExitStack() as hooks:
        hooks.enter_context(patch.object(route_docking, 'select_connection_fallback_entry', select))
        if task['scenario'] == 'platform-end':
            # This scene deliberately has no catcher below the gap. Keep this
            # override local; the normal runner still adds its usual floor.
            hooks.enter_context(patch.object(Scene, 'with_floor', lambda scene: scene))
        row, trace = run_one(task)
    accepted = [admission for admission in row['admissions']
                if admission.get('route_id') is not None
                and (admission['request_id'], admission['tick']) in selected]
    applied_route_ids = {frame.get('sampled_route_id') or frame.get('applied_route_id')
                         for frame in trace
                         if any(frame.get('sampled_input', {}).get(axis)
                                for axis in ('forward', 'strafe', 'jump'))}
    used = [admission for admission in accepted if admission['route_id'] in applied_route_ids]
    return row, trace, used


class DockingSceneTests(unittest.TestCase):
    def test_geometry_keeps_corridor_walls_and_open_platform_gap(self):
        corridor, start, first, _, _ = geometry('corridor-uturn')
        self.assertEqual(len(corridor.solids), 508)
        self.assertEqual(start, (.5, 64., .5))
        self.assertEqual(first, (.5, 64., 30.5))
        self.assertTrue(all((0, 63, z) in corridor.solids for z in range(-24, 46)))
        self.assertTrue(all((x, y, z) in corridor.solids for x in (-1, 1)
                            for y in (64, 65, 66) for z in range(-25, 47)))
        self.assertTrue(all((0, y, z) in corridor.solids
                            for y in (64, 65, 66) for z in (-25, 46)))
        platform, start, first, _, _ = geometry('platform-end')
        self.assertEqual(len(platform.solids), 243)
        self.assertEqual(start, (.5, 64., .5))
        self.assertEqual(first, (.5, 64., 20.5))
        self.assertFalse(any(z in (15, 16) for x, y, z in platform.solids))

    def test_corridor_uturn_accepts_fallback_and_arrives_without_damage(self):
        row, _, used = observed_revision(revision_task('corridor-uturn'))
        self.assertEqual(row['outcome'], 'success', row.get('terminal_reason'))
        self.assertEqual(row['damage'], 0.)
        self.assertTrue(used, 'the revised route did not use a fallback connection')

    def test_platform_end_accepts_fallback_and_arrives_without_damage(self):
        row, _, used = observed_revision(revision_task(
            'platform-end', delay=14, variant='2.0', urgency='unhurried'))
        self.assertEqual(row['outcome'], 'success', row.get('terminal_reason'))
        self.assertEqual(row['damage'], 0.)
        self.assertTrue(used, 'choose a covered platform-end combination from the 64-run matrix')


if __name__ == '__main__':
    unittest.main()
