"""Behavior checks for event-relative exploration push fixtures."""
from types import SimpleNamespace
import unittest

from scripts.exploration_push_gauge import WalkingImpulse, cases, classify_result


class GaugeTests(unittest.TestCase):
    def event(self, level='knock'):
        world = SimpleNamespace(cell=lambda p: SimpleNamespace(knowledge=SimpleNamespace(value='air')))
        actor = SimpleNamespace(state=SimpleNamespace(value='exploring'), navigation=SimpleNamespace(
            runtime=SimpleNamespace(navigation_observation_adapter=SimpleNamespace(
                latest_frame=SimpleNamespace(world=world))),
            session=SimpleNamespace(active_route=None)))
        config = dict(level=level, timing=1, direction='fwd')
        return WalkingImpulse(config, [actor]), actor

    @staticmethod
    def body(x, z, *, on_ground=True):
        return SimpleNamespace(position=(x, 64., z), on_ground=on_ground,
            horizontal_collision=False, yaw_radians=0., velocity_blocks_per_tick=(0., 0., .2))

    def test_turn_uses_displacement_immediately_before_impulse(self):
        event, _ = self.event()
        event.observe(1, self.body(0, 0), self.body(0, .2))
        impulse = event.observe(2, self.body(0, .2), self.body(.2, .2))
        self.assertEqual(impulse, (.4, .36, 0.))

    def test_knock2_reuses_first_direction_after_twelve_ticks(self):
        event, _ = self.event('knock2')
        event.observe(1, self.body(0, 0), self.body(0, .2))
        first = event.observe(2, self.body(0, .2), self.body(.2, .2))
        for tick in range(3, 14):
            self.assertIsNone(event.observe(tick, self.body(.2, .2), self.body(.2, .3)))
        self.assertEqual(event.observe(14, self.body(.2, .3), self.body(.2, .4)), first)
        self.assertEqual([p['tick'] for p in event.pushes], [2, 14])

    def test_arrival_before_due_tick_does_not_inject_during_release(self):
        event, actor = self.event()
        event.observe(1, self.body(0, 0), self.body(0, .2))
        actor.state.value = 'arrived'
        self.assertIsNone(event.observe(2, self.body(0, .2), self.body(0, .2)))
        self.assertEqual(event.pushes, [])

    def test_matrix_contains_requested_controls_and_conditions(self):
        configs = cases()
        self.assertEqual(sum(c['suite'] == 'A' for c in configs), 288)
        self.assertEqual(sum(c['suite'] == 'B' for c in configs), 20)
        self.assertEqual(sum(c['suite'] == 'control' for c in configs), 32)
        controls = [i for i, c in enumerate(configs) if c['suite'] == 'control']
        self.assertEqual(controls, list(range(0, 320, 10)))

    def test_failure_in_flat_scene_is_not_excused_by_reason_string(self):
        result = SimpleNamespace(result='failed', reason='no_route', final_position=(3., 64., 3.))
        scene = SimpleNamespace(volume=((0, 8), (63, 68), (0, 8)))
        self.assertEqual(classify_result(result, scene)[0], 'true_failure')


if __name__ == '__main__':
    unittest.main()
