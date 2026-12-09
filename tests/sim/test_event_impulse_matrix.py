"""Behavior checks for the event-aligned comparison harness."""
import unittest

from tests.sim.event_impulse_matrix import (
    EventRecordingBackend, baseline_tasks, make_plan, pair_status,
    recovery_measurement, sample_id,
)


class EventImpulseMatrixTests(unittest.TestCase):
    def test_baselines_have_one_takeoff_behavior_per_course(self):
        from tests.sim.continuity_courses import all_courses, long_jump_courses
        expected = {course.name for course in (*all_courses(), *long_jump_courses())}
        tasks = baseline_tasks()
        self.assertEqual({task['course'] for task in tasks}, expected)
        self.assertEqual(len(tasks), len(expected))
        self.assertTrue(all('enabled' not in task for task in tasks))
        self.assertTrue(all(sample_id(task).endswith('--sync') for task in tasks))

    def test_event_plan_schedules_one_sample_for_each_event_and_impulse(self):
        plan = make_plan([dict(course='two-jumps', events=[{}, {}], seconds=1.)], 4)
        tasks = plan['tasks']
        keys = {(task['target_jump'], task['timing'], task['offset'], task['disturbance'])
                for task in tasks}
        self.assertEqual(len(tasks), 2 * 4 * 8)
        self.assertEqual(len(keys), len(tasks))
        self.assertEqual(plan['selected_runs'], len(tasks))
        self.assertTrue(all('enabled' not in task for task in tasks))

    def test_missing_event_excludes_pair(self):
        self.assertEqual(pair_status({"status": "applied"},
                                     {"status": "event_missing"}), "event_missing")
        self.assertEqual(pair_status({"status": "applied"},
                                     {"status": "guard_blocked"}), "not_both_applied")
        self.assertEqual(pair_status({"status": "applied"},
                                     {"status": "applied"}), "paired")

    @staticmethod
    def frame(tick, *, phase="tracking", waiting=False):
        return dict(movement_tick=tick, position=(0., 64., tick * .02),
                    source_bound=True, session_state="executing", driver_state="running",
                    action_kind="WalkSegment", active_waits=1 if waiting else 0,
                    recovery_wait_status=None,
                    body_control_activities=[dict(phase=phase)])

    def test_recovery_requires_three_consecutive_normal_progress_frames(self):
        frames = [self.frame(t) for t in range(1, 9)]
        frames[3] = self.frame(4, phase="entry_recovery")
        frames[4] = self.frame(5, waiting=True)
        self.assertEqual(recovery_measurement(frames, 3, 8),
                         dict(recovery_ticks=3, recovery_tick=6,
                              recovery_censored_ticks=None))

    def test_recovery_does_not_use_pre_injection_frames(self):
        frames = [self.frame(t) for t in range(1, 5)]
        self.assertEqual(recovery_measurement(frames, 3, 4),
                         dict(recovery_ticks=None, recovery_tick=None,
                              recovery_censored_ticks=1))

    def test_recovery_needs_movement_and_unbroken_ticks(self):
        frames = [self.frame(t) for t in (4, 6, 7)]
        self.assertIsNone(recovery_measurement(frames, 4, 7)["recovery_ticks"])
        frames = [dict(self.frame(t), position=(0., 64., 0.)) for t in range(4, 8)]
        self.assertIsNone(recovery_measurement(frames, 4, 7)["recovery_ticks"])

    def test_stopped_perturbations_keep_observing_without_applying(self):
        from mc2p.contracts.action_v1 import MovementV1
        from tests.sim.backend import Perturbations, Scene
        from tests.sim.event_impulses import EventImpulse
        trigger = EventImpulse(1, "landing", 1, (.4, .36, 0.),
                               lambda: {"motion_kind": "long_jump"})
        floor = {(x, 63, z): "minecraft:stone" for x in range(-2, 3) for z in range(-2, 3)}
        backend = EventRecordingBackend([0], Scene(floor, ((-2, 2), (60, 72), (-2, 2))),
                                        (.5, 64., .5), perturbations=Perturbations(event_impulses=trigger))
        backend.matrix_trigger = trigger
        backend.advance(MovementV1(jump=True))
        backend.stop_external_perturbations()
        for _ in range(20):
            backend.advance(MovementV1())
        self.assertEqual(trigger.status, "guard_blocked")
        self.assertIsNotNone(trigger.events[0]["landing_tick"])
        self.assertFalse(trigger.injections[0]["applied"])
        self.assertEqual(trigger.injections[0]["before"], trigger.injections[0]["after"])
        self.assertEqual(backend.applied_perturbations, [])


if __name__ == "__main__":
    unittest.main()
