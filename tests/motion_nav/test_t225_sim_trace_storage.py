"""T225 simulation diagnostics retain their exact result outside control."""
from dataclasses import asdict, replace
import gc
import unittest
import weakref
from tests.sim import explore_runner as subject
from tests.motion_nav.test_exploration_driver import _corner


class _WeakRow(dict):
    pass


class SimulationTraceStorageTests(unittest.TestCase):
    def test_spool_releases_written_row_and_preserves_nested_values(self):
        rows = subject._FrameRows()
        original = _WeakRow(position=(1., 64., 2.), planning_results=({'path': [(1, 2, 3)]},),
                            tick_ns=123, active_waits=(), excluded=[{'questions': ((1, 2, 3),)}])
        expected = dict(original)
        reference = weakref.ref(original)
        try:
            rows.append(original)
            del original
            gc.collect()
            self.assertIsNone(reference())
            self.assertEqual(rows.read(), [expected])
        finally:
            rows.close()

    def test_same_input_result_is_field_for_field_equal_after_spooling(self):
        scene, start, goal = _corner()
        sink_rows = []
        def capture(row):
            row['sink_details'] = dict(index=len(sink_rows), route_points=((1, 64, 2),))
            sink_rows.append(row['sink_details'])
        result = subject.run_exploration(scene, start, goal, trace_sink=capture)
        self.assertEqual([row['sink_details'] for row in result.trace], sink_rows)
        rows = subject._FrameRows()
        try:
            for row in result.trace:
                rows.append(row)
            replayed = replace(result, trace=rows.read())
        finally:
            rows.close()
        self.assertEqual(asdict(result), asdict(replayed))
        self.assertEqual(result.result, 'arrived')
        advanced = [row for row in result.trace if row['search_client_ns'] > 0]
        self.assertTrue(advanced)
        for row in advanced:
            self.assertIsInstance(row['search_status'], str)
            self.assertGreater(row['search_client_ns'], 0)
            self.assertLessEqual(row['search_client_ns'], row['tick_ns'])

    def test_release_frame_has_no_stale_search_sample(self):
        result = subject.run_exploration(*_corner(), max_ticks=1)
        self.assertEqual(result.result, 'timeout')
        self.assertTrue(result.trace[-1]['released'])
        advanced = [row for row in result.trace if row['search_client_ns'] > 0]
        released = [row for row in result.trace if row['search_client_ns'] == 0]
        self.assertTrue(advanced)
        self.assertTrue(released)
        for row in released:
            self.assertIsNone(row['search_status'])


if __name__ == '__main__':
    unittest.main()
