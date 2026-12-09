"""GC ownership measurements stay within explicit diagnostic root graphs."""
import gc
import json
from pathlib import Path
import tempfile
import types
import unittest
from unittest.mock import patch

from scripts.exploration_fabric_runtime import (
    exploration_object_census, write_exploration_object_census,
)


class ObjectCensusChecks(unittest.TestCase):
    def test_ordered_ownership_deduplicates_shared_objects_and_stops_boundaries(self):
        shared, truth = [object()], [object()]
        backend = types.SimpleNamespace(truth=truth)
        actor = types.SimpleNamespace(shared=shared, backend=backend)
        fixture = [shared]
        objects = [shared, truth, backend, actor, actor.__dict__, backend.__dict__, fixture]
        with patch.object(gc, 'get_objects', return_value=objects):
            row = exploration_object_census(
                dict(fixture=dict(rows=fixture), actor=dict(runtime=actor)),
                excluded=(backend,), metadata=dict(stage='end'))
        self.assertEqual(row['tracked_objects'], 7)
        self.assertEqual(row['groups']['fixture']['count'], 2)
        self.assertEqual(row['groups']['actor']['count'], 2)
        self.assertEqual(row['groups']['other']['count'], 3)
        self.assertEqual(row['groups']['actor']['reachable_count'], 3)
        self.assertEqual(row['groups']['actor']['shared_with_prior_groups'], 1)
        self.assertEqual(sum(group['count'] for group in row['groups'].values()), 7)
        actor_types = {entry['type']: entry for entry in row['groups']['actor']['top_types']}
        self.assertEqual(actor_types['types.SimpleNamespace']['owners'], dict(runtime=1))
        self.assertEqual(actor_types['builtins.dict']['paths'], ['runtime.__dict__'])

    def test_actor_specific_boundary_keeps_trace_owned_by_fixture(self):
        trace = [[]]
        actor = types.SimpleNamespace(trace=trace)
        with patch.object(gc, 'get_objects', return_value=[trace, trace[0], actor, actor.__dict__]):
            row = exploration_object_census(dict(fixture=dict(trace=trace), actor=dict(runtime=actor)),
                                             boundaries=dict(actor=(trace,)))
        self.assertEqual(row['groups']['fixture']['count'], 2)
        self.assertEqual(row['groups']['actor']['count'], 2)
        self.assertEqual(row['groups']['actor']['reachable_count'], 2)
        self.assertEqual(row['groups']['actor']['shared_with_prior_groups'], 0)

    def test_function_and_module_edges_do_not_claim_their_globals(self):
        hidden = []
        module = types.ModuleType('census_fixture')
        module.hidden = hidden
        function = lambda: hidden
        root = [module, function]
        with patch.object(gc, 'get_objects', return_value=[hidden, module, function, root]):
            row = exploration_object_census(dict(actor=dict(runtime=root)))
        self.assertEqual(row['groups']['actor']['count'], 1)
        self.assertEqual(row['groups']['other']['count'], 3)

    def test_writer_appends_independent_jsonl_and_preserves_gc_policy(self):
        enabled, thresholds, callbacks = gc.isenabled(), gc.get_threshold(), list(gc.callbacks)
        root = [object()]
        with tempfile.TemporaryDirectory() as directory:
            for stage in ('intermediate', 'end'):
                path = write_exploration_object_census(directory,
                    dict(actor=dict(runtime=root)), metadata=dict(stage=stage))
            data = Path(path).read_bytes()
            rows = [json.loads(line) for line in data.splitlines()]
        self.assertNotIn(b'\r\n', data)
        self.assertEqual([row['metadata']['stage'] for row in rows], ['intermediate', 'end'])
        for row in rows:
            self.assertEqual(sum(group['count'] for group in row['groups'].values()), row['tracked_objects'])
        self.assertEqual((gc.isenabled(), gc.get_threshold(), list(gc.callbacks)),
                         (enabled, thresholds, callbacks))


if __name__ == '__main__':
    unittest.main()
