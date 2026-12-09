"""Native vision follows delayed client chunk loading without leaking truth."""
import math
import unittest

from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter
from mc2p.motion_nav.world_model import CellKnowledge
from scripts.exploration_fabric_runtime import build_fixture
from tests.sim.native_vision import NativeVisionBackend
from tests.motion_nav.exploration_fixtures import goal
from mc2p.motion_nav.support_surfaces import surface_for_body
from mc2p.motion_nav.exploration_search import _surface_at, _prove_polyline
from mc2p.motion_nav.geometry import QueryStatus


class SimChunkLoadingTests(unittest.TestCase):
    def backend(self):
        fixture = build_fixture('maze_01', index=3)
        backend = NativeVisionBackend([100_000_000], fixture.scene, fixture.start,
                                      full_view_air=True, loaded_chunks=set())
        self.addCleanup(backend.close)
        return backend, fixture

    def test_unloaded_teleport_keeps_world_unknown_then_loaded_view_sees_floor_and_air(self):
        backend, fixture = self.backend()
        adapter = NavigationObservationAdapter()
        first = adapter.ingest(backend.observation())
        x, y, z = map(math.floor, fixture.start)
        for cell in ((x, y-1, z+2), (x, y, z+2), (x, y+1, z+2)):
            self.assertIs(first.world.cell(cell).knowledge, CellKnowledge.UNKNOWN)
        self.assertEqual(backend.full_view_air_stats['submitted_candidate_count'], 0)
        target = goal(fixture.start[0], fixture.start[1], fixture.start[2]+2)
        start, missing = surface_for_body(first.world, first.body)
        self.assertIsNone(start)
        self.assertTrue(missing)
        chunks = {(cell[0]//16, cell[2]//16) for cell in fixture.scene.solids}
        backend.set_loaded_chunks(chunks)
        backend.sequence += 1
        loaded = adapter.ingest(backend.observation())
        self.assertIs(loaded.world.cell((x, y-1, z+2)).knowledge, CellKnowledge.BLOCK)
        self.assertIs(loaded.world.cell((x, y, z+2)).knowledge, CellKnowledge.AIR)
        self.assertIs(loaded.world.cell((x, y+1, z+2)).knowledge, CellKnowledge.AIR)
        start, missing = surface_for_body(loaded.world, loaded.body)
        self.assertIsNotNone(start)
        self.assertIsNotNone(_surface_at(loaded.world, target.position)[0])
        proof, status, missing = _prove_polyline(loaded.world, loaded.body,
                                               (loaded.body.position, target.position))
        self.assertIs(status, QueryStatus.FEASIBLE)
        self.assertFalse(missing)
        self.assertEqual(len(proof), 1)

    def test_explicit_unloaded_cell_is_unavailable_and_retry_after_load_has_evidence(self):
        backend, fixture = self.backend()
        x, y, z = map(math.floor, fixture.start)
        cell = (x, y+1, z+2)
        _, unavailable = backend.sense(fixture.start, 1.62, 0., 0., (cell,))
        self.assertEqual(unavailable[0]['status'], 'unavailable')
        backend.set_loaded_chunks({(x//16, z//16)})
        _, visible = backend.sense(fixture.start, 1.62, 0., 0., (cell,))
        self.assertEqual(visible[0]['status'], 'visible_air')
        self.assertIsInstance(visible[0]['lower_region_visible'], bool)


if __name__ == '__main__':
    unittest.main()
