import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from tools.navigation_replay import exploration_simulation_spatial
from tools.navigation_replay.exploration import ExplorationStore


class ExplorationSimulationSpatialTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.sources = self.root / 'sources'
        self.fixtures = self.root / 'fixtures'
        self.sources.mkdir()
        self.fixtures.mkdir()
        self.bundle = self.sources / 'capture.json'
        self.fixture_path = self.fixtures / 'group.json'
        self.reference = dict(file=self.fixture_path.name, revision='r1')
        self.scene = dict(fixture_id='fixture-key', start=[.5, .5], goal=[2.5, .5], stats={}, frames=[
            dict(t=2, b=[.5, .5], new=[[1, 0, 2, 2, 2, 2], [0, 1, 2, 0, 2, 0], [2, 0, 2, 2, 2]]),
            dict(t=3, b=[1.5, .5], new=[[1, 0, 0, 2, 1, 0]]),
            dict(t=4, b=[2.5, .5], new=[]),
        ])
        self.archive = dict(revision='r1', scenes={'fixture-key': dict(
            start=[.5, 1., .5], goal=[2.5, 1., .5], volume=[[-2, 4], [-2, 4], [-2, 4]],
            layout=dict(size_blocks=[3, 2], floor_y=0), solids=[
                [0, -2, 0, 'minecraft:stone'], [0, -1, 0, 'minecraft:stone'],
                [-1, 0, 0, 'minecraft:stone'], [1, 0, 0, 'minecraft:grass_block'],
                [1, 1, 0, 'minecraft:smooth_stone_slab[type=bottom]'], [1, 2, 0, 'minecraft:stone'],
                [0, 1, 1, 'minecraft:snow[layers=1]'], [2, 0, 0, 'minecraft:stone'],
            ])})
        self.fixture_path.write_text(json.dumps(self.archive), encoding='utf-8')
        self.bundle.write_text(json.dumps(dict(id='recorded', fixture=self.reference,
                                               scenes={'view-id': self.scene})), encoding='utf-8')

    def test_loads_only_requested_projection_and_reuses_the_matched_fixture(self):
        store = ExplorationStore(self.root, self.root / 'cache', simulation_roots=(self.sources,))
        original = self.bundle.read_bytes()
        with patch.object(exploration_simulation_spatial, 'read_json',
                          wraps=exploration_simulation_spatial.read_json) as read:
            source, = store.catalog()['sources']
            self.assertNotIn('spatial', source)
            read.assert_not_called()
            scene = store.get('recorded', 'view-id')
            self.assertEqual(store.get('recorded', 'view-id'), scene)
            read.assert_called_once_with(self.fixture_path)
        spatial = scene['spatial']
        self.assertTrue(spatial['projected'])
        self.assertEqual(spatial['base'], 1)
        self.assertEqual(spatial['start'], [.5, 1., .5])
        self.assertEqual(spatial['goal'], [2.5, 1., .5])
        self.assertIsNone(spatial['vision'])
        tiles = {tuple(tile[:3]): tile[3:] for tile in spatial['terrain']}
        self.assertEqual(len(tiles), 5)
        self.assertEqual(tiles[(1, 1, 0)], ['stone', 'boxes', [[0., 0., 0., 1., .5, 1.]]])
        self.assertEqual([tile[:3] for tile in spatial['seen_tiles']], [[1, 0, 0], [1, 1, 0], [1, 2, 0]])
        first, second, third = scene['frames']
        self.assertEqual(first['spatial'], dict(delta=[[0, 1], [1, 1], [2, 1]]))
        self.assertEqual(second['spatial'], dict(delta=[[1, 0], [2, 0]]))
        self.assertNotIn('spatial', third)
        self.assertEqual([{k: v for k, v in frame.items() if k != 'spatial'} for frame in scene['frames']],
                         self.scene['frames'])
        self.assertEqual(self.bundle.read_bytes(), original)
        self.fixture_path.write_text(json.dumps(dict(self.archive, revision='revision-changed')), encoding='utf-8')
        self.assertEqual(store.get('recorded', 'view-id'), self.scene)

    def test_skips_projection_when_fixture_link_or_endpoints_do_not_match(self):
        for scene, reference in (
            (self.scene, dict(self.reference, file='../fixtures/group.json')),
            (self.scene, dict(self.reference, file='unavailable.json')),
            (self.scene, dict(self.reference, revision='r2')),
            (dict(self.scene, fixture_id='another-id'), self.reference),
            (dict(self.scene, start=[1.5, .5]), self.reference),
            (dict(self.scene, goal=[3.5, .5]), self.reference),
        ):
            with self.subTest(scene=scene['fixture_id'], reference=reference):
                self.assertIs(exploration_simulation_spatial.project_scene(scene, self.bundle, reference), scene)


if __name__ == '__main__':
    unittest.main()
