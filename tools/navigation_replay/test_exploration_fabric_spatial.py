import gzip
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from scripts.exploration_fabric_runtime import build_fixture_from_scene
from tests.sim.backend import Scene
from tools.navigation_replay import exploration, exploration_fabric, scene_maps


class ExplorationFabricSpatialTests(unittest.TestCase):
    def test_replays_geometry_controls_and_observation_changes_in_shared_frames(self):
        core = Scene({(0, 5, 0): 'minecraft:grass_block',
                      (0, 6, 1): 'minecraft:snow[layers=4]'}, ((0, 2), (3, 9), (0, 2)))
        start, goal = (.5, 6., .5), (2.5, 6., 2.5)
        fixture = build_fixture_from_scene('sample', core, start, goal, offset=(0, 0, 0))
        offset = (100, 10, 200)

        def world(point):
            return [value + o for value, o in zip(point, offset)]

        def valid(value):
            return dict(status='valid', value=value)

        def block(point, material, kind):
            return dict(position=world(point), block_id=f'minecraft:{material}', fluid_id=None,
                        sources=['surface_depth'], collision=dict(kind=kind, boxes=[], reason=None))

        def observed(seq, point, *, episode='a', **groups):
            return dict(record_type='step', payload=dict(backend_result=dict(observation=dict(
                source_backend='fabric', episode_id=episode, sequence_id=seq,
                client_sample=dict(clock_id='client'), controller_clock_id='controller',
                received_at_monotonic_ns=seq * 100, world_time_ticks=valid(seq),
                position=valid(dict(zip('xyz', world(point)))), **groups))))

        def perceive(blocks, **fields):
            return valid(dict(blocks=blocks, **fields))

        def movement(tick, point, **fields):
            return dict(movement_tick=tick + 10, observation_sequence=tick + 1,
                        position=world(point), yaw_radians=.5, route_id='walk-1', **fields)

        trial = dict(scene='sample', start=world(start), goal=world(goal), offset=offset,
                     exploration_start_movement_tick=10, arrival_tick=13, distance=3.0, outcome='arrived',
                     start_pose=dict(position=world(start), yaw_degrees=25., observation_sequence=1))
        row1, row2, row3 = (.7, 6., .5), (1.4, 6., .5), (3.5, 4., .5)
        rows = [
            movement(1, row1, on_ground=True, horizontal_speed=5.5,
                     applied_movement=dict(forward=1, strafe=-1, sprint=True, jump=True),
                     route_points=[world(row1), world(goal)], navigation_checkpoint_id=7,
                     gate_events_new=[dict(type='放下', gate_id=7, point=world(row2),
                                           direction=[1, 0], half_width=[-.2, .4])],
                     s='reference', s_position=world(row2)),
            movement(2, row2, action_request_sequence=7, observation_to_dispatch_ns=10,
                     pre_position=world(row1), applied_movement={}, s='G', s_position=world(goal)),
            movement(3, row3),
        ]
        floor, learned_air, query_air = (0, 5, 0), (1, 6, 0), (1, 7, 1)
        trace = [
            observed(1, start, perception=perceive([]), self_state=valid(dict(eye_height_blocks=1.62)),
                     pitch_degrees=valid(5.), is_on_ground=valid(True)),
            observed(2, row1, perception=perceive([block(floor, 'grass_block', 'full_cube')],
                     horizontal_fov_degrees=120., vertical_fov_degrees=120., max_block_distance=16.,
                     visible_air_cells=dict(origin=world(learned_air), offsets=[[0, 0, 0]]),
                     air_query_results=[dict(position=world(query_air), status='visible_air',
                                             observer_distance_blocks=2., lower_region_visible=True)])),
            observed(3, row2, perception=perceive([block(floor, 'air', 'empty'),
                                                  block(learned_air, 'stone', 'full_cube')]),
                     targeting=valid(dict(hit_kind='block', hit_position=dict(zip('xyz', world(row2)))))),
            observed(4, row3, episode='b', perception=dict(status='missing')),
        ]
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'trace.jsonl'
            path.write_text(''.join(json.dumps(row) + '\n' for row in trace), encoding='utf-8')
            frame_path = path.with_name('frames.jsonl.gz')
            with gzip.open(frame_path, 'wt', encoding='utf-8') as stream:
                stream.writelines(json.dumps(row) + '\n' for row in rows)
            with (patch.object(exploration_fabric, 'build_fixture', return_value=fixture),
                  patch.object(exploration_fabric, 'simulation_scene', return_value=(core, start, goal))):
                scene = exploration_fabric.replay_scene(trial, path, frame_path)

        spatial = scene['spatial']
        self.assertEqual(spatial['vision'], dict(horizontal=120., vertical=120., range=16.))
        self.assertEqual(spatial['start'], list(start))
        self.assertEqual(spatial['goal'], list(goal))
        self.assertEqual(spatial['base'], 6)
        ground = {tuple(tile[:3]): tile[3:] for tile in spatial['terrain']}
        self.assertEqual(ground[(0, 6, 1)], ['snow', 'boxes', [[0., 0., 0., 1., .375, 1.]]])
        self.assertIn((3, 3, 0), ground)
        self.assertNotIn((1, 3, 1), ground)

        old_frame = scene['frames'][1]
        self.assertEqual(old_frame['v'], 4.)
        self.assertEqual(old_frame['b'], [.7, .5])
        self.assertEqual(old_frame['new'], [[0, 0, 0, 2, 0, 0], [1, 0, 0, 0, 1, 0]])
        initial, first, second, last = (frame['spatial'] for frame in scene['frames'])
        self.assertEqual((initial['eye_height'], initial['ground'], initial['pitch']),
                         (1.62, True, math.radians(5.)))
        self.assertIsNone(initial['keys'])
        self.assertEqual(first['speed'], 5.5)
        self.assertEqual(first['keys'], ['W', 'D', 'Ctrl', 'Space'])
        self.assertEqual(exploration_fabric.movement_keys(dict(forward=1, sneak=True)), ['W', 'Shift'])
        self.assertEqual(first['nav'], [list(row1), list(goal)])
        self.assertEqual(first['active_gate'], 7)
        self.assertEqual(first['gates'], [dict(id=7, state='放下', p=list(row2), direction=[1, 0], widths=[-.2, .4])])
        self.assertEqual(first['explore'], list(row2))
        self.assertEqual(first['air'], [list(learned_air), list(query_air)])
        self.assertEqual(first['air_delta'], [[*learned_air, 1]])
        self.assertTrue(all(spatial['mined_delta'] == [] for spatial in (initial, first, second, last)))
        self.assertEqual(first['seen'], [0])
        self.assertEqual(first['delta'], [[0, 1]])
        self.assertIsNone(first['handoff'])
        self.assertEqual(second['handoff'], list(row1))
        self.assertIsNone(second['explore'])
        self.assertEqual(second['keys'], [])
        self.assertEqual(second['delta'], [[0, 0], [1, 1]])
        self.assertEqual(second['air_delta'], [[*floor, 1], [*learned_air, 0]])
        self.assertEqual(second['look'], list(row2))
        self.assertEqual(last['delta'], [[1, 0]])
        self.assertEqual(last['air_delta'], [[*floor, 0]])
        self.assertIsNone(last['eye_height'])
        self.assertIsNone(last['ground'])
        self.assertIsNone(last['speed'])
        self.assertIsNone(last['look'])

    def test_replays_confirmed_mining_and_placement_together(self):
        core = Scene({(0, 5, 0): 'minecraft:stone'}, ((0, 2), (3, 9), (0, 2)))
        start, goal = (.5, 6., .5), (1.5, 6., .5)
        fixture = build_fixture_from_scene('sample', core, start, goal, offset=(0, 0, 0))
        offset = (100, 10, 200)
        world = lambda p: [v + o for v, o in zip(p, offset)]
        valid = lambda v: dict(status='valid', value=v)
        placed_cell = (0, 6, 0)
        mined_cell = (0, 5, 0)
        trial = dict(
            scene='sample', start=world(start), goal=world(goal), offset=offset,
            exploration_start_movement_tick=10, arrival_tick=13, distance=1.0, outcome='arrived',
            confirmed_placements=1, confirmed_minings=1,
            start_pose=dict(position=world(start), yaw_degrees=0., observation_sequence=1),
        )
        rows = [
            dict(movement_tick=11, observation_sequence=2, position=world((.5, 7., .5)), yaw_radians=0.),
            dict(movement_tick=12, observation_sequence=3, position=world(goal), yaw_radians=0.),
            dict(movement_tick=13, observation_sequence=4, position=world(goal), yaw_radians=0.),
        ]
        trace = [
            dict(record_type='step', payload=dict(backend_result=dict(observation=dict(
                source_backend='fabric', episode_id='ep', sequence_id=1,
                client_sample=dict(clock_id='c'), controller_clock_id='ctrl',
                received_at_monotonic_ns=100, world_time_ticks=valid(1),
                position=valid(dict(zip('xyz', world(start)))),
                perception=valid(dict(blocks=[dict(
                    position=world((0, 5, 0)), block_id='minecraft:stone', fluid_id=None,
                    sources=['surface_depth'], collision=dict(kind='full_cube', boxes=[], reason=None),
                )])),
            )))),
            dict(record_type='step', payload=dict(backend_result=dict(observation=dict(
                source_backend='fabric', episode_id='ep', sequence_id=2,
                client_sample=dict(clock_id='c'), controller_clock_id='ctrl',
                received_at_monotonic_ns=200, world_time_ticks=valid(2),
                position=valid(dict(zip('xyz', world((.5, 7., .5))))),
                perception=valid(dict(blocks=[dict(
                    position=world(placed_cell), block_id='minecraft:cobblestone', fluid_id=None,
                    sources=['surface_depth'], collision=dict(kind='full_cube', boxes=[], reason=None),
                )], visible_air_cells=dict(origin=world(mined_cell), offsets=[[0, 0, 0]]))),
            )))),
            dict(record_type='step', payload=dict(backend_result=dict(observation=dict(
                source_backend='fabric', episode_id='ep', sequence_id=3,
                client_sample=dict(clock_id='c'), controller_clock_id='ctrl',
                received_at_monotonic_ns=300, world_time_ticks=valid(3),
                position=valid(dict(zip('xyz', world(goal)))),
                perception=valid(dict(blocks=[], visible_air_cells=dict(
                    origin=world(mined_cell), offsets=[[0, 0, 0]],
                ))),
            )))),
            dict(record_type='step', payload=dict(backend_result=dict(observation=dict(
                source_backend='fabric', episode_id='ep', sequence_id=4,
                client_sample=dict(clock_id='c'), controller_clock_id='ctrl',
                received_at_monotonic_ns=400, world_time_ticks=valid(4),
                position=valid(dict(zip('xyz', world(goal)))),
                perception=valid(dict(blocks=[dict(
                    position=world(mined_cell), block_id='minecraft:cobblestone', fluid_id=None,
                    sources=['surface_depth'], collision=dict(kind='full_cube', boxes=[], reason=None),
                )])),
            )))),
        ]
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'trace.jsonl'
            path.write_text(''.join(json.dumps(r) + '\n' for r in trace), encoding='utf-8')
            frame_path = path.with_name('frames.jsonl.gz')
            with gzip.open(frame_path, 'wt', encoding='utf-8') as stream:
                stream.writelines(json.dumps(r) + '\n' for r in rows)
            with (patch.object(exploration_fabric, 'build_fixture', return_value=fixture),
                  patch.object(exploration_fabric, 'simulation_scene', return_value=(core, start, goal))):
                scene = exploration_fabric.replay_scene(trial, path, frame_path)

        self.assertEqual(scene['stats']['placements'], 1)
        self.assertEqual(scene['stats']['minings'], 1)
        self.assertEqual([f['spatial']['mined_delta'] for f in scene['frames']],
                         [[], [[*mined_cell, 1]], [], [[*mined_cell, 0]]])
        mine_events = [event for frame in scene['frames'] for event in frame['ev'] if event['kind'] == 'mine']
        self.assertEqual(mine_events, [dict(kind='mine', text='挖掘方块 (0, 5, 0)')])
        placed_tiles = [tile for tile in scene['spatial']['seen_tiles'] if tile[3] == 'placed']
        self.assertEqual(len(placed_tiles), 1)
        self.assertEqual(placed_tiles[0][:3], [0, 6, 0])
        place_events = [ev for frame in scene['frames'] for ev in frame['ev'] if ev['kind'] == 'place']
        self.assertEqual(place_events, [dict(kind='place', text='放置方块 (0, 6, 0)')])

    def test_fabric_source_labels_composed_and_legacy_policies(self):
        placement = dict(task_budget=3, block_cost_equiv_blocks=.8)
        mining = dict(task_budget=2, dig_equiv_blocks=1.0)
        direct = dict(preset='direct', placement=None, mining=mining, unknown_detour_factor=1.8)
        cases = (
            (direct, 'D156 direct 纯挖'),
            (dict(direct, placement=placement), 'D156 direct 挖搭'),
            (dict(direct, preset='tunnel_and_bridge', placement=placement), 'D156 tunnel_and_bridge 挖搭'),
            (dict(direct, placement=placement, mining=None), 'D156 direct 纯放'),
            (dict(direct, placement=placement, mining=None, empty_hotbar=True), 'D156 direct 纯放 空方块栏'),
            (dict(direct, preset='pure_locomotion', mining=None), 'D156 pure_locomotion 纯移动'),
            (dict(block_cost_equiv_blocks=2.5, task_budget=3), 'D156 eq=2.5'),
            (dict(block_cost_equiv_blocks=2.5, empty_hotbar=True), 'D156 空方块栏'),
        )
        with tempfile.TemporaryDirectory() as folder:
            summary = Path(folder) / 'exploration-summary.json'
            (summary.parent / 'frames.jsonl.gz').touch()
            for policy, tag in cases:
                with self.subTest(tag=tag):
                    trial = dict(scene='d156-thin-stone-wall', outcome='arrived',
                                 trace_file='frames.jsonl.gz', elapsed_ticks=40)
                    if 'mining' in policy:
                        trial.update(confirmed_minings=2 if policy['mining'] else 0, remaining_mining_budget=0)
                    summary.write_text(json.dumps(dict(trials=[trial], terrain_change_policy=policy)),
                                       encoding='utf-8')
                    source = exploration.fabric_source(summary)
                    self.assertIn(f' · {tag} · ', source.metadata['label'])
                    self.assertEqual(source.metadata['params']['terrain_change_policy'], policy)
                    key = 'd156_thin_stone_wall'
                    stats = source.metadata['scenes'][key]['stats']
                    replay_trial = source.scenes[key][0]
                    if 'confirmed_minings' in trial:
                        self.assertEqual(stats['minings'], trial['confirmed_minings'])
                        self.assertEqual(replay_trial['confirmed_minings'], trial['confirmed_minings'])
                        self.assertEqual(replay_trial['remaining_mining_budget'], 0)
                    else:
                        self.assertNotIn('minings', stats)

    def test_d156_catalog_loads_mining_and_headroom_scenes(self):
        store = scene_maps.MapCatalogStore()
        scenes = ('d156-thin-stone-wall', 'd156-thick-mountain-detour', 'd156-dig-and-bridge',
                  'd156-headroom-ledge', 'd156-overhang-shaft',
                  'd156-stair-descend-mine', 'd156-stair-descend-pit-trap')
        groups = {group['name']: group['scenes'] for group in store.catalog()['groups']}
        entries = {entry['id']: entry for entry in groups.get('地形改造 (D156)', [])}
        for scene_id in scenes:
            with self.subTest(scene=scene_id):
                self.assertIn(scene_id, entries)
                payload = store.get(scene_id)
                self.assertEqual(payload['group'], '地形改造 (D156)')
                self.assertNotEqual(payload['title'], scene_id)
                self.assertEqual(payload['description'], entries[scene_id]['description'])
                kinds = {tile[3] for tile in payload['tiles']}
                self.assertTrue({'bedrock', 'stone'} <= kinds)
                if scene_id in ('d156-dig-and-bridge', 'd156-stair-descend-pit-trap'):
                    self.assertIn('magma', kinds)

    def test_spatial_tile_classifies_d156_materials(self):
        scene = Scene({}, ((0, 0), (0, 0), (0, 0)))
        for material, expected in [('bedrock', 'bedrock'), ('magma_block', 'magma'), ('stone', 'stone')]:
            with self.subTest(material=material):
                block = scene.geometry(f'minecraft:{material}')
                self.assertEqual(exploration_fabric.spatial_tile((0, 0, 0), block)[3], expected)
        cobble = scene.geometry('minecraft:cobblestone')
        self.assertEqual(exploration_fabric.spatial_tile((0, 0, 0), cobble, placed=True)[3], 'placed')


if __name__ == '__main__':
    unittest.main()
