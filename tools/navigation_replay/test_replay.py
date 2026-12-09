import importlib.util
import json
import hashlib
from pathlib import Path
import tempfile
import unittest

HERE = Path(__file__).resolve().parent


class ReplayTests(unittest.TestCase):
    def test_current_terrain_keeps_source_time_separate_from_history_batch(self):
        from types import SimpleNamespace as Obj
        module=self.api('extract')
        block=Obj(position=(1,2,3),block_id='mc2p:navigation_air',
                  collision=Obj(kind='empty'),fluid_id=None,sources=('navigation_volume',))
        source=Obj(request_start_ns=4_990_000_000)
        current=Obj(block=block,last_seen=source,current=True,history_batch_ns=None)
        row=module.terrain_record(current,lambda ns:ns/1e9)
        self.assertEqual(row[7],4.99)
        self.assertEqual(row[8],dict(model='current_history_5s',current=True,history_batch_start=None))
        history=Obj(block=block,last_seen=source,current=False,history_batch_ns=5_000_000_000)
        old=module.terrain_record(history,lambda ns:ns/1e9)
        self.assertEqual(old[7],4.99,'退出批次不能伪装成较新的观察来源')
        self.assertEqual(old[8]['history_batch_start'],5)
        self.assertEqual(module.memory_delta({'a':row},{'a':row})['upsert'],[])
        self.assertEqual(module.memory_delta({'a':row},{'a':old})['upsert'],[old])
        self.assertEqual(len(module.terrain_record(Obj(block=block,last_seen=source),lambda ns:ns/1e9)),8)

    def test_waiting_diagnostic_preserves_new_facts_and_does_not_invent_old_ones(self):
        module=self.api('extract')
        self.assertIsNone(module.waiting_record({}))
        diagnostic={'navigation_waiting':dict(revision=1,category='computation',
            reason='candidate_admission_budget',temporary_candidate={'x':2.5,'y':64,'z':3.5},
            formal_checkpoint=[1.5,64,1.5])}
        self.assertEqual(module.waiting_record(diagnostic),dict(revision=1,category='computation',
            reason='candidate_admission_budget',temporary_candidate=[2.5,64,3.5],
            formal_checkpoint=[1.5,64,1.5]))
        self.assertIsNone(module.search_schedule_record({}))
        schedule=dict(revision=2,mode='urgent_route',budget_ns=2_000_000,required=False,
            urgent=True,foreground_claimed=False,idle_claimed=True,skipped_reason='none',
            control_reserve_ns=3_000_000,final_reserve_ns=1_000_000,
            costs_ns={'idle_search_ns':1200})
        self.assertIs(module.search_schedule_record({'navigation_search_schedule':schedule}),schedule)
        idle=dict(decision_ns=100,mode='required_route',budget_ns=8_000_000,
            elapsed_ns=8_200_000,required=True,urgent=True)
        schedule.update(mode='none',budget_ns=0,previous_idle=idle)
        projected=module.search_schedule_record({'navigation_search_schedule':schedule})
        self.assertEqual(projected['mode'],'none')
        self.assertEqual(projected['previous_idle'],idle)
        self.assertIsNone(module.choice_timing_record({},1_000_000_000))
        timing=dict(publication=['choice',3],requested_ns=1_100_000_000,
            published_ns=1_200_000_000,eligible_ns=None,adopted_ns=None)
        self.assertEqual(module.choice_timing_record({'navigation_choice_timing':timing},1_000_000_000),
            dict(publication=['choice',3],requested_t=.1,published_t=.2,eligible_t=None,adopted_t=None))

    def test_change_submission_does_not_claim_confirmation(self):
        module=self.api('extract')
        change=dict(case='terrain_removed',submitted_at_ns=2000000000,commands=['setblock 7 -61 8 minecraft:air'])
        event=module.change_event(change,None,1000000000)
        self.assertEqual(event['t'],1)
        self.assertIsNone(event['confirmed_t'])
        self.assertEqual(event['blocks'][0]['y'],-61)
        report=dict(case='terrain_removed',submitted_at_ns=2000000000,first_legal_change_ns=2800000000)
        self.assertEqual(module.change_event(change,report,1000000000)['confirmed_t'],1.8)
        del report['case']
        self.assertEqual(module.change_event(change,report,1000000000)['confirmed_t'],1.8)
        report['submitted_at_ns']=1
        self.assertIsNone(module.change_event(change,report,1000000000)['confirmed_t'])

    def test_visible_entity_uses_relative_position_and_disappears(self):
        module=self.api('extract')
        raw=dict(self_state=dict(status='valid',value=dict(position=dict(x=7.5,y=-60,z=4.5))),
                 perception=dict(status='valid',value=dict(visible_entities=[dict(track_id='a',entity_type='minecraft:villager',relative_position=dict(x=.1,y=0,z=4),bounding_box_size=dict(x=.6,y=1.95,z=.6))])))
        self.assertEqual(module.visible_entities(raw)[0]['position'],[7.6,-60,8.5])
        raw['perception']['value']['visible_entities']=[]
        self.assertEqual(module.visible_entities(raw),[])

    def api(self, name):
        spec = importlib.util.find_spec(name)
        self.assertIsNotNone(spec, '回放模块尚未实现：' + name)
        return __import__(name)

    def test_catalog_discovers_matrix_and_unbatched_without_duplicate_runs(self):
        module = self.api('catalog')
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            base = root / 'artifacts/joint-j5'
            run = base / '20260912T100000Z-run'
            (run / 'evidence').mkdir(parents=True)
            manifest = {'case_plan': {'case': 'empty', 'seed': 1}, 'source_archive': {'tree_sha256': 'a'*64}, 'group': 'goal_directed_exploration'}
            (run/'evidence/run-manifest.json').write_text(json.dumps(manifest))
            (run/'evidence/terminal.json').write_text('{}')
            batch = base/'matrix-20260912T100000Z'
            batch.mkdir()
            (batch/'results.json').write_text(json.dumps([{'directory': str(run), 'job': {'case': 'empty', 'seed': 1}, 'engineering': 'valid', 'outcome': 'success'}]))
            rows = module.discover(root)
            self.assertEqual(sum(len(b['runs']) for b in rows), 1)
            self.assertEqual(rows[0]['runs'][0]['case'], 'empty')

    def test_catalog_and_store_expose_sealed_motion_shape_scenarios(self):
        catalog=self.api('catalog')
        server=self.api('server')
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            run=root/'artifacts/fabric-deployment/20260919T100000Z-shape'
            client=run/'client-0';client.mkdir(parents=True)
            scenario=dict(schema_version='mc2p.motion-shape-replay.v1',
                case='shape_line_rotating_view',title='平视直行',kind='line',
                summary=dict(outcome='success',engineering='valid'),samples=[dict(t=0)],
                decisions=[],memory=dict(available=False),layout={},start=[0,0,0],goal=[0,0,1])
            shape=dict(schema_version='mc2p.b03-shape-trials.v1',scenarios=[scenario])
            (client/'b03-shape-trials.json').write_text(json.dumps(shape),encoding='utf-8')
            result=dict(status='passed',scenario='b03-shape-tracking',seed=21001,
                        core_sources_before={'mc2p/motion_nav/fixed_route.py':'a'*64})
            (run/'result.json').write_text(json.dumps(result),encoding='utf-8')
            rows=catalog.discover(root)
            shape_runs=[item for batch in rows for item in batch['runs']
                        if item.get('kind')=='motion_shape']
            self.assertEqual(len(shape_runs),1)
            self.assertEqual(shape_runs[0]['title'],'平视直行')
            store=server.Store(root)
            try:
                ready=store.get(shape_runs[0]['id'])
                self.assertEqual(ready['status'],'ready')
                self.assertEqual(json.loads(ready['path'].read_text('utf-8'))['case'],
                                 'shape_line_rotating_view')
            finally:
                store.executor.shutdown(wait=True)

    def test_path_cannot_escape_root(self):
        module = self.api('catalog')
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(ValueError):
                module.inside(Path(folder), '../outside')

    def test_failed_launch_without_manifest_stays_in_catalog(self):
        module=self.api('catalog')
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            info=module.run_info(root,root/'artifacts/joint-j5/failed',{'job':{'case':'empty'},'engineering':'invalid','outcome':'failed'})
            self.assertFalse(info['complete'])
            self.assertEqual(info['engineering'],'invalid')

    def test_delta_removes_forgotten_cells_and_preserves_updates(self):
        module = self.api('extract')
        old = {'1,2,3': [1,2,3,'stone',0], '4,5,6': [4,5,6,'stone',0]}
        new = {'4,5,6': [4,5,6,'air',1]}
        delta = module.memory_delta(old, new)
        self.assertEqual(delta['remove'], ['1,2,3'])
        self.assertEqual(delta['upsert'], [[4,5,6,'air',1]])

    def test_missing_stream_is_not_empty_success(self):
        module = self.api('extract')
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises((ValueError, FileNotFoundError)):
                list(module.read_stream(Path(folder)))

    def test_sealed_stream_checks_hash_and_count(self):
        module=self.api('extract')
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);raw=b'{"record_type":"sample"}\n'
            (root/'segment-00000000.jsonl').write_bytes(raw)
            entry=dict(index=0,filename='segment-00000000.jsonl',byte_count=len(raw),record_count=1,
                       first_record_ordinal=0,last_record_ordinal=0,sha256=hashlib.sha256(raw).hexdigest())
            manifest=(json.dumps(entry)+'\n').encode()
            (root/'manifest.jsonl').write_bytes(manifest)
            (root/'complete.json').write_text(json.dumps(dict(record_count=1,byte_count=len(raw),segment_count=1,
                manifest_sha256=hashlib.sha256(manifest).hexdigest())))
            self.assertEqual(list(module.read_stream(root)),[{'record_type':'sample'}])
            (root/'segment-00000000.jsonl').write_bytes(raw.replace(b'sample',b'broken'))
            with self.assertRaisesRegex(ValueError,'损坏'):
                list(module.read_stream(root))

    def test_proxy_host_requires_explicit_allowance(self):
        from http.client import HTTPConnection
        from http.server import ThreadingHTTPServer
        from threading import Thread
        from types import SimpleNamespace
        module=self.api('server')
        domain='viewer.example.ts.net'
        for allowed in ((),(domain,)):
            store=SimpleNamespace(catalog=lambda **kwargs: [])
            server=ThreadingHTTPServer(('127.0.0.1',0),module.handler(store,allowed))
            thread=Thread(target=server.serve_forever,daemon=True)
            thread.start()
            try:
                for host,expected in [('localhost',200),('127.0.0.1',200),
                    (domain,200 if allowed else 403),
                    (domain.upper()+':443',200 if allowed else 403),
                    (domain+'.evil.test',403),('other.example.ts.net',403)]:
                    with self.subTest(allowed=allowed,host=host):
                        connection=HTTPConnection('127.0.0.1',server.server_port,timeout=5)
                        try:
                            connection.request('GET','/api/catalog',headers={'Host':host})
                            response=connection.getresponse()
                            self.assertEqual(response.status,expected)
                            body=json.loads(response.read())
                            if expected==200:self.assertEqual(body,{'batches':[]})
                        finally:connection.close()
            finally:
                server.shutdown();server.server_close();thread.join()

    def test_exploration_catalog_refresh_and_scene_endpoint(self):
        from http.client import HTTPConnection
        from http.server import ThreadingHTTPServer
        from threading import Thread

        module = self.api('server')
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            extra_simulations = root / '.tmp/T286/replay'
            store = module.Store(root, simulation_roots=(extra_simulations,))
            server = ThreadingHTTPServer(('127.0.0.1', 0), module.handler(store))
            thread = Thread(target=server.serve_forever, daemon=True)
            thread.start()

            def get(path):
                connection = HTTPConnection('127.0.0.1', server.server_port, timeout=10)
                try:
                    connection.request('GET', path)
                    response = connection.getresponse()
                    return response.status, json.loads(response.read())
                finally:
                    connection.close()

            catalog_url = '/api/exploration/catalog'
            scene_url = '/api/exploration/scene'
            try:
                self.assertEqual(get(catalog_url), (200, {'sources': [], 'baseline': None, 'latest': None}))
                simulations = root / 'artifacts/exploration-replay/sources'
                simulations.mkdir(parents=True)
                scene = dict(title='Dead end', stats=dict(arrived=True, ticks=1, distance=0.1),
                             frames=[dict(t=1, b=[1.5, 1.6])])
                saved = dict(id='main', label='recovered', scenes={'dead_end': scene})
                (simulations / 'legacy-v8.json').write_text(
                    json.dumps(dict(sources=[saved])), encoding='utf-8')
                (simulations / 'route-reset.json').write_text(
                    json.dumps(dict(saved, id='route-reset', label='baseline')), encoding='utf-8')

                client = root / 'artifacts/fabric-deployment/current/client-0'
                client.mkdir(parents=True)
                (client / 'trace.jsonl').write_text('', encoding='utf-8')
                trial = dict(scene='dead-end', outcome='arrived', distance=0.1, arrival_tick=15,
                             exploration_start_movement_tick=14, trace_file='frames.jsonl.gz')
                (client.parent / 'replay-label.txt').write_text('D163 配对 新版 d07fb88b', encoding='utf-8')
                (client / 'exploration-summary.json').write_text(
                    json.dumps(dict(trials=[trial])), encoding='utf-8')
                self.assertEqual(len(get(catalog_url + '?refresh=1')[1]['sources']), 2)
                (client / trial['trace_file']).touch()

                status, payload = get(catalog_url + '?refresh=1')
                self.assertEqual(status, 200)
                self.assertEqual(payload['baseline'], 'route-reset')
                self.assertIn(payload['latest'], {'main', 'route-reset'})
                self.assertEqual(len(payload['sources']), 3)
                sources = {item['id']: item for item in payload['sources']}
                fabric_label = next(item['label'] for key, item in sources.items() if key.startswith('fabric-'))
                self.assertEqual(fabric_label, 'Fabric 实机 · D163 配对 新版 d07fb88b')
                (client.parent / 'replay-label.txt').write_text('D169 新版 · 跨高度三场', encoding='utf-8')
                status, refreshed = get(catalog_url + '?refresh=1')
                self.assertEqual(status, 200)
                refreshed_label = next(item['label'] for item in refreshed['sources'] if item['id'].startswith('fabric-'))
                self.assertEqual(refreshed_label, 'Fabric 实机 · D169 新版 · 跨高度三场')
                (client.parent / 'replay-label.txt').unlink()
                status, fallback = get(catalog_url + '?refresh=1')
                self.assertEqual(status, 200)
                fallback_label = next(item['label'] for item in fallback['sources'] if item['id'].startswith('fabric-'))
                self.assertIn('dead-end', fallback_label)
                self.assertNotIn('client-0', fallback_label)
                self.assertEqual(sources['main']['scenes']['dead_end'],
                                 dict(title=scene['title'], stats=scene['stats']))
                fabric = next(item for item in sources.values() if item.get('fabric'))
                self.assertTrue(fabric['id'].startswith('fabric-'))
                self.assertEqual(fabric['scenes']['dead_end']['stats']['ticks'], 1)
                self.assertEqual(get(scene_url + '?source=route-reset&scene=dead_end'), (200, scene))
                self.assertEqual(get(scene_url + '?source=route-reset&scene=..%2F..%2Fsecret')[0], 404)
                self.assertEqual(get(scene_url + '?source=route-reset')[0], 400)

                shadow = dict(sequence=7, observation_tick=15, route=[[1.5, 2.5], [3.5, 2.5]],
                              legs=[dict(kind='jump_gap', start=[1.5, 2.5], end=[3.5, 2.5])],
                              route_cost_ticks=20, planning_cost_ticks=21,
                              walk_route_cost_ticks=26, walk_planning_cost_ticks=26)
                shadow_scene = dict(scene, frames=[dict(scene['frames'][0], route=0)],
                                    routes=[dict(known=[[1.5, 2.5]], shadow=shadow)])
                extra_simulations.mkdir(parents=True)
                (extra_simulations / 'd164-t286.json').write_text(json.dumps(dict(
                    id='d164-t286', label='D164 第 1 步', shadow_full_actions=True,
                    scenes={'dead_end': shadow_scene},
                )), encoding='utf-8', newline='\n')

                status, payload = get(catalog_url + '?refresh=1')
                self.assertEqual(status, 200)
                sources = {item['id']: item for item in payload['sources']}
                self.assertEqual(payload['latest'], 'd164-t286')
                self.assertTrue(sources['d164-t286']['shadow_full_actions'])
                self.assertIn('dead_end', sources['d164-t286']['scenes'])
                self.assertNotIn('shadow_full_actions', sources['route-reset'])
                self.assertEqual(get(scene_url + '?source=d164-t286&scene=dead_end'),
                                 (200, shadow_scene))
                self.assertEqual(get(scene_url + '?source=route-reset&scene=dead_end'), (200, scene))
            finally:
                server.shutdown()
                server.server_close()
                thread.join()
                store.executor.shutdown(wait=True)

    def test_exploration_fabric_reads_and_caches_only_requested_scene(self):
        from unittest.mock import patch
        import gzip

        module = self.api('server')
        converter = self.api('exploration_fabric')
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            shared = root / 'shared-runs'
            client = shared / 'run1/client-0'
            client.mkdir(parents=True)
            trial = dict(scene='dead-end', outcome='arrived', distance=0.2, arrival_tick=2,
                         exploration_start_movement_tick=1, trace_file='one.jsonl.gz')
            other = dict(trial, scene='long-wall', trace_file='two.jsonl.gz')
            for item in (trial, other):
                with gzip.open(client / item['trace_file'], 'wt', encoding='utf-8') as stream:
                    stream.write('{}\n')
            summary = client / 'exploration-summary.json'
            summary.write_text(json.dumps(dict(trials=[trial, other])), encoding='utf-8')
            trace = client / 'trace.jsonl'
            trace.write_text('{}\n', encoding='utf-8')
            store = module.Store(root, fabric_roots=(shared,))
            try:
                converted = dict(id='dead_end', frames=[dict(t=0), dict(t=1)])
                with patch.object(converter, 'replay_scene', return_value=converted) as parse:
                    source = store.exploration.catalog()['sources'][0]
                    parse.assert_not_called()
                    raw = store.exploration.get(source['id'], 'dead_end')
                    self.assertEqual(json.loads(raw), converted)
                    parse.assert_called_once_with(trial, trace, client / trial['trace_file'])
                    self.assertEqual(store.exploration.get(source['id'], 'dead_end'), raw)
                    self.assertEqual(parse.call_count, 1)
                    trace.write_text('{"updated":true}\n', encoding='utf-8')
                    self.assertEqual(store.exploration.get(source['id'], 'dead_end'), raw)
                    self.assertEqual(parse.call_count, 2)
            finally:
                store.executor.shutdown(wait=True)

    def test_cache_fingerprint_changes_with_memory_record(self):
        module=self.api('server')
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            (root/'memory-observations.json').write_text('[]')
            before=module.fingerprint(root)
            (root/'memory-observations.json').write_text('[1]')
            self.assertNotEqual(before,module.fingerprint(root))

    def test_rejected_air_marks_only_preserved_non_air_history(self):
        module=self.api('extract')
        raw=[dict(position=[1,2,3],sources=['inferred_air']),
             dict(position=[2,2,3],sources=['inferred_air'])]
        current={'1,2,3':[1,2,3,'minecraft:stone_slab'],
                 '2,2,3':[2,2,3,'minecraft:air']}
        self.assertEqual(module.protected_inferences(raw,current,set()),['1,2,3'])
        self.assertEqual(module.protected_inferences(raw,current,{'1,2,3'}),[])

    def test_scene_maps_endpoints_serve_mountains_and_static_assets(self):
        from http.client import HTTPConnection
        from http.server import ThreadingHTTPServer
        from threading import Thread
        module = self.api('server')
        store = module.Store(HERE.parents[1])
        server = ThreadingHTTPServer(('127.0.0.1', 0), module.handler(store))
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            conn = HTTPConnection('127.0.0.1', server.server_port, timeout=15)
            try:
                conn.request('GET', '/api/maps/catalog', headers={'Host': '127.0.0.1'})
                res = conn.getresponse()
                self.assertEqual(res.status, 200)
                catalog = json.loads(res.read())
                self.assertEqual(catalog['default_scene'], 'mountain-winding-ascent')
                self.assertEqual(catalog['groups'][0]['name'], '自然高山')
                mountain_ids = [s['id'] for s in catalog['groups'][0]['scenes']]
                self.assertEqual(mountain_ids, [
                    'mountain-winding-ascent',
                    'mountain-cliff-switchback',
                    'mountain-snowy-ridge',
                ])

                for scene_id in (*mountain_ids, 'd169-ridge-over-start-goal', 'maze_07'):
                    conn.request('GET', f'/api/maps/scene?scene={scene_id}', headers={'Host': '127.0.0.1'})
                    res = conn.getresponse()
                    self.assertEqual(res.status, 200, scene_id)
                    payload = json.loads(res.read())
                    self.assertEqual(payload['id'], scene_id)
                    self.assertGreater(len(payload['tiles']), 50)
                    self.assertLessEqual(payload['stats']['surface_blocks'], payload['stats']['total_blocks'])
                    self.assertTrue(payload['reference_path']['reachable'], scene_id)
                    hm = payload['heightmap']
                    self.assertEqual(len(hm['grid']), hm['nx'] * hm['nz'])

                conn.request('GET', '/api/maps/scene?scene=does-not-exist', headers={'Host': '127.0.0.1'})
                res = conn.getresponse()
                self.assertEqual(res.status, 404)
                res.read()

                for asset in ('/maps.html', '/maps.css', '/maps.js'):
                    conn.request('GET', asset, headers={'Host': '127.0.0.1'})
                    res = conn.getresponse()
                    self.assertEqual(res.status, 200, asset)
                    self.assertGreater(len(res.read()), 100)
            finally:
                conn.close()
        finally:
            server.shutdown()
            server.server_close()
            store.executor.shutdown(wait=True)


if __name__ == '__main__':
    unittest.main()
