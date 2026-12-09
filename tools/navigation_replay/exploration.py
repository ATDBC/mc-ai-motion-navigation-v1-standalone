"""Catalog and per-scene cache for exploration evidence."""
from dataclasses import dataclass
from datetime import datetime, timezone
import json
from pathlib import Path
import re
import tempfile
import threading
import time

if __package__:
    from .catalog import discover_exploration, identity, inside, read_json
else:
    from catalog import discover_exploration, identity, inside, read_json


@dataclass
class Source:
    metadata: dict
    scenes: dict
    manifest: Path | None = None
    simulation_bundle: Path | None = None


def simulation_sources(path):
    data = read_json(path)
    for item in data.get('sources', [data]):
        scenes = item['scenes']
        if not scenes:
            continue
        metadata = {key: value for key, value in item.items() if key != 'scenes'}
        metadata['scenes'] = {
            key: dict(title=scene.get('title', key), stats=scene['stats'])
            for key, scene in scenes.items()
        }
        yield Source(metadata, scenes, simulation_bundle=path)


_RUN_TIMESTAMP = re.compile(r'^(\d{4})(\d{2})(\d{2})T(\d{2})(\d{2})(\d{2})\d*Z(?:-[0-9a-f]+)?$')


def _fallback_fabric_label(run, scene_titles, *, tag=''):
    match = _RUN_TIMESTAMP.match(run)
    if match:
        stamp = datetime(*map(int, match.groups()), tzinfo=timezone.utc).astimezone()
        when = stamp.strftime('%m-%d %H:%M')
    else:
        when = run
    prefix = f'Fabric 实机 · {tag} · {when}' if tag else f'Fabric 实机 · {when}'
    names = list(scene_titles)
    if not names:
        return prefix
    preview = '、'.join(names[:2])
    if len(names) > 2:
        preview += f' 等{len(names)}场'
    return f'{prefix} · {preview}'


def fabric_source(summary_path):
    directory = summary_path.parent
    summary = read_json(summary_path)
    scenes, entries = {}, {}
    total_placements = 0
    for trial in summary['trials']:
        if trial.get('outcome') == 'error' or not trial.get('trace_file'):
            continue
        path = inside(directory, trial['trace_file'])
        if not path.is_file():
            continue
        name = trial['scene']
        key = name.replace('-', '_')
        arrival = trial.get('arrival_tick')
        ticks = trial.get('elapsed_ticks') if arrival is None else (
            arrival - trial['exploration_start_movement_tick'])
        trace_fields = (
            'scene', 'offset', 'exploration_start_movement_tick', 'arrival_tick', 'start_pose',
            'start', 'goal', 'submissions', 'outcome', 'distance', 'reason', 'trace_file',
            'confirmed_placements', 'remaining_placement_budget',
            'confirmed_minings', 'remaining_mining_budget',
        )
        placed = trial.get('confirmed_placements')
        mined = trial.get('confirmed_minings')
        if isinstance(placed, int) and placed > 0:
            total_placements += placed
        scenes[key] = ({field: trial[field] for field in trace_fields if field in trial}, path)
        stats = dict(
            arrived=trial['outcome'] == 'arrived', ticks=ticks, distance=trial.get('distance'),
            checkpoints=trial.get('submission_count'), ops=None)
        if placed is not None:
            stats['placements'] = placed
        if mined is not None:
            stats['minings'] = mined
        entries[key] = dict(title=name, stats=stats)
    if not scenes:
        return None
    run = directory.parent.name
    source_id = 'fabric-' + identity(summary_path)
    # An optional note written by the lead (commit, old/new in a pairing).
    note_path = directory.parent / 'replay-label.txt'
    note = note_path.read_text(encoding='utf-8').strip() if note_path.is_file() else ''
    policy = summary.get('terrain_change_policy')
    auto_tag = ''
    if isinstance(policy, dict) and ('placement' in policy or 'mining' in policy):
        placement = policy.get('placement') is not None
        mining = policy.get('mining') is not None
        mode = {
            (False, False): '纯移动', (True, False): '纯放',
            (False, True): '纯挖', (True, True): '挖搭',
        }[placement, mining]
        auto_tag = ' '.join(filter(None, ('D156', policy.get('preset'), mode)))
        if placement and not mining and policy.get('empty_hotbar'):
            auto_tag += ' 空方块栏'
    elif isinstance(policy, dict):
        auto_tag = (
            'D156 空方块栏' if policy.get('empty_hotbar')
            else f'D156 eq={policy.get("block_cost_equiv_blocks", 4.0):g}'
        )
    elif total_placements > 0:
        auto_tag = f'D156 放置{total_placements}块'
    label = (f'Fabric 实机 · {note}' if note
             else _fallback_fabric_label(run, (entry['title'] for entry in entries.values()), tag=auto_tag))
    metadata = dict(id=source_id, label=label, run_id=run,
                    fabric=True, spatial=True, params={key: summary[key] for key in (
                        'probe', 'observation_source', 'overrides', 'scene_timeout_seconds',
                        'pre_observation', 'world_isolation', 'terrain_change_policy',
                    ) if key in summary and summary[key] is not None}, scenes=entries)
    return Source(metadata, scenes, summary_path)


def file_stamp(path):
    stat = path.stat()
    return str(path), stat.st_size, stat.st_mtime_ns


def _source_stamp(path, is_fabric):
    base = file_stamp(path)
    if not is_fabric:
        return base
    note_path = path.parent.parent / 'replay-label.txt'
    note_stamp = file_stamp(note_path) if note_path.is_file() else None
    return base, note_stamp


class ExplorationStore:
    def __init__(self, root, cache, fabric_roots=(), *, simulation_roots=()):
        self.root = root
        self.cache = cache
        self.fabric_roots = tuple(map(Path, fabric_roots))
        self.simulation_roots = tuple(map(Path, simulation_roots))
        self.files = {}
        self.sources = {}
        self.updated = {}
        self.loaded_at = None
        self.lock = threading.Lock()

    def _refresh(self, force):
        if not force and self.loaded_at is not None and time.monotonic() - self.loaded_at < 30:
            return
        simulations, fabric = discover_exploration(
            self.root, self.fabric_roots, simulation_roots=self.simulation_roots,
        )
        files, sources, updated = {}, {}, {}
        for paths, load, is_fabric in (
            (simulations, simulation_sources, False),
            (fabric, lambda path: [fabric_source(path)], True),
        ):
            for path in paths:
                try:
                    signature = _source_stamp(path, is_fabric)
                    mtime = signature[0][2] if is_fabric else signature[2]
                    cached = self.files.get(signature)
                    if cached is None:
                        cached = tuple(source for source in load(path) if source is not None)
                    # A Fabric manifest can precede its frame files during a live run.
                    if cached:
                        files[signature] = cached
                    for source in cached:
                        if source.metadata['id'] not in sources:
                            sources[source.metadata['id']] = source
                            updated[source.metadata['id']] = mtime
                except (OSError, ValueError, KeyError, TypeError, AttributeError):
                    continue
        self.files = files
        self.sources = sources
        self.updated = updated
        self.loaded_at = time.monotonic()

    def catalog(self, *, force=False):
        with self.lock:
            self._refresh(force)
            return dict(sources=[source.metadata for source in self.sources.values()],
                        baseline='route-reset' if 'route-reset' in self.sources else None,
                        latest=self._latest())

    def _latest(self):
        # A pairing ends with an old-version run, so the newest file is not
        # the newest result. Default to the newest simulation round.
        simulations = [key for key, source in self.sources.items()
                       if not source.metadata.get('fabric')]
        return max(simulations or self.sources, key=self.updated.__getitem__, default=None)

    def get(self, source_id, scene_id):
        with self.lock:
            self._refresh(False)
            source = self.sources.get(source_id)
            scene = None if source is None else source.scenes.get(scene_id)
        if scene is None:
            raise KeyError('未找到探索场景')
        if source.manifest is None:
            reference = source.metadata.get('fixture')
            if source.simulation_bundle is None or not isinstance(reference, dict) or 'spatial' in scene:
                return scene
            if __package__:
                from .exploration_simulation_spatial import project_scene
            else:
                from exploration_simulation_spatial import project_scene
            return project_scene(scene, source.simulation_bundle, reference)
        trial, frame_file = scene
        trace = inside(source.manifest.parent, 'trace.jsonl')
        return self._fabric_scene(source.manifest, trace, frame_file, trial)

    def _fabric_scene(self, manifest, trace, frame_file, trial):
        parser = Path(__file__).with_name('exploration_fabric.py')
        dependencies = manifest, trace, frame_file, parser
        stamp = tuple(map(file_stamp, dependencies))
        path = self.cache / f'exploration-{identity(stamp)}.json'
        if path.is_file():
            return path.read_bytes()
        if __package__:
            from .exploration_fabric import replay_scene
        else:
            from exploration_fabric import replay_scene
        try:
            payload = replay_scene(trial, trace, frame_file)
        except KeyError as error:
            raise ValueError(f'实机探索记录缺少字段 {error}') from error
        if stamp != tuple(map(file_stamp, dependencies)):
            raise ValueError('解析期间探索记录发生变化，请刷新后重试')
        raw = json.dumps(payload, ensure_ascii=False, separators=(',', ':')).encode('utf-8')
        self.cache.mkdir(parents=True, exist_ok=True)
        temp_path = None
        try:
            with tempfile.NamedTemporaryFile(dir=self.cache, suffix='.pending', delete=False) as pending:
                temp_path = Path(pending.name)
                pending.write(raw)
            temp_path.replace(path)
        finally:
            if temp_path is not None:
                temp_path.unlink(missing_ok=True)
        return raw
