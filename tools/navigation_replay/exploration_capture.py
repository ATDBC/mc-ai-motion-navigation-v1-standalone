"""Capture deterministic exploration replays using the selected worktree's Group 1 gauge."""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
from dataclasses import replace
import json
import math
from pathlib import Path
import re
import subprocess
import sys
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
ROOT = Path.cwd().resolve()
ARTIFACTS = HERE.parents[1] / 'artifacts' / 'exploration-replay'
# Keep spawned simulation workers on the same revision as their parent.
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT))


def revision():
    return subprocess.check_output(
        ['git', '-c', f'safe.directory={ROOT.as_posix()}', 'rev-parse', 'HEAD'],
        cwd=ROOT, text=True,
    ).strip()


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    staging = path.with_suffix(path.suffix + '.part')
    try:
        with staging.open('w', encoding='utf-8', newline='\n') as stream:
            json.dump(value, stream, ensure_ascii=False, separators=(',', ':'))
        staging.replace(path)
    finally:
        staging.unlink(missing_ok=True)


def export_fixtures(path):
    from scripts import exploration_gauge as gauge
    from tests.sim.t272e_scenes import EXTRA_SCENES

    scenes = {}
    names = sorted(set(gauge.scene_catalog()) | set(gauge.EXTRA_SCENES) | set(EXTRA_SCENES))
    for name in names:
        scene, start, goal, yaw, layout, pits, source, category = gauge.load_scene(name)
        scenes[name] = dict(solids=[[*pos, material] for pos, material in sorted(scene.solids.items())],
                            volume=scene.volume, start=start, goal=goal, yaw=yaw,
                            layout=layout, pits=pits, source=source, category=category)
    write_json(path, dict(revision=revision(), scenes=scenes))
    print(f'Exported {len(scenes)} fixtures to {path}', flush=True)


def xz(point):
    return None if point is None else [round(point[0], 4), round(point[2], 4)]


def column_state(world, x, z, feet):
    from mc2p.motion_nav.world_model import CellKnowledge

    layers = []
    for y in range(feet - 1, feet + 2):
        cell = world.cell((x, y, z))
        if cell.knowledge is CellKnowledge.UNKNOWN:
            layers.append(0)
        elif cell.knowledge is CellKnowledge.AIR or cell.block.collision_kind == 'empty':
            layers.append(1)
        else:
            layers.append(2)
    support, foot, head = layers
    if foot == 2:
        kind = 3 if head == 1 else 2
    elif head == 2:
        kind = 5 if foot == 1 else 2
    elif support == 1:
        kind = 4
    else:
        kind = int(layers == [2, 1, 1])
    return kind, *layers


def map_truth(scene, feet):
    (x0, x1), _, (z0, z1) = scene.volume
    walls = []
    for x in range(x0, x1 + 1):
        for z in range(z0, z1 + 1):
            foot = (x, feet, z) in scene.solids
            head = (x, feet + 1, z) in scene.solids
            if foot or head:
                walls.append([x, z, 2 if foot and head else 3 if foot else 5])
            elif (x, feet - 1, z) not in scene.solids:
                walls.append([x, z, 4])
    return walls


class SnapshotPool:
    def __init__(self):
        self.items = []
        self.indices = {}

    def index(self, value):
        key = json.dumps(value, ensure_ascii=False, separators=(',', ':'))
        if key not in self.indices:
            self.indices[key] = len(self.items)
            self.items.append(value)
        return self.indices[key]


def checkpoint(gate_id, point, direction, widths, state):
    x, z = xz(point)
    dx, dz = direction
    left, right = widths or (0., 0.)
    return dict(id=gate_id, x=x, z=z, s=state, final=False, op=False,
                g=[round(x + dz * left, 4), round(z - dx * left, 4),
                   round(x - dz * right, 4), round(z + dx * right, 4)])


GATE_STATES = dict(放下='pending', 穿过='passed', 到达='passed', 被取代='superseded')
GATE_EVENTS = {'穿过': ('pass', '穿过检查点'), '到达': ('pass', '到达检查点'),
               '被取代': ('pass', '取代检查点'), '偏离': ('accident', '偏离检查点')}


def record_shortcuts(stack, shortcuts):
    from mc2p.motion_nav import exploration_search

    standing = getattr(exploration_search, '_StandingSearch', None)
    if standing is None:
        return
    engine = exploration_search.ExplorationSearchEngine
    rebuild = standing.rebuild
    search = engine.search
    rebuilt = []

    def record_rebuild(work, first, last, *args, **kwargs):
        result = rebuild(work, first, last, *args, **kwargs)
        if result is not None:
            rebuilt.append((first.position, last.position))
        return result

    def record_search(worker, world, task):
        rebuilt.clear()
        result = search(worker, world, task)
        route = {point.position for point in result.route}
        shortcuts[result.sequence] = tuple((a, b) for a, b in rebuilt if a in route and b in route)
        return result

    stack.enter_context(patch.object(standing, 'rebuild', record_rebuild))
    stack.enter_context(patch.object(engine, 'search', record_search))


def record_shadow_inputs(stack, searches):
    from mc2p.motion_nav.exploration_search import ExplorationSearchEngine

    advance = ExplorationSearchEngine.advance_facts
    search = ExplorationSearchEngine.search
    deltas = {}

    def record_delta(engine, task, updates, forgotten=()):
        advance(engine, task, updates, forgotten)
        deltas[engine] = (updates, forgotten)

    def record_search(engine, world, task):
        result = search(engine, world, task)
        searches.append((engine, world, task, deltas.pop(engine), result))
        return result

    stack.enter_context(patch.object(ExplorationSearchEngine, 'advance_facts', record_delta))
    stack.enter_context(patch.object(ExplorationSearchEngine, 'search', record_search))


def replay_shadows(searches, shadow_actions):
    from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
    from mc2p.motion_nav.exploration_search import ExplorationSearchEngine
    from tests.sim.planning_clock import deterministic_planning_clock

    walk_actions = ('walk',)
    enabled_actions = (tuple(sorted(spec.kind_name for spec in ACTION_REGISTRY.edge_generation_specs))
                       if shadow_actions == 'full' else walk_actions)
    action_sets = dict.fromkeys((enabled_actions, walk_actions))
    engines, shadows = {}, {}
    for original, world, task, delta, actual in searches:
        results = {}
        for enabled in action_sets:
            if enabled == task.identity.enabled_actions:
                results[enabled] = actual
                continue
            key = original, enabled
            if key not in engines:
                engines[key] = ExplorationSearchEngine()
            engine = engines[key]
            shadow_task = replace(task, identity=replace(task.identity, enabled_actions=enabled))
            engine.advance_facts(shadow_task, *delta)
            with deterministic_planning_clock():
                results[enabled] = engine.search(world, shadow_task)
        shadow = results[enabled_actions]
        shadow_metrics = dict(shadow.metrics)
        actual_metrics = dict(actual.metrics)
        walk_metrics = dict(results[walk_actions].metrics)
        shadows[task.sequence] = dict(
            sequence=task.sequence, observation_tick=task.body.movement_tick_id,
            route=[xz(point.position) for point in shadow.route],
            legs=[dict(kind=leg.action[0], profile_id=leg.action[1],
                       start=xz(leg.start.position), end=xz(leg.end.position))
                  for leg in shadow.legs if leg.action is not None],
            route_cost_ticks=shadow_metrics.get('route_cost_ticks'),
            planning_cost_ticks=shadow_metrics.get('planning_cost_ticks'),
            actual_route_cost_ticks=actual_metrics.get('route_cost_ticks'),
            actual_planning_cost_ticks=actual_metrics.get('planning_cost_ticks'),
            walk_route_cost_ticks=walk_metrics.get('route_cost_ticks'),
            walk_planning_cost_ticks=walk_metrics.get('planning_cost_ticks'),
        )
    return shadows


def capture_case(task):
    from scripts import exploration_gauge as gauge
    from scripts.exploration_fabric_runtime import route_points, suggested_route_record
    from mc2p.motion_nav import runtime_adapter
    from mc2p.skills.exploration_driver import ExplorationDriver
    from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
    from tests.sim import explore_runner
    from tests.sim.backend import Scene

    name, fixture, shadow_actions = task
    scene = Scene({(x, y, z): material for x, y, z, material in fixture['solids']},
                  tuple(tuple(pair) for pair in fixture['volume']))
    start, goal = tuple(fixture['start']), tuple(fixture['goal'])
    feet = math.floor(start[1])
    (x0, x1), _, (z0, z1) = scene.volume
    frames, dirty, columns = [], set(), {}
    snapshots, routes, navs = SnapshotPool(), SnapshotPool(), SnapshotPool()
    shortcuts, checkpoints = {}, {}
    search_inputs = []
    current = dict(explorer=None, advice=None, look=None, destination=None, advice_version=None)
    event_cursor = ops = accidents = handovers = 0
    previous_position = start
    move_yaw = None
    last_observation, last_route_mode, last_state = None, None, None
    original_observe = runtime_adapter.apply_observed_blocks
    original_tick = ExplorationDriver.tick
    original_stop = ExplorationDriver.stop
    original_look = ExplorationDriver._look_target
    original_run = explore_runner.run_exploration

    def observe(*args, **kwargs):
        changed = original_observe(*args, **kwargs)
        dirty.update((x, z) for x, y, z in changed
                     if feet - 1 <= y <= feet + 1 and x0 <= x <= x1 and z0 <= z <= z1)
        return changed

    def tick(explorer, *args, **kwargs):
        current.update(explorer=explorer, look=None)
        return original_tick(explorer, *args, **kwargs)

    def look(explorer, *args, **kwargs):
        target = original_look(explorer, *args, **kwargs)
        current['look'] = xz(target)
        return target

    def stop(explorer, reason):
        if reason == 'max_ticks_reached':
            # The fixture stops between decisions. Refresh the closing
            # client's world view before it reports unresolved cells.
            client = explorer._decisions._search
            frame = explorer.navigation.runtime.navigation_observation_adapter.latest_frame
            if frame is not None and client._world is not None and frame.world.session == client._world.session:
                client._world = frame.world
        return original_stop(explorer, reason)

    def run(*args, **kwargs):
        gauge_sink = kwargs['trace_sink']
        replace_goal = RuntimeNavigationDriver.replace_goal
        update_route_advice = RuntimeNavigationDriver.update_route_advice

        def replace(driver, goal_id, rev, subgoal, now_ns, **options):
            accepted = replace_goal(driver, goal_id, rev, subgoal, now_ns, **options)
            if current['explorer'] is not None and accepted:
                region = subgoal.region.as_tuple()
                target = tuple((a + b) / 2 for a, b in zip(region[:3], region[3:]))
                current.update(destination=(target, rev), advice=None, advice_version=None)
            return accepted

        def advise(driver, goal_id, rev, **options):
            accepted = update_route_advice(driver, goal_id, rev, **options)
            if current['explorer'] is not None and accepted:
                current.update(advice=[xz(p) for p in options['points']],
                               advice_version=options['route_version'])
            return accepted

        def capture(row):
            gauge_sink(row)
            append_frame(row)

        with (patch.object(RuntimeNavigationDriver, 'replace_goal', replace),
              patch.object(RuntimeNavigationDriver, 'update_route_advice', advise)):
            return original_run(*args, **dict(kwargs, trace_sink=capture))

    def append_frame(row):
        nonlocal event_cursor, ops, accidents, handovers, move_yaw, previous_position
        nonlocal last_observation, last_route_mode, last_state
        explorer = current['explorer']
        decisions = explorer._decisions
        frame = explorer.navigation.runtime.navigation_observation_adapter.latest_frame
        world = frame.world
        if not frames:
            dirty.update((x, z) for x in range(x0, x1 + 1) for z in range(z0, z1 + 1))
        new = []
        for x, z in sorted(dirty):
            state = column_state(world, x, z, feet)
            if state != columns.get((x, z), (0, 0, 0, 0)):
                columns[x, z] = state
                new.append([x, z, *state])
        dirty.clear()

        events = []
        all_events = explorer.gate_events
        for event in all_events[event_cursor:]:
            gate_id, kind = event['gate_id'], event['type']
            if kind in GATE_STATES:
                checkpoints[gate_id] = checkpoint(gate_id, event['point'], event['direction'],
                                                  event['half_width'], GATE_STATES[kind])
            if kind in GATE_EVENTS:
                event_kind, text = GATE_EVENTS[kind]
                events.append(dict(kind=event_kind, text=f'{text} {gate_id}'))
            accidents += kind == '偏离'
        event_cursor = len(all_events)
        pending = explorer.navigation.session.checkpoint_snapshot.pending
        active = pending[0] if pending else None
        destination = current.pop('destination', None)
        if destination is not None:
            _, rev = destination
            events.append(dict(kind='route', text=f'目的地修订 {rev}'))
        for event in row.get('navigation_events', ()):
            if event['kind'] == 'takeover':
                handovers += 1
                events.append(dict(kind='handover', text=f'接管路线 {event["route_id"]}',
                                   control_sequence=event['control_sequence'],
                                   route_version=event['route_version'], actions=event['actions']))
            elif event['kind'] == 'route_advice':
                if event['strict_legs']:
                    events.append(dict(kind='route', text=f'建议版本 {event["route_version"]}',
                                       points=event['points'], strict_legs=event['strict_legs']))
            elif event['kind'] in ('strict_start', 'strict_end'):
                verb = '开始' if event['kind'] == 'strict_start' else '结束'
                events.append(dict(event, kind='route', text=f'{verb} {event["action"]["kind"]}'))

        shown = list(checkpoints.values())

        route = suggested_route_record(decisions._suggested_route)
        observation = None
        view = decisions.view
        if view is not None and route is not None:
            if shadow_actions:
                route['shadow'] = view.sequence
            route_points_set = {p.position for p in view.route}
            straightened = [[xz(a), xz(b)] for a, b in shortcuts.get(view.sequence, ())
                            if a in route_points_set and b in route_points_set]
            if straightened:
                route['straightened'] = straightened
            if route['mode'] != last_route_mode:
                events.append(dict(kind='route', text='建议路线：直线' if route['mode'] == 'direct'
                                   else '建议路线：搜索'))
                last_route_mode = route['mode']
            if decisions._information is not None:
                source = decisions._information[0]
                question_point = next((p.position for p in view.route if p.surface_id == source), None)
                questions = decisions._unknowns(world, source)
                if question_point is not None and questions:
                    if question_point != last_observation:
                        ops += 1
                        events.append(dict(kind='op', text=f'观察点 {ops}'))
                    x, z = xz(question_point)
                    targets = sorted({(qx, qz) for qx, _, qz in questions})
                    observation = dict(id=ops, x=x, z=z, targets=targets,
                                       at_end=bool(route['known'] and xz(question_point) == route['known'][-1]))
                    last_observation = question_point
        if observation is None:
            last_observation = None

        state_name = row['exploration_state']
        if state_name != last_state and state_name != 'exploring':
            events.append(dict(kind='state', text=f'{state_name} · {row["exploration_reason"]}'))
        last_state = state_name
        position = row['position']
        angle = row['yaw_radians']
        yaw = math.atan2(math.cos(angle), -math.sin(angle))
        dx, dz = position[0] - previous_position[0], position[2] - previous_position[2]
        if dx or dz:
            move_yaw = math.atan2(dz, dx)
        previous_position = position
        nav = [xz(p) for p in route_points(explorer.navigation.session.active_route)]
        frames.append(dict(t=row['movement_tick'], b=xz(position), yaw=round(yaw, 4),
                           move_yaw=round(yaw if move_yaw is None else move_yaw, 4),
                           v=round(math.hypot(dx, dz) * 20, 2), new=new, ev=events,
                           route=None if route is None else routes.index(route),
                           nav=navs.index(nav) if nav else None, cps=snapshots.index(shown),
                           handed=active.gate_id if active else None, tp=xz(row['submitted_position']),
                           op=observation, look=current['look'], advice=current['advice'],
                           advice_version=current['advice_version'],
                           state=dict(exploration=state_name, navigation=row['session_state'],
                                      reason=row['session_reason'], search=view.status if view else None,
                                      search_pending=row['search_pending'],
                                      planning=row['planning_in_progress'], action=row['action_kind'],
                                      collision=row['horizontal_collision'], released=row['released'])))

    def load_scene(scene_name):
        if scene_name != name:
            raise ValueError(f'Unexpected fixture request: {scene_name}')
        return scene, start, goal, fixture['yaw'], fixture['layout'], fixture['pits'], fixture['source'], fixture['category']

    with ExitStack() as stack:
        stack.enter_context(patch.object(gauge, 'load_scene', load_scene))
        stack.enter_context(patch.object(explore_runner, 'run_exploration', run))
        stack.enter_context(patch.object(runtime_adapter, 'apply_observed_blocks', observe))
        stack.enter_context(patch.object(ExplorationDriver, 'tick', tick))
        stack.enter_context(patch.object(ExplorationDriver, '_look_target', look))
        stack.enter_context(patch.object(ExplorationDriver, 'stop', stop))
        record_shortcuts(stack, shortcuts)
        if shadow_actions:
            record_shadow_inputs(stack, search_inputs)
        result = gauge.run_case(1, name)
    if result['result'] == 'exception':
        raise RuntimeError(result['reason'])
    last_tick = result['total_ticks']
    first_tick = frames[0]['t']
    # The sealed-body gauge seeds memory before the first captured tick.
    # Keep those observation tick IDs while counting the captured interval.
    if (any(frame['t'] != tick for tick, frame in enumerate(frames, first_tick))
            or len(frames) != last_tick - first_tick + 1):
        raise ValueError(f'{name}: incomplete movement interval {first_tick}–{last_tick}')
    scene_id = name.replace('-', '_')
    arrival = result['arrival_tick']
    stats = dict(ticks=arrival if arrival is not None else len(frames), total_ticks=len(frames),
                 first_movement_tick=first_tick, last_movement_tick=last_tick,
                 arrival_tick=arrival, arrived=result['result'] == 'arrived',
                 result=result['result'], reason=result['reason'], distance=result['distance'],
                 checkpoints=sum(event['type'] == '放下' for event in current['explorer'].gate_events),
                 ops=ops, accidents=accidents, handovers=handovers,
                 slow=sum(0 < f['v'] < 4 for f in frames),
                 failure_class=result['failure_class'], classification_basis=result['classification_basis'],
                 final_position=result['final_position'])
    replay = dict(id=scene_id, fixture_id=name, title=fixture['layout'].get('title', name),
                  size=[x1 + 1, z1 + 1], bounds=[x0, x1, z0, z1], walls=map_truth(scene, feet),
                  start=xz(start), goal=xz(goal), frames=frames, routes=routes.items,
                  navs=navs.items, checkpoint_snapshots=snapshots.items,
                  reference={}, stats=stats)
    if shadow_actions:
        shadows = replay_shadows(search_inputs, shadow_actions)
        replay['shadow_searches'] = list(shadows.values())
        for route in routes.items:
            if (sequence := route.pop('shadow', None)) in shadows:
                route['shadow'] = shadows[sequence]
    return scene_id, replay


def main():
    from scripts import exploration_gauge as gauge
    from mc2p.motion_nav import exploration_search, navigation_checkpoints

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, nargs='?')
    parser.add_argument('--export-fixtures', type=Path)
    parser.add_argument('--fixtures', type=Path, default=ARTIFACTS / 'fixtures' / 'group1.json')
    parser.add_argument('--id')
    parser.add_argument('--label')
    parser.add_argument('--workers', type=int, default=1)
    parser.add_argument('--scenes', nargs='+')
    shadow = parser.add_mutually_exclusive_group()
    shadow.add_argument('--shadow-actions', choices=('full', 'walk'),
                        help='Replay each recorded search with all actions or walk only.')
    shadow.add_argument('--shadow-full-actions', dest='shadow_actions', action='store_const', const='full',
                        help='Alias for --shadow-actions full.')
    args = parser.parse_args()
    if args.export_fixtures is not None:
        export_fixtures(args.export_fixtures)
        return
    if args.output is None or not args.label or not re.fullmatch(r'[a-z0-9_-]+', args.id or ''):
        parser.error('Capture requires an output path, a URL-safe --id, and --label.')
    if not 1 <= args.workers <= 16:
        parser.error('--workers must be between 1 and 16.')
    fixture_data = json.loads(args.fixtures.read_text(encoding='utf-8'))
    fixtures = fixture_data['scenes']
    selected = args.scenes or list(fixtures)
    if unknown := sorted(set(selected) - fixtures.keys()):
        parser.error(f'Unknown fixture scenes: {", ".join(unknown)}')
    tasks = [(name, fixtures[name], args.shadow_actions) for name in selected]
    if args.workers == 1:
        scenes = dict(map(capture_case, tasks))
    else:
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            scenes = dict(pool.map(capture_case, tasks))
    params = dict(configuration='defaults', gauge_group=1, planning_margin_cells=1,
                  planner_mode='deterministic', planner_delay_ticks=1, search_worker_mode='deterministic',
                  full_view_air=True, native_vision='surface-cache.dll', add_floor=False,
                  max_ticks=gauge.MAX_TICKS, damage_allowance=0.,
                  checkpoint_spacing_blocks=navigation_checkpoints.CHECKPOINT_SPACING_BLOCKS,
                  standing_region_search=hasattr(exploration_search, '_StandingSearch'))
    source = dict(id=args.id, label=args.label, revision=revision(), params=params,
                  fixture=dict(file=args.fixtures.name, revision=fixture_data['revision']),
                  scenes=scenes)
    if args.shadow_actions:
        source['shadow_actions'] = args.shadow_actions
    write_json(args.output, source)
    print(f'Captured {len(scenes)} scenes in {args.output}', flush=True)


if __name__ == '__main__':
    main()
