"""Convert recorded Fabric exploration frames and observations for the viewer."""
import gzip
import json
import math
import sys
from pathlib import Path

if str(Path(__file__).resolve().parents[2]) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from mc2p.contracts.observation_v3 import (
    AabbV3, AirQueryResultV3, CollisionShapeV3, ObservedBlockV3, VisibleAirCellsV3,
)
from mc2p.motion_nav.observed_block_adapter import apply_observed_blocks
from mc2p.motion_nav.world_model import CellKnowledge, ObservationStamp, WorldKnowledge, WorldSessionId
from scripts.exploration_fabric_runtime import build_fixture, simulation_scene


def observations(path):
    with path.open(encoding='utf-8') as stream:
        for line in stream:
            record = json.loads(line)
            payload = record['payload']
            if record['record_type'] == 'reset':
                snapshot = payload['result'].get('observation')
            elif record['record_type'] == 'step':
                snapshot = payload['backend_result'].get('observation')
            else:
                continue
            if snapshot is not None:
                yield snapshot


def typed_perception(value, shapes):
    blocks = []
    for block in value['blocks']:
        raw = block['collision']
        boxes = tuple(AabbV3(**box) for box in raw['boxes'])
        key = raw['kind'], boxes, raw['reason']
        shape = shapes.get(key)
        if shape is None:
            shape = shapes[key] = CollisionShapeV3(*key)
        blocks.append(ObservedBlockV3(tuple(block['position']), block['block_id'],
                                     shape, block['fluid_id'], tuple(block['sources'])))
    answers = tuple(AirQueryResultV3(
        tuple(raw['position']), raw['status'],
        raw.get('observer_distance_blocks'), raw.get('lower_region_visible'),
    ) for raw in value.get('air_query_results', ()))
    raw_air = value.get('visible_air_cells')
    air = None if raw_air is None else VisibleAirCellsV3(
        tuple(raw_air['origin']), tuple(tuple(p) for p in raw_air['offsets']))
    return tuple(blocks), answers, air


def column_state(world, x, z, feet):
    states = []
    for dy in (-1, 0, 1):
        cell = world.cell((x, feet + dy, z))
        if cell.knowledge is CellKnowledge.AIR:
            states.append(1)
        elif cell.knowledge is CellKnowledge.BLOCK and cell.block is not None:
            states.append(1 if cell.block.collision_kind == 'empty' else 2)
        else:
            states.append(0)
    support, foot, head = states
    if foot == 2:
        kind = 3 if head == 1 else 2
    elif head == 2:
        kind = 5 if foot == 1 else 2
    elif support == 1:
        kind = 4
    elif (support, foot, head) == (2, 1, 1):
        kind = 1
    else:
        kind = 0
    return kind, *states


def truth_geometry(fixture):
    feet = math.floor(fixture.start[1])
    heights = {}
    for x, y, z in fixture.scene.solids:
        if y in (feet, feet + 1):
            heights.setdefault((x, z), set()).add(y - feet)
    truth = [[x, z, 2 if ys >= {0, 1} else 3 if 0 in ys else 5]
             for (x, z), ys in sorted(heights.items())]
    (x0, x1), _, (z0, z1) = fixture.bounds
    for x in range(x0, x1 + 1):
        for z in range(z0, z1 + 1):
            if (x, feet - 1, z) not in fixture.scene.solids and (x, z) not in heights:
                truth.append([x, z, 4])
    return truth


AIR_IDS = {'minecraft:air', 'minecraft:cave_air', 'minecraft:void_air'}


def spatial_tile(position, block, *, placed=False):
    if placed:
        kind = 'placed'
    else:
        material = block.material_key.partition('[')[0]
        if material == 'minecraft:snow':
            kind = 'snow'
        elif 'carpet' in material:
            kind = 'carpet'
        elif 'fence' in material:
            kind = 'fence'
        elif 'dirt' in material or material == 'minecraft:grass_block':
            kind = 'dirt'
        elif material == 'minecraft:bedrock':
            kind = 'bedrock'
        elif 'magma' in material:
            kind = 'magma'
        else:
            kind = 'stone'
    boxes = [[round(value, 5) for value in box.as_tuple()]
             for box in block.world_boxes((0, 0, 0))]
    return [*position, kind, block.collision_kind, boxes]


def inside(position, bounds):
    return all(low <= value <= high for value, (low, high) in zip(position, bounds))


def spatial_terrain(fixture, core, positions):
    (x0, x1), (floor, cap), (z0, z1) = core.volume
    xs, ys, zs = zip(*positions)
    low_foot, high_foot = math.floor(min(ys)), math.floor(max(ys))
    air_y = low_foot - 1, high_foot + 1
    deep_subfloor = floor < low_foot - 2
    authored = {p for p in core.solids if not (deep_subfloor and p[1] <= floor)}
    lowest_block = min((y for _, y, _ in authored), default=air_y[0])
    bounds = (
        (min((x for x, _, _ in authored), default=x0) if deep_subfloor else min(x0, math.floor(min(xs) - .3)),
         max((x for x, _, _ in authored), default=x1) if deep_subfloor else max(x1, math.floor(max(xs) + .3))),
        (min(lowest_block, air_y[0]), max(cap, air_y[1])),
        (min((z for _, _, z in authored), default=z0) if deep_subfloor else min(z0, math.floor(min(zs) - .3)),
         max((z for _, _, z in authored), default=z1) if deep_subfloor else max(z1, math.floor(max(zs) + .3))),
    )
    bounds = (
        (min(bounds[0][0], math.floor(min(xs) - .3)), max(bounds[0][1], math.floor(max(xs) + .3))),
        bounds[1],
        (min(bounds[2][0], math.floor(min(zs) - .3)), max(bounds[2][1], math.floor(max(zs) + .3))),
    )
    floor_contacts = {(xx, floor, zz) for x, y, z in positions if math.floor(y) == floor + 1
                      for xx in range(math.floor(x - .3), math.floor(x + .3) + 1)
                      for zz in range(math.floor(z - .3), math.floor(z + .3) + 1)}
    # Retain the authored geometry and the fixture additions used by the trajectory.
    terrain = [spatial_tile(p, fixture.scene.geometry(material))
               for p, material in sorted(fixture.scene.solids.items())
               if (p in authored or p in floor_contacts or p[1] > floor) and inside(p, bounds)]
    return terrain, bounds, air_y


def valid_value(group):
    return group.get('value') if group and group.get('status') == 'valid' else None


def observed_air_positions(blocks, answers, air):
    positions = {block.position for block in blocks if block.block_id in AIR_IDS}
    positions.update(answer.position for answer in answers if answer.status == 'visible_air')
    if air is not None:
        x, y, z = air.origin
        positions.update((x + dx, y + dy, z + dz) for dx, dy, dz in air.offsets)
    positions.difference_update(block.position for block in blocks if block.block_id not in AIR_IDS)
    return positions


class SpatialKnowledge:
    def __init__(self, scene, bounds, air_y, offset, *, initial_solids=frozenset(),
                 track_placements=False, track_minings: bool = False):
        self.scene = scene
        self.bounds = tuple((low + o, high + o) for (low, high), o in zip(bounds, offset))
        self.air_y = air_y[0] + offset[1], air_y[1] + offset[1]
        self.offset = offset
        self.initial_solids = initial_solids
        self.track_placements = track_placements
        self.track_minings = track_minings
        self.placed_positions = set()
        self.mined_positions = set()
        self.palette, self.blocks = {}, {}
        self.air, self.changed = set(), set()

    def reset(self):
        self.changed.update(self.blocks)
        self.changed.update(self.air)

    def include_changes(self, positions):
        self.changed.update(p for p in positions if inside(p, self.bounds))

    def local(self, position):
        return [value - o for value, o in zip(position, self.offset)]

    def in_air_scope(self, position):
        return self.air_y[0] <= position[1] <= self.air_y[1] and inside(position, self.bounds)

    def append_frame(self, frame, snapshot, view, blocks, answers, air, *, events=None):
        delta, air_delta, mined_delta = [], [], []
        for position in sorted(self.changed):
            fact = view.cell(position)
            old = self.blocks.pop(position, None)
            new = None
            local_pos = tuple(self.local(position))
            if fact.knowledge is CellKnowledge.BLOCK:
                is_placed = (
                    self.track_placements
                    and fact.block is not None
                    and fact.block.collision_kind != 'empty'
                    and local_pos not in self.initial_solids
                )
                key = position, fact.block, is_placed
                new = self.palette.get(key)
                if new is None:
                    new = self.palette[key] = len(self.scene['seen_tiles'])
                    self.scene['seen_tiles'].append(
                        spatial_tile(list(local_pos), fact.block, placed=is_placed)
                    )
                self.blocks[position] = new
                if is_placed and local_pos not in self.placed_positions:
                    self.placed_positions.add(local_pos)
                    if events is not None:
                        lx, ly, lz = local_pos
                        events.append(dict(kind='place', text=f'放置方块 ({lx}, {ly}, {lz})'))
            if self.track_minings and local_pos in self.initial_solids:
                if fact.knowledge is CellKnowledge.AIR and local_pos not in self.mined_positions:
                    self.mined_positions.add(local_pos)
                    mined_delta.append([*local_pos, 1])
                    if events is not None:
                        lx, ly, lz = local_pos
                        events.append(dict(kind='mine', text=f'挖掘方块 ({lx}, {ly}, {lz})'))
                elif (fact.knowledge is CellKnowledge.BLOCK and fact.block is not None
                      and fact.block.collision_kind != 'empty' and local_pos in self.mined_positions):
                    self.mined_positions.remove(local_pos)
                    mined_delta.append([*local_pos, 0])
            if old != new:
                if old is not None:
                    delta.append([old, 0])
                if new is not None:
                    delta.append([new, 1])
            known_air = fact.knowledge is CellKnowledge.AIR and self.in_air_scope(position)
            if known_air != (position in self.air):
                if known_air:
                    self.air.add(position)
                else:
                    self.air.remove(position)
                air_delta.append([*self.local(position), int(known_air)])
        self.changed.clear()

        perception = valid_value(snapshot.get('perception'))
        if self.scene['vision'] is None and perception is not None:
            names = 'horizontal_fov_degrees', 'vertical_fov_degrees', 'max_block_distance'
            if all(perception.get(name) is not None for name in names):
                self.scene['vision'] = dict(zip(('horizontal', 'vertical', 'range'),
                                                (perception[name] for name in names)))
        body = valid_value(snapshot.get('self_state')) or {}
        frame['eye_height'] = body.get('eye_height_blocks')
        if frame['ground'] is None:
            frame['ground'] = valid_value(snapshot.get('is_on_ground'))
        for angle in ('yaw', 'pitch'):
            if frame[angle] is None:
                degrees = valid_value(snapshot.get(f'{angle}_degrees'))
                if degrees is not None:
                    frame[angle] = math.radians(degrees)
        targeting = valid_value(snapshot.get('targeting')) or {}
        hit = targeting.get('hit_position')
        if targeting.get('hit_kind') in ('block', 'entity') and hit is not None:
            frame['look'] = [round(value, 5) for value in self.local(tuple(hit[axis] for axis in 'xyz'))]
        frame['seen'] = [self.blocks[b.position] for b in blocks
                         if b.block_id not in AIR_IDS and b.position in self.blocks]
        frame['delta'] = delta
        frame['air'] = [self.local(p) for p in sorted(observed_air_positions(blocks, answers, air))
                        if self.in_air_scope(p)]
        frame['air_delta'] = air_delta
        frame['mined_delta'] = mined_delta


def replay_knowledge(path, frames, sequences, fixture, offset, spatial):
    targets = {}
    for frame, sequence in zip(frames, sequences, strict=True):
        targets.setdefault(sequence, []).append(frame)
    last_sequence = max(targets)
    (x0, x1), _, (z0, z1) = fixture.bounds
    ox, oy, oz = offset
    feet = math.floor(fixture.start[1]) + oy
    world, session = None, None
    shapes, geometries, known, pending = {}, {}, {}, {}
    unknown = (0, 0, 0, 0)
    for snapshot in observations(path):
        sequence = snapshot['sequence_id']
        if sequence > last_sequence:
            break
        next_session = WorldSessionId(':'.join((snapshot['source_backend'], snapshot['episode_id'],
                                                snapshot['client_sample']['clock_id'])))
        if next_session != session:
            world = WorldKnowledge(next_session)
            session = next_session
            pending.update(dict.fromkeys(known, unknown))
            known.clear()
            geometries.clear()
            spatial.reset()
        stamp = ObservationStamp(session, sequence, snapshot['world_time_ticks']['value'],
                                 snapshot['controller_clock_id'], snapshot['received_at_monotonic_ns'])
        perception = snapshot['perception']
        blocks, answers, air = (), (), None
        if perception['status'] == 'valid':
            blocks, answers, air = typed_perception(perception['value'], shapes)
            changed = apply_observed_blocks(world, stamp, blocks, geometries, answers, air)
            spatial.include_changes(changed)
            columns = {(x, z) for x, y, z in changed if feet - 1 <= y <= feet + 1
                       and x0 <= x - ox <= x1 and z0 <= z - oz <= z1}
            if columns:
                view = world.view()
                for x, z in columns:
                    state = column_state(view, x, z, feet)
                    local = x - ox, z - oz
                    if state != known.get(local, unknown):
                        known[local] = pending[local] = state
        position = snapshot['position']['value']
        world.set_protection_center(tuple(position[axis] for axis in ('x', 'y', 'z')))
        for frame in targets.pop(sequence, ()):
            frame['new'] = [[x, z, *state] for (x, z), state in sorted(pending.items())]
            pending.clear()
            spatial.append_frame(frame['spatial'], snapshot, world.view(), blocks, answers, air,
                                 events=frame['ev'])
        if not targets:
            return
    raise ValueError(f'正式观察记录缺少 {len(targets)} 个采样序号')


GATE_KIND = {'放下': 'checkpoint', '候选重算': 'route', '提交': 'handover', '临时门': 'handover',
             '临时门转正': 'handover', '穿过': 'pass', '到达': 'pass', '被取代': 'pass',
             '意外': 'accident', '偏离': 'accident'}
FRAME_STATE = {
    'exploration': 'exploration_state', 'navigation': 'session_state',
    'reason': 'session_reason', 'search': 'search_status',
    'search_pending': 'search_pending', 'planning': 'planning_in_progress',
    'action': 'action_kind', 'collision': 'horizontal_collision', 'released': 'released',
}


def checkpoint(point, direction, widths, gate_id, state):
    x, z = point
    dx, dz = direction
    lo, hi = widths
    return dict(id=gate_id, x=x, z=z, s=state, final=False, op=False,
                g=[x - dz * lo, z + dx * lo, x - dz * hi, z + dx * hi])


def movement_keys(command):
    if command is None:
        return None
    forward, strafe = command.get('forward') or 0, command.get('strafe') or 0
    return [key for key, active in (
        ('W', forward > 0), ('S', forward < 0), ('A', strafe > 0), ('D', strafe < 0),
        ('Ctrl', command.get('sprint')), ('Shift', command.get('sneak')),
        ('Space', command.get('jump')),
    ) if active]


def replay_scene(trial, trace, frame_file):
    scene_name = trial['scene']
    fixture = build_fixture(scene_name, offset=(0, 0, 0))
    offset = trial['offset']
    start_tick = trial['exploration_start_movement_tick']
    end_tick = trial.get('arrival_tick')

    def local(point):
        if point is not None:
            return [round(point[0] - offset[0], 3), round(point[2] - offset[2], 3)]

    def local_xyz(point):
        if point is not None:
            return [round(value - o, 5) for value, o in zip(point, offset)]

    with gzip.open(frame_file, 'rt', encoding='utf-8') as stream:
        rows = [row for row in map(json.loads, stream)
                if row['movement_tick'] >= start_tick
                and (end_tick is None or row['movement_tick'] <= end_tick)]
    if not rows or (end_tick is not None and rows[-1]['movement_tick'] != end_tick):
        raise ValueError(f'{scene_name} 的逐帧记录缺少结束时刻')
    start = trial['start_pose']
    if rows[0]['observation_sequence'] != start['observation_sequence']:
        rows.insert(0, dict(movement_tick=start_tick, observation_sequence=start['observation_sequence'],
                            position=start['position'], yaw_radians=math.radians(start['yaw_degrees'])))

    recorded_gates = any('gate_events_new' in row for row in rows)
    navigation_checkpoints = any('navigation_checkpoint_id' in row for row in rows)
    recorded_routes = any('suggested_route' in row for row in rows)
    frames, routes, navs, snapshots = [], [], [], []
    route_ids, nav_ids, snapshot_ids = {}, {}, {}
    checkpoints, handed = {}, None
    active_route, handoff_pending = None, False
    heading = math.pi / 2 + rows[0]['yaw_radians']
    previous_position = None
    handoffs = placed = accidents = 0
    submissions = iter(sorted(trial.get('submissions', ()), key=lambda item: item['tick']))
    submission = next(submissions, None)

    def intern(value, pool, indices):
        key = json.dumps(value, separators=(',', ':'))
        if key not in indices:
            indices[key] = len(pool)
            pool.append(value)
        return indices[key]

    for row in rows:
        tick = row['movement_tick'] - start_tick
        position = local(row['position'])
        yaw = math.pi / 2 + row['yaw_radians']
        speed = 0.
        if previous_position is not None:
            dx = row['position'][0] - previous_position[0]
            dz = row['position'][2] - previous_position[2]
            if dx or dz:
                heading = math.atan2(dz, dx)
            speed = math.hypot(dx, dz) * 20 / max(1, tick - frames[-1]['t'])
        previous_position = row['position']
        events = []
        spatial_gates = []
        for event in row.get('gate_events_new') or ():
            kind, gate_id = event['type'], event['gate_id']
            if all(event.get(field) is not None for field in ('point', 'direction', 'half_width')):
                spatial_gates.append(dict(id=gate_id, state=kind, p=local_xyz(event['point']),
                                          direction=[round(value, 5) for value in event['direction']],
                                          widths=[round(value, 5) for value in event['half_width']]))
            placed += kind == '放下'
            if kind in ('放下', '临时门') and event.get('point') is not None:
                checkpoints[gate_id] = checkpoint(local(event['point']), event['direction'],
                                                  event.get('half_width') or (0, 0), gate_id, 'pending')
            if kind in ('提交', '临时门', '临时门转正'):
                handoffs += 1
                if handed in checkpoints:
                    old = checkpoints[handed]
                    if old['s'] == 'handed':
                        checkpoints[handed] = dict(old, s='pending')
                handed = gate_id
                if gate_id in checkpoints:
                    checkpoints[gate_id] = dict(checkpoints[gate_id], s='handed')
            elif gate_id in checkpoints and kind in ('穿过', '到达', '被取代', '意外', '偏离'):
                state = 'passed' if kind in ('穿过', '到达') else 'superseded'
                checkpoints[gate_id] = dict(checkpoints[gate_id], s=state)
            accidents += kind in ('意外', '偏离')
            text = f'{kind} · 检查点 {gate_id}'
            if event.get('reason'):
                text += f'（{event["reason"]}）'
            events.append(dict(kind=GATE_KIND.get(kind, 'checkpoint'), text=text))
        while submission is not None and submission['tick'] <= row['movement_tick']:
            if submission['tick'] >= start_tick and (not recorded_gates or submission.get('is_final_goal')):
                goal = '终点' if submission.get('is_final_goal') else '探索目标'
                events.append(dict(kind='handover', text=f'交给导航 · {goal}'))
            submission = next(submissions, None)

        if navigation_checkpoints:
            handed = row.get('navigation_checkpoint_id')
        shown = list(checkpoints.values())
        candidate = local(row.get('gate_candidate'))
        if candidate is not None:
            shown.append(checkpoint(candidate, (0, 0), (0, 0), '候', 'candidate'))
        route = row.get('suggested_route')
        if route is not None:
            route = dict(route, **{
                name: [local((x, 0, z)) for x, z in route.get(name, ())]
                for name in ('known', 'opt')
            })
        points = row.get('route_points') or ()
        nav = [local(point) for point in points]
        state = {name: row[key] for name, key in FRAME_STATE.items() if key in row}
        route_id = row.get('route_id')
        if route_id != active_route:
            active_route, handoff_pending = route_id, bool(route_id)
        handoff = None
        if (handoff_pending and row.get('action_request_sequence') is not None
                and row.get('observation_to_dispatch_ns') is not None):
            handoff = local_xyz(row.get('pre_position'))
            handoff_pending = False
        spatial = dict(p=local_xyz(row['position']), yaw=row.get('yaw_radians'), pitch=row.get('pitch_radians'),
                       eye_height=None, ground=row.get('on_ground'), keys=movement_keys(row.get('applied_movement')),
                       seen=[], delta=[], air=[], air_delta=[], nav=[local_xyz(point) for point in points if point],
                       gates=spatial_gates, active_gate=row.get('navigation_checkpoint_id'), handoff=handoff,
                       explore=local_xyz(row.get('s_position')) if row.get('s') != 'G' else None,
                       look=None, speed=row.get('horizontal_speed'))
        frames.append(dict(t=tick, b=position, yaw=yaw, v=round(speed, 2), move_yaw=heading,
                           route=None if route is None else intern(route, routes, route_ids),
                           nav=intern(nav, navs, nav_ids) if nav else None,
                           cps=intern(shown, snapshots, snapshot_ids), handed=handed,
                           op=None, look=None, tp=local(row.get('submitted_position')), ev=events,
                           state=state, spatial=spatial))

    start_xyz, goal_xyz = local_xyz(trial['start']), local_xyz(trial['goal'])
    core, _, _ = simulation_scene(scene_name)
    terrain, bounds, air_y = spatial_terrain(fixture, core, [start_xyz, goal_xyz, *(f['spatial']['p'] for f in frames)])
    spatial = dict(base=math.floor(fixture.start[1]), start=start_xyz, goal=goal_xyz,
                   terrain=terrain, seen_tiles=[], vision=None)
    confirmed_placements = trial.get('confirmed_placements')
    confirmed_minings = trial.get('confirmed_minings')
    knowledge = SpatialKnowledge(
        spatial, bounds, air_y, offset,
        initial_solids=frozenset(fixture.scene.solids),
        track_placements=bool(confirmed_placements),
        track_minings=bool(confirmed_minings),
    )
    replay_knowledge(trace, frames, [row['observation_sequence'] for row in rows], fixture, offset, knowledge)
    (x0, x1), _, (z0, z1) = fixture.bounds
    missing = ['观察点']
    if not recorded_gates:
        missing.extend(('检查点事件', '候选', '意外'))
    if not recorded_routes:
        missing.append('建议路线')
    key = scene_name.replace('-', '_')
    checkpoint_count = placed if navigation_checkpoints else handoffs
    stats = dict(ticks=frames[-1]['t'], arrived=trial['outcome'] == 'arrived',
                 distance=trial['distance'], checkpoints=checkpoint_count if recorded_gates else
                 len(trial.get('submissions', ())), ops=None,
                 accidents=accidents if recorded_gates else None,
                 slow=sum(0 < frame['v'] < 4 for frame in frames))
    if confirmed_placements is not None:
        stats['placements'] = confirmed_placements
    if confirmed_minings is not None:
        stats['minings'] = confirmed_minings
    return dict(id=key, title=scene_name, bounds=[x0, x1, z0, z1], size=[x1 + 1, z1 + 1],
                start=local(trial['start']), goal=local(trial['goal']), walls=truth_geometry(fixture),
                frames=frames, routes=routes, navs=navs, checkpoint_snapshots=snapshots,
                missing_fields=missing, reason=trial.get('reason'), reference={}, spatial=spatial,
                stats=stats)
