"""Configuration for the opt-in exploration Fabric probe; starts nothing."""
import json
import math
import os

from mc2p.motion_nav.terrain_change_planner import (
    MAX_HOTBAR_PLACEMENT_BLOCKS, TERRAIN_CHANGE_PRESET_NAMES,
)
from tests.sim.d156_scenes import D156_SCENE_NAMES
from tests.sim.d169_scenes import D169_EXPLORATION_SCENE_NAMES
from tests.sim.drop_scenes import DROP_SCENE_NAMES
from tests.sim.material_scenes import MATERIAL_SCENE_NAMES, T326_SCENE_NAMES, T327_SCENE_NAMES
from tests.sim.mountain_scenes import MOUNTAIN_SCENE_NAMES


# Legacy maze layouts beyond maze_01..06, read from experiments/*/layouts the
# same way scripts/exploration_gauge.py does (low and floating walls, pits).
LEGACY_EXTRA_MAZES = (
    *(f'maze_{number:02d}_low' for number in range(3, 7)),
    *(f'maze_{number:02d}_floating' for number in range(3, 7)),
    'maze_07', 'maze_08', 'maze_09', 'maze_01_pits', 'maze_03_pits')
# These layouts can reveal goal cells through ordinary vision at the start.
# The probe records those cells and still requires an empty map before setup.
GOAL_VISIBLE_AT_START_SCENES = ('maze_01_pits', *DROP_SCENE_NAMES, 'd169-three-level-slope-b', *D156_SCENE_NAMES)
SCENE_NAMES = ('corner', *(f'maze_{number:02d}' for number in range(1, 7)),
               'dead-end', 'long-dead-end-45', 'far-corridor-60', 'yard-64',
               'scatter-5-s1', 'long-wall', 'u-trap', *LEGACY_EXTRA_MAZES, *DROP_SCENE_NAMES,
               *MATERIAL_SCENE_NAMES, *T326_SCENE_NAMES, *T327_SCENE_NAMES,
               *D169_EXPLORATION_SCENE_NAMES, *MOUNTAIN_SCENE_NAMES, *D156_SCENE_NAMES)


def parse_explore_push(spec):
    parts = spec.split(':') if isinstance(spec, str) else ()
    if len(parts) != 4:
        raise ValueError('--explore-push expects SCENE:TICK:METHOD:DIRECTION')
    scene, tick, method, direction = parts
    if scene not in SCENE_NAMES:
        raise ValueError(f'unknown exploration push scene: {scene}')
    if not tick.isascii() or not tick.isdigit():
        raise ValueError('exploration push tick must be a nonnegative integer')
    if method not in {'damage', 'damage-resist'}:
        raise ValueError(f'unknown exploration push method: {method}')
    if direction not in {'fwd', 'back', 'left', 'right'}:
        raise ValueError(f'unknown exploration push direction: {direction}')
    return dict(spec=spec, scene=scene, tick=int(tick), method=method, direction=direction)


def add_exploration_arguments(parser):
    parser.add_argument('--explore', action='store_true', help='measure exploration with real vision')
    parser.add_argument('--explore-full-view-air', choices=('true', 'false'),
                        help='map the paired run to -Dmc2p.surface.fullViewAir; Java defaults to true')
    parser.add_argument('--explore-scene', action='append', choices=SCENE_NAMES)
    parser.add_argument('--explore-push', action='append', metavar='SCENE:TICK:METHOD:DIRECTION',
                        help='independent exploration run with a D142 damage push')
    parser.add_argument('--explore-timeout-seconds', type=float,
                        help='per-scene wall-clock limit, default 120 (maximum 600)')
    parser.add_argument('--explore-inject-stall-ms', type=float,
                        help='suspend the client Java process for this many ms; default 0 (off)')
    parser.add_argument('--explore-inject-stall-period-s', type=float,
                        help='seconds between stall starts; default 10')
    parser.add_argument('--explore-inject-stall-delay-s', type=float,
                        help='seconds after exploration starts before the first stall; default 10')
    parser.add_argument('--explore-set', action='append', metavar='mc2p.module.ATTRIBUTE=JSON',
                        help='process-local module override for the exploration run, '
                             'e.g. mc2p.motion_nav.navigation_checkpoints.CHECKPOINT_SPACING_BLOCKS=8')
    parser.add_argument('--explore-terrain-change-budget', type=int,
                        help='opt-in D156 terrain-change placement budget (0=inventory-bounded, 1..576); off by default')
    parser.add_argument('--explore-terrain-change-equiv', type=float,
                        help='override the preset block detour equivalent in walk blocks')
    parser.add_argument('--explore-terrain-change-empty-hotbar', action='store_true',
                        help='give no building blocks in hotbar to test empty-inventory fallback')
    parser.add_argument('--explore-terrain-change-preset', choices=TERRAIN_CHANGE_PRESET_NAMES,
                        help='choose the exploration terrain-change policy')
    parser.add_argument('--explore-allow-place', choices=('true', 'false'),
                        help='override whether the terrain-change policy enables placement')
    parser.add_argument('--explore-allow-dig', choices=('true', 'false'),
                        help='enable or disable mining for horizontal clearance, headroom, and downward stairs')
    parser.add_argument('--explore-mining-budget', type=int,
                        help='mining budget (0=tool durability, 1..576)')
    parser.add_argument('--explore-dig-equiv', type=float,
                        help='override the mining detour equivalent in walk blocks')
    parser.add_argument('--explore-place-ticks', type=float,
                        help='override the preset placement ticks per block')
    parser.add_argument('--explore-unknown-detour-factor', type=float,
                        help='override the preset cost multiplier for lateral unknown exploration')


def configure_exploration(parser, extra, rest):
    terrain_options = (
        ('TERRAIN_CHANGE_PRESET', extra.explore_terrain_change_preset),
        ('TERRAIN_CHANGE_BUDGET', extra.explore_terrain_change_budget),
        ('TERRAIN_CHANGE_EQUIV', extra.explore_terrain_change_equiv),
        ('TERRAIN_CHANGE_EMPTY_HOTBAR', 1 if extra.explore_terrain_change_empty_hotbar else None),
        ('PLACE_TICKS', extra.explore_place_ticks),
        ('UNKNOWN_DETOUR_FACTOR', extra.explore_unknown_detour_factor),
    )
    mining_options = (
        ('ALLOW_PLACE', extra.explore_allow_place),
        ('ALLOW_DIG', extra.explore_allow_dig),
        ('MINING_BUDGET', extra.explore_mining_budget),
        ('DIG_EQUIV', extra.explore_dig_equiv),
    )
    if not extra.explore:
        for suffix in ('PROBE', 'SCENES', 'PUSHES', 'TIMEOUT_SECONDS', 'OVERRIDES', 'JVM_ARGS',
                       'INJECT_STALL_MS', 'INJECT_STALL_PERIOD_S', 'INJECT_STALL_DELAY_S',
                       *(suffix for suffix, _ in (*terrain_options, *mining_options))):
            os.environ.pop('MC2P_EXPLORATION_' + suffix, None)
        for suffix, value in (*terrain_options, *mining_options):
            if value is not None:
                parser.error(f"--explore-{suffix.lower().replace('_', '-')} requires --explore")
        if (extra.explore_scene or extra.explore_push or extra.explore_set
                or extra.explore_full_view_air is not None
                or extra.explore_inject_stall_ms is not None
                or extra.explore_inject_stall_period_s is not None
                or extra.explore_inject_stall_delay_s is not None
                or extra.explore_timeout_seconds is not None):
            parser.error('--explore-scene, --explore-push, --explore-set and '
                         '--explore-timeout-seconds require --explore')
        return
    scenes, pushes = list(extra.explore_scene or []), []
    for spec in extra.explore_push or []:
        try:
            push = parse_explore_push(spec)
        except ValueError as error:
            parser.error(str(error))
        pushes.append(dict(push, run_index=len(scenes)))
        scenes.append(push['scene'])
    if not 1 <= len(scenes) <= 5:
        parser.error('--explore requires between one and five explicit scene/push runs')
    if (extra.d138 or extra.d138_course or extra.d142_push or extra.d151_revise
            or extra.d143_resource or extra.d143_resource_food is not None
            or extra.start_delivery or extra.kind or extra.flat_drop_view
            or extra.r28_3_operation or extra.direction is not None):
        parser.error('--explore cannot combine with other probe families')
    # The outer launcher accepts many additional probe flags. Permit only its
    # launch/diagnostic settings here so those flags cannot bypass exclusivity.
    allowed = {'--seed', '--server-port', '--ipc-port', '--timeout-seconds',
               '--launch-json', '--gradle-home', '--time-diagnostics',
               '--physics-tick-diagnostics', '--worker', '--run-dir', '--help', '-h'}
    if any(arg.split('=', 1)[0] not in allowed
           for arg in rest if arg.startswith('-') and not arg[1:2].isdigit()):
        parser.error('--explore cannot combine with other launcher probe options')
    seconds = 120. if extra.explore_timeout_seconds is None else extra.explore_timeout_seconds
    if not math.isfinite(seconds) or not 0 < seconds <= 600:
        parser.error('--explore-timeout-seconds must be finite, positive and at most 600')
    duration = 0. if extra.explore_inject_stall_ms is None else extra.explore_inject_stall_ms
    period = 10. if extra.explore_inject_stall_period_s is None else extra.explore_inject_stall_period_s
    delay = 10. if extra.explore_inject_stall_delay_s is None else extra.explore_inject_stall_delay_s
    if (not all(math.isfinite(value) for value in (duration, period, delay))
            or duration < 0 or period <= 0 or delay < 0 or duration >= period * 1000):
        parser.error('stall duration/delay must be nonnegative, period positive, '
                     'all finite, and duration shorter than period')
    os.environ['MC2P_EXPLORATION_INJECT_STALL_MS'] = str(duration)
    os.environ['MC2P_EXPLORATION_INJECT_STALL_PERIOD_S'] = str(period)
    os.environ['MC2P_EXPLORATION_INJECT_STALL_DELAY_S'] = str(delay)
    os.environ['MC2P_EXPLORATION_PROBE'] = '1'
    os.environ['MC2P_EXPLORATION_JVM_ARGS'] = json.dumps(
        [] if extra.explore_full_view_air is None else
        ['-Dmc2p.surface.fullViewAir=' + extra.explore_full_view_air])
    os.environ['MC2P_EXPLORATION_SCENES'] = json.dumps(scenes)
    if pushes:
        os.environ['MC2P_EXPLORATION_PUSHES'] = json.dumps(pushes)
    else:
        os.environ.pop('MC2P_EXPLORATION_PUSHES', None)
    os.environ['MC2P_EXPLORATION_TIMEOUT_SECONDS'] = str(seconds)
    overrides = list(extra.explore_set or [])
    for assignment in overrides:
        path, separator, literal = assignment.partition('=')
        try:
            json.loads(literal)
        except ValueError:
            separator = ''
        if not separator or not path.startswith('mc2p.'):
            parser.error('--explore-set requires mc2p.module.ATTRIBUTE=JSON')
    os.environ['MC2P_EXPLORATION_OVERRIDES'] = json.dumps(overrides)
    budget = extra.explore_terrain_change_budget
    if (budget is None and extra.explore_terrain_change_preset is None
            and all(value is None for _, value in mining_options)):
        for suffix, value in terrain_options[2:]:
            if value is not None:
                option = f"--explore-{suffix.lower().replace('_', '-')}"
                parser.error(f'{option} requires --explore-terrain-change-budget or --explore-terrain-change-preset')
    if budget is not None and not 0 <= budget <= MAX_HOTBAR_PLACEMENT_BLOCKS:
        parser.error(f'--explore-terrain-change-budget must be 0 (inventory-bounded) '
                     f'or within 1..{MAX_HOTBAR_PLACEMENT_BLOCKS}')
    mining_budget = extra.explore_mining_budget
    if mining_budget is not None and not 0 <= mining_budget <= MAX_HOTBAR_PLACEMENT_BLOCKS:
        parser.error(f'--explore-mining-budget must be 0 (tool durability) '
                     f'or within 1..{MAX_HOTBAR_PLACEMENT_BLOCKS}')
    dig_equiv = extra.explore_dig_equiv
    if dig_equiv is not None and (not math.isfinite(dig_equiv) or dig_equiv < 0.):
        parser.error('--explore-dig-equiv must be finite and nonnegative')
    equiv = extra.explore_terrain_change_equiv
    if equiv is not None and (not math.isfinite(equiv) or equiv <= 0.):
        parser.error('--explore-terrain-change-equiv must be finite and positive')
    ticks = extra.explore_place_ticks
    if ticks is not None and (not math.isfinite(ticks) or ticks < 0.):
        parser.error('--explore-place-ticks must be finite and nonnegative')
    factor = extra.explore_unknown_detour_factor
    if factor is not None and (not math.isfinite(factor) or factor < 1.):
        parser.error('--explore-unknown-detour-factor must be finite and at least 1.0')
    for suffix, value in (*terrain_options, *mining_options):
        key = 'MC2P_EXPLORATION_' + suffix
        if value is None:
            os.environ.pop(key, None)
        else:
            os.environ[key] = str(value)
    for suffix in ('PROBE', 'KIND'):
        os.environ.pop('MC2P_MOTION_START_DELIVERY_' + suffix, None)
