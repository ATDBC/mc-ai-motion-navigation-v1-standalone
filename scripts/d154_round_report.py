"""D154 round capture and report, using exploration gauge group 1 unchanged.

All instrumentation is process-local and observes return values without changing
them. Decision snapshots precede the completed movement row with the same loop
tick. Truth geometry is used exclusively by evaluator metrics and replay export.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import ExitStack
from dataclasses import fields, is_dataclass
from enum import Enum
import gzip
import hashlib
import inspect
import json
import math
from pathlib import Path
import re
import sys
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
for _path in (ROOT, ROOT / 'scripts'):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))
import exploration_gauge as gauge


def jsonable(value):
    if isinstance(value, Enum):
        return value.value
    if is_dataclass(value) and not isinstance(value, type):
        return {field.name: jsonable(getattr(value, field.name)) for field in fields(value)}
    if isinstance(value, dict):
        return {str(key): jsonable(item) for key, item in value.items()}
    if isinstance(value, (tuple, list, set, frozenset)):
        return [jsonable(item) for item in value]
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    return str(value)


def config_overrides(config):
    if config.endswith('+full-view-air'):
        return config_overrides(config.removesuffix('+full-view-air')) + [
            'mc2p.contracts.observation_v3.SIM_FULL_VIEW_AIR=true']
    if config == 'off':
        return []
    match = re.fullmatch(r'S(\d+)', config)
    if match is None:
        raise ValueError(f'Unsupported configuration: {config}')
    spacing = int(match[1])
    if spacing <= 0:
        raise ValueError('Checkpoint spacing must be positive.')
    return [f'mc2p.motion_nav.navigation_checkpoints.CHECKPOINT_SPACING_BLOCKS={spacing}']


def route_snapshot(route):
    if route is None:
        return None
    actions = []
    action_route = getattr(route, 'action_route', None)
    for action in (() if action_route is None else action_route.actions):
        fixed = getattr(action, 'fixed_route', None)
        transition = getattr(action, 'transition', None)
        actions.append(dict(kind=type(action).__name__,
            mode=jsonable(getattr(transition, 'mode', None)),
            points=[] if fixed is None else [[p.x, p.y, p.z] for p in fixed.points]))
    fixed = getattr(route, 'fixed_route', None)
    points = ([[p.x, p.y, p.z] for p in fixed.points] if fixed is not None else
              [point for action in actions for point in action['points']])
    return dict(route_id=route.route_id, goal_revision=route.goal_revision,
                points=points, actions=actions)


def suggested_snapshot(explorer):
    route = getattr(explorer, '_suggested_route', None)
    if route is None:
        return None
    return dict(known=jsonable(route.known), opt=jsonable(route.optimistic),
                points=jsonable(route.points), direct=route.direct, length=route.length,
                source=str(route.source), search_failed=route.search_failed)


def knowledge_snapshot(world, positions):
    if world is None:
        return []
    return [dict(position=list(position), knowledge=world.cell(tuple(position)).knowledge.value)
            for position in dict.fromkeys(tuple(p) for p in positions)]


def controller_snapshot(control, frame=None):
    if control is None:
        return None
    executor = control.executor
    controller = executor._controller
    result = dict(state=jsonable(executor.state), action_index=executor.action_index,
                  phase=None, mode=None, reason=None)
    if controller is None:
        return result
    geometry = getattr(controller, '_geometry', None)
    profile = getattr(controller, 'mode_profile', None)
    config = getattr(controller, 'config', None)
    progress = getattr(controller, '_progress', None)
    result.update(phase=jsonable(getattr(controller, 'state', None)),
        mode=jsonable(getattr(profile, 'mode', None)),
        progress=progress, segment_index=getattr(controller, '_segment_index', None),
        cross_track=getattr(controller, '_cross_track', None),
        remaining=(None if frame is None else
                   executor.remaining_ground_length(frame, include_cross_track=False)),
        action_remaining=(None if frame is None or geometry is None else
                          controller.remaining_ground_length(frame, include_cross_track=False)),
        total_length=None if geometry is None else geometry.total_length,
        points=[] if geometry is None else [[p.x, p.y, p.z] for p in geometry.points],
        endpoint_tolerance=getattr(config, 'endpoint_tolerance_blocks', None),
        corner_braking_lookahead=getattr(config, 'corner_braking_lookahead_blocks', None),
        corner_speed=getattr(config, 'corner_speed_blocks_per_second', None),
        handoff_target=jsonable(getattr(controller, '_handoff_target_hint', None)),
        previous_movement=jsonable(getattr(controller, '_previous_movement', None)))
    if frame is not None and geometry is not None:
        points = result['points']
        direction = next(((b[0]-a[0], b[2]-a[2]) for a, b in
                          reversed(list(zip(points, points[1:])))
                          if math.hypot(b[0]-a[0], b[2]-a[2]) > 1e-9), None)
        beyond = []
        if direction is not None:
            dx, dz = direction
            length = math.hypot(dx, dz)
            x, y, z = points[-1]
            beyond = [(math.floor(x + dx/length*distance), math.floor(y)+dy,
                       math.floor(z + dz/length*distance))
                      for distance in (.51, 1.01) for dy in (-1, 0, 1)]
        result['beyond_endpoint'] = knowledge_snapshot(frame.world, beyond)
    return result


def successor_is_executable(evidence):
    """Require this frame's validation, mode and pre-dispatch Runtime choice."""
    return bool(evidence and evidence.get('measured') is True
        and evidence.get('route_id') is not None
        and evidence.get('validation') in ('unaffected', 'continue')
        and evidence.get('validation_sequence') == evidence.get('observation_sequence')
        and evidence.get('progress_validation') in ('unaffected', 'continue')
        and evidence.get('mode_readiness') == 'ready'
        and evidence.get('proposal_submit_input') is True
        and evidence.get('proposal_state') == 'running'
        and evidence.get('proposal_reason') != 'ground_mode_confirmation_pending'
        and evidence.get('proposal_matches_successor') is True
        and evidence.get('runtime_selected') is True
        and evidence.get('runtime_movement_matches') is True)


def _source(function):
    path = Path(inspect.getsourcefile(function)).resolve()
    return f'{path.relative_to(ROOT).as_posix()}:{inspect.getsourcelines(function)[1]}'


def source_map():
    from mc2p.skills.exploration_driver import ExplorationDriver
    from mc2p.motion_nav.navigation_checkpoints import NavigationCheckpoints
    from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
    from mc2p.motion_nav.navigation_session import NavigationSession
    from mc2p.motion_nav.route_admission import RouteAdmitter
    from mc2p.motion_nav.execution_supervisor import ExecutionSupervisor
    from mc2p.motion_nav.fixed_route import FixedRouteController
    from mc2p.motion_nav import flat_sprint
    from mc2p.motion_nav.route_body_controller import RouteControl
    from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
    from tests.sim import explore_runner
    return {
        'body_position_displacement_velocity_input_on_ground': 'tests/sim/explore_runner.py:355; scripts/exploration_gauge.py:469',
        'gauge_normalization_fixed_metrics': _source(gauge.run_case),
        'suggested_route_candidate_checkpoint': _source(NavigationCheckpoints._record),
        'checkpoint_submit': _source(NavigationSession.checkpoint_snapshot.fget),
        'replace_goal': _source(RuntimeNavigationDriver.replace_goal),
        'body_route_pending': _source(ExecutionSupervisor.offer_route),
        'takeover': _source(ExecutionSupervisor.adopt_route_selection),
        'successor_route_validation': _source(ExecutionSupervisor._validate_routes),
        'successor_current_action_validation': _source(RouteControl.advance),
        'successor_mode_confirmation': 'mc2p/motion_nav/fixed_route.py:1308',
        'successor_runtime_selection_guard': _source(PlayerRuntimeV1._guard_selected_execution_window),
        'successor_report_predicate': _source(successor_is_executable),
        'navigation_diagnostics': _source(NavigationSession.diagnostics.fget),
        'direct_admission': _source(RouteAdmitter.admit_ground_direct),
        'ordinary_admission': _source(RouteAdmitter.admit_surface),
        'controller_decision': _source(FixedRouteController._decision),
        'controller_braking_corner': _source(FixedRouteController.decide),
        'controller_endpoint_stop_distance': 'mc2p/motion_nav/fixed_route.py:1516',
        'controller_corner_speed_control': 'mc2p/motion_nav/fixed_route.py:1543',
        'controller_walk_deceleration': 'mc2p/motion_nav/fixed_route.py:1605',
        'sprint_profit': _source(flat_sprint.sprint_is_profitable),
        'sprint_search_segmentation': _source(flat_sprint.annotate_sprint_candidate),
        'sprint_turn_split': 'mc2p/motion_nav/flat_sprint.py:221',
        'sprint_search_run_profit': 'mc2p/motion_nav/flat_sprint.py:267',
        'sprint_controller_profit': 'mc2p/motion_nav/actions/walk.py:548',
        'sprint_direct_profit': 'mc2p/motion_nav/route_admission.py:1053',
        'checkpoint_accepted_events': _source(NavigationCheckpoints._record),
        'missing_cell_knowledge': 'mc2p/motion_nav/world_model.py:412; admission missing_cells queried at return',
        'handoff_T199_definition': 'D:/My_project/mc_ai-wt/T199/.tmp/codex-T199/round-d/instrumentation.py:146',
    }


def behavior_hash(rows, metadata=None):
    """Hash every movement's physical state, actual input and route identity.

    Wall-clock diagnostics are deliberately absent: they do not control this
    no-budget experiment. Every included value is compared exactly, unrounded.
    """
    def behavior(value):
        if isinstance(value, dict):
            return {
                key: ([name for name, _ in item] if key == 'trigger_fact_observations'
                      else behavior(item))
                for key, item in value.items()
                if not key.endswith('_ns') and key != 'new_logic_parts'
            }
        if isinstance(value, (list, tuple)):
            return [behavior(item) for item in value]
        return value
    payload = dict(rows=behavior(jsonable(rows)), metadata=behavior(jsonable(metadata)))
    return hashlib.sha256(json.dumps(jsonable(payload), sort_keys=True,
        ensure_ascii=False, separators=(',', ':'), allow_nan=False).encode('utf-8')).hexdigest()


def _column_kind(world, x, z, y):
    from mc2p.motion_nav.world_model import CellKnowledge
    def solid(cell):
        return cell.knowledge is CellKnowledge.BLOCK and cell.block is not None and cell.block.collision_kind != 'empty'
    def air(cell):
        return cell.knowledge is CellKnowledge.AIR or (cell.knowledge is CellKnowledge.BLOCK and cell.block is not None and cell.block.collision_kind == 'empty')
    support, feet, head = (world.cell((x, yy, z)) for yy in (y-1, y, y+1))
    if solid(feet):
        return 3 if air(head) else 2
    if solid(head):
        return 5 if air(feet) else 2
    if air(support):
        return 4
    return 1 if solid(support) and air(feet) else 0


def capture_case(scene_name, config, overrides=(), capture=True):
    """Invoke the existing group-1 runner with return-preserving wrappers."""
    from mc2p.skills.exploration_driver import ExplorationDriver
    from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
    from mc2p.motion_nav.route_admission import RouteAdmitter
    from mc2p.motion_nav.fixed_route import FixedRouteController
    from mc2p.motion_nav.execution_supervisor import ExecutionSupervisor
    from mc2p.motion_nav.route_body_controller import RouteControl
    from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
    from mc2p.motion_nav.ground_modes import evaluate_ground_mode
    from mc2p.motion_nav.movement_transition import MovementMode
    from mc2p.motion_nav import flat_sprint
    scene, start, goal, yaw, layout, pits, source, category = gauge.load_scene(scene_name)
    (x0, x1), (_, _), (z0, z1) = scene.volume
    feet = math.floor(start[1])
    state = dict(explorer=None, snapshot=None, kinds={}, frames=[])
    snapshots, admissions, sprint_decisions, submissions, lifecycle = [], [], [], [], []
    original_tick = ExplorationDriver.tick
    original_replace = RuntimeNavigationDriver.replace_goal
    original_metrics = gauge.compute_metrics
    original_decision = FixedRouteController._decision
    original_profit = flat_sprint.sprint_is_profitable
    original_release = FixedRouteController._release_distance
    original_deceleration = FixedRouteController._needs_walking_deceleration
    original_advance = RouteControl.advance
    original_runtime_guard = PlayerRuntimeV1._guard_selected_execution_window
    release_distances, decelerations = {}, {}
    progress_validations = {}
    readiness_events = []
    prepared_ticks = {}

    def observed_controller(control, frame):
        result = controller_snapshot(control, frame)
        if result is not None and control.executor._controller is not None:
            controller = control.executor._controller
            release = release_distances.get(controller)
            tolerance = result.get('endpoint_tolerance') or 0.
            result['braking_distance'] = None if release is None else release + tolerance * .65
            result['mode_switch'] = decelerations.get(controller, False)
        return result

    def context():
        explorer = state['explorer']
        frame = None if explorer is None else explorer.navigation.runtime.navigation_observation_adapter.latest_frame
        return explorer, frame

    def metrics(frames, *args, **kwargs):
        state['frames'] = jsonable(frames)
        state['prefix_events'] = jsonable(kwargs.get('prefix_events', ()))
        state['submissions'] = jsonable(kwargs.get('submissions', ()))
        return original_metrics(frames, *args, **kwargs)

    def snapshot(explorer, before):
        frame = explorer.navigation.runtime.navigation_observation_adapter.latest_frame
        if frame is None:
            return None
        session = explorer.navigation.session
        supervisor = session._supervisor
        checkpoints = session.checkpoint_snapshot.pending
        candidate = checkpoints[0] if checkpoints else None
        body = frame.body
        incumbent = supervisor.incumbent_route
        pending = supervisor._pending_route
        controller = observed_controller(incumbent, frame)
        if controller is not None:
            decision = session._last_decision
            controller['reason'] = getattr(decision, 'reason_code', None)
        route = suggested_snapshot(explorer)
        points = route_snapshot(None if incumbent is None else incumbent.route)
        new = []
        for x in range(x0-1, x1+2):
            for z in range(z0-1, z1+2):
                kind = _column_kind(frame.world, x, z, feet)
                if kind and state['kinds'].get((x, z)) != kind:
                    state['kinds'][(x, z)] = kind
                    new.append([x, z, kind])
        missing = tuple(dict.fromkeys((*session.report.missing_cells,
                                      *session.ground_progress.local_missing)))
        snap = dict(movement_tick=body.movement_tick_id, position=list(body.position),
            velocity=list(body.velocity_blocks_per_second), velocity_units='blocks_per_second',
            before=before, suggested_route=route, candidate=jsonable(candidate),
            submitted_position=jsonable(explorer._submitted_position),
            current_position=jsonable(explorer._current_position),
            active_route=points, body_route=points,
            offered_route=route_snapshot(session.active_route),
            successor=route_snapshot(None if pending is None else pending.route),
            successor_pending=pending is not None, successor_ready=False, successor_ready_tick=None,
            successor_offered_tick=None if pending is None else prepared_ticks.get(pending.route.route_id),
            successor_controller=observed_controller(pending, frame),
            successor_readiness=dict(measured=True, tick=body.movement_tick_id,
                executable=False, reason='no_runtime_dispatch'),
            planning=session.planning_in_progress, controller=controller,
            missing=knowledge_snapshot(frame.world, missing),
            navigation_state=jsonable(session.report.state), navigation_reason=str(session.report.reason),
            ground_progress=jsonable(session.ground_progress),
            route_advice_progress=jsonable(session.route_advice_progress),
            admissions=[], sprint_decisions=[], controller_decisions=[], lifecycle=[],
            new=new,
            route=None if route is None else dict(mode='direct' if route['direct'] else 'search',
                known=[[p[0], p[2]] for p in route['known']], opt=[[p[0], p[2]] for p in route['opt']],
                cost=route['length']),
            cand=None if candidate is None else [candidate.point[0], candidate.point[2]],
            nav=[] if points is None else [[p[0], p[2]] for p in points['points']],
            tp=None if explorer._submitted_position is None else [explorer._submitted_position[0], explorer._submitted_position[2]],
            current=None if explorer._current_position is None or explorer._current == 'G' else
                [explorer._current_position[0], explorer._current_position[2]])
        motion = session.profiles.ground_modes.require(MovementMode.SPRINT).motion
        state['sprint_profile'] = dict(profile_id=motion.profile_id,
            maximum_speed_blocks_per_second=motion.maximum_speed_blocks_per_second,
            tick_seconds=motion.tick_seconds,
            threshold_blocks_per_tick=.6*motion.maximum_speed_blocks_per_second*motion.tick_seconds)
        return snap

    def tick(explorer, *args, **kwargs):
        state['explorer'] = explorer
        state['successor_readiness'] = None
        pre = snapshot(explorer, True)
        state['snapshot'] = pre
        answer = original_tick(explorer, *args, **kwargs)
        after = snapshot(explorer, False)
        if pre is None:
            pre = after
        if pre is not None:
            events = {key: pre[key] for key in ('admissions', 'sprint_decisions', 'controller_decisions', 'lifecycle')}
            # Body position is from the decision observation; navigation state is
            # what that decision produced before the next observation arrives.
            pre.update({key: value for key, value in after.items()
                        if key not in ('movement_tick', 'position', 'velocity', 'before', 'new')})
            pre.update(events)
            if state['successor_readiness'] is not None:
                pre['successor_readiness'] = state['successor_readiness']
                pre['successor_ready'] = state['successor_readiness']['executable']
                pre['successor_ready_tick'] = (pre['movement_tick'] if pre['successor_ready'] else None)
            pre['new'] = pre['new'] + after['new']
            snapshots.append(pre)
        state['snapshot'] = None
        return answer

    def replace_goal(driver, *args, **kwargs):
        explorer, frame = context()
        before = None if frame is None else dict(tick=frame.body.movement_tick_id,
            body_position=jsonable(frame.body.position), velocity=jsonable(frame.body.velocity_blocks_per_second),
            suggested_route=None if explorer is None else suggested_snapshot(explorer),
            candidate=None)
        result = original_replace(driver, *args, **kwargs)
        if before is not None:
            before.update(accepted=result, goal_id=args[0], revision=args[1])
            submissions.append(before)
        return result

    def append_event(key, event, collection):
        event = jsonable(event)
        collection.append(event)
        if state['snapshot'] is not None:
            state['snapshot'][key].append(event)

    def decision(controller, *args, **kwargs):
        result = original_decision(controller, *args, **kwargs)
        explorer, frame = context()
        event = dict(tick=None if frame is None else frame.body.movement_tick_id,
            route_id=None if controller._route is None else controller._route.route_id,
            state=jsonable(result.state), reason=result.reason, movement=jsonable(result.movement),
            progress=result.progress_blocks, cross_track=result.cross_track_error_blocks,
            missing=knowledge_snapshot(None if frame is None else frame.world, result.missing_cells),
            controller=observed_controller(explorer.navigation.session._supervisor.incumbent_route, frame)
                if explorer is not None else None)
        append_event('controller_decisions', event, state.setdefault('controller_decisions', []))
        return result

    def profitable(*args, **kwargs):
        result = original_profit(*args, **kwargs)
        explorer, frame = context()
        caller = sys._getframe(1)
        local = caller.f_locals
        heading, next_heading = local.get('heading'), local.get('next_heading')
        split_turn = (heading is not None and next_heading is not None and heading != next_heading
                      and not flat_sprint.SPRINT_ACROSS_TURNS)
        run_points = local.get('points', ())
        if run_points and not isinstance(run_points[0], (tuple, list)):
            run_points = [[p.x, p.y, p.z] for p in run_points]
        append_event('sprint_decisions', dict(tick=None if frame is None else frame.body.movement_tick_id,
            length=args[0], initial_speed=args[1] if len(args)>1 else kwargs.get('initial_speed', 0.),
            arguments=jsonable(kwargs), profitable=result,
            run_start=local.get('i'), run_end=local.get('end'), split_at_turn=split_turn,
            run_points=jsonable(run_points), heading=jsonable(heading), next_heading=jsonable(next_heading),
            caller=f'{Path(caller.f_code.co_filename).name}:{caller.f_lineno}',
            caller_function=caller.f_code.co_name), sprint_decisions)
        return result

    def release_distance(controller, *args, **kwargs):
        result = original_release(controller, *args, **kwargs)
        release_distances[controller] = result
        return result

    def walking_deceleration(controller, *args, **kwargs):
        result = original_deceleration(controller, *args, **kwargs)
        decelerations[controller] = result
        return result

    def route_advance(control, *args, **kwargs):
        result = original_advance(control, *args, **kwargs)
        frame = args[0]
        progress_validations[id(control)] = (frame.body.sequence_id, result.progress_validation)
        return result

    def runtime_guard(runtime, *args, **kwargs):
        result = original_runtime_guard(runtime, *args, **kwargs)
        explorer, frame = context()
        if explorer is None or frame is None:
            return result
        session = explorer.navigation.session
        supervisor = session._supervisor
        pending = supervisor._pending_route
        incumbent = supervisor.incumbent_route
        proposal = explorer.navigation._prepared_proposal
        decision = None if proposal is None else proposal.route_decision
        body_validation = session._route_validation
        validation = None if body_validation is None else body_validation.pending
        controller = None if pending is None else pending.executor._controller
        mode_profile = None if controller is None else getattr(controller, 'mode_profile', None)
        mode_readiness = (None if mode_profile is None else
                          jsonable(evaluate_ground_mode(mode_profile, frame.body)))
        progress_sequence, progress = progress_validations.get(id(pending), (None, None))
        runtime_decision = result[0]
        intent_ids = set() if proposal is None or proposal.control_frame is None else {
            envelope.intent.intent_id for envelope in proposal.control_frame.intents}
        selected = dict(runtime_decision.selected_intents).get('movement')
        evidence = dict(measured=True, tick=frame.body.movement_tick_id,
            observation_sequence=frame.body.sequence_id,
            incumbent_route_id=None if incumbent is None else incumbent.route.route_id,
            route_id=None if pending is None else pending.route.route_id,
            route=route_snapshot(None if pending is None else pending.route),
            validation=jsonable(None if validation is None else validation.disposition),
            validation_reason=jsonable(None if validation is None else validation.reason),
            validation_sequence=(None if body_validation is None else body_validation.observation_sequence_id),
            progress_validation=jsonable(None if progress is None or progress_sequence != frame.body.sequence_id
                                         else progress.disposition),
            mode_readiness=mode_readiness,
            proposal_submit_input=bool(decision is not None and decision.submit_input),
            proposal_state=jsonable(None if decision is None else decision.state),
            proposal_reason=None if decision is None else decision.reason_code,
            proposal_matches_successor=bool(proposal is not None and pending is not None
                                            and proposal.route_control is pending),
            runtime_selected=selected is not None and selected in intent_ids,
            runtime_selected_intent=selected,
            runtime_suppressed_intents=jsonable(runtime_decision.suppressed_intents),
            runtime_movement_matches=bool(decision is not None
                and runtime_decision.action.movement == decision.movement),
            incumbent_controller=observed_controller(incumbent, frame),
            successor_controller=observed_controller(pending, frame),
            sources=dict(validation='mc2p/motion_nav/execution_supervisor.py:332',
                         progress='mc2p/motion_nav/route_body_controller.py:150',
                         mode='mc2p/motion_nav/fixed_route.py:1308',
                         runtime='mc2p/runtime/player_runtime_v1.py:470'))
        evidence['executable'] = successor_is_executable(evidence)
        state['successor_readiness'] = evidence
        if pending is not None:
            readiness_events.append(evidence)
        return result

    with ExitStack() as stack:
        stack.enter_context(patch.object(gauge, 'compute_metrics', metrics))
        if capture:
            stack.enter_context(patch.object(ExplorationDriver, 'tick', tick))
            stack.enter_context(patch.object(RuntimeNavigationDriver, 'replace_goal', replace_goal))
            stack.enter_context(patch.object(FixedRouteController, '_decision', decision))
            stack.enter_context(patch.object(FixedRouteController, '_release_distance', release_distance))
            stack.enter_context(patch.object(FixedRouteController, '_needs_walking_deceleration', walking_deceleration))
            stack.enter_context(patch.object(flat_sprint, 'sprint_is_profitable', profitable))
            stack.enter_context(patch.object(RouteControl, 'advance', route_advance))
            stack.enter_context(patch.object(PlayerRuntimeV1, '_guard_selected_execution_window', runtime_guard))
            for method, category_name in (('admit_ground_direct', 'direct'),
                                         ('admit_ground_polyline', 'polyline'),
                                         ('admit_surface', 'ordinary')):
                original = getattr(RouteAdmitter, method, None)
                if original is None:
                    continue
                def admission(admitter, *args, _original=original, _category=category_name, **kwargs):
                    result = _original(admitter, *args, **kwargs)
                    frame = args[1]
                    missing = knowledge_snapshot(frame.world, result.missing_cells)
                    caller = sys._getframe(1)
                    append_event('admissions', dict(tick=frame.body.movement_tick_id,
                        category=_category, status=jsonable(result.status), reason=jsonable(result.reason),
                        missing=missing, missing_cells=jsonable(result.missing_cells),
                        unknown_cells=[m['position'] for m in missing if m['knowledge']=='unknown'],
                        route=route_snapshot(result.route), body_position=jsonable(frame.body.position),
                        caller=f'{Path(caller.f_code.co_filename).name}:{caller.f_lineno}',
                        goal_revision=getattr(args[0], 'goal_revision', kwargs.get('goal_revision'))), admissions)
                    return result
                stack.enter_context(patch.object(RouteAdmitter, method, admission))
            for method in ('offer_route', 'adopt_route_selection'):
                original = getattr(ExecutionSupervisor, method)
                def transition(supervisor, *args, _original=original, _method=method, **kwargs):
                    before = route_snapshot(None if supervisor.incumbent_route is None else supervisor.incumbent_route.route)
                    result = _original(supervisor, *args, **kwargs)
                    explorer, frame = context()
                    if supervisor._pending_route is not None:
                        prepared_ticks.setdefault(supervisor._pending_route.route.route_id,
                            None if frame is None else frame.body.movement_tick_id)
                    append_event('lifecycle', dict(kind=_method,
                        tick=None if frame is None else frame.body.movement_tick_id,
                        before=before,
                        after=route_snapshot(None if supervisor.incumbent_route is None else supervisor.incumbent_route.route),
                        pending=route_snapshot(None if supervisor._pending_route is None else supervisor._pending_route.route)), lifecycle)
                    return result
                stack.enter_context(patch.object(ExecutionSupervisor, method, transition))
        metric_row = gauge.run_case(1, scene_name,
            overrides=tuple(config_overrides(config)) + tuple(overrides))
    raw_rows = state['frames']
    behavior_metadata = dict(submissions=state.get('submissions', []),
        prefix_events=state.get('prefix_events', []), result=metric_row['result'],
        reason=metric_row['reason'], arrival_tick=metric_row['arrival_tick'],
        final_position=metric_row.get('final_position'))
    observed_hash = behavior_hash(raw_rows, behavior_metadata)
    # The fixture's loop rows explicitly identify the observation/control tick.
    for index, snap in enumerate(snapshots):
        if index < len(raw_rows):
            snap['loop_tick'] = raw_rows[index]['loop_tick']
            snap['completed_movement_tick'] = raw_rows[index]['movement_tick']
    previous_position = start
    prior_vector = (0., 0., 0.)
    for row, snap in zip(raw_rows, snapshots):
        snap['inertial_velocity'] = snap['velocity']
        snap['velocity'] = list(prior_vector)
        position = row['position']
        prior_vector = tuple((a-b)*20 for a,b in zip(position, previous_position))
        previous_position = position
    for record in state.get('submissions', []):
        enriched = next((s for s in submissions if s['tick']==record['tick'] and s['revision']==record['revision']), None)
        if enriched:
            record.update({key: value for key, value in enriched.items() if key not in record})
    solids = scene.solids
    walkable = [[x, z] for x in range(x0, x1+1) for z in range(z0, z1+1)
                if (x, feet-1, z) in solids and (x, feet, z) not in solids and (x, feet+1, z) not in solids]
    truth = []
    for x in range(x0, x1+1):
        for z in range(z0, z1+1):
            low, high = (x, feet, z) in solids, (x, feet+1, z) in solids
            kind = 2 if low and high else 3 if low else 5 if high else 4 if (x, feet-1, z) not in solids else 1
            if kind != 1:
                truth.append([x, z, kind])
    explorer = state['explorer']
    events = [] if explorer is None else jsonable(explorer.gate_events)
    return dict(scene=scene_name, config=config, start=list(start), goal=list(goal),
        bounds=[x0, x1, z0, z1], feet_y=feet, truth=truth,
        truth_walkable_columns=walkable, raw_rows=raw_rows, captured=snapshots,
        submissions=state.get('submissions', []), prefix_events=state.get('prefix_events', []),
        gate_events=events, admissions=admissions, sprint_decisions=sprint_decisions,
        controller_decisions=state.get('controller_decisions', []), lifecycle=lifecycle,
        sprint_profile=state.get('sprint_profile'), metrics=metric_row,
        behavior_hash=observed_hash, result=metric_row['result'],
        reason=metric_row['reason'], arrival_tick=metric_row['arrival_tick'],
        distance=metric_row.get('distance'), overrides=config_overrides(config)+list(overrides),
        successor_readiness_events=readiness_events)


"""Pure tick-level report calculations; evaluator truth is used only for metrics."""
import math
from collections import Counter


def angle_degrees(a, b):
    size = math.hypot(*a) * math.hypot(*b)
    if size <= 1e-12:
        return None
    return math.degrees(math.acos(max(-1., min(1., sum(x*y for x, y in zip(a, b))/size))))


def _xz(point):
    return (point[0], point[2]) if len(point) >= 3 else tuple(point[:2])


def _sub(a, b):
    a, b = _xz(a), _xz(b)
    return a[0]-b[0], a[1]-b[1]


def project_progress(point, points):
    """Nearest clamped projection: (arclength, absolute cross-track, total length)."""
    query = _xz(point)
    segments = [(_xz(a), _xz(b)) for a, b in zip(points, points[1:])]
    total = sum(math.dist(a, b) for a, b in segments)
    best, offset = None, 0.
    for a, b in segments:
        dx, dz = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx, dz)
        if length <= 1e-12:
            continue
        fraction = max(0., min(1., ((query[0]-a[0])*dx+(query[1]-a[1])*dz)/length**2))
        distance = math.hypot(query[0]-a[0]-fraction*dx, query[1]-a[1]-fraction*dz)
        progress = offset+fraction*length
        if best is None or distance < best[0]-1e-12:
            best = distance, progress
        offset += length
    if best is None:
        return 0., math.dist(query, _xz(points[0])) if points else None, total
    return best[1], best[0], total


def _route_points(route):
    if not route:
        return []
    if isinstance(route, (list, tuple)):
        return route
    points = route.get('points')
    if points:
        return points
    known, opt = route.get('known', []), route.get('opt', route.get('optimistic', []))
    return list(known) + list(opt[1:] if known and opt and known[-1] == opt[0] else opt)


def _state_lookup(states):
    return {s['movement_tick']: s for s in states if s.get('movement_tick') is not None}


def _state_for_row(row, states):
    if isinstance(states, dict):
        lookup = states
    else:
        lookup = _state_lookup(states)
    tick = row.get('body_route_control_tick', row['movement_tick']-1)
    return lookup.get(tick, {})


def _start_tangent(points, position):
    if len(points) < 2:
        return (0., 0.)
    progress, _, _ = project_progress(position, points)
    offset = 0.
    for a, b in zip(points, points[1:]):
        vector = _sub(b, a)
        length = math.hypot(*vector)
        if length and offset+length >= progress-1e-12:
            return vector
        offset += length
    return _sub(points[-1], points[-2])


def _is_necessary(state, velocity=None):
    position = state.get('position')
    points = _route_points(state.get('suggested_route'))
    velocity = velocity if velocity is not None else state.get('velocity', (0., 0., 0.))
    if not position or not points:
        return None
    angle = angle_degrees(_xz(velocity), _start_tangent(points, position))
    return None if angle is None else angle > 90.+1e-9


def _distribution(values):
    if not values:
        return dict(count=0, minimum=None, p25=None, median=None, p75=None, p90=None, maximum=None)
    ordered = sorted(values)
    def quantile(q):
        index = q*(len(ordered)-1)
        lo, hi = math.floor(index), math.ceil(index)
        return ordered[lo]+(ordered[hi]-ordered[lo])*(index-lo)
    return dict(count=len(values), minimum=ordered[0], p25=quantile(.25), median=quantile(.5),
                p75=quantile(.75), p90=quantile(.9), maximum=ordered[-1])


def checkpoint_diagnostics(events, states):
    """Project every issued checkpoint and body on that decision's suggestion."""
    lookup = _state_lookup(states)
    issued = [e for e in events if e.get('type') in ('放下', '临时门')]
    details = []
    missing = []
    for event in issued:
        state = lookup.get(event['tick'], {})
        point = event.get('point')
        body = event.get('body_position', state.get('position'))
        points = _route_points(state.get('suggested_route'))
        velocity = state.get('velocity', (0., 0., 0.))
        if not point or not body or len(points) < 2:
            missing.append(dict(tick=event['tick'], gate_id=event.get('gate_id'), reason='交出tick缺少身体或建议折线'))
            continue
        checkpoint_progress, lateral, _ = project_progress(point, points)
        body_progress, _, _ = project_progress(body, points)
        necessary = _is_necessary(state)
        details.append(dict(tick=event['tick'], gate_id=event.get('gate_id'), point=point,
            body_position=body, checkpoint_progress=checkpoint_progress, body_progress=body_progress,
            lateral=lateral, behind=checkpoint_progress <= body_progress+1e-12,
            necessary_turn=necessary,
            angle_degrees=angle_degrees(_xz(velocity), _sub(point, body)),
            suggested_angle_degrees=angle_degrees(_xz(velocity), _start_tangent(points, body))))
    return dict(issued=len(issued), formal_issued=sum(e.get('type')=='放下' for e in issued), temporary_issued=sum(e.get('type')=='临时门' for e in issued), behind=sum(e['behind'] and e['necessary_turn'] is not True for e in details),
                necessary_turns=sum(e['necessary_turn'] is True for e in details),
                behind_including_necessary=sum(e['behind'] for e in details), events=details, unmeasured=missing)


def _vectors(rows, start):
    previous, vectors, distances = start, [], []
    for row in rows:
        vector = _sub(row['position'], previous)
        vectors.append(vector)
        distances.append(math.hypot(*vector))
        previous = row['position']
    return vectors, distances


def reverse_starts(rows, states, start):
    """Actual reverse displacement in first ten movement ticks after ownership."""
    lookup = _state_lookup(states)
    vectors, distances = _vectors(rows, start)
    seen, details, missing = set(), [], []
    for index, row in enumerate(rows):
        state = _state_for_row(row, lookup)
        route = state.get('body_route') or row.get('body_route_snapshot') or {}
        identity = route.get('route_id', row.get('route_id'))
        if identity is None or identity in seen:
            continue
        seen.add(identity)
        # Use the last completed displacement before this route controlled the body.
        # Stored inertial velocity is used only if ownership began before trace start.
        pre = vectors[index-1] if index else _xz(state.get('velocity', (0., 0., 0.)))
        speed = math.hypot(*pre)
        if speed <= 1e-6:
            continue
        control_tick = row.get('body_route_control_tick', row['movement_tick']-1)
        ticks = [j for j in range(index, len(rows)) if 0 < rows[j]['movement_tick']-control_tick <= 10]
        reverse = sum(max(0., -(vectors[j][0]*pre[0]+vectors[j][1]*pre[1])/speed) for j in ticks)
        if reverse < .3-1e-12:
            continue
        necessary = _is_necessary(state, pre)
        details.append(dict(tick=row['movement_tick'], control_tick=control_tick, route_id=identity,
            displacement=reverse, necessary_turn=necessary,
            window_tick_ids=[rows[j]['movement_tick'] for j in ticks],
            pre_velocity=pre, state=state,
            sampled_inputs=[rows[j].get('sampled_input') for j in ticks]))
        if necessary is None:
            missing.append(dict(tick=row['movement_tick'],reason='缺少接管tick建议路线，必要掉头未判定'))
    return dict(total_count=len(details),count=sum(e['necessary_turn'] is not True for e in details),
                necessary_count=sum(e['necessary_turn'] is True for e in details),events=details,unmeasured=missing)


def _knowledge(item):
    return str(item.get('knowledge', '')).lower().split('.')[-1]


def classify_slowdown(state, *, backward=False, switching=False):
    """Classify only observed causes; a planner being busy alone is insufficient."""
    controller = state.get('controller') or {}
    remaining = controller.get('remaining')
    braking = controller.get('braking_distance')
    near_end = (remaining is not None and braking is not None and remaining <= braking+1e-9)
    endpoint_limited = bool(state.get('endpoint_limited', near_end))
    reason = str(controller.get('reason', '')).lower()
    admissions = state.get('admissions', [])
    missing = state.get('missing', [])
    unknown = [item for item in missing if _knowledge(item) == 'unknown']
    if backward:
        return dict(category='f', reason='接管后10tick内实际反向累计位移达到0.3格')
    if endpoint_limited and unknown:
        return dict(category='a', reason='接近生效路线端点；后继证明所缺格在此tick仍为UNKNOWN', missing=unknown)
    if endpoint_limited and state.get('planning') and not state.get('successor'):
        return dict(category='b', reason='接近生效路线端点，后继规划进行中且尚未交付')
    for admission in reversed(admissions):
        status = str(admission.get('status', '')).lower()
        absent = admission.get('missing', admission.get('missing_cells', []))
        known = bool(absent) and all(isinstance(item, dict) and _knowledge(item) not in ('', 'unknown') for item in absent)
        proved_known = admission.get('all_missing_known') is True
        if endpoint_limited and ('needs_information' in status or 'not_applicable' in status) and (known or proved_known):
            return dict(category='c', reason='后继接纳缺信息/不适用，所缺格均已知', admission=admission)
    readiness = state.get('successor_readiness') or {}
    owner_id = (state.get('body_route') or state.get('active_route') or {}).get('route_id')
    same_tick = readiness.get('tick') == state.get('movement_tick')
    ready = successor_is_executable(readiness) and same_tick
    taking_over = owner_id is not None and owner_id == readiness.get('route_id')
    retained_incumbent = owner_id is not None and owner_id == readiness.get('incumbent_route_id')
    if ready and (taking_over or (retained_incumbent and endpoint_limited)):
        return dict(category='d', reason='后继同tick通过路线验证、模式确认与Runtime执行窗口选择，交接时身体仍低于阈值',
                    successor_evidence=readiness)
    if not endpoint_limited and controller.get('tracking_turn_evidence'):
        return dict(category='e',reason='同一路线转弯跟踪改变加速度方向或释放输入；路线端点在实际制动距离以外',
                    evidence=controller['tracking_turn_evidence'])
    if not endpoint_limited and ('corner' in reason or 'turn' in reason or controller.get('corner_limited') is True or controller.get('phase') == 'turning'):
        return dict(category='e', reason='控制器因同一路线转弯限速，端点在制动距离以外')
    if reason=='ground_mode_confirmation_pending':
        return dict(category='g',reason='实际选中控制器等待走跑模式确认，发出记录中的切换输入',
                    source='mc2p/motion_nav/fixed_route.py:1322')
    if switching or controller.get('mode_switch') is True:
        return dict(category='g', reason='已记录的走跑模式切换')
    return dict(category='h', reason='现有状态未闭合直接因果；保留开始tick全部状态')


def _intervals(ticks):
    result = []
    for tick in sorted(set(ticks)):
        if not result or tick != result[-1][-1]+1:
            result.append([tick])
        else:
            result[-1].append(tick)
    return result


def slowdown_intervals(rows, states, start, arrival_tick, reverse_events=(), threshold=2.6,
                       startup_ticks=10, terminal_ticks=()):
    lookup = _state_lookup(states)
    vectors, distances = _vectors(rows, start)
    by_tick = {r['movement_tick']:(i,r) for i,r in enumerate(rows)}
    # End braking is identified from final-goal ownership, not an arbitrary tail length.
    terminal = set(terminal_ticks)
    for row in rows:
        state = _state_for_row(row, lookup)
        if state.get('terminal_braking') is True:
            terminal.add(row['movement_tick'])
    lows = {row['movement_tick'] for i,row in enumerate(rows) if distances[i]*20 < threshold-1e-12}
    startup = {t for t in lows if t <= startup_ticks}
    final = lows & terminal
    active = lows-startup-final
    backward_ticks = set()
    for event in reverse_events:
        if event.get('necessary_turn') is not True:
            backward_ticks.update(event.get('window_tick_ids', []))
    details, tick_categories = [], {}
    for sequence in _intervals(active):
        def at_tick(tick, *, without_ready=False):
            index, row = by_tick[tick]
            state = _state_for_row(row, lookup)
            controller = state.get('controller') or {}
            prior = _state_for_row(rows[index-1],lookup) if index else {}
            old_mode = (prior.get('controller') or {}).get('mode')
            mode = controller.get('mode')
            mode_switch = old_mode is not None and mode is not None and old_mode != mode
            classified = classify_slowdown(
                dict(state,successor_readiness=None) if without_ready else state,
                backward=tick in backward_ticks,switching=mode_switch)
            return row,state,classified

        # The original interval's first observation still classifies non-d ticks.
        # A ready event has a one-frame proof and must never colour its later tail.
        _,_,base_classification = at_tick(sequence[0],without_ready=True)
        same_tick_d = {}
        for tick in sequence:
            row,state,classified = at_tick(tick)
            if classified['category']=='d':
                same_tick_d[tick] = classified
        groups = []
        for tick in sequence:
            is_d = tick in same_tick_d
            if not groups or (groups[-1][0] in same_tick_d) != is_d:
                groups.append([])
            groups[-1].append(tick)
        for group in groups:
            tick = group[0]
            row,state,_ = at_tick(tick)
            classified = same_tick_d.get(tick,base_classification)
            detail = dict(start=tick,end=group[-1],start_tick=tick,end_tick=group[-1],
                ticks=len(group),tick_ids=group,parent_start_tick=sequence[0],
                parent_end_tick=sequence[-1],classification_tick=tick if tick in same_tick_d else sequence[0],
                position=row.get('pre_position',state.get('position',row['position'])),
                state=state,input=row.get('sampled_input'),**classified)
            if tick in same_tick_d:
                detail['successor_evidence_by_tick'] = {
                    t:same_tick_d[t]['successor_evidence'] for t in group}
            details.append(detail)
            tick_categories.update({t:detail['category'] for t in group})
    categories = {category:dict(count=sum(e['category']==category for e in details),
                    ticks=sum(e['ticks'] for e in details if e['category']==category)) for category in 'abcdefgh'}
    return dict(categories=categories,intervals=details,tick_categories=tick_categories,
                excluded=dict(startup=sorted(startup),terminal=sorted(final)), threshold=threshold)


def handoff_metrics(rows, events, submissions, config, sprint_speed=5.611986):
    """T199 unique displacement-low ticks in successful handoff +/-10 windows."""
    if any('navigation_events' in row for row in rows):
        handoffs = [
            dict(tick=event['applied_movement_tick'], route_id=event['route_id'])
            for row in rows for event in row.get('navigation_events', ())
            if event['kind'] == 'takeover' and event.get('previous_route_id') is not None
        ]
    elif config.removesuffix('+full-view-air') == 'off':
        accepted = [s for s in submissions if s.get('accepted') and not s.get('is_final_goal',s.get('purpose')=='final')]
        handoffs = [dict(tick=s['tick'],point=s.get('position'),gate_id=s.get('revision')) for s in accepted[1:]]
    else:
        handoffs = [e for e in events if e.get('type')=='放下' and e.get('has_previous')]
    all_window, all_low, records = set(), set(), []
    # Rows carry displacement produced by the fixture and have completed-tick semantics.
    for event in handoffs:
        tick = event['tick']
        window = [r for r in rows if tick-10 <= r['movement_tick'] <= tick+10]
        lows = [r['movement_tick'] for r in window if r['displacement']*20 < sprint_speed*.6-1e-12]
        all_window.update(r['movement_tick'] for r in window)
        all_low.update(lows)
        records.append(dict(tick=tick,gate_id=event.get('gate_id'),point=event.get('point'),
                            route_id=event.get('route_id'),
                            low_tick_ids=lows,window_tick_ids=[r['movement_tick'] for r in window]))
    return dict(count=len(handoffs),window_tick_ids=sorted(all_window),low_tick_ids=sorted(all_low),
        all_low_tick_ids=[r['movement_tick'] for r in rows if r['displacement']*20 < sprint_speed*.6-1e-12],
        low_ticks=len(all_low),low_episodes=len(_intervals(all_low)),records=records,
        event_window_low_ticks=sum(len(r['low_tick_ids']) for r in records),threshold=sprint_speed*.6)


def motion_shape_metrics(rows, start, states, walkable_columns, necessary_ticks=()):
    """Truth-open eight neighbors; signed angular kick and return; long-leg RMS."""
    lookup = _state_lookup(states)
    vectors, distances = _vectors(rows,start)
    walkable = {tuple(column) for column in walkable_columns}
    necessary = set(necessary_ticks)
    open_distance = nonaxis_distance = 0.
    moving = [i for i,d in enumerate(distances) if d>1e-6 and rows[i]['movement_tick'] not in necessary]
    headings = {i:math.atan2(vectors[i][1],vectors[i][0]) for i in moving}
    direction_changes = []
    def delta(a,b):
        return (a-b+math.pi)%(2*math.pi)-math.pi
    for index,row in enumerate(rows):
        x,z = map(math.floor,_xz(row['position']))
        if all((x+dx,z+dz) in walkable for dx in (-1,0,1) for dz in (-1,0,1)):
            open_distance += distances[index]
            if distances[index]>1e-6:
                degrees = abs(math.degrees(math.atan2(vectors[index][1],vectors[index][0])))%90
                axis_offset = min(degrees,90-degrees)
                if axis_offset>10.+1e-9:
                    nonaxis_distance += distances[index]
    jitter = []
    for index in moving:
        if index-1 not in headings:
            continue
        change = delta(headings[index],headings[index-1])
        if abs(math.degrees(change))<=20.+1e-9:
            continue
        direction_changes.append(dict(tick=rows[index]['movement_tick'],degrees=math.degrees(change)))
        for future in moving:
            if future<=index or rows[future]['movement_tick']-rows[index]['movement_tick']>5:
                continue
            if future-1 not in headings:
                continue
            returned = delta(headings[future],headings[future-1])
            # Only the initiating kick has a 20-degree threshold; return has opposite sign.
            if change*returned < 0 and abs(math.degrees(returned))>1e-9:
                jitter.append(dict(tick=rows[index]['movement_tick'],return_tick=rows[future]['movement_tick'],
                    degrees=math.degrees(change),return_degrees=math.degrees(returned)))
                break
    lateral = []
    for index in moving:
        row = rows[index]
        state = _state_for_row(row,lookup)
        route = state.get('body_route') or state.get('active_route')
        controller = state.get('controller') or {}
        points = controller.get('points') or _route_points(route)
        segment_index = controller.get('segment_index')
        if segment_index is not None and 0 <= segment_index < len(points)-1:
            points = points[segment_index:segment_index+2]
        nearest = None
        for a,b in zip(points,points[1:]):
            a,b,p = _xz(a),_xz(b),_xz(row['position'])
            dx,dz = b[0]-a[0],b[1]-a[1]
            length = math.hypot(dx,dz)
            if length < 3.-1e-12:
                continue
            along = ((p[0]-a[0])*dx+(p[1]-a[1])*dz)/length
            if along < -1e-12 or along > length+1e-12:
                continue
            offset = abs(-(p[0]-a[0])*dz+(p[1]-a[1])*dx)/length
            if nearest is None or offset<nearest:
                nearest=offset
        if nearest is not None:
            lateral.append(nearest)
    return dict(movement=dict(open_distance=open_distance,nonaxis_distance=nonaxis_distance,
        nonaxis_ratio=nonaxis_distance/open_distance if open_distance else None),
        jitter=dict(count=len(jitter),events=jitter,direction_changes=len(direction_changes),
            direction_change_events=direction_changes,
            straight_rms=math.sqrt(sum(v*v for v in lateral)/len(lateral)) if lateral else None,
            samples=len(lateral)))


def checkpoint_lifecycle(events, states, spacing=8.):
    issued = [e for e in events if e.get('type') in ('放下', '临时门')]
    intervals = [dict(tick=b['tick'],from_gate=a.get('gate_id'),to_gate=b.get('gate_id'),
        distance=math.dist(_xz(a['point']),_xz(b['point']))) for a,b in zip(issued,issued[1:])]
    lookup = _state_lookup(states)
    open_intervals = [e for e in intervals if lookup.get(e['tick'],{}).get('truth_open') is True]
    counter = Counter(e.get('type') for e in events)
    accidents = Counter(str(e.get('reason')) for e in events if e.get('type') in ('意外', '偏离'))
    passed, accidents_seen, invalid = set(),set(),[]
    pending, promotion_superseded = {}, []
    for event in events:
        gate = event.get('gate_id')
        kind = event.get('type')
        if kind in ('放下','临时门'):
            pending[gate]=event
        elif kind in ('穿过','到达'):
            passed.add(gate)
            pending.pop(gate,None)
        elif kind in ('意外', '偏离'):
            # clear() emits one accident followed by withdrawals of every pending gate.
            accidents_seen.update(pending)
        elif kind=='临时门转正' and not event.get('merged',False):
            for previous in pending:
                replacement=dict(event,gate_id=previous,type='被取代',cause='临时门转正时清空pending')
                promotion_superseded.append(replacement)
                if previous not in passed and previous not in accidents_seen:
                    invalid.append(replacement)
            pending.clear()
        elif kind=='被取代':
            pending.pop(gate,None)
            if gate not in passed and gate not in accidents_seen:
                invalid.append(event)
    return dict(spacing=_distribution([e['distance'] for e in intervals]),spacing_events=intervals,
        open_spacing=_distribution([e['distance'] for e in open_intervals]),
        open_within_spacing=sum(spacing-1-1e-12<=e['distance']<=spacing+1+1e-12 for e in open_intervals),
        crossings=counter['穿过'],region_entries=counter['到达'],superseded=counter['被取代']+len(promotion_superseded),promotion_superseded=promotion_superseded,
        accidents=dict(accidents),withdrawn_without_pass_or_accident=len(invalid),withdrawal_events=invalid,
        issued=len(issued),formal_issued=sum(e.get('type')=='放下' for e in issued),
        temporary_issued=sum(e.get('type')=='临时门' for e in issued))


def _sprint_reason(state, necessary=False, reverse=False):
    controller=state.get('controller') or {}
    if reverse:
        return '起步往回'
    for decision in reversed(state.get('selected_sprint_decisions',state.get('sprint_decisions',[]))):
        if decision.get('profitable') is False or decision.get('result') is False:
            return '段太短判定不划算'
    route=state.get('body_route') or state.get('active_route') or {}
    if route.get('source_kind')=='ordinary' or state.get('route_admission_kind')=='ordinary':
        return '走图搜索'
    if controller.get('corner_limited') is True or 'corner' in str(controller.get('reason','')).lower():
        return '转弯断开'
    return '其他'


def _tracking_turn_evidence(state, prior_state, row, prior_vector):
    """Recognize vector cancellation while the same route steers through a corner.

    A neutral input or acceleration pointed away from the prior actual movement
    reduces speed under physics_1_21._input_velocity. This rule requires an
    observed local route corner and an endpoint outside actual brake distance.
    """
    controller=state.get('controller') or {}
    remaining=controller.get('remaining')
    braking=controller.get('braking_distance')
    if remaining is None or braking is None or remaining <= braking+1e-9:
        return None
    route=state.get('body_route') or {}
    previous=prior_state.get('body_route') or {}
    if route.get('route_id') is None or route.get('route_id') != previous.get('route_id'):
        return None
    points=controller.get('points') or []
    progress=controller.get('progress')
    lookahead=controller.get('corner_braking_lookahead')
    if progress is None or lookahead is None:
        return None
    nearby=[]
    offset=0.
    for a,b,c in zip(points,points[1:],points[2:]):
        offset += math.dist(_xz(a),_xz(b))
        turn=angle_degrees(_sub(b,a),_sub(c,b))
        if turn is not None and turn>20.+1e-9 and abs(offset-progress)<=lookahead+1e-12:
            nearby.append(dict(relative_progress=offset-progress,turn_degrees=turn,point=b))
    if not nearby:
        return None
    movement=row.get('sampled_input') or {}
    yaw=movement.get('movement_yaw_radians',row.get('yaw_radians'))
    if yaw is None:
        return None
    forward,strafe=movement.get('forward',0.),movement.get('strafe',0.)
    acceleration=(-math.sin(yaw)*forward+math.cos(yaw)*strafe,
                  math.cos(yaw)*forward+math.sin(yaw)*strafe)
    angle=angle_degrees(prior_vector,acceleration)
    neutral=math.hypot(*acceleration)<=1e-12
    if not neutral and (angle is None or angle<=20.+1e-9):
        return None
    if math.hypot(*prior_vector)<=1e-6:
        return None
    return dict(route_id=route['route_id'],remaining=remaining,braking_distance=braking,
        nearby_corners=nearby,prior_actual_displacement=prior_vector,
        acceleration_direction=acceleration,acceleration_turn_degrees=angle,
        sampled_input=movement,neutral=neutral,
        source='mc2p/motion_nav/fixed_route.py:1704;mc2p/motion_nav/fixed_route.py:1752;mc2p/motion_nav/physics_1_21.py:65')

def _selected_profit_decisions(state, route_id, controller, admission):
    """Bind a profitability return to the selected controller without guessing."""
    calls=state.get('sprint_decisions',[])
    synthetic=[d for d in calls if not d.get('caller')]
    if synthetic:
        return synthetic
    decisions=state.get('controller_decisions',[])
    foreign=any(route_id is None or not (d.get('route_id')==route_id or
                str(d.get('route_id','')).startswith(str(route_id)+'-')) for d in decisions)
    if foreign:
        return []
    walk=[d for d in calls if str(d.get('caller','')).split(':')[0]=='walk.py']
    if len(walk)==1:
        decision=walk[0]
        remaining=controller.get('action_remaining', controller.get('remaining'))
        tail=(decision.get('arguments') or {}).get('walk_tail_blocks') or 0.
        if remaining is not None and decision.get('length') is not None and abs(decision['length']-remaining-tail)<=1e-7:
            return walk
    direct=[d for d in calls if str(d.get('caller','')).split(':')[0]=='route_admission.py']
    if admission and admission.get('category')=='direct' and len(direct)==1:
        accepted=[a for a in state.get('admissions',[]) if str(a.get('status','')).lower()=='accepted'
                  and (a.get('route') or {}).get('route_id')==route_id]
        total=controller.get('total_length')
        if accepted and total is not None and direct[0].get('length') is not None and abs(direct[0]['length']-total)<=1e-7:
            return direct
    return []

def _prepare_states(case):
    """Align controller provenance with the body owner selected for actual input."""
    states=case.get('states',case.get('captured',[]))
    rows=case.get('raw_rows',case.get('frames',[]))
    start=case.get('start_xyz',case.get('start'))
    row_vectors,_=_vectors(rows,start) if start is not None else ([],[])
    rows_by_control={r.get('body_route_control_tick',r['movement_tick']-1):(i,r) for i,r in enumerate(rows)}
    walkable={tuple(column) for column in case.get('truth_walkable_columns',[])}
    final_revisions={s.get('revision') for s in case.get('submissions',[]) if s.get('accepted') and
                     s.get('is_final_goal',s.get('purpose')=='final')}
    admitted={}
    routes={}
    for admission in case.get('admissions',[]):
        route=admission.get('route') or {}
        if str(admission.get('status','')).lower()=='accepted' and route.get('route_id') is not None:
            admitted[route['route_id']]=admission
            routes[route['route_id']]=route
    for observed in states:
        for key in ('body_route','active_route','successor','offered_route'):
            route=observed.get(key) or {}
            if route.get('route_id') is not None:
                routes[route['route_id']]=route
    prepared=[]
    profit_by_controller={}
    for old in states:
        state=dict(old)
        controller=dict(old.get('controller') or {})
        incumbent=old.get('body_route') or old.get('active_route') or {}
        successor=old.get('successor') or {}
        state['pre_selection_incumbent']=old.get('body_route')
        state['pre_selection_successor']=old.get('successor')
        control_row=rows_by_control.get(state.get('movement_tick'))
        row_index,row=control_row if control_row is not None else (None,{})
        observed=row.get('body_route_snapshot')
        state['observed_body_route_snapshot']=observed
        actual_id=(observed or {}).get('route_id')
        if actual_id is not None and actual_id != incumbent.get('route_id'):
            state['body_route']=routes.get(actual_id,dict(observed))
            if actual_id == successor.get('route_id'):
                controller=dict(old.get('successor_controller') or {})
                state['controller_source']='selected_successor'
                # The returned input now belongs to this successor, so it is
                # no longer pending at the completed movement observation.
                state['successor']=None
            else:
                controller={}
                state['controller_source']='actual_owner_without_controller_snapshot'
        else:
            state['controller_source']='incumbent'
        state['controller']=controller
        route=state.get('body_route') or state.get('active_route') or {}
        route_id=route.get('route_id')
        # Admission decisions can name a fixed Walk action under a body route.
        decisions=[d for d in state.get('controller_decisions',[])
                   if route_id is not None and (d.get('route_id')==route_id or
                      str(d.get('route_id','')).startswith(str(route_id)+'-'))]
        if decisions:
            controller['reason']=decisions[-1].get('reason',controller.get('reason'))
            if not controller.get('phase'):
                controller['phase']=decisions[-1].get('state')
        elif not route_id and state.get('controller_decisions'):
            controller['reason_unmeasured']='没有实际body-owned route，未将候选决策归给身体控制器'
        state['selected_controller_decisions']=decisions
        admission=admitted.get(route_id)
        if admission:
            state['route_admission_kind']=admission.get('category')
        route_key=(route_id,controller.get('action_index'))
        selected=_selected_profit_decisions(state,route_id,controller,admission)
        state['short_profit_attribution_unmeasured']=bool(not selected and any(
            d.get('profitable') is False for d in state.get('sprint_decisions',[])))
        if selected:
            profit_by_controller[route_key]=selected
        state['selected_sprint_decisions']=profit_by_controller.get(route_key,[])
        reason=str(controller.get('reason','')).lower()
        remaining=controller.get('remaining')
        braking=controller.get('braking_distance')
        endpoint_reason=reason in ('goal_braking','goal_reached_for_handoff','goal_reached_and_stopped',
                                   'completion_region_tail_braking')
        state['endpoint_limited']=state.get('endpoint_limited',endpoint_reason or
            (remaining is not None and braking is not None and remaining <= braking+1e-9))
        terminal=route.get('goal_revision') in final_revisions and endpoint_reason
        state['terminal_braking']=state.get('terminal_braking',terminal)
        controller['corner_limited']=controller.get('corner_limited',reason=='corner_speed_control')
        missing=list(state.get('missing',[]))
        for decision in decisions:
            missing.extend(decision.get('missing',[]))
        if state['endpoint_limited']:
            missing.extend(controller.get('beyond_endpoint',[]))
        unique={tuple(item['position']):item for item in missing if isinstance(item,dict) and item.get('position') is not None}
        state['missing']=list(unique.values())
        position=state.get('position')
        if position is not None and walkable:
            x,z=map(math.floor,_xz(position))
            state['truth_open']=all((x+dx,z+dz) in walkable for dx in (-1,0,1) for dz in (-1,0,1))
        if row_index is not None and row_index>0 and prepared:
            evidence=_tracking_turn_evidence(state,prepared[-1],row,row_vectors[row_index-1])
            if evidence is not None:
                controller['tracking_turn_evidence']=evidence
        prepared.append(state)
    return prepared

def analyze_case(case, known_distance=None):
    """All measured definitions and missing fields remain explicit in the result."""
    from scripts import exploration_gauge as gauge
    rows = case.get('raw_rows',case.get('frames',[]))
    arrival = case.get('arrival_tick')
    # T199 handoff rows include final release, fixed movement metrics stop at arrival.
    measured = [r for r in rows if arrival is None or r['movement_tick']<=arrival]
    start = case.get('start_xyz',case.get('start'))
    goal = case.get('goal_xyz',case.get('goal'))
    if start is not None and len(start)==2:
        start=(start[0],case.get('feet_y',64),start[1])
    if goal is not None and len(goal)==2:
        goal=(goal[0],case.get('feet_y',64),goal[1])
    states=_prepare_states(case)
    readiness_states = [s for s in states if (s.get('successor_readiness') or {}).get('measured') is True]
    readiness_events = [s['successor_readiness'] for s in readiness_states
                        if s['successor_readiness'].get('route_id') is not None]
    readiness = dict(measured=bool(states) and len(readiness_states)==len(states),
        observations=len(states), measured_observations=len(readiness_states),
        pending_observations=len(readiness_events),
        ready_observations=sum(successor_is_executable(e) for e in readiness_events),
        events=readiness_events)
    events=case.get('gate_events',[])
    submissions=case.get('submissions',[])
    fixed=gauge.compute_metrics(rows,start,goal,arrival,submissions=submissions,
                                prefix_events=case.get('prefix_events',[]))
    checkpoint=checkpoint_diagnostics(events,states)
    checkpoint.update(checkpoint_lifecycle(events,states,case.get('spacing',8.)))
    reverse=reverse_starts(measured,states,start)
    slowdown=slowdown_intervals(measured,states,start,arrival,reverse['events'])
    speed=case.get('sprint_speed',(case.get('sprint_profile') or {}).get('maximum_speed_blocks_per_second',5.611986))
    handoff=handoff_metrics(measured,events,submissions,case.get('config','off'),speed)
    by_tick={r['movement_tick']:r for r in rows}
    lookup=_state_lookup(states)
    handoff_categories={c:[] for c in 'abcdefgh'}
    handoff_categories.update(startup=[],terminal=[])
    # Recompute intervals using the higher handoff threshold: the speed band can
    # have a cause even when it never falls below the absolute walking threshold.
    handoff_all=slowdown_intervals(measured,states,start,arrival,reverse['events'],threshold=speed*.6)
    for tick in handoff['low_tick_ids']:
        if tick in handoff_all['excluded']['startup']:
            category='startup'
        elif tick in handoff_all['excluded']['terminal']:
            category='terminal'
        else:
            category=handoff_all['tick_categories'].get(tick,'h')
        handoff_categories[category].append(tick)
    handoff['by_category']={key:dict(ticks=len(values),tick_ids=values) for key,values in handoff_categories.items()}
    handoff['intervals']=handoff_all['intervals']
    necessary_ticks=set()
    reverse_ticks=set()
    for event in reverse['events']:
        if event['necessary_turn'] is True:
            necessary_ticks.update(event['window_tick_ids'])
        else:
            reverse_ticks.update(event['window_tick_ids'])
    shape=motion_shape_metrics(measured,start,states,case.get('truth_walkable_columns',[]),necessary_ticks)
    vectors,distances=_vectors(measured,start)
    moving=[i for i,d in enumerate(distances) if d>1e-6]
    non_sprint={key:[] for key in ('段太短判定不划算','起步往回','走图搜索','转弯断开','其他')}
    for index in moving:
        row=measured[index]
        if not (row.get('sampled_input') or {}).get('sprint'):
            state=_state_for_row(row,lookup)
            reason=_sprint_reason(state,reverse=row['movement_tick'] in reverse_ticks)
            non_sprint[reason].append(row['movement_tick'])
    sprint_ticks=sum(bool((measured[i].get('sampled_input') or {}).get('sprint')) for i in moving)
    sprint=dict(moving_ticks=len(moving),sprint_ticks=sprint_ticks,ratio=sprint_ticks/len(moving) if moving else None,
        non_sprint_reasons={key:dict(ticks=len(value),tick_ids=value) for key,value in non_sprint.items()},
        decisions=case.get('sprint_decisions',[]))
    pitches=[math.degrees(r['pitch_radians']) for r in measured if 'pitch_radians' in r]
    missing_metrics={
        'observation_points':'未实现',
        'observation_answered_before_arrival':'未实现',
        'observation_higher_priority_view':'未实现',
        'observation_only_detour_distance':'未实现',
        'observation_head_response_ticks':'未实现',
        'junction_seen_to_redirect_ticks':'未测：现有记录没有可稳定复核的岔口出现事件定义',
        'corner_entry_exit':'未测：28场没有预先定义拐角入口门和出口门，无法给出可比较的逐拐角用时',
        'planning_admission_time_by_length':'未测（第 3 项单独量）',
        'main_thread_ms':'未测（第 3 项单独量）',
        'budget_5ms_three_repeats':'未测：本任务限定第1组无预算off和S8L4各28场',
        'sprint_turn_attribution':'未测：图搜索收益事件缺少请求/动作身份，尚未和已选路线的直腿逐条可靠绑定；原始run_points和split_at_turn保留',
        'background_delay_5_14':'未测：本任务未运行独立后台规划延迟夹具',
        'fabric':'未测：本任务为量尺模拟报告',
        'playback_visual_review':'未测：已导出回放JSON，逐帧图像审阅由主导重建网页完成',
        'inference_reference':'未测：未读取同物理同视觉的推演对照',
    }
    if not readiness['measured']:
        missing_metrics['successor_executable_at_slowdown'] = ('未测：历史记录缺少同tick路线验证、模式确认与'
            'Runtime执行窗口选择链；不将pending或历史计数0视为可执行证据')
    if any(s.get('short_profit_attribution_unmeasured') for s in states):
        missing_metrics['sprint_short_attribution']='部分未测：未能唯一绑定已选控制器的收益事件归其他，未推断其原因'
    if not case.get('truth_walkable_columns'):
        missing_metrics['nonaxis_open']='未测：未提供真值可走列'
    if known_distance is None:
        missing_metrics['path_ratio_known']='未测：已知地图＋拉直第4组没有此场可用路程'
    if checkpoint['unmeasured']:
        missing_metrics['checkpoint_behind']='部分未测：交出tick缺少建议路线，详见unmeasured逐条记录'
    return dict(scene=case.get('scene'),config=case.get('config'),arrival_tick=arrival,
        result=case.get('result'),compliant_arrived=case.get('compliant_arrived',case.get('result')=='arrived' and fixed.get('damage')==0),
        failure_class=case.get('failure_class',case.get('metrics',{}).get('failure_class')),classification_basis=case.get('classification_basis',case.get('metrics',{}).get('classification_basis')),
        fixed=fixed,checkpoint=checkpoint,reverse=reverse,slowdown=slowdown,handoff=handoff,sprint=sprint,
        successor_readiness=readiness,
        **shape,path_ratio_known=fixed['distance']/known_distance if known_distance else None,
        known_distance=known_distance,pitch_degrees=_distribution(pitches),missing_metrics=missing_metrics)


def _report_number(value, digits=3):
    if value is None:
        return '未测'
    if isinstance(value, float):
        return f'{value:.{digits}f}'
    return str(value)


def _report_table(headers, records):
    return ['| ' + ' | '.join(map(str, headers)) + ' |',
            '|' + '|'.join('---' for _ in headers) + '|',
            *['| ' + ' | '.join(str(x).replace('|', '/') for x in record) + ' |' for record in records]]


def compare_cases(baseline, current):
    """Exact set accounting on each scene's absolute completed-tick axis.

    Freeze the current speed mask while replacing windows, then freeze baseline
    windows while replacing the speed trace. These are descriptive identities.
    """
    a, b = baseline['analysis']['handoff'], current['analysis']['handoff']
    old_window, new_window = set(a['window_tick_ids']), set(b['window_tick_ids'])
    old_low, new_low = set(a['low_tick_ids']), set(b['low_tick_ids'])
    current_all_low = set(b['all_low_tick_ids'])
    added = len(current_all_low & (new_window-old_window))
    removed = len(current_all_low & (old_window-new_window))
    speed_difference = len(current_all_low & old_window)-len(old_low)
    def sprint_ids(case):
        arrival = case['analysis']['fixed']['arrival_tick']
        return {r['movement_tick'] for r in case.get('raw_rows',case.get('rows',[]))
                if (arrival is None or r['movement_tick'] <= arrival)
                and (r.get('sampled_input') or {}).get('sprint')
                and r.get('displacement',0.) > 1e-6}
    old_sprint, new_sprint = sprint_ids(baseline), sprint_ids(current)
    lost, gained = old_sprint-new_sprint, new_sprint-old_sprint
    reasons = {k: [] for k in ('段太短判定不划算','起步往回','走图搜索','转弯断开','其他')}
    provenance = {tick: reason for reason, value in current['analysis']['sprint']['non_sprint_reasons'].items()
                  for tick in value['tick_ids']}
    for tick in sorted(lost):
        reasons[provenance.get(tick,'其他')].append(tick)
    return dict(handoff_delta=len(new_low)-len(old_low),window_added_low=added,
        window_removed_low=removed,window_net=added-removed,speed_trace_net=speed_difference,
        identity_residual=len(new_low)-len(old_low)-(added-removed+speed_difference),
        sprint_lost_tick_ids=sorted(lost),sprint_gained_tick_ids=sorted(gained),
        sprint_net=len(new_sprint)-len(old_sprint),sprint_loss_by_reason=reasons)


def write_report(output, cases, parity):
    """Render every acceptance row, keeping machine-readable interval evidence."""
    from collections import Counter, defaultdict
    from statistics import median
    output = Path(output)
    configs = list(dict.fromkeys(c['config'] for c in cases))
    grouped = {cfg: [c for c in cases if c['config'] == cfg] for cfg in configs}
    def analysis(c):
        return c['analysis']
    def fixed(c):
        return analysis(c)['fixed']
    def total(cfg, key):
        return sum(fixed(c).get(key) or 0 for c in grouped[cfg])
    summary = {}
    for cfg in configs:
        selected = grouped[cfg]
        m = [fixed(c) for c in selected]
        sums = {}
        for label, predicate in (
            ('开阔地', lambda n: n in ('yard-64', 'yard-64-side')),
            ('长墙', lambda n: n == 'long-wall'),
            ('U形', lambda n: n == 'u-trap'),
            ('迷宫', lambda n: n.startswith('maze_')),
            ('其余', lambda n: n not in ('yard-64', 'yard-64-side', 'long-wall', 'u-trap') and not n.startswith('maze_'))):
            subset = [c for c in selected if predicate(c['scene'])]
            sums[label] = sum(fixed(c)['arrival_tick'] for c in subset) if all(fixed(c).get('arrival_tick') is not None for c in subset) else None
        cats = {k: {'count': sum(analysis(c)['slowdown']['categories'][k]['count'] for c in selected),
                    'ticks': sum(analysis(c)['slowdown']['categories'][k]['ticks'] for c in selected)} for k in 'abcdefgh'}
        handoff_cats = Counter()
        for c in selected:
            handoff_cats.update({key: value['ticks'] for key,value in analysis(c)['handoff']['by_category'].items()})
        summary[cfg] = dict(scenes=len(selected), arrived=sum(c.get('result', c.get('metrics', {}).get('result')) == 'arrived' for c in selected),
            compliant=sum(c.get('compliant_arrived', c.get('metrics', {}).get('compliant_arrived', False)) for c in selected),
            ticks=sum(x['arrival_tick'] for x in m) if all(x.get('arrival_tick') is not None for x in m) else None,
            subtotals=sums, sprint_median=median(x['sprint_ratio'] for x in m if x.get('sprint_ratio') is not None),
            handoff_low_ticks=sum(analysis(c)['handoff']['low_ticks'] for c in selected),
            handoff_episodes=sum(analysis(c)['handoff']['low_episodes'] for c in selected),
            slowdown=cats, handoff_categories=dict(handoff_cats),
            behind=sum(analysis(c)['checkpoint']['behind'] for c in selected),
            successor_readiness_measured=all(analysis(c).get('successor_readiness',{}).get('measured') is True for c in selected),
            checkpoint_necessary_turns=sum(analysis(c)['checkpoint']['necessary_turns'] for c in selected),
            reverse=sum(analysis(c)['reverse']['count'] for c in selected),
            reverse_necessary=sum(analysis(c)['reverse']['necessary_count'] for c in selected))
    title = ['# D154 每轮模拟报告', '',
        '范围：探索量尺第 1 组，原生视觉，planning margin=1，规划延迟 1 tick，无 reach 预算，最大 3500 tick。各组进程内配置保存在 cases 的 overrides 字段。', '',
        '行为门禁：两场 off 分别以无抓取补丁和完整抓取补丁运行，比较去除耗时字段后的完整逐帧行为、提交、前缀和结果 SHA256；详见 `parity.json`。', '',
        '## 路径合理性', '']
    lines = title + _report_table(['配置', '到达/合规', '合计tick', '开阔地', '长墙', 'U形', '19迷宫', '其余', '疾跑中位数', '交接低速段/tick'], [
        [cfg, f"{s['arrived']}/{s['compliant']}", s['ticks'], *s['subtotals'].values(),
         f"{100*s['sprint_median']:.2f}%", f"{s['handoff_episodes']}/{s['handoff_low_ticks']}"] for cfg, s in summary.items()])
    lines += ['', '用时按物理终点区域内且水平速度≤0.6格/秒的 movement_tick；仅全部到达时汇总全场。合规到达沿用量尺 arrived 且伤害为 0。失败先经 `_classify` 按真值几何检查终点支撑层及坑底连通结构，分预期失败、真正失败、未判定。', '']
    for cfg in configs:
        counts = Counter(c.get('failure_class', c.get('metrics', {}).get('failure_class')) for c in grouped[cfg])
        lines.append(f"- {cfg}：预期失败 {counts['expected_failure']}，真正失败 {counts['true_failure']}，未判定 {counts['undetermined']}。")
    lines += ['', '每场指标和路径比（分母只取 T198 known-margin64 第 4 组的实际 distance；缺失或失败分母列未测）：', '']
    lines += _report_table(['场景', '配置', '到达tick', '路程', '路程/已知拉直', '路程/直线', '疾跑占比', '检查点落后/必要掉头', '起步反向/必要掉头'], [
        [c['scene'], c['config'], fixed(c).get('arrival_tick'), _report_number(fixed(c).get('distance')),
         _report_number(analysis(c).get('path_ratio_known')), _report_number(fixed(c).get('distance_ratio')),
         _report_number(fixed(c).get('sprint_ratio')), f"{analysis(c)['checkpoint']['behind']}/{analysis(c)['checkpoint']['necessary_turns']}",
         f"{analysis(c)['reverse']['count']}/{analysis(c)['reverse']['necessary_count']}"] for c in cases])
    comparisons = {}
    if 'off' in grouped:
        base = {c['scene']: c for c in grouped['off']}
        for cfg in configs:
            if cfg == 'off':
                continue
            details = []
            for c in grouped[cfg]:
                b = base.get(c['scene'])
                if b is None:
                    continue
                off_rows = {r['movement_tick']: r for r in b['rows']}
                on_rows = {r['movement_tick']: r for r in c['rows']}
                divergence = next((dict(tick=t, off={k: off_rows[t].get(k) for k in ('position', 'sampled_input', 'submitted_position', 'route_id')},
                    current={k: on_rows[t].get(k) for k in ('position', 'sampled_input', 'submitted_position', 'route_id')})
                    for t in sorted(off_rows.keys() & on_rows.keys())
                    if any(off_rows[t].get(k) != on_rows[t].get(k) for k in ('position', 'sampled_input', 'submitted_position'))), None)
                delta = (fixed(c).get('arrival_tick') or 0)-(fixed(b).get('arrival_tick') or 0)
                details.append(dict(scene=c['scene'],delta_ticks=delta,first_divergence=divergence,
                                    **compare_cases(b,c)))
            comparisons[cfg] = details
        lines += ['', '比 off 慢超过 20 tick 的场景（首次分叉按实际目标、输入、位置；随后全程差额独立统计）：', '']
        for cfg, details in comparisons.items():
            for d in details:
                if d['delta_ticks'] > 20:
                    c = next(c for c in grouped[cfg] if c['scene'] == d['scene'])
                    div = d['first_divergence']
                    control_tick = None if div is None else div['tick']-1
                    pair = {label: next((s for s in _prepare_states(item) if s['movement_tick']==control_tick),{})
                            for label,item in (('off',base[d['scene']]),(cfg,c))}
                    context = {label: {k:s.get(k) for k in ('submitted_position','suggested_route','body_route','controller','planning','admissions','navigation_reason')}
                               for label,s in pair.items()}
                    lines.append(f"- {cfg}/{d['scene']}：+{d['delta_ticks']} tick；首次分叉 `{json.dumps(div, ensure_ascii=False)}`。分叉时两组的目标、输入或位置发生变化，当时导航证据 `{json.dumps(context,ensure_ascii=False,separators=(',',':'))}`。后续全程差额按逐段记录核对。")
    lines += ['', '## 检查点与观察点合理性', '',
        '检查点落后：每次成功提交非最终检查点，使用同一控制 tick 的建议折线，对身体和检查点做最近点投影；检查点进度≤身体进度记一次。建议路线首个非零方向与提交前身体速度点积<0的另列必要掉头，并记录目标夹角。',
        '起步反向：实际身体路线每次接管，取接管前一 tick 的位移方向；接管后前10 tick 的反向投影累计≥0.3格。建议路线在接管同一 tick 也反向则单列必要掉头。接管点、夹角、输入与投影距离均保留。', '']
    for cfg in configs:
        s = summary[cfg]
        lines.append(f"- {cfg}：落后 {s['behind']}；建议路线必要掉头 {s['checkpoint_necessary_turns']}；起步反向 {s['reverse']}；必要起步掉头 {s['reverse_necessary']}。")
    lines += ['', '检查点间距和生命周期（临时门也是成功提交点；正式点另计；开阔地表列 yard 两场）：', '']
    lines += _report_table(['场景/配置','正式/临时点','相邻间距 min/P25/中位/P75/max','开阔处间距分布','开阔处S±1个数/样本','穿过/区域/取代','意外按原因','无经过无意外撤销'], [
        [f"{c['scene']}/{c['config']}",f"{analysis(c)['checkpoint']['formal_issued']}/{analysis(c)['checkpoint']['temporary_issued']}",
         '/'.join(_report_number(analysis(c)['checkpoint']['spacing'][k]) for k in ('minimum','p25','median','p75','maximum')),
         '/'.join(_report_number(analysis(c)['checkpoint']['open_spacing'][k]) for k in ('minimum','p25','median','p75','maximum')),
         f"{analysis(c)['checkpoint']['open_within_spacing']}/{analysis(c)['checkpoint']['open_spacing']['count']}",
         f"{analysis(c)['checkpoint']['crossings']}/{analysis(c)['checkpoint']['region_entries']}/{analysis(c)['checkpoint']['superseded']}",
         json.dumps(analysis(c)['checkpoint']['accidents'],ensure_ascii=False),analysis(c)['checkpoint']['withdrawn_without_pass_or_accident']] for c in cases])
    lines += ['', '逐场间距、开阔地间距、生命周期以及全部异常事件保存在 `metrics.json` 的 checkpoint；分布采用最小/P25/中位/P75/最大。间距为已成功交出相邻检查点的水平欧氏距离；开阔地另列。观察点相关行均为“未实现”。', '',
        '## 性能与减速归因', '',
        '减速：以相邻位置水平位移×20算格/秒，严格低于2.6的最大连续区间；先将开局 movement_tick≤10 和确实面向最终目标的终点制动单列。最大区间内逐tick核对完整d资格，按其进入/退出拆出d子段；其余tick沿用原最大区间首帧的非d归因。parent_start_tick/parent_end_tick/classification_tick保留区间和证据来源，d另存逐tick证明，f/a/b/c优先级不变。未知格必须现场查询world.cell的knowledge；仅有needs_information字符串不会认作真实缺信息。', '']
    names = dict(a='真实缺信息', b='计算还没完成', c='证明策略拒绝', d='后继准备好却减速', e='同路线转弯限速', f='往回交点/起步反向', g='走跑切换', h='解释不了')
    lines += _report_table(['类', '定义', *[f'{cfg} 次数/tick' for cfg in configs]], [
        [k, names[k], *[('未测' if k=='d' and not summary[cfg]['successor_readiness_measured'] else f"{summary[cfg]['slowdown'][k]['count']}/{summary[cfg]['slowdown'][k]['ticks']}") for cfg in configs]] for k in 'abcdefgh'])
    lines += ['', 'd类按同一观测tick抓取后继验证结果、当前动作进度验证、模式READY、可提交RUNNING提案，及Runtime仲裁后执行窗口检查保留的实际movement意图；记录在backend dispatch前，完整证据见metrics.json successor_readiness。接管当帧低速可计d，后继以后自身末端制动不沿用旧ready证据；没有这条捕获链的历史配置标未测。']
    lines += ['', '开局与终点排除项：', '']
    for cfg in configs:
        lines.append(f"- {cfg}：`{json.dumps([dict(scene=c['scene'],excluded=analysis(c)['slowdown']['excluded']) for c in grouped[cfg]],ensure_ascii=False)}`")
    lines += ['', '交接低速沿用 T199：on 的放下且 has_previous=true；off accepted 非最终提交排除首个初始化提交；控制tick前后各10 tick闭区间，窗口重叠去重。阈值取本场 Sprint profile 巡航速度×60%，开局保留；按 T199 measure.py 的 measured 定义截到物理到达帧。交叉分类在较高阈值下独立重算连续区间并按开始状态归类。', '']
    keys = sorted({k for cfg in configs for k in summary[cfg]['handoff_categories']})
    lines += _report_table(['交接分类', *configs], [[k,*[summary[cfg]['handoff_categories'].get(k,0) for cfg in configs]] for k in keys])
    lines += ['', '交接速度带（与分类交叉正交）：', '']
    lines += _report_table(['配置','<2.6','2.6至Sprint×60%'], [[cfg,
        sum(sum(r['movement_tick'] in set(analysis(c)['handoff']['low_tick_ids']) and r['displacement']*20<2.6 for r in c['raw_rows']) for c in grouped[cfg]),
        sum(sum(r['movement_tick'] in set(analysis(c)['handoff']['low_tick_ids']) and r['displacement']*20>=2.6 for r in c['raw_rows']) for c in grouped[cfg])] for cfg in configs])
    if 'off' in summary:
        lines += ['', '交接低速各类差额相对 off：', '']
        lines += _report_table(['类',*[cfg for cfg in configs if cfg!='off']], [[k,*[summary[cfg]['handoff_categories'].get(k,0)-summary['off']['handoff_categories'].get(k,0) for cfg in configs if cfg!='off']] for k in keys])
    for cfg, details in comparisons.items():
        added = sum(d['window_added_low'] for d in details)
        removed = sum(d['window_removed_low'] for d in details)
        trace = sum(d['speed_trace_net'] for d in details)
        delta = sum(d['handoff_delta'] for d in details)
        lines += ['', f"{cfg} 相对 off：交接低速差额 {delta} tick = 固定 {cfg} 速度轨迹时换窗口净增 {added-removed}（新增覆盖 {added}，移出 {removed}）+ 固定 off 窗口时速度轨迹差额 {trace}。逐场恒等式残差={sum(abs(d['identity_residual']) for d in details)}。",
            '此分解按同一场的绝对 movement_tick 对齐，是窗口统计效应；路径、进度和时长会变化，窗口净增量不作物理因果或可省时间。', '']
        lines += _report_table(['场景','低速差','窗口净增','固定off窗速度差'], [[d['scene'],d['handoff_delta'],d['window_net'],d['speed_trace_net']] for d in details])
    lines += ['', '逐段减速清单（起点状态完整保存在 `metrics.json` slowdown.intervals，h 在下方逐条列出）：', '']
    lines += _report_table(['场景/配置','区间','tick数','类','开始状态的依据'], [[f"{c['scene']}/{c['config']}", f"{i['start']}—{i['end']}",i['ticks'],i['category'],i.get('reason','')] for c in cases for i in analysis(c)['slowdown']['intervals']])
    unknown = [('绝对减速',c,i) for c in cases for i in analysis(c)['slowdown']['intervals'] if i['category']=='h']
    handoff_intervals = [(c,i) for c in cases for i in analysis(c)['handoff']['intervals']
                         if set(i['tick_ids']) & set(analysis(c)['handoff']['low_tick_ids'])]
    lines += ['', '交接阈值下全部相关连续区间：', '']
    lines += _report_table(['场景/配置','完整区间','窗口内tick','类','依据'], [[f"{c['scene']}/{c['config']}",f"{i['start']}—{i['end']}",len(set(i['tick_ids']) & set(analysis(c)['handoff']['low_tick_ids'])),i['category'],i['reason']] for c,i in handoff_intervals])
    unknown += [('交接低速',c,i) for c,i in handoff_intervals if i['category']=='h']
    lines += ['', f"解释不了（h）：绝对减速 {sum(label=='绝对减速' for label,c,i in unknown)} 条；交接相关区间 {sum(label=='交接低速' for label,c,i in unknown)} 条（两个阈值下的区间可交叠，分别计数）。", '']
    for label,c,i in unknown:
        lines.append(f"- {label} {c['scene']}/{c['config']} tick {i['start']}—{i['end']}：`{json.dumps(i,ensure_ascii=False,separators=(',',':'))}`")
    lines += ['', '## 疾跑比例', '',
        '固定疾跑占比沿用量尺：有位移（>1e-6格）的 tick 中，实际 sampled_input.sprint=true 的比例。中位数取每场占比的中位数。少疾跑 tick 的原因按真实决策记录分类；图搜索、转弯断开与短段可能同时出现，详细原始决策保留，用单一归因优先级避免重复。', '']
    lines += _report_table(['配置','移动tick','疾跑tick','非疾跑原因/tick'], [[cfg,sum(analysis(c)['sprint']['moving_ticks'] for c in grouped[cfg]),sum(analysis(c)['sprint']['sprint_ticks'] for c in grouped[cfg]),json.dumps(dict(sum((Counter({k:v['ticks'] for k,v in analysis(c)['sprint']['non_sprint_reasons'].items()}) for c in grouped[cfg]),Counter())),ensure_ascii=False)] for cfg in configs])
    for cfg,details in comparisons.items():
        lines += ['',f'{cfg} 相对 off 的疾跑 tick 差额：按绝对 movement_tick 对齐，off 疾跑且本组未疾跑记损失，反向记新增；终点后不存在的帧记其他。原因描述实际规则和路线来源；不将其换算成可省用时。', '']
        reasons = ('段太短判定不划算','起步往回','走图搜索','转弯断开','其他')
        lines += _report_table(['场景','少疾跑tick','新增疾跑tick','净差',*reasons], [[d['scene'],len(d['sprint_lost_tick_ids']),len(d['sprint_gained_tick_ids']),d['sprint_net'],*[len(d['sprint_loss_by_reason'][k]) for k in reasons]] for d in details])
        lines.append(f"合计：损失 {sum(len(d['sprint_lost_tick_ids']) for d in details)}，新增 {sum(len(d['sprint_gained_tick_ids']) for d in details)}，净差 {sum(d['sprint_net'] for d in details)}；原因合计 "+json.dumps({k:sum(len(d['sprint_loss_by_reason'][k]) for d in details) for k in reasons},ensure_ascii=False)+'。')
    lines += ['', '## 移动方式效率', '',
        '只取身体所在水平格及四周8邻格在真值中均可走的 tick；只用于评测。非轴向按位移方向偏离最近的 X/Z 四轴严格>10°，报路程加权比例。', '']
    lines += _report_table(['配置','开阔处路程','非轴向路程','路程占比'], [[cfg,_report_number(sum(analysis(c)['movement']['open_distance'] for c in grouped[cfg])),_report_number(sum(analysis(c)['movement']['nonaxis_distance'] for c in grouped[cfg])),_report_number(sum(analysis(c)['movement']['nonaxis_distance'] for c in grouped[cfg])/sum(analysis(c)['movement']['open_distance'] for c in grouped[cfg]) if sum(analysis(c)['movement']['open_distance'] for c in grouped[cfg]) else None)] for cfg in configs])
    lines += ['', '## 抖动与丝滑', '',
        '抖动：相邻移动 tick 方向严格变化>20°，5 tick内发生反向角变化的回摆计一次；停稳帧和必要掉头窗口排除。横向RMS只采当前路线长度≥3格的直腿，按身体到该腿投影的横距平方均值开根；有限腿投影外的帧排除。', '']
    lines += _report_table(['场景','配置','回摆次数','改向次数','直腿横向RMS'], [[c['scene'],c['config'],analysis(c)['jitter']['count'],analysis(c)['jitter']['direction_changes'],_report_number(analysis(c)['jitter']['straight_rms'])] for c in cases])
    lines += ['', '## 固定量尺全部指标', '', '所有定义沿用 `scripts/exploration_gauge.py:compute_metrics` 的版本 d154-v1；计算结果完整写入 `metrics.json` 的 fixed。', '']
    definitions = [
        ('distance / distance_ratio','相邻水平位置位移累计；除以起终点水平直线距离'),
        ('goal_submissions','成功提交按 exploration、segment、final 分别计数'),
        ('prefix_acceptances','量尺 prefix_events 的条数，保留逐事件身份'),
        ('stall_count / stall_ticks','首次移动之后、到达之前，位移<0.03格的连续≥2 tick区间数及长度'),
        ('stop_go_ticks','完整12tick窗位移和<1格且实际移动输入由关到开≥2次，所有匹配窗口并集'),
        ('route_backtracks','每条新route id初现，前两tick位移≥0.08格且与身体指向路线第二点的余弦<−0.5'),
        ('collision_frames / damage','到达前水平碰撞tick数；全运行末帧累计伤害'),
        ('resolved_exploration_distance / ticks','当前已提交目标purpose=exploration且其待确认格均已解决时的路程/tick'),
        ('turn_window_ticks','移动方向相对前5tick内任一移动方向变化>30°，其前后3tick窗口并集'),
        ('turn_window_time_deficit_ticks','转向窗口内Σ(P90位移−本tick位移)/P90；诊断亏空，可为负'),
        ('moving_speed_p90_blocks_per_second','所有位移>1e-6的tick，位移P90×20'),
        ('head_movement_angle_median/p90','Minecraft yaw头向向量与实际位移向量的夹角P50/P90'),
        ('sprint_ratio','位移>1e-6的tick中实际sprint输入为true的占比'),
        ('pitch_degrees','所有测量tick的pitch_radians转角度分布，保留P25/P50/P75/P90/极值'),
        ('main_thread_ms','未测（第 3 项单独量）')]
    lines += _report_table(['固定指标','定义'],definitions)
    lines += ['']
    keys = ['route_backtracks','stall_count','stall_ticks','stop_go_ticks','collision_frames','damage','goal_submissions','prefix_acceptances','resolved_exploration_distance','resolved_exploration_ticks','turn_window_ticks','turn_window_time_deficit_ticks','moving_speed_p90_blocks_per_second','head_movement_angle_median_degrees','head_movement_angle_p90_degrees']
    nonadditive = {'moving_speed_p90_blocks_per_second','head_movement_angle_median_degrees','head_movement_angle_p90_degrees'}
    records = []
    for key in keys:
        values = []
        for cfg in configs:
            samples = [fixed(c).get(key) for c in grouped[cfg]]
            if any(value is None for value in samples):
                value = '未测：有场景缺少该字段，见fixed.insufficient_evidence'
            elif key=='goal_submissions':
                value = json.dumps(dict(sum((Counter(x) for x in samples),Counter())),ensure_ascii=False)
            elif key in nonadditive:
                value = '逐场值见下表'
            else:
                value = _report_number(sum(samples))
            values.append(value)
        records.append([key,*values])
    lines += _report_table(['指标',*configs],records)
    lines += ['', '速度分位、头身夹角与俯仰逐场值：', '']
    lines += _report_table(['场景/配置','速度P90','头身夹角P50/P90','俯仰P50/P90'], [[f"{c['scene']}/{c['config']}",
        _report_number(fixed(c).get('moving_speed_p90_blocks_per_second')),
        f"{_report_number(fixed(c).get('head_movement_angle_median_degrees'))}/{_report_number(fixed(c).get('head_movement_angle_p90_degrees'))}",
        f"{_report_number(analysis(c)['pitch_degrees']['median'])}/{_report_number(analysis(c)['pitch_degrees']['p90'])}"] for c in cases])
    lines += ['', '## 其余验收行', '']
    acceptance = [
        ('开阔地/远走廊观察点数','未实现'),('看到后只为观察点多走的路程；死胡同/弯死胡同/长墙','未实现'),
        ('提前回答后撤观察点','未实现'),('视角被占/请求未生效不误记无收获','未实现'),
        ('检查点没经过无意外撤销','已测：checkpoint.lifecycle，逐门列事件并保留未配对撤销'),
        ('检查点穿过/区域到达/被取代','已测：checkpoint.lifecycle，三类分开'),
        ('检查点数/提交/前缀数','已测：checkpoint.issued；fixed.goal_submissions/prefix_acceptances'),
        ('每段规划接纳耗时按段长桶','未测（第 3 项单独量）'),
        ('每个拐角入口出口用时和出口速度','未测：现有场景没有独立标定的入口/出口门；不拿转向窗口代替'),
        ('总用时/疾跑/撞墙','已测，见总表与固定指标'),('路程/直线及已知拉直','已测，见逐场路径表'),
        ('改向与换路实际往回','已测：jitter.direction_changes 与 reverse'),('U形用时和折返','已测：u-trap 逐场 fixed'),
        ('看到岔口到改向tick','未测：现有记录没有带身份的岔口首次可辨识事件'),('迷宫5折返','已测：maze_05 fixed.route_backtracks'),
        ('头与步行夹角/俯仰','夹角已测：fixed；俯仰已记录 rows.pitch_radians，逐场分位见 metrics'),
        ('观察点到头转过去tick','未实现'),('柱旁停顿次数/tick','已测：fixed.stall_count/stall_ticks'),
        ('主线程耗时','未测（第 3 项单独量）'),('5ms预算三次','未测：本任务指定无预算 off、S8L4 各28场'),
        ('后台规划延迟5/14tick用例','未测：本任务固定桥接规划延迟1tick，不改参数'),('回放网页人工评审','已输出兼容 capture_impl.py 的 JSON；人工网页评审未测')]
    lines += _report_table(['验收行','结果'],acceptance)
    lines += ['', '## 字段与原因来源', '']
    sources = source_map()
    lines += _report_table(['字段/规则','文件:行'], [[key,value] for key,value in sources.items()])
    configured = {item for config in configs for item in config_overrides(config)}
    common = [item for item in cases[0].get('overrides', ()) if item not in configured
              and all(item in case.get('overrides', ()) for case in cases)] if cases else []
    rerun = (f'D:/Miniforge3/Scripts/conda.exe run --prefix D:/My_project/mc_ai/.venv --no-capture-output '
             f'python scripts/d154_round_report.py "{output.as_posix()}" --configs {" ".join(configs)}'
             + ''.join(f' --set {item}' for item in common))
    lines += ['', '采样区分控制前观测与动作完成后的 movement_tick；同一帧 rows 保留 pre_position、body_route_control_tick 和完整实际输入；captured 按原回放格式保留逐决策状态。', '', '## 复跑', '',
        '```powershell', rerun,
        'D:/Miniforge3/Scripts/conda.exe run --prefix D:/My_project/mc_ai/.venv --no-capture-output python -m unittest tests.motion_nav.test_d154_round_report -v', '```']
    for c in cases:
        if analysis(c).get('missing_metrics'):
            lines += ['', f"{c['scene']}/{c['config']} 未测项：`{json.dumps(analysis(c)['missing_metrics'],ensure_ascii=False)}`"]
        if analysis(c)['reverse'].get('unmeasured'):
            lines += ['', f"{c['scene']}/{c['config']} 起步反向的必要性未判定：`{json.dumps(analysis(c)['reverse']['unmeasured'],ensure_ascii=False)}`。off旧驱动未产生建议折线；这部分计入待核对反向次数，另保留未判定条数。"]
    (output/'report.md').write_text('\n'.join(lines)+'\n',encoding='utf-8',newline='\n')
    (output/'summary.json').write_text(json.dumps(dict(configs=summary,comparisons=comparisons,parity=parity),ensure_ascii=False,indent=2)+'\n',encoding='utf-8',newline='\n')
    return summary

def _write_json(path, value, compressed=False):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    opener = gzip.open if compressed else open
    with opener(path, 'wt', encoding='utf-8', newline='\n') as stream:
        json.dump(jsonable(value), stream, ensure_ascii=False, separators=(',', ':'), allow_nan=False)


def replay_case(case):
    rows = [dict(loop_tick=r['loop_tick'], movement_tick=r['movement_tick'],
                 position=[r['position'][0], r['position'][2]], yaw=r['yaw_radians'],
                 speed=r['horizontal_speed'], collision=r['horizontal_collision']) for r in case['raw_rows']]
    return dict(scene=case['scene'], config=case['config'],
                start=[case['start'][0], case['start'][2]], goal=[case['goal'][0], case['goal'][2]],
                bounds=case['bounds'], truth=case['truth'], rows=rows, captured=case['captured'],
                gate_events=case['gate_events'], submissions=case['submissions'],
                result=case['result'], reason=case['reason'], arrival_tick=case['arrival_tick'], distance=case['distance'])


def parity_check(output, overrides=(), scenes=('yard-64', 'maze_05')):
    records = []
    for scene in scenes:
        baseline = capture_case(scene, 'off', overrides, capture=False)
        captured = capture_case(scene, 'off', overrides, capture=True)
        record = dict(scene=scene, baseline_hash=baseline['behavior_hash'],
                      captured_hash=captured['behavior_hash'],
                      equal=baseline['behavior_hash']==captured['behavior_hash'],
                      baseline_ticks=baseline['arrival_tick'], captured_ticks=captured['arrival_tick'])
        records.append(record)
        _write_json(Path(output)/f'parity-{scene}.json', record)
        if not record['equal'] or baseline['result']=='exception' or captured['result']=='exception':
            _write_json(Path(output)/f'parity-{scene}-baseline.json.gz', baseline, True)
            _write_json(Path(output)/f'parity-{scene}-captured.json.gz', captured, True)
            raise RuntimeError(f'Capture behavior parity failed: {scene}; see parity evidence.')
    _write_json(Path(output)/'parity.json', records)
    return records


def _worker(arguments):
    scene, config, overrides, output = arguments
    case = capture_case(scene, config, overrides)
    _write_json(Path(output)/'cases'/f'{config}--{scene}.json.gz', case, True)
    print(config, scene, case['result'], case['arrival_tick'], flush=True)
    return case


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--configs', nargs='+', default=['off', 'S8'])
    parser.add_argument('--set', action='append', default=[], dest='overrides')
    parser.add_argument('--full-view-air', action='store_true',
                        help='Enable simulation full-view incremental visual air.')
    parser.add_argument('--scenes', nargs='+')
    parser.add_argument('--workers', type=int, default=8)
    args = parser.parse_args(argv)
    if args.full_view_air:
        args.overrides.append('mc2p.contracts.observation_v3.SIM_FULL_VIEW_AIR=true')
    if not 1 <= args.workers <= 16:
        parser.error('--workers must be between 1 and 16')
    for config in args.configs:
        config_overrides(config)
    args.output.mkdir(parents=True, exist_ok=True)
    parity = parity_check(args.output, args.overrides)
    scenes = args.scenes or list(gauge.scene_catalog()) + list(gauge.EXTRA_SCENES)
    tasks = [(scene, config, args.overrides, str(args.output)) for config in args.configs for scene in scenes]
    cases = []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for future in as_completed([pool.submit(_worker, task) for task in tasks]):
            cases.append(future.result())
    cases.sort(key=lambda case: (args.configs.index(case['config']), scenes.index(case['scene'])))
    for config in args.configs:
        _write_json(args.output/f'replay-{config}.json', dict(config=config,
            results=[replay_case(case) for case in cases if case['config']==config]))
    _write_json(args.output/'sources.json', source_map())
    known_path = Path('D:/My_project/mc_ai/.tmp/codex-T198/known-margin64/runs.jsonl')
    known = {}
    if known_path.is_file():
        for line in known_path.read_text(encoding='utf-8').splitlines():
            item = json.loads(line)
            if item.get('group') == 4 and item.get('result') == 'arrived':
                known[item['scene']] = item['distance']
    for case in cases:
        case['rows'] = case['raw_rows']
        case['analysis'] = analyze_case(case, known.get(case['scene']))
    _write_json(args.output/'metrics.json', [case['analysis'] for case in cases])
    write_report(args.output, cases, parity)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
