"""Independent exploration of the F1 low-wall destination region."""
from __future__ import annotations

import argparse
from dataclasses import replace
import json
import math
from pathlib import Path
import time
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.intent_source import ControlFrameProposalV1
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav import exploration_route
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.exploration_driver import ExplorationDriver, ExplorationState
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.standoff import StandoffHeight, standoff_region
from tests.sim.approach_follow_scenes import (
    FixedDelaySearchWorker, FollowingVisionBackend, TRACK_ID, _inside,
    _install_runtime_recording, _motion_delivery_barrier, _motion_metrics,
    _percentiles, _record_context, _withdrawals, scene_catalog,
    _surface_diagnostics,
)
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker
from tests.test_player_runtime import _RecordingTrace, _task


FOLLOW_REGION_DISTANCE_BLOCKS = 2.5


def run_region_exploration(max_ticks=600):
    spec = scene_catalog(max_ticks)["low_wall_new_region"]
    target = Vec3V0(2.5, 0., 9.5)
    spec = replace(spec, player_path=((target.x, target.y, target.z),),
                   scenario=replace(spec.scenario, goal=(target.x, target.y, target.z)))
    goal = standoff_region(target, target,
        half_extent_blocks=FOLLOW_REGION_DISTANCE_BLOCKS/math.sqrt(2.),
        height=StandoffHeight.AT_STAND)
    clock = [100_000_000]
    backend = FollowingVisionBackend(clock, spec.scenario.scene.with_floor(),
        spec.scenario.start, spec.scenario.yaw_degrees, follow_scene=spec)
    runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
    profiles = NavigationSessionProfiles.load(CONFIG)
    search = FixedDelaySearchWorker(2)
    session = NavigationSession("region-exploration", profiles,
        planner_worker=InlinePlannerWorker(), motion_worker=InlineMotionWorker(),
        planning_margin_cells=1, clock_ns=lambda: clock[0])
    _motion_delivery_barrier(session)
    explorer = None
    rows, contexts, arrival = [], {}, None
    try:
        reset = runtime.reset(ResetRequestV0("region-reset", backend.episode, "test", 1, 10_000_000_000))
        if not reset.succeeded:
            raise RuntimeError("region fixture reset failed")
        request = ObservationRequestV3("navigation_v1", entity_track_id=TRACK_ID)
        deadline = clock[0]+500_000_000
        runtime.control_frame(_task(deadline), BehaviorProfileV0(), deadline,
            proposals=(ControlFrameProposalV1(observation_request=request),))
        navigation = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0],
            observation_request=request)
        explorer = ExplorationDriver(navigation, task_id="region-task", goal_id="region-goal",
            goal=goal, profiles=profiles, search_worker=search, clock_ns=lambda: clock[0])
        start_tick = backend.movement_tick
        explorer.start(clock[0])
        calls, sources = _install_runtime_recording(runtime)
        terminal = (ExplorationState.ARRIVED, ExplorationState.NO_ROUTE, ExplorationState.FAILED)
        for _ in range(max_ticks):
            tick = backend.movement_tick
            contexts[tick] = _record_context(explorer, backend, tick)
            count = calls[0]
            started = time.perf_counter_ns()
            explorer.tick(BehaviorProfileV0(), clock[0]+500_000_000)
            elapsed = time.perf_counter_ns()-started
            report = explorer.navigation.session.report
            speed = math.hypot(backend.state.velocity_blocks_per_tick[0],
                               backend.state.velocity_blocks_per_tick[2])*20.
            if arrival is None and _inside(backend.state.position, goal) and speed <= .6:
                arrival = backend.movement_tick-start_tick
            view = explorer._decisions.view
            rows.append(dict(tick=tick, movement_tick=backend.movement_tick,
                position=backend.state.position, speed=speed,
                velocity=backend.state.velocity_blocks_per_tick,
                report_state=report.state.value, report_reason=report.reason,
                missing_cells=report.missing_cells,
                exploration_state=explorer.state.value, exploration_reason=explorer.reason,
                all_known=False if view is None else view.all_known,
                goal_revision=explorer.navigation.goal_revision,
                goal_surface_diagnostics=_surface_diagnostics(explorer.navigation.session),
                runtime_control_calls=calls[0]-count, tick_elapsed_ns=elapsed,
                recovery_total_starts=explorer.navigation.session.diagnostics.recovery_total_starts,
                source_labels=tuple(sources.values()),
                parent_air_positions=explorer.navigation._parent_air_positions))
            if explorer.state in terminal or explorer.released:
                break
        withdrawals = _withdrawals(explorer.gate_events, contexts)
        return dict(summary=dict(scenario="low_wall_static_f1_region",
            state=explorer.state.value, reason=explorer.reason,
            classification="success" if explorer.state is ExplorationState.ARRIVED and arrival is not None else "genuine_failure",
            arrived=arrival is not None, arrival_tick=arrival,
            arrival_seconds=None if arrival is None else arrival/20.,
            total_ticks=backend.movement_tick-start_tick,
            final_position=backend.state.position, target=(target.x,target.y,target.z),
            goal_region=goal.region.as_tuple(), navigation_rebuilds=explorer._generation,
            goal_conditions=dict(support=goal.support.value,
                allowed_modes=sorted(mode.value for mode in goal.allowed_modes),
                allowed_poses=sorted(goal.allowed_poses),
                maximum_terminal_speed_blocks_per_second=goal.maximum_terminal_speed_blocks_per_second,
                minimum_resources=goal.minimum_resources.as_dict(),
                required_yaw_radians=goal.required_yaw_radians,
                maximum_yaw_error_radians=goal.maximum_yaw_error_radians,
                risk_policy_id=goal.risk_policy_id),
            runtime_control_call_violations=[row["tick"] for row in rows if row["runtime_control_calls"] != 1],
            tick_performance=_percentiles([row["tick_elapsed_ns"] for row in rows]),
            checkpoint_withdrawals=withdrawals, **_motion_metrics(rows,spec.scenario.start)),
            rows=rows, gate_events=explorer.gate_events,
            search_diagnostics=explorer.search_diagnostics,
            search_submissions=search.submissions,
            fixture=dict(backend="NativeVisionBackend",preload_map=False,full_view_air=True,
                scripted_player_path=spec.player_path,scene_solids=tuple(sorted(spec.scenario.scene.solids)),
                start=spec.scenario.start,goal_region=goal.region.as_tuple(),
                search_delivery_ticks=2,stationary_bootstrap_frames=start_tick))
    finally:
        if explorer is not None:
            explorer.stop("fixture_closed")
            explorer.close()
            explorer.navigation.session.close()
        else:
            session.close()
        search.close()
        runtime.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--label",required=True)
    parser.add_argument("--max-ticks",type=int,default=600)
    parser.add_argument("--output",type=Path,default=Path(".tmp/T246/cont3-region-exploration"))
    args = parser.parse_args(argv)
    args.output.mkdir(parents=True,exist_ok=True)
    result = run_region_exploration(args.max_ticks)
    (args.output/(args.label+".json")).write_text(
        json.dumps(result,ensure_ascii=False,indent=2)+"\n",encoding="utf8",newline="\n")
    print(json.dumps(result["summary"],ensure_ascii=False),flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
