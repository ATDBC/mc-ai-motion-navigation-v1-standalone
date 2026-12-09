"""T187 fixture bridges; all observations and controls use production interfaces."""
from __future__ import annotations

import math
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from unittest.mock import patch

import tests.sim.runner as runner
from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, LookV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.intent_source import ControlFrameProposalV1, OrderedIntentV1, ordered_intent_id
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.motion_nav.world_model import CellKnowledge
from tests.motion_nav.delayed_planner import DelayedPlanner
from tests.sim.async_monitor import ObservedAsyncActivity
from tests.sim.planning_clock import deterministic_planning_clock


def install_session_wrapper(margin=16):
    """Patch only runner's constructor and cap its session-owned request at 64."""
    base = runner.NavigationSession

    class T187Session(base):
        def __init__(self, *args, **kwargs):
            kwargs["planning_margin_cells"] = margin
            super().__init__(*args, **kwargs)

        def observation_request(self, *, max_positions=128):
            return super().observation_request(max_positions=min(64, max_positions))

    return patch.object(runner, "NavigationSession", T187Session)


class T187DelayedPlanner(DelayedPlanner):
    """The requested DelayedPlanner with runner's activity instrumentation."""
    def __init__(self, delay):
        super().__init__(default_delay=delay)
        self.activity = []

    def submit_surface_snapshot(self, snapshot, ground_profile, action_profiles,
                                request, *, ground_mode_profile=None):
        with deterministic_planning_clock():
            accepted = super().submit_surface_snapshot(
                snapshot, ground_profile, action_profiles, request,
                ground_mode_profile=ground_mode_profile)
        if accepted:
            self.activity.append(ObservedAsyncActivity(request.work_identity, "submit"))
        return accepted

    def poll_available(self):
        ready = super().poll_available()
        self.activity.extend(ObservedAsyncActivity(item.work_identity, "poll") for item in ready)
        return ready


def planner_factory(delay):
    return runner.InlinePlannerWorker if delay == 0 else lambda: T187DelayedPlanner(delay)


def step_planner(ctx):
    if hasattr(ctx.planner_worker, "begin_propose"):
        ctx.planner_worker.begin_propose()


def _wrap_angle(degrees):
    return (degrees + 180.0) % 360.0 - 180.0


def _clip(degrees):
    return max(-36.0, min(36.0, degrees))


def _look_envelope(ctx, aim, deadline):
    driver = ctx.driver
    runtime = driver.runtime
    observation = runtime.observation
    own = observation.self_state.value
    if own is None or own.eye_height_blocks is None:
        return None
    source = getattr(driver, "_t187_look_source", None)
    if source is None:
        source = runtime.register_ordered_source("t187-prototype-look")
        driver._t187_look_source = source
        driver._t187_look_sequence = 0
    driver._t187_look_sequence += 1
    dx = aim[0] - own.position.x
    dy = aim[1] - (own.position.y + own.eye_height_blocks)
    dz = aim[2] - own.position.z
    yaw = math.degrees(math.atan2(-dx, dz))
    pitch = -math.degrees(math.atan2(dy, math.hypot(dx, dz)))
    look = LookV1(_clip(_wrap_angle(yaw - own.yaw_degrees)),
                  _clip(pitch - own.pitch_degrees))
    return OrderedIntentV1(source, driver._t187_look_sequence, ActionIntentV1(
        ordered_intent_id(source, driver._t187_look_sequence), source.source_id,
        observation.episode_id, observation.sequence_id, ActionPriorityV0.TASK,
        ctx.clock[0], deadline, look=look, valid_for_ticks=1))


def _release_look(ctx):
    source = getattr(ctx.driver, "_t187_look_source", None)
    if source is not None:
        ctx.driver.runtime.cancel_source(source.source_id)
        ctx.driver.runtime.unregister_ordered_source(source)
        ctx.driver._t187_look_source = None


def tick(ctx, cells=(), aim=None):
    """Advance one production control frame; cells are in score/coordinate order.

    Singleton air_request calls preserve caller order while retaining the shared
    adapter's unknown check and retry throttle (its batch method sorts inputs).
    """
    driver = ctx.driver
    adapter = driver.runtime.navigation_observation_adapter
    frame = adapter.latest_frame
    requested, throttled, deferred, known = [], [], [], []
    for cell in dict.fromkeys(tuple(p) for p in cells):
        if frame.world.cell(cell).knowledge is not CellKnowledge.UNKNOWN:
            known.append(cell)
            continue
        if len(requested) >= 64:
            deferred.append(cell)
            continue
        request, _ = adapter.air_request((cell,), max_positions=1)
        if request.air_positions:
            requested.extend(request.air_positions)
        else:
            throttled.append(cell)
    driver._observation_request = ObservationRequestV3("navigation_v1", tuple(requested))
    deadline = ctx.clock[0] + 500_000_000
    log = dict(prototype_requested=requested, prototype_throttled=throttled,
               prototype_deferred=deferred, prototype_known=known,
               look_submitted=False, route_look_yield=False)
    if aim is None or ctx.session.current_action_requires_route_look():
        if aim is not None:
            log["route_look_yield"] = True
        _release_look(ctx)
        driver.tick(BehaviorProfileV0(), deadline)
        return log
    envelope = _look_envelope(ctx, aim, deadline)
    if envelope is None:
        driver.tick(BehaviorProfileV0(), deadline)
        return log
    proposals = driver.prepare_proposals(deadline, conditioned_look=envelope)
    if ctx.session.current_action_requires_route_look():
        _release_look(ctx)
        log["route_look_yield"] = True
        driver.advance_prepared(BehaviorProfileV0(), proposals=proposals)
        return log
    look_proposal = ControlFrameProposalV1((envelope,))
    try:
        result = driver.runtime.control_frame(
            driver._task(deadline), BehaviorProfileV0(), deadline,
            proposals=(look_proposal, *proposals))
    except BaseException:
        if driver.has_prepared_frame:
            driver.discard_prepared()
        raise
    driver.adopt_result(result)
    log.update(look_submitted=True, look_delta=[envelope.intent.look.yaw_delta_degrees,
                                               envelope.intent.look.pitch_delta_degrees])
    return log
