"""Independent C1 jump/melee fixture; importing starts no game or worker.

Terrain truth is installed only through the existing TEST_ORACLE entry point.
Client movement ticks and server world ticks are kept as separate clocks.
"""
from __future__ import annotations

from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import time

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.action_v1 import AttackEntityV1
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.interaction_selection import (
    CapabilityUnavailable, InteractionDependencies, InteractionRequest,
    InteractionTask, select_interaction,
)
from scripts.c1_moving_melee_runtime import _observation_task
from scripts.d122_fabric_timing import seed_runtime_known_fixture_map
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.motion_nav.world_model import BlockGeometry, CellKnowledge
from mc2p.runtime.trace import trace_projection
from mc2p.runtime.player_runtime_v1 import RuntimeStateV1


ROOT = Path(__file__).resolve().parents[1]
AIR_KINDS = ("JumpUp", "LongJump")
TERRAINS = ("step", "gap2")
FLOWS = ("normal", "move_in_air", "cancel_in_air")
TARGET_TAG = "mc2p-c1-jump-target"
TRIAL_LIMIT_NS = 50_000_000_000
SETTLE_FRAMES = 3


def terrain_heights(terrain: str) -> dict:
    if terrain not in TERRAINS:
        raise ValueError("unknown C1 jump terrain")
    return {(x, z): (64 if terrain == "step" and z >= 3 else 63)
            for x in (-1, 0, 1) for z in range(19)
            if terrain != "gap2" or z not in (4, 5)}


def jump_trial_plan(world_seed: int) -> tuple[dict, ...]:
    if type(world_seed) is not int:
        raise ValueError("world seed must be an integer")
    return tuple(dict(trial_id=f"jump-{terrain}-{flow.replace('_', '-')}-{repeat}",
                      terrain=terrain, flow=flow, repeat=repeat, world_seed=world_seed,
                      expected_action="JumpUp" if terrain == "step" else "LongJump",
                      start_position=dict(x=.5, y=64., z=.5),
                      target_position=dict(x=.5, y=65. if terrain == "step" else 64., z=14.5),
                      moved_target_position=dict(x=.5, y=65. if terrain == "step" else 64.,
                                                 z=4.5 if terrain == "step" else (8.0 if flow == "move_in_air" else 6.5)),
                      yaw_degrees=0., pitch_degrees=0.)
                 for terrain in TERRAINS for flow in FLOWS for repeat in (1, 2, 3))


def fixture_map(terrain: str) -> dict:
    """Generate commands and oracle cells from the same cuboids.

    Three columns reproduce the continuity course. Seven-block high walls
    enclose every side; the gap has a twelve-block drop to its pit floor.
    """
    heights = terrain_heights(terrain)
    rows = [((-3, 52, -2), (3, 72, 20), "minecraft:air"),
            ((-2, 52, -1), (2, 52, 19), "minecraft:stone")]
    rows.extend(((x, 53, z), (x, top, z), "minecraft:stone")
                for (x, z), top in sorted(heights.items()))
    rows.extend((low, high, "minecraft:stone") for low, high in (
        ((-2, 53, -1), (-2, 70, 19)), ((2, 53, -1), (2, 70, 19)),
        ((-1, 53, -1), (1, 70, -1)), ((-1, 53, 19), (1, 70, 19))))
    cells = {}
    commands = []
    for low, high, material in rows:
        commands.append(f"fill {' '.join(map(str, low))} {' '.join(map(str, high))} {material} replace")
        for x in range(low[0], high[0] + 1):
            for y in range(low[1], high[1] + 1):
                for z in range(low[2], high[2] + 1):
                    cells[x, y, z] = material
    blocks = {p: BlockGeometry.full_cube(m) for p, m in cells.items() if m != "minecraft:air"}
    air = tuple(sorted(p for p, m in cells.items() if m == "minecraft:air"))
    digest = lambda value: hashlib.sha256(json.dumps(value, sort_keys=True).encode("utf-8")).hexdigest()
    return dict(commands=tuple(commands), blocks=blocks, air=air,
                rows_sha256=digest(rows), facts_sha256=digest(sorted(cells.items())))


def fixture_commands(trial: dict) -> tuple[str, ...]:
    own, target = trial["start_position"], trial["target_position"]
    return ("difficulty normal", "time set midnight", "gamerule doDaylightCycle false",
            "gamerule doWeatherCycle false", "gamerule doMobSpawning false", "weather clear",
            "gamerule naturalRegeneration false",
            "forceload add -16 -16 16 32", "kill @e[type=!minecraft:player]",
            *fixture_map(trial["terrain"])["commands"],
            "gamemode survival MC2PProbe",
            "item replace entity MC2PProbe weapon.mainhand with minecraft:stone_sword",
            "effect give MC2PProbe minecraft:instant_health 1 10 true",
            f"tp MC2PProbe {own['x']} {own['y']} {own['z']} 0 0",
            f"summon minecraft:zombie {target['x']} {target['y']} {target['z']} "
            "{NoAI:1b,PersistenceRequired:1b,Silent:1b,IsBaby:0b,Tags:[\"" + TARGET_TAG + "\"]}")


def _write_json(path, value):
    with Path(path).open("w", encoding="utf-8", newline="\n") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def _body(runtime):
    return runtime.navigation_observation_adapter.latest_frame.body


def _target_position(runtime):
    tracked = runtime.observation.tracked_entity.value
    if tracked is None:
        return None
    own = runtime.observation.self_state.value.position
    rel = tracked.relative_position
    return (own.x + rel.x, own.y + rel.y, own.z + rel.z)


def _values(movement):
    return (movement.forward, movement.strafe, movement.jump, movement.sneak, movement.sprint)


def _relative(tick, origin):
    return None if tick is None or origin is None else tick - origin


class _TrialTrace:
    """Forward the real trace, retaining only the trial's small diagnostics.

    Capturing the route kind at dispatch binds it to a request sequence. Later
    samples keep this identity even if the executor has advanced to Walk.
    """
    def __init__(self, original, driver, on_takeoff_input=None):
        self.original, self.driver = original, driver
        self.dispatches, self.conflicts = {}, []
        self.on_takeoff_input = on_takeoff_input

    def write(self, kind, payload):
        self.original.write(kind, payload)
        if kind == "preloaded_motion_conflict":
            self.conflicts.append(trace_projection(payload))
        elif kind == "dispatch":
            action = payload["decision"].action
            session = self.driver.navigation_session
            route = session.active_route
            decision = getattr(session, "_last_decision", None)
            index = None if decision is None else decision.action_index
            action_kind = None
            if route is not None and index is not None and 0 <= index < len(route.action_route.actions):
                action_kind = type(route.action_route.actions[index]).__name__.removesuffix("Segment")
            body = _body(self.driver.runtime)
            self.dispatches[action.request_sequence_id] = dict(
                action_kind=action_kind, basis_movement_tick=body.movement_tick_id,
                basis_on_ground=body.is_on_ground,
                observation_received_monotonic_ns=self.driver.runtime.observation.received_at_monotonic_ns)
            if (self.on_takeoff_input is not None and action_kind in AIR_KINDS
                    and action.first_effect_window is not None and action.movement.jump):
                # Dispatch is visible before the blocking backend exchange. A
                # later airborne observation can already consume the jump.
                self.on_takeoff_input(body)
                self.on_takeoff_input = None
                self.dispatches[action.request_sequence_id]["fixture_event"] = "target_move_issued"

    def close(self):
        return self.original.close()


def run_jump_trial(driver, trial: dict, *, deadline_ns: int, fixture_writer,
                   clock_ns=time.perf_counter_ns, sleep=time.sleep, frame_sink=None,
                   action_schema=None) -> dict:
    """Shared real-driver loop; a confirmed hit, rather than a kill, completes it.

    ``mc2p_c1_strike`` makes the zombie attack the player and is never issued.
    Confirmed-hit observations and attack submissions retain distinct ticks.
    """
    runtime, profile = driver.runtime, BehaviorProfileV0()
    initial = _body(runtime)
    start_tick, initial_health = initial.movement_tick_id, initial.health_points
    frames, expected_samples, problems = [], {}, set()
    takeoff_tick = landing_tick = trigger_issued = trigger_effective = None
    trigger_local_accepted = trigger_confirmed = None
    trigger_kind = cancel_sequence = None
    trigger_effective_air = trigger_close = None
    trigger_close_tick = None
    observed_air = False
    executed_kinds, jumps, attacks, takeoff_dispatch = [], [], [], []
    first_hit = completion_report = None
    runtime_error = None
    timed_out, cleanup_timed_out = False, False
    last_tick = start_tick
    minimum_health = initial_health
    tail_end = start_tick
    retained_input_end_tick = start_tick
    settled_frames = 0
    frame_sink = frame_sink or (lambda row: None)
    original_trace = runtime._trace

    def move_target_at_takeoff(body):
        nonlocal trigger_issued, trigger_kind
        trigger_issued = body.movement_tick_id
        trigger_kind = trial["flow"]
        target = trial["moved_target_position"]
        fixture_writer((f"tp @e[type=minecraft:zombie,tag={TARGET_TAG},limit=1] "
                        f"{target['x']} {target['y']} {target['z']}",), trial)

    trace = _TrialTrace(original_trace, driver,
                        move_target_at_takeoff if trial["flow"] == "move_in_air" else None)
    runtime._trace = trace

    def record(result, before, event=None):
        nonlocal takeoff_tick, landing_tick, observed_air, last_tick, minimum_health, tail_end, retained_input_end_tick
        nonlocal first_hit, trigger_effective, trigger_confirmed, trigger_effective_air, trigger_close, trigger_close_tick
        body = _body(runtime)
        action = None if result is None or result.decision is None else result.decision.action
        dispatch = {} if action is None else trace.dispatches.get(action.request_sequence_id, {})
        event = event or dispatch.get("fixture_event")
        kind = dispatch.get("action_kind")
        samples = (() if body.movement_tick_id <= before.movement_tick_id else
                   runtime.input_ledger.samples_between(before.movement_tick_id + 1, body.movement_tick_id))
        sample_map = {s.movement_tick_id: s for s in samples}
        if action is not None and (action.movement.jump or not before.is_on_ground):
            entry = runtime.input_ledger.record(action.request_sequence_id)
            if entry is not None:
                retained_input_end_tick = max(retained_input_end_tick, entry.requested_last_tick)
        if action is not None and action.first_effect_window is not None and action.movement.jump:
            tick = action.first_effect_window.earliest_tick
            jumps.append(dict(request_sequence=action.request_sequence_id, requested_tick=tick,
                              action_kind=kind, applied_tick=None))
            default = action.safe_default
            for t in range(tick, tick + action.valid_for_ticks):
                expected_samples[t] = _values(action.movement)
            if default is not None:
                for t in range(default.activation_tick, default.activation_tick + default.valid_for_ticks):
                    expected_samples[t] = _values(default.movement)
                tail_end = max(tail_end, default.activation_tick + default.valid_for_ticks - 1)
            dispatched = getattr(result, "dispatched_monotonic_ns", None)
            received_ns = dispatch.get("observation_received_monotonic_ns")
            takeoff_dispatch.append(dict(request_sequence=action.request_sequence_id,
                observation_received_monotonic_ns=received_ns, dispatched_monotonic_ns=dispatched,
                observation_to_dispatch_ns=None if received_ns is None or dispatched is None else dispatched-received_ns))
        for sample in samples:
            if sample.jump:
                match = next((j for j in reversed(jumps) if j["request_sequence"] == sample.request_sequence_id), None)
                if match is not None:
                    if match["applied_tick"] is None:
                        match["applied_tick"] = sample.movement_tick_id
                    if takeoff_tick is None:
                        takeoff_tick = sample.movement_tick_id
                    if match["action_kind"] not in executed_kinds:
                        executed_kinds.append(match["action_kind"])
            expected = expected_samples.get(sample.movement_tick_id)
            if (expected is not None and (landing_tick is None or sample.movement_tick_id <= landing_tick)
                    and _values(sample) != expected):
                problems.add("preloaded_input_sample_changed")
        for tick in range(before.movement_tick_id + 1, body.movement_tick_id + 1):
            if tick in expected_samples and tick not in sample_map and (landing_tick is None or tick <= landing_tick):
                problems.add("preloaded_input_sample_missing")
        if takeoff_tick is not None and not body.is_on_ground:
            observed_air = True
        if observed_air and body.is_on_ground and landing_tick is None:
            landing_tick = body.movement_tick_id
        minimum_health = min(minimum_health, body.health_points)
        receipt = getattr(getattr(result, "backend_result", None), "receipt", None)
        timing_events = () if receipt is None else getattr(receipt, "timing_events", ())
        if any(event.status.value == "window_missed" for event in timing_events):
            problems.add("window_missed")
        strings = (driver.report.reason, driver.navigation_session.report.reason,
                   "" if receipt is None else receipt.reason)
        for reason in strings:
            for label in ("preloaded_motion_conflict", "preloaded_input_sample_missing",
                          "preloaded_input_sample_changed", "window_expired", "window_missed",
                          "applied_outside_window", "expired"):
                if label in reason:
                    problems.add(label)
        if trace.conflicts:
            problems.add("preloaded_motion_conflict")
        if action is not None and isinstance(action.operation, AttackEntityV1):
            attacks.append(dict(request_sequence=action.request_sequence_id,
                basis_movement_tick=dispatch.get("basis_movement_tick", before.movement_tick_id),
                observed_movement_tick=body.movement_tick_id,
                basis_on_ground=dispatch.get("basis_on_ground", before.is_on_ground),
                observed_on_ground=body.is_on_ground))
        if first_hit is None and driver.report.confirmed_hits > 0:
            first_hit = dict(confirmed_observed_movement_tick=body.movement_tick_id,
                             confirmed_observed_world_tick=runtime.observation.world_time_ticks.value,
                             on_ground=body.is_on_ground, confirmed_hits=driver.report.confirmed_hits)
        if trigger_issued is not None and trial["flow"] == "move_in_air":
            actual = _target_position(runtime)
            wanted = tuple(trial["moved_target_position"][key] for key in ("x", "y", "z"))
            if actual is not None and math.dist(actual, wanted) < .12:
                if trigger_effective is None:
                    trigger_confirmed = trigger_effective = body.movement_tick_id
                    trigger_effective_air = not body.is_on_ground
                    trigger_close = False
                # Early command submission can precede reaching melee range.
                # Retain actual airborne evidence, never a post-landing approach.
                if (trigger_close is not True and landing_tick is None and not body.is_on_ground
                        and math.dist(actual, body.position) <= 3.):
                    trigger_close = True
                    trigger_close_tick = body.movement_tick_id
        elif trigger_issued is not None and trigger_effective is None and cancel_sequence is not None:
            applied = [s for s in samples if s.request_sequence_id == cancel_sequence]
            if applied:
                trigger_effective = applied[0].movement_tick_id
                trigger_confirmed = body.movement_tick_id
                # No position interpolation is invented for skipped frames.
                trigger_effective_air = (not before.is_on_ground and not body.is_on_ground)
        row = dict(trial_id=trial["trial_id"], frame=len(frames), movement_tick=body.movement_tick_id,
                   previous_movement_tick=before.movement_tick_id, world_tick=runtime.observation.world_time_ticks.value,
                   position=body.position, on_ground=body.is_on_ground, health=body.health_points,
                   state=driver.report.state, reason=driver.report.reason, action_kind=kind,
                   navigation_reason=driver.navigation_session.report.reason,
                   body_owned=driver.navigation_session.has_owned_body_control,
                   target_position=_target_position(runtime), input_samples=[asdict(s) for s in samples],
                   action=None if action is None else asdict(action),
                   receipt=None if receipt is None else dict(status=receipt.status, reason=receipt.reason),
                   client_timing_events=[asdict(e) for e in timing_events],
                   event=event)
        frames.append(row)
        frame_sink(row)
        last_tick = body.movement_tick_id

    try:
        for cycle in range(900):
            if driver.report.terminal or first_hit is not None:
                completion_report = asdict(driver.report)
                break
            # Leave bounded time for a cooperative cancellation and its suffix.
            if clock_ns() >= deadline_ns - 5_000_000_000:
                timed_out = True
                break
            before = _body(runtime)
            event = None
            if (trigger_issued is None and trial["flow"] == "cancel_in_air" and observed_air
                    and not before.is_on_ground):
                trigger_issued = before.movement_tick_id
                trigger_kind = trial["flow"]
                trigger_local_accepted = before.movement_tick_id
                result = driver.cancel(profile, "jump_fixture_cancel_in_air")
                action = None if result is None or result.decision is None else result.decision.action
                cancel_sequence = None if action is None else action.request_sequence_id
                record(result, before, "cancel_locally_accepted")
                continue
            result = driver.tick(profile, min(deadline_ns, clock_ns() + 3_000_000_000))
            record(result, before, event)
            if result is None:
                sleep(.005)
        else:
            timed_out = True

        completion_report = completion_report or asdict(driver.report)
        if not driver.report.terminal and runtime.state is RuntimeStateV1.READY:
            before = _body(runtime)
            result = driver.cancel(profile, "jump_fixture_trial_cleanup")
            record(result, before, "trial_cleanup_cancel")
        for _ in range(160):
            if driver.report.terminal or runtime.state is not RuntimeStateV1.READY:
                break
            if clock_ns() >= deadline_ns:
                cleanup_timed_out = True
                break
            before = _body(runtime)
            result = driver.tick(profile, min(deadline_ns, clock_ns()+3_000_000_000))
            record(result, before, "trial_cleanup_wait")
            if result is None:
                sleep(.005)
        else:
            cleanup_timed_out = True
        # Once body control is returned, sample beyond the original suffix end.
        # These are ordinary neutral Runtime observations, never post-terminal
        # driver.tick calls or fixture teleports of the player.
        observation_task = _observation_task(trial["trial_id"] + "-settle", deadline_ns)
        for _ in range(100):
            if (not driver.report.terminal or driver.navigation_session.has_owned_body_control
                    or runtime.state is not RuntimeStateV1.READY):
                break
            if (settled_frames >= SETTLE_FRAMES
                    and _body(runtime).movement_tick_id > max(tail_end, retained_input_end_tick) + SETTLE_FRAMES):
                break
            if clock_ns() >= deadline_ns:
                cleanup_timed_out = True
                break
            before = _body(runtime)
            result = runtime.step(observation_task, profile, min(deadline_ns, clock_ns()+500_000_000),
                observation_request=ObservationRequestV3("navigation_v1"))
            record(result, before, "post_task_observation")
            settled_frames += 1
        else:
            cleanup_timed_out = True
    except Exception as error:
        runtime_error = dict(type=type(error).__name__, message=str(error))
        # A fixture/trace exception is still a failed trial. Cooperatively
        # retain the production driver's air suffix before returning evidence.
        if runtime.state is RuntimeStateV1.READY and not driver.report.terminal:
            try:
                before = _body(runtime)
                result = driver.cancel(profile, "jump_fixture_exception_cleanup")
                record(result, before, "exception_cleanup_cancel")
                for _ in range(160):
                    if driver.report.terminal or clock_ns() >= deadline_ns:
                        break
                    before = _body(runtime)
                    result = driver.tick(profile, min(deadline_ns, clock_ns()+3_000_000_000))
                    record(result, before, "exception_cleanup_wait")
                    if result is None:
                        sleep(.005)
                cleanup_timed_out = not driver.report.terminal
            except Exception as cleanup_error:
                runtime_error["cleanup_error"] = str(cleanup_error)
                cleanup_timed_out = True
    finally:
        runtime._trace = original_trace

    body = _body(runtime)
    damage = max(0., initial_health-minimum_health)
    wrong_route = (any(kind != trial["expected_action"] for kind in executed_kinds)
                   or any(not (-.7 <= row["position"][0] <= 1.7 and -.2 <= row["position"][2] <= 18.7)
                          for row in frames))
    for attack in attacks:
        attack["basis_relative_landing_tick"] = _relative(attack["basis_movement_tick"], landing_tick)
    if first_hit is not None:
        first_hit["relative_landing_tick"] = _relative(first_hit["confirmed_observed_movement_tick"], landing_tick)
    late = trigger_effective is not None and landing_tick is not None and (
        trigger_effective >= landing_tick or trigger_effective_air is not True)
    failures = []
    if takeoff_tick is None or trial["expected_action"] not in executed_kinds:
        failures.append("required_air_action_not_observed")
    if wrong_route:
        failures.append("alternate_route_observed")
    if landing_tick is None or not body.is_on_ground:
        failures.append("safe_landing_not_observed")
    if damage:
        failures.append("player_damage")
    if any(not attack["basis_on_ground"] for attack in attacks):
        failures.append("attack_in_air")
    # A missed or expired window is the designed safe path (D144): the client
    # rejects the late input and the sync check retries. Record it, do not fail.
    timing_problems = problems & {"window_missed", "window_expired", "expired"}
    if problems - timing_problems:
        failures.append("input_or_window_problem")
    if trial["flow"] == "cancel_in_air":
        if driver.report.state != "cancelled" or driver.navigation_session.has_owned_body_control:
            failures.append("cancel_body_not_returned")
        if attacks or driver.report.attack_submissions:
            failures.append("attack_after_cancel")
    elif first_hit is None or not first_hit["on_ground"]:
        failures.append("confirmed_hit_absent")
    if trial["flow"] != "normal" and trigger_effective is None:
        failures.append("trigger_not_confirmed")
    if trial["flow"] == "move_in_air" and trigger_effective is not None and trigger_close is not True:
        failures.append("moved_target_not_in_attack_distance")
    if cleanup_timed_out or not driver.report.terminal or settled_frames < SETTLE_FRAMES:
        failures.append("cleanup_not_confirmed")
    outcome = ("error" if runtime_error else "timed_out" if timed_out or cleanup_timed_out
               else "late_trigger" if late else "trigger_unconfirmed" if trigger_issued is not None
               and trigger_effective is None else "failed" if failures else "passed")
    return dict(schema_version="mc2p.c1-melee-jump-trial.v1", **trial,
                action_schema=action_schema, outcome=outcome,
                passed=(None if outcome in ("late_trigger", "trigger_unconfirmed") else outcome == "passed"),
                failures=failures, executed_air_action_kinds=executed_kinds, alternate_route=wrong_route,
                input_problems=sorted(problems - timing_problems),
                timing_problems=sorted(timing_problems), takeoff_movement_tick=takeoff_tick,
                landing_observed_movement_tick=landing_tick, landing_tick_precision="first_grounded_observation",
                takeoff_dispatch=takeoff_dispatch, attack_submissions=attacks, first_confirmed_hit=first_hit,
                air_action_requests=jumps,
                preloaded_motion_conflicts=trace.conflicts,
                server_strike_receipts=[], server_strike_receipt_status="unavailable_for_player_attack",
                trigger=dict(kind=trigger_kind, issued_movement_tick=trigger_issued,
                    effective_observed_movement_tick=trigger_effective,
                    local_accepted_movement_tick=trigger_local_accepted,
                    confirmation_observation_movement_tick=trigger_confirmed,
                    confirmation_relative_takeoff_tick=_relative(trigger_confirmed, takeoff_tick),
                    confirmation_relative_landing_tick=_relative(trigger_confirmed, landing_tick),
                    local_accepted_relative_takeoff_tick=_relative(trigger_local_accepted, takeoff_tick),
                    local_accepted_relative_landing_tick=_relative(trigger_local_accepted, landing_tick),
                    cancel_action_request_sequence=cancel_sequence,
                    effective_observed_in_air=trigger_effective_air,
                    moved_target_in_attack_distance=trigger_close,
                    attack_distance_observed_movement_tick=trigger_close_tick,
                    issued_relative_takeoff_tick=_relative(trigger_issued, takeoff_tick),
                    effective_relative_takeoff_tick=_relative(trigger_effective, takeoff_tick),
                    issued_relative_landing_tick=_relative(trigger_issued, landing_tick),
                    effective_relative_landing_tick=_relative(trigger_effective, landing_tick),
                    late_after_landing=late,
                    late_classification="conservative: confirmation spanning landing cannot prove an airborne effect"),
                damage=damage, final_on_ground=body.is_on_ground,
                body_returned=not driver.navigation_session.has_owned_body_control,
                final_phase=driver.report.state, final_reason=driver.report.reason, report=asdict(driver.report),
                completion_report=completion_report, cleanup_timed_out=cleanup_timed_out,
                completion_phase=None if completion_report is None else completion_report["state"],
                completion_reason=None if completion_report is None else completion_report["reason"],
                cleanup_phase=driver.report.state, cleanup_reason=driver.report.reason,
                runtime_error=runtime_error,
                post_task_observations=settled_frames, preloaded_suffix_end_tick=tail_end,
                retained_input_end_tick=retained_input_end_tick,
                total_ticks=last_tick-start_tick, total_frames=len(frames))


def _prepare_fixture(runtime, trial, deadline_ns, fixture_writer, old_tracks):
    """Wait for the new entity and the teleported, stationary player.

    A visible zombie alone is insufficient: the previous trial's entity may
    still be in the client index while the console commands are in transit.
    """
    fixture_writer(fixture_commands(trial), trial)
    wanted = tuple(trial["target_position"][key] for key in ("x", "y", "z"))
    start = tuple(trial["start_position"][key] for key in ("x", "y", "z"))
    target = None
    stable = 0
    task = _observation_task(trial["trial_id"] + "-fixture", deadline_ns)
    for _ in range(100):
        if time.perf_counter_ns() >= deadline_ns:
            raise TimeoutError("C1 jump fixture confirmation timed out")
        runtime.step(task, BehaviorProfileV0(), min(deadline_ns, time.perf_counter_ns()+500_000_000),
                     observation_request=ObservationRequestV3("navigation_v1"))
        observation = runtime.observation
        body = _body(runtime)
        perception = observation.perception.value
        zombies = [] if perception is None else [e for e in perception.visible_entities
                                                 if e.entity_type == "minecraft:zombie"]
        own = observation.self_state.value.position
        good = (len(zombies) == 1 and zombies[0].track_id not in old_tracks
                and math.dist(body.position, start) < .1 and body.is_on_ground
                and math.hypot(body.velocity_blocks_per_second[0], body.velocity_blocks_per_second[2]) < .1
                and all(effect.effect_id != "minecraft:instant_health" for effect in body.status_effects))
        if good:
            relative = zombies[0].relative_position
            absolute = (own.x+relative.x, own.y+relative.y, own.z+relative.z)
            good = math.dist(absolute, wanted) < .1
        if good:
            target, stable = zombies[0], stable + 1
            if stable >= 2:
                break
        else:
            stable = 0
        time.sleep(.005)
    else:
        raise RuntimeError("C1 jump fresh stationary fixture was not observed")
    if target is None or stable < 2:
        raise RuntimeError("C1 jump target confirmation absent")
    known = fixture_map(trial["terrain"])
    for attempt in range(1, 11):
        _, known_summary = seed_runtime_known_fixture_map(runtime, known)
        world = runtime.navigation_observation_adapter.latest_frame.world
        mismatches = sum(world.cell(p).knowledge is not CellKnowledge.AIR for p in known["air"])
        mismatches += sum(world.cell(p).block != block for p, block in known["blocks"].items())
        if not mismatches:
            known_summary.update(consistency_attempts=attempt, consistency_mismatches=0)
            return target, known_summary
        if time.perf_counter_ns() >= deadline_ns:
            raise TimeoutError("C1 jump known-map confirmation timed out")
        runtime.step(task, BehaviorProfileV0(), min(deadline_ns, time.perf_counter_ns()+500_000_000),
                     observation_request=ObservationRequestV3("navigation_v1"))
    raise RuntimeError(f"C1 jump TEST_ORACLE map disagrees with fixture: {mismatches} cells")


def run_c1_melee_jump_runtime(runtime, backend, episode, directory, deadline_ns, *,
                             world_seed, code_hashes, fixture_writer, fixture_events):
    """Fabric entry point; output never treats the zombie strike command as a hit."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    trials = jump_trial_plan(world_seed)
    _write_json(directory / "c1-melee-jump-manifest.json", dict(trials=trials, code_hashes=code_hashes,
        world_seed=world_seed, fixture_events=str(fixture_events),
        evidence_boundary="confirmed_hits/target_dead are existing client-observed melee evidence; no server strike receipt",
        trial_limit_seconds=TRIAL_LIMIT_NS/1e9, planned_trial_budget_seconds=18*TRIAL_LIMIT_NS/1e9))
    if getattr(backend, "negotiated_action_schema", None) != "mc2p.client_action.v3":
        summary = dict(schema_version="mc2p.c1-melee-jump-summary.v1",
            action_schema=getattr(backend, "negotiated_action_schema", None), planned_trials=18,
            completed_trials=0, passed=0, failed=0, late_trigger=0, trigger_unconfirmed=0,
            errors=0, timed_out=0, trials=[], outcome="blocked", stopped_reason="action_schema_v3_required",
            not_started=[trial["trial_id"] for trial in trials])
        _write_json(directory / "c1-melee-jump-summary.json", summary)
        return dict(summary=summary, trials=[]), [], [dict(name="c1_jump_action_schema_v3", passed=False)]
    rows = []
    old_tracks = set()
    stopped_reason = None
    profiles = NavigationSessionProfiles.load(ROOT / "config/motion-navigation")
    with (directory / "c1-melee-jump-frames.jsonl").open("w", encoding="utf-8", newline="\n") as frames, \
         (directory / "c1-melee-jump-trials.jsonl").open("w", encoding="utf-8", newline="\n") as trial_stream:
        for trial in trials:
            if time.perf_counter_ns() >= deadline_ns:
                stopped_reason = "overall_timeout"
                break
            limit = min(deadline_ns, time.perf_counter_ns() + TRIAL_LIMIT_NS)
            began = time.perf_counter_ns()
            driver = None
            try:
                visible = runtime.observation.perception.value
                if visible is not None:
                    old_tracks.update(e.track_id for e in visible.visible_entities if e.entity_type == "minecraft:zombie")
                target, known_summary = _prepare_fixture(runtime, trial, limit-5_000_000_000,
                                                        fixture_writer, old_tracks)
                old_tracks.add(target.track_id)
                session = NavigationSession("c1-jump-" + trial["trial_id"], profiles,
                    observation_adapter=runtime.navigation_observation_adapter)
                selection = select_interaction(
                    InteractionRequest(
                        task=InteractionTask.ATTACK, target_track_id=target.track_id,
                        target_entity_type=target.entity_type,
                        task_id="c1-jump-" + trial["trial_id"], goal_id=trial["trial_id"],
                    ),
                    InteractionDependencies(runtime=runtime, navigation_session=session),
                )
                if isinstance(selection, CapabilityUnavailable):
                    raise RuntimeError(f"C1 jump interaction unavailable: {selection.reason}")
                driver = selection.skill
                driver.start(CombatTargetV1("c1-jump-" + trial["trial_id"], trial["trial_id"],
                             1, episode, target.track_id), time.perf_counter_ns())
                def sink(row):
                    frames.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
                    frames.flush()
                row = run_jump_trial(driver, trial, deadline_ns=limit, fixture_writer=fixture_writer,
                    frame_sink=sink, action_schema=getattr(backend, "negotiated_action_schema", None))
                row["known_map"] = known_summary
                row["fixture_target_track_id"] = target.track_id
            except Exception as error:
                row = dict(**trial, outcome="fixture_error", passed=False,
                           error_type=type(error).__name__, final_reason=str(error),
                           action_schema=getattr(backend, "negotiated_action_schema", None))
            finally:
                if driver is not None:
                    # Also covers start()/output exceptions before the shared
                    # loop had a chance to perform its normal cancellation.
                    if not driver.report.terminal and runtime.state is RuntimeStateV1.READY:
                        try:
                            driver.cancel(BehaviorProfileV0(), "jump_fixture_outer_cleanup")
                            for _ in range(160):
                                if driver.report.terminal or time.perf_counter_ns() >= limit:
                                    break
                                result = driver.tick(BehaviorProfileV0(), min(limit, time.perf_counter_ns()+3_000_000_000))
                                if result is None:
                                    time.sleep(.005)
                        except Exception as cleanup_error:
                            row["outer_cleanup_error"] = str(cleanup_error)
                    unresolved = (not driver.report.terminal or driver.navigation_session.has_owned_body_control)
                    row["body_returned"] = not unresolved
                    if unresolved:
                        driver.navigation_session.close_resources_only()
                        row["outcome"], row["passed"] = "body_unresolved", False
                    else:
                        driver.navigation_session.close()
                try:
                    fixture_writer((f"kill @e[tag={TARGET_TAG}]",), trial)
                except Exception as remove_error:
                    row["fixture_remove_error"] = str(remove_error)
                    row["outcome"], row["passed"] = "fixture_error", False
            row["wall_seconds_including_setup"] = (time.perf_counter_ns()-began)/1e9
            rows.append(row)
            trial_stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
            trial_stream.flush()
            # Keep running past ordinary failures so every flow is measured;
            # stop only when the body or fixture can no longer be trusted.
            if (row["outcome"] in ("error", "fixture_error", "body_unresolved", "timed_out")
                    or row.get("damage", 0) > 0):
                stopped_reason = row["outcome"] + ":" + trial["trial_id"]
                break
    summary = dict(schema_version="mc2p.c1-melee-jump-summary.v1",
        action_schema=getattr(backend, "negotiated_action_schema", None), planned_trials=18,
        completed_trials=len(rows), passed=sum(r["outcome"] == "passed" for r in rows),
        failed=sum(r["outcome"] == "failed" for r in rows),
        late_trigger=sum(r["outcome"] == "late_trigger" for r in rows),
        trigger_unconfirmed=sum(r["outcome"] == "trigger_unconfirmed" for r in rows),
        errors=sum(r["outcome"] in ("error", "fixture_error", "body_unresolved") for r in rows),
        timed_out=sum(r["outcome"] == "timed_out" for r in rows),
        trials_with_window_timing_problems=sum(bool(r.get("timing_problems")) for r in rows), trials=rows,
        not_started=[trial["trial_id"] for trial in trials[len(rows):]], stopped_reason=stopped_reason,
        server_strike_receipt_status="unavailable_for_player_attack")
    _write_json(directory / "c1-melee-jump-summary.json", summary)
    checks = [dict(name="c1_jump_18_trials", passed=len(rows) == 18),
              dict(name="c1_jump_no_failed_trials", passed=summary["failed"] == summary["timed_out"] == summary["errors"] == 0),
              dict(name="c1_jump_action_schema_v3", passed=summary["action_schema"] == "mc2p.client_action.v3"),
              dict(name="c1_jump_all_flows_covered", passed=all(any(r["terrain"] == terrain and r["flow"] == flow
                    and r["outcome"] == "passed" for r in rows) for terrain in TERRAINS for flow in FLOWS))]
    return dict(summary=summary, trials=rows), rows, checks
