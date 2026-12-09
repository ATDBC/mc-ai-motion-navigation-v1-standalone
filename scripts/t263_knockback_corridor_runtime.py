"""T263 fixed-point corridor experiment; no combat or entity goal enters the actor.

External recovery submits empty movement without look, so recovery_idle and current
would exercise the same behavior; only current is retained.
"""
from __future__ import annotations

import sys
from pathlib import Path
if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import json
import time

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.motion_nav.external_motion import DamageKnockbackDetector
from mc2p.motion_nav.external_motion_recovery import ExternalMotionRecoveryController
from mc2p.motion_nav.navigation_session import (
    ExternalMotionReentryStatus, NavigationSession, NavigationSessionProfiles,
)
from mc2p.runtime.trace import trace_projection
from mc2p.skills.external_motion_recovery_driver import ExternalMotionRecoveryDriver
from mc2p.skills.navigation_session_driver import (
    RuntimeNavigationDriver, RuntimeNavigationDriverState,
)
from scripts.c1_moving_melee_runtime import (
    CONFIG, _await_seed_receipt, _observation_task, validate_seed_receipt,
)
from scripts.continuous_height_runtime import _goal_at


AI_SEEDS = (26301, 26302, 26303, 26304, 26305)
VARIANTS = ("nav_keeps", "current")
TERMINAL = {
    RuntimeNavigationDriverState.SUCCESS, RuntimeNavigationDriverState.FAILED,
    RuntimeNavigationDriverState.CANCELLED, RuntimeNavigationDriverState.STOPPED,
    RuntimeNavigationDriverState.INTERACTION_REQUIRED,
    RuntimeNavigationDriverState.UNRESOLVED,
}


def write_json(path, value):
    with Path(path).open("w", encoding="utf-8", newline="\n") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2)
        stream.write("\n")


def append_row(path, value):
    with Path(path).open("a", encoding="utf-8", newline="\n") as stream:
        stream.write(json.dumps(value, ensure_ascii=False) + "\n")


def parse_seeds(value):
    try:
        seeds = tuple(int(part.strip()) for part in value.split(","))
    except (ValueError, AttributeError) as error:
        raise ValueError("--t263-seeds requires comma-separated signed 64-bit integers") from error
    if not seeds or any(not -(2**63) <= seed < 2**63 for seed in seeds):
        raise ValueError("--t263-seeds requires signed 64-bit integers")
    return seeds


def trial_plan(variant, seeds):
    if variant not in VARIANTS:
        raise ValueError("unsupported T263 variant: " + str(variant))
    return tuple(dict(trial_id=f"t263-{variant.replace('_', '-')}-{index:02d}",
                      variant=variant, ai_seed=seed)
                 for index, seed in enumerate(seeds, 1))


def fixture_commands(trial):
    trial_id = trial["trial_id"]
    return (
        "difficulty normal", "time set midnight", "gamerule doDaylightCycle false",
        "gamerule doWeatherCycle false", "gamerule doMobSpawning false", "weather clear",
        "kill @e[type=!minecraft:player]", "kill @e[type=minecraft:item]",
        "fill -10 99 -10 10 99 10 minecraft:grass_block replace",
        "fill -10 100 -10 10 110 10 minecraft:air replace",
        "fill -1 100 -1 8 104 1 minecraft:stone replace",
        "fill 0 100 0 7 104 0 minecraft:air replace",
        "gamemode survival MC2PProbe", "gamerule naturalRegeneration false",
        "effect clear MC2PProbe", "attribute MC2PProbe minecraft:generic.max_health base set 20",
        "effect give MC2PProbe minecraft:instant_health 1 10 true",
        "clear MC2PProbe",
        "tp MC2PProbe 0.5 100 0.5 -90 0",
        f"mc2p_c1_spawn {trial_id} {trial['ai_seed']} 7.5 100 0.5 real_vanish",
        f"data merge entity @e[tag=mc2p-c1-fixture-{trial_id},limit=1] {{Rotation:[90f,0f]}}",
    )


def corridor_goal():
    # Production fixed-point probe constructor, also used by D138 via tests.sim.runner._goal.
    return _goal_at({"kind": "walk"}, (7.5, 100.0, .5))


class CorridorTrialDriver:
    """Copy the moving-melee damage handoff around an ordinary fixed-point driver."""

    def __init__(self, runtime, session, trial, deadline_ns, *, clock_ns=time.perf_counter_ns,
                 trace_sink=lambda row: None):
        if trial["variant"] not in VARIANTS:
            raise ValueError("unsupported T263 variant")
        self.runtime, self.navigation_session = runtime, session
        self.trial, self.deadline_ns, self.clock = trial, deadline_ns, clock_ns
        self.trace_sink = trace_sink
        self.detector = DamageKnockbackDetector()
        self.controller = ExternalMotionRecoveryController()
        self.navigation = None
        self._transferred_navigation = None
        self.recovery = None
        self.state, self.reason = "ready", "not_started"
        self.generation = 0
        self._last_sample = None
        self._transitions = []
        self._last_navigation_state = None
        self._last_navigation_reason = None
        self._navigation_continuation_detail = None

    def _transition(self, stage):
        self._transitions.append(stage)
        self.runtime.record_task_event("external_motion_recovery", dict(
            **self.trial, stage=stage, schema_version="mc2p.external-motion-recovery-event.v1",
            episode_id=self.runtime.observation.episode_id,
            movement_tick_id=self.runtime.observation.self_state.value.movement_tick_id))

    def _start_navigation(self):
        self.generation += 1
        self.navigation = RuntimeNavigationDriver(
            self.runtime, self.navigation_session, clock_ns=self.clock)
        self.navigation.start(self.trial["trial_id"], self.generation,
                              corridor_goal(), self.clock(), task_id=self.trial["trial_id"])
        self._transition("navigation_started")
        self.state, self.reason = "running", "navigation_started"

    def _fail_navigation_continuation(self, detail):
        self._navigation_continuation_detail = detail
        if self.navigation_session.body_transfer_pending:
            self.navigation_session.handle_control_unavailable()
        self.state, self.reason = "failed", "navigation_task_continuation_unavailable"

    def _resume_after_external_recovery(self):
        try:
            completed = self._transferred_navigation.complete_body_transfer(
                self.runtime.observation, self.runtime.input_ledger)
        except ContractViolation as error:
            self._fail_navigation_continuation("body_transfer_contract/" + str(error))
            return
        if not completed:
            self._fail_navigation_continuation(
                self.navigation_session.body_transfer_reason or "body_transfer_incomplete")
            return
        self._transition("body_transfer_completed")
        continuation = self.navigation_session.same_task_continuation_evidence()
        if continuation is None:
            self._fail_navigation_continuation("same_task_continuation_evidence_unavailable")
            return
        try:
            self.navigation_session = self.navigation_session.rebuild_same_task(
                f"{self.trial['trial_id']}-resume-{self.generation}", continuation)
        except ContractViolation as error:
            self._fail_navigation_continuation("rebuild_same_task/" + str(error))
            return
        self._transition("navigation_session_rebuilt")
        self._transferred_navigation = None
        self._navigation_continuation_detail = None
        self._start_navigation()

    def start(self):
        self._start_navigation()
        self._detect()

    def _record(self, detection=None, result=None, *, owner=None):
        obs = self.runtime.observation
        own = obs.self_state.value
        sample = self.runtime.input_ledger.sample(own.movement_tick_id)
        nav = self.navigation
        movement = None if sample is None else {
            key: getattr(sample, key) for key in ("forward", "strafe", "jump", "sneak", "sprint")}
        action = None if result is None or result.decision is None else result.decision.action
        row = dict(**self.trial, episode_id=obs.episode_id, observation_sequence_id=obs.sequence_id,
            tick=own.movement_tick_id, server_tick=None,
            client_world_tick=obs.world_time_ticks.value,
            position=trace_projection(own.position), velocity=trace_projection(own.velocity),
            on_ground=own.is_on_ground, health=own.health_points,
            movement=movement, application_known=sample is not None,
            input_sample=trace_projection(sample),
            look=dict(yaw=own.yaw_degrees, pitch=own.pitch_degrees),
            submitted_action=trace_projection(action),
            submitted_tick=getattr(self, "_submitted_tick", None) if action else None,
            submitted_owner=getattr(self, "_submitted_owner", None) if action else None,
            submitted_navigation_state=getattr(self, "_submitted_navigation_state", None) if action else None,
            submitted_navigation_reason=getattr(self, "_submitted_navigation_reason", None) if action else None,
            owner=owner or ("external_recovery" if self.recovery else "navigation"),
            navigation_state=self._last_navigation_state if nav is None else nav.state.value,
            navigation_reason=self._last_navigation_reason if nav is None else nav.reason,
            detection=trace_projection(detection),
            recovery_state=None if self.recovery is None else trace_projection(self.recovery.report),
            transitions=list(self._transitions), generation=self.generation,
            navigation_continuation_detail=self._navigation_continuation_detail,
            state=self.state, reason=self.reason)
        self._transitions.clear()
        self.trace_sink(row)

    def _detect(self):
        obs = self.runtime.observation
        sample = obs.episode_id, obs.sequence_id
        if sample == self._last_sample:
            return
        residual = self.navigation_session.motion_residual(obs, self.runtime.input_ledger)
        detection = self.detector.observe(obs, residual)
        self._last_sample = sample
        self.runtime.record_task_event("external_motion_detection", dict(
            **self.trial, schema_version="mc2p.external-motion-detection-event.v1",
            episode_id=obs.episode_id, observation_sequence_id=obs.sequence_id, detection=detection))
        self._record(detection)
        event = detection.event
        if event is None or self.trial["variant"] == "nav_keeps":
            return
        if self.recovery is not None:
            self.recovery.observe_event(event)
            return
        reentry = self.navigation_session.external_motion_reentry(obs)
        if reentry.status is ExternalMotionReentryStatus.CONTINUE_NAVIGATION:
            self.reason = reentry.reason
            self._transition("navigation_reanchored")
            self._record()
            return
        self.recovery = ExternalMotionRecoveryDriver(
            self.runtime, task_deadline_ns=self.deadline_ns, clock_ns=self.clock,
            observation_request=ObservationRequestV3("navigation_v1"),
            controller=self.controller, evidence_scope_id=self.trial["trial_id"])
        self.recovery.start(event)
        self._transition("recovery_started")
        self.navigation.transfer_to_successor(self.recovery, "external_motion_recovery_owns_body")
        self._transition("navigation_transferred")
        self._last_navigation_state = self.navigation.state.value
        self._last_navigation_reason = self.navigation.reason
        self._transferred_navigation = self.navigation
        self.navigation = None
        self._record()

    def tick(self, profile, owner_deadline_ns):
        self._detect()
        self._submitted_tick = self.runtime.observation.self_state.value.movement_tick_id
        self._submitted_owner = "external_recovery" if self.recovery else "navigation"
        self._submitted_navigation_state = self._last_navigation_state if self.navigation is None else self.navigation.state.value
        self._submitted_navigation_reason = self._last_navigation_reason if self.navigation is None else self.navigation.reason
        if self.recovery is not None:
            result = self.recovery.tick(profile, owner_deadline_ns)
            report = self.recovery.report
            self._record(result=result, owner="external_recovery")
            if report.state in {"cancelled", "failed"}:
                self.state, self.reason = "failed", "external_motion/" + str(report.reason)
            elif report.complete:
                self._transition("recovery_returned")
                self.recovery = None
                if report.task_limit_reason is not None:
                    self.state, self.reason = "failed", "external_motion/" + report.task_limit_reason
                else:
                    self._resume_after_external_recovery()
                self._record()
            # As in moving melee, recovery's resulting observation is detected next tick.
            return result
        result = self.navigation.tick(profile, owner_deadline_ns)
        self._record(result=result)
        self._detect()  # Capture the child's newest observation before accepting its terminal state.
        if self.recovery is None and self.navigation.state in TERMINAL:
            self.state = "complete" if self.navigation.state is RuntimeNavigationDriverState.SUCCESS else "failed"
            self.reason = self.navigation.reason
            self._record()
        return result


def run_t263_runtime(runtime, backend, episode, directory, deadline_ns, *,
                     world_seed, code_hashes, fixture_writer, fixture_events,
                     variant, seeds=AI_SEEDS):
    directory = Path(directory)
    trials = trial_plan(variant, seeds)
    write_json(directory / "t263-manifest.json", dict(
        variant=variant, seeds=list(seeds), world_seed=world_seed, code_hashes=code_hashes,
        trials=trials, goal=dict(grid=[7, 100, 0], position=[7.5, 100, .5], pose="standing")))
    rows = []
    profiles = NavigationSessionProfiles.load(CONFIG)
    profile = BehaviorProfileV0()
    for trial in trials:
        fixture_writer(fixture_commands(trial), trial)
        receipt = _await_seed_receipt(Path(fixture_events), trial, deadline_ns)
        row = dict(**trial, state="failed", reason="fixture_invalid", start_tick=None, end_tick=None,
                   seed_receipt=receipt, fixture_events=[])
        parent = None
        if validate_seed_receipt(trial, receipt) and receipt.get("damage_mode") == "real_vanish":
            # Refresh after authoritative fixture commands, before navigation/detector baseline.
            for _ in range(20):
                runtime.step(_observation_task(trial["trial_id"], deadline_ns), profile,
                    min(deadline_ns, time.perf_counter_ns() + 500_000_000),
                    observation_request=ObservationRequestV3("navigation_v1"))
                own = runtime.observation.self_state.value
                if abs(own.position.x - .5) < .1 and abs(own.position.y - 100) < .1:
                    break
            else:
                row["reason"] = "fixture_teleport_unobserved"
                append_row(directory / "t263-trials.jsonl", row)
                rows.append(row)
                fixture_writer((f"mc2p_c1_remove {trial['trial_id']}",), trial)
                continue
            trial_deadline = min(deadline_ns - 2_000_000_000, time.perf_counter_ns() + 30_000_000_000)
            session = NavigationSession(trial["trial_id"], profiles,
                observation_adapter=runtime.navigation_observation_adapter)
            # The measured loop stops at 30 s; the owner retains the batch cleanup window.
            parent = CorridorTrialDriver(runtime, session, trial, deadline_ns - 2_000_000_000,
                trace_sink=lambda sample: append_row(directory / "t263-trace.jsonl", sample))
            row["start_tick"] = own.movement_tick_id
            try:
                parent.start()
                while parent.state == "running" and time.perf_counter_ns() < trial_deadline:
                    result = parent.tick(profile, min(trial_deadline, time.perf_counter_ns() + 3_000_000_000))
                    if result is None:
                        time.sleep(.005)
                if parent.state == "running":
                    parent.state, parent.reason = "timeout", "trial_30s_timeout"
                row.update(state=parent.state, reason=parent.reason,
                           end_tick=runtime.observation.self_state.value.movement_tick_id)
            except Exception as error:
                row.update(state="failed", reason=f"{type(error).__name__}: {error}",
                           end_tick=runtime.observation.self_state.value.movement_tick_id)
            finally:
                # Cleanup is outside the measured interval and uses the existing owners.
                if parent.recovery is not None and parent.recovery.report.state not in {"complete", "cancelled", "failed"}:
                    parent.recovery.cancel(profile, "t263_trial_cleanup")
                if parent.navigation is not None and parent.navigation.source is not None:
                    parent.navigation.release("t263_trial_cleanup")
                    for _ in range(60):
                        if parent.navigation.source is None:
                            break
                        parent.navigation.tick(profile, min(deadline_ns, time.perf_counter_ns() + 3_000_000_000))
                parent.navigation_session.close()
        fixture_writer((f"mc2p_c1_remove {trial['trial_id']}",), trial)
        if Path(fixture_events).is_file():
            row["fixture_events"] = [event for line in Path(fixture_events).read_text("utf-8").splitlines()
                                     if (event := json.loads(line)).get("scenario_id") == trial["trial_id"]]
        rows.append(row)
        append_row(directory / "t263-trials.jsonl", row)
    checks = [dict(name="t263_all_trials_recorded", passed=len(rows) == len(trials)),
              dict(name="t263_seed_receipts", passed=all(validate_seed_receipt(row, row["seed_receipt"]) for row in rows))]
    return dict(manifest="t263-manifest.json", trials=rows), rows, checks


def main(argv=None):
    from scripts.probe_fabric_deployment_observation import main as launch
    return launch(sys.argv[1:] if argv is None else argv)


if __name__ == "__main__":
    raise SystemExit(main())
