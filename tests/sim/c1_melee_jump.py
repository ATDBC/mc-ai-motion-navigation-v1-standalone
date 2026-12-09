"""T124 uses real navigation and v3 input sampling with a simulated stationary mob.

Only Minecraft entity targeting and attack observations are supplied here. A
hit requires a grounded body, an unobstructed eye ray through the target box,
and a hit distance within three blocks. No production driver state is changed.
"""
from dataclasses import replace
import math

from mc2p.contracts.action_v1 import AttackEntityV1
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v2 import ObservationGroupV2
from mc2p.contracts.observation_v3 import DamageEventV3, TargetingStateV3
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.interaction_selection import (
    CapabilityUnavailable, InteractionDependencies, InteractionRequest,
    InteractionTask, select_interaction,
)
from tests.sim.backend import Scene
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
from tests.sim.runtime_faults import FaultBackend, TRACK
from tests.test_melee_sync_handoff import MeleeSyncCase
from tests.test_player_runtime import _RecordingTrace


def scene_from_commands(commands):
    """Interpret only vanilla fixture fill commands, preserving their order."""
    solids = {}
    corners = []
    for command in commands:
        fields = command.split()
        if not fields or fields[0] != "fill":
            continue
        x0, y0, z0, x1, y1, z1 = map(int, fields[1:7])
        material = fields[7]
        corners.extend(((x0, y0, z0), (x1, y1, z1)))
        for x in range(min(x0, x1), max(x0, x1) + 1):
            for y in range(min(y0, y1), max(y0, y1) + 1):
                for z in range(min(z0, z1), max(z0, z1) + 1):
                    if material == "minecraft:air":
                        solids.pop((x, y, z), None)
                    else:
                        solids[x, y, z] = material
    if not corners:
        raise ValueError("fixture has no fill commands")
    return Scene(solids, tuple((min(p[i] for p in corners),
                                max(p[i] for p in corners)) for i in range(3)))


class JumpMeleeBackend(FaultBackend):
    """Existing physical backend plus explicit geometric melee observations."""

    def __init__(self, *args, **kwargs):
        self.profile = "navigation_v1"
        self.target_hurt = 0
        self.target_health = 20.
        self.hit_rows = []
        self.attack_rows = []
        self.last_damage_tick = None
        self.body_rows = []
        self.pending_target = None
        self.operation_replies = {}
        self.sprint_hit_slowdowns = []
        super().__init__(*args, **kwargs)
        self.perturbations.report_hurt_animation = True

    def ray_target(self):
        eye = self._eye()
        yaw, pitch = self.state.yaw_radians, self.state.pitch_radians
        direction = (-math.sin(yaw)*math.cos(pitch), -math.sin(pitch),
                     math.cos(yaw)*math.cos(pitch))
        x, y, z = self.target
        lower, upper = (x-.3, y, z-.3), (x+.3, y+1.95, z+.3)
        near, far = 0., 3.
        for origin, delta, lo, hi in zip(eye, direction, lower, upper):
            if abs(delta) < 1e-12:
                if not lo <= origin <= hi:
                    return None
                continue
            a, b = sorted(((lo-origin)/delta, (hi-origin)/delta))
            near, far = max(near, a), min(far, b)
            if near > far:
                return None
        hit = tuple(origin + near*delta for origin, delta in zip(eye, direction))
        if not self._visible(eye, hit, tuple(math.floor(v) for v in hit)):
            return None
        return hit, near

    def observation(self, **kwargs):
        snapshot = super().observation(**kwargs)
        entity = replace(snapshot.perception.value.visible_entities[0],
            entity_type="minecraft:zombie", bounding_box_size=Vec3V0(.6, 1.95, .6),
            hurt_animation_ticks=self.target_hurt)
        tracked = replace(snapshot.tracked_entity.value,
            entity_type="minecraft:zombie", bounding_box_size=Vec3V0(.6, 1.95, .6),
            health_points=self.target_health, is_dead=self.target_health == 0.)
        targeting = snapshot.targeting
        if self.profile == "interaction_v1":
            ray = self.ray_target()
            target = (TargetingStateV3("miss", None, None, None, None, None)
                      if ray is None else
                      TargetingStateV3("entity", None, TRACK, None,
                                       Vec3V0(*ray[0]), ray[1]))
            targeting = ObservationGroupV2.valid(snapshot.world_time_ticks.value,
                                                "client_perception_filtered", target)
        snapshot = replace(snapshot, field_profile=self.profile, targeting=targeting,
            self_state=replace(snapshot.self_state,
                value=replace(snapshot.self_state.value, attack_cooldown=1.)),
            perception=replace(snapshot.perception,
                value=replace(snapshot.perception.value, visible_entities=(entity,))),
            tracked_entity=replace(snapshot.tracked_entity, value=tracked))
        if self.last_damage_tick is not None:
            snapshot = replace(snapshot, damage_events=(DamageEventV3(
                1, self.last_damage_tick, False, TRACK, "minecraft:player_attack",
                True, True, None, True, True, None),))
        return snapshot

    def advance(self, *args, **kwargs):
        super().advance(*args, **kwargs)
        if self.pending_target is not None and self.movement_tick >= self.pending_target[0]:
            self.target = self.pending_target[1]
            self.pending_target = None
        if self.target_hurt > 0:
            self.target_hurt -= 1
        self.body_rows.append({"movement_tick": self.movement_tick,
            "position": self.state.position,
            "velocity": self.state.velocity_blocks_per_tick,
            "on_ground": self.state.on_ground, "damage": self.damage_taken})

    def step(self, action, deadline, *, observation_request=None):
        if observation_request is not None:
            self.profile = observation_request.field_profile
        return super().step(action, deadline, observation_request=observation_request)

    def apply_sampled_operation(self, action, look_yaw, look_pitch):
        if (action is None or not isinstance(action.operation, AttackEntityV1)
                or action.request_sequence_id in self.operation_replies):
            return
        before = self.state
        # ClientBehaviorExecutor applies the selected look before the operation.
        self.state = replace(before,
            yaw_radians=math.atan2(math.sin(before.yaw_radians + math.radians(look_yaw)),
                                   math.cos(before.yaw_radians + math.radians(look_yaw))),
            pitch_radians=max(-math.pi / 2, min(math.pi / 2,
                before.pitch_radians + math.radians(look_pitch))))
        try:
            self.operation_replies[action.request_sequence_id] = self.apply_attack(action)
        finally:
            # The ordinary movement tick applies the same look exactly once.
            self.state = replace(self.state, yaw_radians=before.yaw_radians,
                                 pitch_radians=before.pitch_radians)

    def slow_after_sprint_hit(self):
        if not self.state.sprinting:
            return
        before = self.state
        vx, vy, vz = before.velocity_blocks_per_tick
        self.state = replace(before, velocity_blocks_per_tick=(vx * .6, vy, vz * .6),
                             sprinting=False)
        self.sprint_hit_slowdowns.append(dict(movement_tick=self.movement_tick + 1,
            velocity_before=before.velocity_blocks_per_tick,
            velocity_after=self.state.velocity_blocks_per_tick,
            sprinting_before=before.sprinting, sprinting_after=self.state.sprinting))

    def apply_attack(self, action):
        kwargs = {}
        if isinstance(action.operation, AttackEntityV1):
            ray = self.ray_target()
            passed = (self.state.on_ground and ray is not None
                      and action.operation.entity_ref == TRACK)
            self.attack_rows.append({"movement_tick": self.movement_tick + 1,
                "world_tick": 100+self.sequence, "on_ground": self.state.on_ground,
                "position": self.state.position, "target": self.target,
                "ray_distance": None if ray is None else ray[1],
                "accepted": passed, "request_sequence_id": action.request_sequence_id})
            if passed:
                self.slow_after_sprint_hit()
                self.target_hurt = 10
                self.target_health = max(0., self.target_health - 6.)
                self.last_damage_tick = 100+self.sequence
                self.hit_rows.append(dict(self.attack_rows[-1],
                    evidence_source="simulated_geometric_attack_and_hurt"))
                kwargs.update(status="pending_confirmation", reason="entity_attack_dispatched")
            else:
                kwargs.update(status="operation_rejected", reason="entity_target_mismatch")
        return kwargs

    def _step_response(self, action, observation_request, sample_state, **kwargs):
        kwargs.update(self.operation_replies.get(action.request_sequence_id, {}))
        return super()._step_response(action, observation_request, sample_state, **kwargs)


def build_jump_case(trial, commands, *, risk_tiered_tracking="off"):
    """Assemble build_melee_sync_case's real components on the exact fill map."""
    from scripts.risk_tiered_tracking import tracking_admitter
    clock = [100_000_000]
    scene = scene_from_commands(commands)
    start = tuple(trial["start_position"][axis] for axis in "xyz")
    target = tuple(trial["target_position"][axis] for axis in "xyz")
    backend = JumpMeleeBackend(clock, scene, start, action_timing_v3=True)
    backend.target = target
    trace = _RecordingTrace()
    runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
    reset = runtime.reset(ResetRequestV0("reset-jump-" + trial["trial_id"], backend.episode,
                                       "test", 1, 10_000_000_000))
    if not reset.succeeded:
        raise AssertionError("melee simulation reset failed")
    seed_memory(runtime, scene)
    session = NavigationSession("jump-melee-" + trial["trial_id"],
        NavigationSessionProfiles.load(CONFIG), planner_worker=InlinePlannerWorker(),
        motion_worker=InlineMotionWorker(),
        route_admitter=tracking_admitter(risk_tiered_tracking),
        observation_adapter=runtime.navigation_observation_adapter,
        clock_ns=lambda: clock[0])
    # The game clock advances synchronously; synchronize the already-existing
    # motion inbox receiver before spending the next simulated movement tick.
    inbox = session._motion_result_inbox
    original_drain = inbox.drain_once
    def drain(worker, sequence):
        inbox.attach_worker(worker)
        if not inbox.wait_for_receiver(timeout=10.):
            raise AssertionError("motion result receiver did not deliver")
        return original_drain(worker, sequence)
    inbox.drain_once = drain
    selection = select_interaction(
        InteractionRequest(
            task=InteractionTask.ATTACK, target_track_id=TRACK,
            target_entity_type=runtime.observation.tracked_entity.value.entity_type,
            task_id="jump-task", goal_id="jump-goal",
        ),
        InteractionDependencies(runtime=runtime, navigation_session=session,
                                clock_ns=lambda: clock[0]),
    )
    if isinstance(selection, CapabilityUnavailable):
        raise RuntimeError(f"jump simulation interaction unavailable: {selection.reason}")
    driver = selection.skill
    driver.start(CombatTargetV1("jump-task", "jump-goal", 1, backend.episode, TRACK), clock[0])
    return MeleeSyncCase(clock, backend, runtime, session, driver, trace)


def run_jump_simulation(trial, *, target_delay_ticks=0, discard_target_move=False, risk_tiered_tracking="off"):
    """Execute the Fabric runner's exact loop with only console tp simulated."""
    from scripts.c1_melee_jump_runtime import fixture_commands, run_jump_trial
    case = build_jump_case(trial, fixture_commands(trial), risk_tiered_tracking=risk_tiered_tracking)
    frames, commands = [], []
    def writer(batch, _trial):
        for command in batch:
            commands.append({"movement_tick": case.backend.movement_tick, "command": command})
            fields = command.split()
            if fields[0] == "tp" and fields[1].startswith("@e["):
                target = tuple(map(float, fields[2:5]))
                if discard_target_move:
                    continue
                if target_delay_ticks:
                    case.backend.pending_target = (case.backend.movement_tick+target_delay_ticks, target)
                else:
                    case.backend.target = target
            else:
                raise AssertionError("unexpected console command inside shared trial loop: " + command)
    try:
        summary = run_jump_trial(case.driver, trial, deadline_ns=case.clock[0]+50_000_000_000,
            fixture_writer=writer, clock_ns=lambda: case.clock[0], sleep=lambda _: None,
            frame_sink=frames.append, action_schema=case.backend.negotiated_action_schema)
        summary["risk_tiered_tracking"] = risk_tiered_tracking
        return summary, dict(risk_tiered_tracking=risk_tiered_tracking, frames=frames, commands=commands, body_samples=list(case.backend.body_rows),
            input_samples=list(case.backend._sample_records),
            actions=list(case.backend.actions), attacks=list(case.backend.attack_rows),
            simulated_hits=list(case.backend.hit_rows), trace_records=list(case.trace.records),
            evidence_boundary="Calculator physics plus geometrically checked target/hurt/damage fixtures; no real server receipt")
    finally:
        case.close()


def main(argv=None):
    import argparse
    import json
    from pathlib import Path
    from scripts.c1_melee_jump_runtime import jump_trial_plan
    from scripts.risk_tiered_tracking import add_risk_tiered_tracking_argument
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trial", action="append")
    parser.add_argument("--world-seed", type=int, default=124)
    parser.add_argument("--output", type=Path, required=True)
    add_risk_tiered_tracking_argument(parser)
    args = parser.parse_args(argv)
    trials = [trial for trial in jump_trial_plan(args.world_seed) if not args.trial or trial["trial_id"] in args.trial]
    if args.trial and set(args.trial)-{trial["trial_id"] for trial in trials}:
        parser.error("unknown --trial")
    rows = [run_jump_simulation(trial, risk_tiered_tracking=args.risk_tiered_tracking)[0] for trial in trials]
    report = dict(risk_tiered_tracking=args.risk_tiered_tracking, trials=rows)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n", encoding="utf-8", newline="\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
