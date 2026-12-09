from copy import deepcopy
from pathlib import Path
import json
import subprocess
import sys
import unittest
from unittest.mock import patch

import psutil

ROOT = Path(__file__).resolve().parents[1]


class FabricDeploymentProbeTests(unittest.TestCase):
    def test_ranged_weapon_probe_worker_routes_and_fingerprints_sources(self):
        from tempfile import TemporaryDirectory
        from scripts import probe_fabric_deployment_observation as deployment

        sources = deployment.frozen_deployment_sources(
            b03_fixed_route_probe=False, ranged_weapon_probe=True,
        )
        self.assertIn("scripts/ranged_weapon_probe.py", sources)
        self.assertIn("mc2p/backends/runtime_overlays/mc121_actions/ClientUseLease.java", sources)
        self.assertTrue(deployment._uses_single_client_session({"ranged_weapon"}))
        with TemporaryDirectory() as temp, patch.object(deployment, "run_worker", return_value=0) as worker:
            launch = Path(temp) / "launch.json"
            launch.write_text("{}", encoding="utf-8", newline="\n")
            options = [
                "--worker", "--run-dir", temp, "--launch-json", str(launch),
                "--gradle-home", str(ROOT / ".gradle"), "--ranged-weapon-probe",
            ]
            self.assertEqual(deployment.main(options), 0)
            self.assertTrue(worker.call_args.kwargs["ranged_weapon_probe"])
            with patch("sys.stderr"), self.assertRaises(SystemExit) as invalid:
                deployment.main([*options, "--shield-hold-probe"])
            self.assertEqual(invalid.exception.code, 2)

    def test_ranged_weapon_full_draw_uses_twenty_two_one_tick_control_requests(self):
        from dataclasses import replace
        from tempfile import TemporaryDirectory
        from types import SimpleNamespace

        from mc2p.backends.client_observation_payload import _visible_entity
        from mc2p.contracts.action_v1 import ReleaseUseItemV1, UseItemV1
        from mc2p.contracts.observation import Vec3V0
        from mc2p.contracts.observation_v2 import ItemStackV2
        from scripts.ranged_weapon_probe import run_ranged_weapon_probe
        from tests.observation_v2_fixtures import visible_entity_value
        from tests.observation_v3_fixtures import valid_snapshot_v3

        class NextCase(Exception):
            pass

        initial = valid_snapshot_v3()
        own = replace(initial.self_state.value, position=Vec3V0(.5, 100., .5),
                      is_on_ground=True, is_sprinting=False)
        inventory = initial.inventory.value
        bow = ItemStackV2(False, "minecraft:bow", 1, 0, 384, True, None)
        arrow = ItemStackV2(False, "minecraft:arrow", 3, 0, 0, False, None)
        slots = list(inventory.main)
        slots[0], slots[1] = bow, arrow
        inventory = replace(inventory, main=tuple(slots), main_hand=bow, selected_hotbar_slot=0)
        target = _visible_entity(
            visible_entity_value() | {"track_id": "zombie", "display_name": "mc2p-ranged-weapon-0"}, 0,
        )

        actions, commands = [], []
        use_ticks = 0

        def step(action, deadline, *, observation_request):
            nonlocal use_ticks, own
            actions.append(action)
            starting_or_renewing = isinstance(action.operation, UseItemV1)
            use_ticks = use_ticks + 1 if starting_or_renewing else 0
            own = replace(own, is_using_item=starting_or_renewing,
                          active_hand="main_hand" if starting_or_renewing else None,
                          item_use_ticks_remaining=72_000 - use_ticks if use_ticks else 0,
                          yaw_degrees=own.yaw_degrees + action.look.yaw_delta_degrees,
                          pitch_degrees=own.pitch_degrees + action.look.pitch_delta_degrees,
                          movement_tick_id=action.request_sequence_id)
            status = "pending_confirmation" if starting_or_renewing else "executed"
            receipt = dict(status=status, reason="item_use_held" if starting_or_renewing else "neutral",
                           input_applications=[dict(request_sequence_id=action.request_sequence_id,
                                                    forward=action.movement.forward)])
            observation = SimpleNamespace(
                sequence_id=action.request_sequence_id, episode_id=action.episode_id,
                self_state=SimpleNamespace(value=own), inventory=SimpleNamespace(value=inventory),
                perception=SimpleNamespace(value=SimpleNamespace(visible_entities=(target,))),
                world_time_ticks=SimpleNamespace(value=action.request_sequence_id),
                tracked_entity=SimpleNamespace(value=dict(health_points=100)
                                               if observation_request.entity_track_id else None),
                damage_events=(), damage_events_dropped=0,
            )
            return SimpleNamespace(observation=observation, receipt=receipt)

        def write_commands(batch):
            commands.append(batch)
            if len(commands) == 3:
                raise NextCase

        with TemporaryDirectory() as temp:
            directory = Path(temp)
            with self.assertRaises(NextCase):
                run_ranged_weapon_probe(SimpleNamespace(step=step), initial, directory, write_commands, 10**20)
            checks = [json.loads(line) for line in
                      (directory / "ranged-weapon-checks.jsonl").read_text("utf-8").splitlines()]
        holds = [action for action in actions if isinstance(action.operation, UseItemV1)]
        self.assertEqual(len(holds), 22)
        self.assertTrue(all(action.valid_for_ticks == 1 and action.movement.forward == 1
                            and action.look.yaw_delta_degrees != 0 for action in holds))
        self.assertIsInstance(actions[actions.index(holds[-1]) + 1].operation, ReleaseUseItemV1)
        by_name = {check["name"]: check["passed"] for check in checks}
        self.assertTrue(by_name["bow_full_draw:continuous_one_tick_use"])
        self.assertTrue(by_name["bow_full_draw:moving_and_aiming_during_every_renewal"])
        self.assertFalse(by_name["bow_full_draw:target_hit_with_self_sourced_arrow_damage"])

    def test_ranged_weapon_hit_evidence_matches_target_source_type_and_window(self):
        from scripts.ranged_weapon_probe import _shot_evidence

        arrow = dict(entity_type="minecraft:arrow", track_id="new-arrow")
        hit = dict(event_sequence_id=10, world_tick=103, target_entity_ref="zombie",
                   damage_type="minecraft:arrow", source_is_self=True)
        rows = [
            dict(world_tick=101, visible_entities=[dict(arrow, track_id="old-arrow"), arrow],
                 damage_events=[dict(hit, event_sequence_id=5, world_tick=101)]),
            dict(world_tick=103, visible_entities=[], damage_events=[
                hit, dict(hit, event_sequence_id=11, target_entity_ref="other"),
                dict(hit, event_sequence_id=12, source_is_self=False),
                dict(hit, event_sequence_id=13, damage_type="minecraft:mob_attack"),
                dict(hit, event_sequence_id=14, world_tick=99),
                dict(hit, event_sequence_id=15, world_tick=104),
            ]),
            dict(world_tick=104, visible_entities=[], damage_events=[hit]),
        ]
        self.assertEqual(_shot_evidence(rows, target="zombie", prior_arrow_ids={"old-arrow"},
                                       prior_event_sequence=5, start_world_tick=100),
                         dict(visible_arrow_ids=["new-arrow"], hit_events=[hit]))

    def test_sound_probe_worker_selects_single_session_and_freezes_capture(self):
        from tempfile import TemporaryDirectory
        from scripts import probe_fabric_deployment_observation as deployment

        sources = deployment.frozen_deployment_sources(b03_fixed_route_probe=False, sound_probe=True)
        self.assertIn("mc2p/backends/client_observation_payload_v3.py", sources)
        self.assertTrue(any(path.endswith("/WorldSoundPlaybackMixin.java") for path in sources))
        self.assertTrue(deployment._uses_single_client_session({"sound"}))
        with TemporaryDirectory() as temp, patch.object(deployment, "run_worker", return_value=0) as worker:
            launch = Path(temp) / "launch.json"
            launch.write_text("{}", encoding="utf-8", newline="\n")
            options = [
                "--worker", "--run-dir", temp, "--launch-json", str(launch),
                "--gradle-home", str(ROOT / ".gradle"), "--sound-probe",
            ]
            self.assertEqual(deployment.main(options), 0)
            self.assertTrue(worker.call_args.kwargs["sound_probe"])
            with patch("sys.stderr"), self.assertRaises(SystemExit) as invalid:
                deployment.main([*options, "--shield-hold-probe"])
            self.assertEqual(invalid.exception.code, 2)

    def test_shield_probe_worker_receives_repeats_and_freezes_lease_sources(self):
        from tempfile import TemporaryDirectory
        from scripts import probe_fabric_deployment_observation as deployment

        sources = deployment.frozen_deployment_sources(
            b03_fixed_route_probe=False, shield_hold_probe=True,
        )
        self.assertIn("config/combat/weapons-v1.json", sources)
        self.assertIn("mc2p/motion_nav/physics_1_21.py", sources)
        self.assertIn("mc2p/backends/runtime_overlays/mc121_actions/ClientUseLease.java", sources)
        from inspect import signature
        worker_signature = signature(deployment.run_worker)
        with TemporaryDirectory() as temp, patch.object(deployment, "run_worker", return_value=0) as worker:
            directory = Path(temp)
            launch = directory / "launch.json"
            launch.write_text("{}", encoding="utf-8", newline="\n")
            self.assertEqual(deployment.main([
                "--worker", "--run-dir", temp, "--launch-json", str(launch),
                "--gradle-home", str(ROOT / ".gradle"), "--shield-hold-probe",
                "--shield-hold-repeats", "3",
            ]), 0)
        self.assertTrue(worker.call_args.kwargs["shield_hold_probe"])
        self.assertEqual(worker.call_args.kwargs["shield_hold_repeats"], 3)
        worker_args = worker_signature.bind_partial(*worker.call_args.args, **worker.call_args.kwargs)
        self.assertTrue(worker_args.arguments["physics_tick_diagnostics"])

    def test_shield_walk_checks_every_sample_and_release_with_open_loop_replay(self):
        from dataclasses import asdict
        from tempfile import TemporaryDirectory

        from mc2p.contracts.action_v1 import MovementV1
        from scripts import probe_fabric_deployment_observation as deployment

        def sample(position, velocity):
            return dict(pose="standing", position=dict(zip("xyz", position)),
                        velocity=dict(zip("xyz", velocity)), supporting_block_pos=None,
                        on_ground=True, horizontal_collision=False, vertical_collision=True,
                        actual_sprinting=False, actual_sneaking=False, yaw=0., pitch=0.)

        commands = (
            ("forward", MovementV1(forward=1)),
            ("sideways", MovementV1(strafe=1)),
            ("diagonal", MovementV1(forward=1, strafe=1)),
            ("sprint_attempt", MovementV1(forward=1, sprint=True)),
            ("release", MovementV1()),
            ("released_forward", MovementV1(forward=1)),
        )
        x, z, vx, vz = .5, .5, 0., 0.
        rows, phases = [], {}
        for label, movement in commands:
            release = label == "release"
            requested = []
            for _ in range(1 if release else 20):
                tick = len(rows) + 1
                pre = sample((x, 100., z), (vx, -.0784000015258789, vz))
                # Straight and diagonal held keys are below vanilla normalization.
                key_acceleration = .098000009 if label == "released_forward" else .019600002
                dx = (vx if abs(vx) >= .003 else 0.) + key_acceleration * movement.strafe
                dz = (vz if abs(vz) >= .003 else 0.) + key_acceleration * movement.forward
                x, z = x + dx, z + dz
                vx, vz = dx * .54600006, dz * .54600006
                post = sample((x, 100., z), (vx, -.0784000015258789, vz))
                rows.append(dict(movement_tick_id=tick, request_sequence_id=tick, movement_yaw=0.,
                                 pre_state=pre, post_state=post, actual_input=asdict(movement)))
                requested.append(tick)
            if release:
                release_request = requested[0]
            else:
                phases[label] = dict(requests=requested, movement=asdict(movement))
        walking = dict(phases=phases, release_request=release_request)
        with TemporaryDirectory() as directory:
            checks = []
            with patch("mc2p.runtime.segmented_trace.iter_segmented_jsonl", return_value=rows):
                deployment._seal_shield_walk(Path(directory), walking, checks)
            self.assertTrue(all(item["passed"] for item in checks), checks)
            recorded = (Path(directory) / "shield-walk-physics.jsonl").read_text(encoding="utf-8")
            self.assertEqual(len(recorded.splitlines()), 101)

            rows[40]["post_state"]["position"]["x"] += .0001
            checks = []
            with patch("mc2p.runtime.segmented_trace.iter_segmented_jsonl", return_value=rows):
                deployment._seal_shield_walk(Path(directory), walking, checks)
            failed = {item["name"] for item in checks if not item["passed"]}
            self.assertEqual(failed, {"shield-walk:diagonal_physics_parity"})

    def test_t263_completion_reads_its_segmented_trace(self):
        import ast
        from dataclasses import dataclass
        import inspect
        from types import SimpleNamespace

        from mc2p.runtime import segmented_trace
        from scripts import probe_fabric_deployment_observation as probe
        from scripts import t263_summarize

        module = ast.parse(Path(probe.__file__).read_text("utf-8"))
        worker = next(node for node in module.body
                      if isinstance(node, ast.FunctionDef) and node.name == "run_worker")
        completion, = [node for node in ast.walk(worker)
                       if isinstance(node, ast.If)
                       and isinstance(node.test, ast.Name)
                       and node.test.id == "b12a_attack_evidence_probe"
                       and any(isinstance(row, ast.ImportFrom)
                               and row.module == "scripts.b12a_fabric_runtime"
                               and any(name.name == "evaluate_b12a_fabric_records" for name in row.names)
                               for row in node.body)]
        environment = dict(probe.__dict__)
        environment.update({name: parameter.default
                            for name, parameter in inspect.signature(probe.run_worker).parameters.items()
                            if type(parameter.default) is bool})
        aggregate, = [node for node in ast.walk(worker)
                      if isinstance(node, ast.Assign)
                      and any(isinstance(target, ast.Name) and target.id == "c1_probe"
                              for target in node.targets)]
        siblings, = [value for parent in ast.walk(worker)
                     for _, value in ast.iter_fields(parent)
                     if isinstance(value, list) and completion in value]
        first = next(index for index, node in enumerate(siblings)
                     if isinstance(node, ast.If)
                     and isinstance(node.test, ast.Name) and node.test.id == "t263_probe"
                     and any(isinstance(row, ast.ImportFrom)
                             and row.module == "scripts.t263_summarize" for row in node.body))
        last = next(index for index, node in enumerate(siblings)
                    if isinstance(node, ast.Expr) and isinstance(node.value, ast.Call)
                    and isinstance(node.value.func, ast.Name)
                    and node.value.func.id == "write_json_atomic"
                    and any(isinstance(child, ast.Constant) and child.value == "episode.json"
                            for child in ast.walk(node)))

        @dataclass
        class Stats:
            dropped_records: int = 0

        directory = Path("unused-t263-client")
        checks = [{"name": "t263_all_trials_arrived", "passed": True}]
        environment.update(t263_probe=True, directory=directory, stages={},
                           trace=SimpleNamespace(stats=Stats()), episode_checks=list(checks),
                           number=0, session_records=[], checks=[], sessions=[], identity=Stats(),
                           episode="t263", initial={}, final={}, proof={}, air_evidence=None)
        compiled = compile(ast.Module(body=[aggregate, *siblings[first:last + 1]], type_ignores=[]),
                           probe.__file__, "exec")
        with patch.object(segmented_trace, "iter_segmented_jsonl", return_value=iter([{"tick": 59}])) as read, \
                patch.object(t263_summarize, "summarize_run", return_value={"trials": "summary"}) as summarize, \
                patch.object(Path, "read_text", side_effect=AssertionError("legacy trace.jsonl read")), \
                patch.object(probe, "write_json_atomic") as write, \
                patch.object(probe, "evaluate_stages", side_effect=AssertionError("generic stages")) as stages, \
                patch.object(probe, "evaluate_trace", side_effect=AssertionError("generic trace")) as generic:
            environment.update(write_json_atomic=write, evaluate_stages=stages, evaluate_trace=generic)
            exec(compiled, environment)
        read.assert_called_once_with(directory / "runtime-trace" / "trace")
        summarize.assert_called_once_with(directory)
        stages.assert_not_called()
        generic.assert_not_called()
        self.assertEqual(environment["records"], [{"tick": 59}])
        self.assertEqual(environment["episode_checks"][0], checks[0])
        self.assertTrue(all(check["passed"] for check in environment["episode_checks"]))
        self.assertEqual(environment["checks"][0]["name"], "client-0:t263_all_trials_arrived")
        self.assertEqual(environment["sessions"][0]["t263_corridor"]["summary"], {"trials": "summary"})
        write.assert_called_once_with(directory / "episode.json", environment["sessions"][0])

    def test_ftick_cli_requires_time_diagnostics(self):
        script = ROOT / "scripts/probe_fabric_deployment_observation.py"
        missing_time = subprocess.run(
            [sys.executable, str(script), "--b10-gap-solver-probe",
             "--ftick-diagnostics"],
            cwd=ROOT, capture_output=True, text=True,
        )
        self.assertNotEqual(missing_time.returncode, 0)
        self.assertIn("requires --time-diagnostics", missing_time.stderr)

    def test_formal_run_manifest_names_surface_visibility_contract(self):
        source = (ROOT / "scripts/probe_fabric_deployment_observation.py").read_text("utf-8")
        self.assertIn('sensor_profile_revision=4', source)
        self.assertIn('visibility_rules_id="surface_visibility_1_21_v1"', source)

    def test_c1_source_freeze_includes_full_control_and_replay_chain(self):
        from scripts.probe_fabric_deployment_observation import (
            C1_MELEE_CORE_SOURCES, frozen_deployment_sources,
        )
        required = {
            "mc2p/skills/fixed_melee.py",
            "mc2p/skills/melee_strike_driver.py",
            "mc2p/skills/attack_evidence.py",
            "mc2p/skills/attack_evidence_replay.py",
            "mc2p/skills/control_capabilities.py",
            "mc2p/skills/navigation_session_driver.py",
            "mc2p/motion_nav/navigation_session.py",
            "mc2p/motion_nav/known_map_planner.py",
            "mc2p/motion_nav/route_admission.py",
            "mc2p/contracts/action_v1.py",
            "mc2p/contracts/observation_v2.py",
            "mc2p/runtime/async_trace.py",
            "scripts/c1_melee_evidence.py",
            "mc2p/backends/runtime_overlays/mc121_actions/ClientBehaviorExecutor.java",
            "mc2p/backends/runtime_overlays/mc121_observation/ClientEntityIndex.java",
            "mc2p/backends/runtime_overlays/mc121_observation/ClientDamageEventBuffer.java",
            "deployment/fabric-observation-probe/src/main/java/com/mc2p/deployment/mixin/ClientDamagePacketMixin.java",
        }
        self.assertTrue(required <= set(C1_MELEE_CORE_SOURCES))
        for mode in (
            "c1_moving_melee_probe", "c1_melee_jump_probe", "c1_external_motion_probe",
            "c1r_control_frame_probe", "b12a_attack_evidence_probe", "b12b_partial_combat_probe",
        ):
            with self.subTest(mode=mode):
                frozen = frozen_deployment_sources(b03_fixed_route_probe=False, **{mode: True})
                self.assertTrue(required <= frozen.keys(), required - frozen.keys())

    def test_c1b_source_freeze_includes_moving_chain_and_server_fixture(self):
        from scripts.probe_fabric_deployment_observation import (
            C1_MOVING_MELEE_SOURCES, frozen_deployment_sources,
        )
        required = {
            "mc2p/motion_nav/execution_supervisor.py",
            "mc2p/motion_nav/navigation_handoff.py",
            "mc2p/motion_nav/goal_motion.py",
            "mc2p/skills/entity_frame.py",
            "mc2p/skills/gaze_arbiter.py",
            "mc2p/skills/reach.py",
            "mc2p/skills/stand_policy.py",
            "mc2p/skills/target_track.py",
            "mc2p/skills/exploration_decisions.py",
            "mc2p/skills/exploration_step.py",
            "mc2p/skills/interaction_selection.py",
            "mc2p/skills/standoff.py",
            "mc2p/skills/engagement_memory.py",
            "mc2p/skills/melee_strike_driver.py",
            "mc2p/skills/moving_melee_driver.py",
            "scripts/c1_moving_melee_runtime.py",
            "scripts/c1_moving_melee_evidence.py",
            "deployment/fabric-c1-fixture-server/src/main/java/com/mc2p/fixture/C1FixtureServer.java",
        }
        self.assertTrue(required <= set(C1_MOVING_MELEE_SOURCES))
        frozen = frozen_deployment_sources(
            b03_fixed_route_probe=False, c1_moving_melee_probe=True,
        )
        self.assertTrue(required <= set(frozen))

    def test_c1b_cli_is_bounded_and_mutually_exclusive(self):
        script = ROOT / "scripts/probe_fabric_deployment_observation.py"
        invalid = subprocess.run(
            [sys.executable, str(script), "--c1-moving-melee-probe",
             "--c1-melee-jump-probe"], cwd=ROOT, capture_output=True, text=True,
        )
        self.assertNotEqual(invalid.returncode, 0)
        self.assertIn("mutually exclusive", invalid.stderr)
        too_long = subprocess.run(
            [sys.executable, str(script), "--c1-moving-melee-probe",
             "--timeout-seconds", "1201"], cwd=ROOT, capture_output=True, text=True,
        )
        self.assertNotEqual(too_long.returncode, 0)
        self.assertIn("invalid bounded probe configuration", too_long.stderr)

    def test_c1c_source_freeze_and_cli_are_independent(self):
        from scripts.probe_fabric_deployment_observation import (
            C1_EXTERNAL_MOTION_SOURCES, frozen_deployment_sources,
        )
        required = {
            "mc2p/motion_nav/external_motion.py",
            "mc2p/motion_nav/external_motion_recovery.py",
            "mc2p/skills/external_motion_recovery_driver.py",
            "scripts/c1_external_motion_runtime.py",
            "scripts/c1_external_motion_evidence.py",
        }
        self.assertTrue(required <= set(C1_EXTERNAL_MOTION_SOURCES))
        frozen = frozen_deployment_sources(
            b03_fixed_route_probe=False, c1_external_motion_probe=True,
        )
        self.assertTrue(required <= set(frozen))
        script = ROOT / "scripts/probe_fabric_deployment_observation.py"
        invalid = subprocess.run(
            [sys.executable, str(script), "--c1-external-motion-probe",
             "--c1-moving-melee-probe"], cwd=ROOT, capture_output=True, text=True,
        )
        self.assertNotEqual(invalid.returncode, 0)
        self.assertIn("mutually exclusive", invalid.stderr)

    def test_c1r_control_frame_source_freeze_and_cli_require_diagnostics(self):
        from scripts.probe_fabric_deployment_observation import (
            C1R_CONTROL_FRAME_SOURCES, frozen_deployment_sources,
        )
        required = {
            "scripts/c1r_control_frame_runtime.py",
            "mc2p/runtime/player_runtime_v1.py",
            "mc2p/runtime/arbiter_v1.py",
            "mc2p/skills/melee_strike_driver.py",
            "mc2p/backends/runtime_overlays/mc121_diagnostics/ClientControlDiagnostics.java",
        }
        self.assertTrue(required <= set(C1R_CONTROL_FRAME_SOURCES))
        frozen = frozen_deployment_sources(
            b03_fixed_route_probe=False, c1r_control_frame_probe=True,
        )
        self.assertTrue(required <= set(frozen))
        script = ROOT / "scripts/probe_fabric_deployment_observation.py"
        missing_diagnostics = subprocess.run(
            [sys.executable, str(script), "--c1r-control-frame-probe"],
            cwd=ROOT, capture_output=True, text=True,
        )
        self.assertNotEqual(missing_diagnostics.returncode, 0)
        self.assertIn("requires --time-diagnostics", missing_diagnostics.stderr)

    def test_b12a_source_freeze_and_cli_are_independent(self):
        from scripts.probe_fabric_deployment_observation import (
            B12A_ATTACK_EVIDENCE_SOURCES, frozen_deployment_sources,
        )
        required = {
            "scripts/b12_attack_evidence_runtime.py",
            "scripts/b12a_fabric_runtime.py",
            "mc2p/skills/attack_evidence.py",
            "mc2p/skills/attack_evidence_replay.py",
            "mc2p/skills/melee_strike_driver.py",
        }
        self.assertTrue(required <= set(B12A_ATTACK_EVIDENCE_SOURCES))
        frozen = frozen_deployment_sources(
            b03_fixed_route_probe=False,
            b12a_attack_evidence_probe=True,
        )
        self.assertTrue(required <= set(frozen))
        script = ROOT / "scripts/probe_fabric_deployment_observation.py"
        invalid = subprocess.run(
            [sys.executable, str(script), "--b12a-attack-evidence-probe",
             "--c1-moving-melee-probe"],
            cwd=ROOT, capture_output=True, text=True,
        )
        self.assertNotEqual(invalid.returncode, 0)
        self.assertIn("mutually exclusive", invalid.stderr)

    def test_b12b_source_freeze_and_cli_require_control_diagnostics(self):
        from scripts.probe_fabric_deployment_observation import (
            B12B_PARTIAL_COMBAT_SOURCES, frozen_deployment_sources,
        )
        required = {
            "scripts/b12b_partial_combat_runtime.py",
            "mc2p/contracts/action_v1.py",
            "mc2p/runtime/arbiter_v1.py",
            "mc2p/motion_nav/navigation_session.py",
            "mc2p/skills/navigation_session_driver.py",
            "mc2p/skills/engagement_memory.py",
            "mc2p/skills/moving_melee_driver.py",
            "mc2p/skills/melee_strike_driver.py",
        }
        self.assertTrue(required <= set(B12B_PARTIAL_COMBAT_SOURCES))
        frozen = frozen_deployment_sources(
            b03_fixed_route_probe=False,
            b12b_partial_combat_probe=True,
        )
        self.assertTrue(required <= set(frozen))
        script = ROOT / "scripts/probe_fabric_deployment_observation.py"
        missing_diagnostics = subprocess.run(
            [sys.executable, str(script), "--b12b-partial-combat-probe"],
            cwd=ROOT, capture_output=True, text=True,
        )
        self.assertNotEqual(missing_diagnostics.returncode, 0)
        self.assertIn("requires --time-diagnostics", missing_diagnostics.stderr)

    def test_b10_source_freeze_includes_the_receipt_driven_executor(self):
        from scripts.probe_fabric_deployment_observation import (
            B10_GAP_SOLVER_SOURCES,
        )
        self.assertIn("mc2p/motion_nav/motion_candidate.py",
                      B10_GAP_SOLVER_SOURCES)
        self.assertIn("mc2p/motion_nav/navigation_session.py",
                      B10_GAP_SOLVER_SOURCES)
        self.assertIn("mc2p/skills/navigation_session_driver.py",
                      B10_GAP_SOLVER_SOURCES)

    def test_continuous_height_probe_freezes_formal_chain_and_is_exclusive(self):
        from scripts.probe_fabric_deployment_observation import (
            CONTINUOUS_HEIGHT_SOURCES, frozen_deployment_sources,
            minimum_full_matrix_timeout_seconds,
        )
        required = {
            "scripts/continuous_height_runtime.py",
            "tests/sim/manifests/continuous-height-full-matrix.json",
            "mc2p/motion_nav/ground_traversal.py",
            "mc2p/motion_nav/motion_solver.py",
            "mc2p/motion_nav/motion_risk.py",
            "config/motion-navigation/verified-height-transitions-v1.json",
        }
        self.assertTrue(required <= set(CONTINUOUS_HEIGHT_SOURCES))
        frozen = frozen_deployment_sources(
            b03_fixed_route_probe=False,
            continuous_height_probe=True,
        )
        self.assertTrue(required <= set(frozen))
        script = ROOT / "scripts/probe_fabric_deployment_observation.py"
        invalid = subprocess.run(
            [sys.executable, str(script), "--continuous-height-probe",
             "--b10-gap-solver-probe"],
            cwd=ROOT, capture_output=True, text=True,
        )
        self.assertNotEqual(invalid.returncode, 0)
        self.assertIn("mutually exclusive", invalid.stderr)

        missing_parent = subprocess.run(
            [sys.executable, str(script),
             "--continuous-height-full-matrix"],
            cwd=ROOT, capture_output=True, text=True,
        )
        self.assertNotEqual(missing_parent.returncode, 0)
        self.assertIn(
            "requires --continuous-height-probe", missing_parent.stderr,
        )

        self.assertEqual(minimum_full_matrix_timeout_seconds(8), 520)
        undersized = subprocess.run(
            [sys.executable, str(script), "--continuous-height-probe",
             "--continuous-height-full-matrix", "--matrix-shard-index", "0",
             "--matrix-shard-count", "8", "--timeout-seconds", "519"],
            cwd=ROOT, capture_output=True, text=True,
        )
        self.assertNotEqual(undersized.returncode, 0)
        self.assertIn(
            "full matrix timeout is too short for the selected shard",
            undersized.stderr,
        )

    def test_b11_source_freeze_includes_world_change_chain(self):
        from scripts.probe_fabric_deployment_observation import (
            B11_WORLD_CHANGE_SOURCES, frozen_deployment_sources,
        )
        required = {
            "scripts/b11_world_change_runtime.py",
            "mc2p/motion_nav/bridge_planner.py",
            "mc2p/motion_nav/world_interaction.py",
            "mc2p/skills/block_placement_driver.py",
            "mc2p/skills/world_change_navigation_driver.py",
        }
        self.assertTrue(required <= set(B11_WORLD_CHANGE_SOURCES))
        frozen = frozen_deployment_sources(
            b03_fixed_route_probe=False, b11_world_change_probe=True,
        )
        self.assertTrue(required <= set(frozen))
        script = ROOT / "scripts/probe_fabric_deployment_observation.py"
        invalid = subprocess.run(
            [sys.executable, str(script), "--b11-world-change-probe",
             "--b10-gap-solver-probe"],
            cwd=ROOT, capture_output=True, text=True,
        )
        self.assertNotEqual(invalid.returncode, 0)
        self.assertIn("mutually exclusive", invalid.stderr)

    def test_input_buffer_idle_source_is_frozen_for_live_evidence(self):
        from scripts.probe_fabric_deployment_observation import (
            INPUT_BUFFER_IDLE_SOURCES,
            frozen_deployment_sources,
        )
        self.assertEqual(
            INPUT_BUFFER_IDLE_SOURCES,
            ("scripts/input_buffer_idle_runtime.py",),
        )
        frozen = frozen_deployment_sources(
            b03_fixed_route_probe=False,
            input_buffer_idle_probe=True,
        )
        self.assertIn(INPUT_BUFFER_IDLE_SOURCES[0], frozen)

    def setUp(self):
        self.assertTrue((ROOT / "scripts/probe_fabric_deployment_observation.py").is_file(), "independent real-game probe is missing")

    def test_java_probe_routes_negotiated_v3_steps_and_consumes_each_profile_once(self):
        source = (ROOT / "deployment/fabric-observation-probe/src/main/java/com/mc2p/deployment/DeploymentObservationProbe.java").read_text("utf-8")
        self.assertIn("DeploymentStepV3.decode(frame, actionSchemaVersion)", source)
        self.assertIn("executor.configureActionSchema(client, actionSchemaVersion)", source)
        self.assertIn("ClientObservationCollector.collectV3", source)
        self.assertIn("DeploymentSampleEncoder.encode", source)
        encoder = (ROOT / "deployment/fabric-observation-probe/src/main/java/"
                   "com/mc2p/deployment/DeploymentSampleEncoder.java").read_text("utf-8")
        self.assertIn('mc2p.deployment_sample.v2', encoder)
        self.assertIn("observationRequest = ClientObservationRequestV3.navigation()", source)
        self.assertIn("if (!executor.receiptReady()) return;", source)

    def test_client_respawn_is_explicit_and_cannot_be_inherited(self):
        from scripts.fabric_deployment_sandbox import client_environment

        base = {"MC2P_ALLOW_RESPAWN": "1", "mc2p_allow_respawn": "1"}
        arguments = dict(token="a" * 64, server_port=25565, ipc_port=12345)
        with patch("scripts.fabric_deployment_sandbox.SURFACE_NATIVE_LIBRARY") as library:
            library.is_file.return_value = True
            for selection in ({}, {"allow_respawn": False}):
                environment = client_environment(base, **arguments, **selection)
                self.assertNotIn("MC2P_ALLOW_RESPAWN", environment)
                self.assertNotIn("mc2p_allow_respawn", environment)
            self.assertEqual(client_environment(
                base, **arguments, allow_respawn=True,
            )["MC2P_ALLOW_RESPAWN"], "1")
            with self.assertRaisesRegex(ValueError, "respawn.*boolean"):
                client_environment(base, **arguments, allow_respawn=1)

    def test_java_probe_limits_respawn_to_same_connection_and_dimension(self):
        source = (ROOT / "deployment/fabric-observation-probe/src/main/java/"
                  "com/mc2p/deployment/DeploymentObservationProbe.java").read_text("utf-8")
        self.assertIn('allowRespawn = "1".equals(System.getenv("MC2P_ALLOW_RESPAWN"))', source)
        self.assertIn("dimensionKey = client.world.getRegistryKey()", source)
        guard = source.split("private void requireWorld(", 1)[1].split("\n    }", 1)[0]
        self.assertIn("client.getNetworkHandler() != connection || client.world == null || client.player == null", guard)
        self.assertIn("!allowRespawn || !client.world.getRegistryKey().equals(dimensionKey)", guard)
        self.assertEqual(guard.count('throw new IllegalStateException("deployment world/player/connection changed")'), 2)
        self.assertIn("world = client.world; player = client.player;", guard)
        self.assertIn("executor.onPlayerRespawn(client)", guard)
        self.assertIn("instanceof DeathScreen", source)
        self.assertIn("client.player.requestRespawn()", source)
        end_tick = source.split("private void endTick(", 1)[1].split("\n    }", 1)[0]
        self.assertIn('if (!"cancelled".equals(receipt.get("status").getAsString()))\n'
                      '                    receipt.addProperty("status", "pending_confirmation");', end_tick)
        self.assertIn('receipt.addProperty("reason", "player_respawned");', end_tick)

    def test_java_probe_waits_for_screen_and_allowed_input_sample_after_respawn(self):
        source = (ROOT / "deployment/fabric-observation-probe/src/main/java/"
                  "com/mc2p/deployment/DeploymentObservationProbe.java").read_text("utf-8")
        available = source.split("private boolean playerAvailable(", 1)[1].split("\n    }", 1)[0]
        self.assertIn("if (!allowRespawn) return true;", available)
        self.assertIn("return !playerRespawned || client.currentScreen == null;", available)
        start_tick = source.split("private void startTick(", 1)[1].split("\n    }", 1)[0]
        end_tick = source.split("private void endTick(", 1)[1].split("\n    }", 1)[0]
        self.assertLess(start_tick.index("if (!playerAvailable(client)) return;"),
                        start_tick.index("executor.execute("))
        self.assertLess(end_tick.index("if (!playerAvailable(client)) return;"),
                        end_tick.index("ClientObservationCollector.collectV3Diagnostic("))
        self.assertRegex(end_tick, r'(?s)if \(playerRespawned && generation != 0.*?'
                         r'input\.lastSample\(\) == null.*?'
                         r'"disallowed"\.equals\(input\.lastSample\(\)\.state\(\)\).*?return;')

    def test_java_probe_closes_terrain_screen_only_for_live_demo_player_in_loaded_chunk(self):
        source = (ROOT / "deployment/fabric-observation-probe/src/main/java/"
                  "com/mc2p/deployment/DeploymentObservationProbe.java").read_text("utf-8")
        available = source.split("private boolean playerAvailable(", 1)[1].split("\n    }", 1)[0]
        self.assertRegex(available, r"(?s)\{\s*if \(!allowRespawn\) return true;\s*"
                         r"if \(!client\.player\.isAlive\(\)\) \{.*?return false;\s*\}\s*"
                         r"if \(playerRespawned\) dismissHeadlessTerrainScreen\(client\);\s*"
                         r"return !playerRespawned \|\| client\.currentScreen == null;")
        dismiss = source.split("private void dismissHeadlessTerrainScreen(", 1)[1].split("\n    }", 1)[0]
        self.assertRegex(dismiss, r"\{\s*if \(allowRespawn\s*"
                         r"&& client\.currentScreen instanceof DownloadingTerrainScreen\s*"
                         r"&& client\.world != null\s*"
                         r"&& client\.player != null\s*"
                         r"&& client\.player\.isAlive\(\)\s*"
                         r"&& client\.world\.isChunkLoaded\(client\.player\.getChunkPos\(\)\.x,\s*"
                         r"client\.player\.getChunkPos\(\)\.z\)\) \{\s*"
                         r"(?://[^\n]*\n\s*)?client\.setScreen\(null\);\s*\}\s*$")

    def test_java_probe_checks_terrain_screen_and_player_age_before_initial_ready(self):
        source = (ROOT / "deployment/fabric-observation-probe/src/main/java/"
                  "com/mc2p/deployment/DeploymentObservationProbe.java").read_text("utf-8")
        start_tick = source.split("private void startTick(", 1)[1].split("\n    }", 1)[0]
        self.assertRegex(start_tick, r'(?s)if \(!ready\) \{.*?'
                         r'dismissHeadlessTerrainScreen\(client\);\s*'
                         r'if \(client\.currentScreen != null\) \{\s*'
                         r'bootstrap\("waiting_screen:.*?; return;\s*\}\s*'
                         r'if \(client\.player\.age == 0\) \{\s*'
                         r'bootstrap\("waiting_player_tick"\); return;\s*\}.*?ready = true;')

    def test_windowed_respawn_receipt_and_late_cancel_keep_runtime_ready(self):
        from dataclasses import replace

        from mc2p.contracts.action import ActionPriorityV0
        from mc2p.contracts.action_v1 import ActionIntentV1, MovementTickWindowV1, MovementV1
        from mc2p.contracts.behavior import BehaviorProfileV0
        from mc2p.contracts.intent_source import ControlFrameProposalV1, OrderedIntentV1, ordered_intent_id
        from mc2p.contracts.reset import ResetRequestV0
        from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1, RuntimeStateV1
        from scripts.entity_live_demo import DemoSourceTracker, follow_task
        from tests.sim.backend import CalculatorBackend, Scene

        class RespawnBackend(CalculatorBackend):
            def step(self, action, deadline, *, observation_request=None):
                if self.sequence != 1 and action.cancel_request_sequence_id is None:
                    return super().step(action, deadline, observation_request=observation_request)
                self.actions.append(action)
                self.sequence += 1
                self.clock[0] += 50_000_000
                self._client_timing.clear()
                _, _, sample = self._sample_timed_command(None)
                if self.sequence == 2:
                    status, reason = "pending_confirmation", "player_respawned"
                else:
                    status, reason = "cancelled", "cancelled_by_request"
                return self._step_response(action, observation_request, sample,
                                           status=status, reason=reason)

        clock = [100_000_000]
        scene = Scene({(0, 0, 0): "minecraft:stone"}, ((-1, 1), (0, 3), (-1, 1)))
        backend = RespawnBackend(clock, scene, (.5, 1., .5), action_timing_v3=True)
        sources = DemoSourceTracker()
        runtime = PlayerRuntimeV1(backend, sources, clock_ns=lambda: clock[0])
        self.addCleanup(runtime.close)
        deadline = 1_000_000_000
        self.assertTrue(runtime.reset(ResetRequestV0(
            "reset", backend.episode, "entity-demo", 0, deadline,
        )).succeeded)
        task, profile = follow_task(deadline), BehaviorProfileV0()
        incumbent = runtime.step(task, profile, deadline)
        self.assertIsNone(incumbent.report.failure)
        initial_position = backend.state.position
        source = runtime.register_ordered_source("navigation")
        next_tick = runtime.observation.self_state.value.movement_tick_id + 1
        window = MovementTickWindowV1(next_tick, next_tick)
        intent_id = ordered_intent_id(source, 1)
        intent = ActionIntentV1(
            intent_id, source.source_id, backend.episode, runtime.observation.sequence_id, ActionPriorityV0.TASK,
            clock[0], deadline, movement=MovementV1(forward=1), valid_for_ticks=2,
            movement_tick_window=window,
        )
        result = runtime.control_frame(task, profile, deadline, proposals=(ControlFrameProposalV1(
            (OrderedIntentV1(source, 1, intent),),
        ),))

        self.assertIsNone(result.report.failure)
        accepted_action, action = backend.actions
        self.assertEqual(action.first_effect_window, window, result.decision)
        receipt = result.backend_result.receipt
        self.assertEqual(receipt.schema_version, "mc2p.client_action_receipt.v5")
        self.assertEqual((receipt.status, receipt.reason), ("pending_confirmation", "player_respawned"))
        self.assertIsNone(result.transport_fact)
        self.assertIs(runtime.state, RuntimeStateV1.READY)
        self.assertEqual(runtime.observation.sequence_id, 2)
        self.assertEqual(backend.state.position, initial_position)

        sources.release_sources(runtime)
        resolve = runtime._arbiter.resolve

        # Supply an explicit wire cancel so Runtime validates the V5 acknowledgement.
        def resolve_explicit_cancel(*args, **kwargs):
            decision = resolve(*args, **kwargs)
            return replace(decision, action=replace(
                decision.action, cancel_request_sequence_id=accepted_action.request_sequence_id,
            ))

        with patch.object(runtime._arbiter, "resolve", resolve_explicit_cancel):
            result = runtime.step(task, profile, deadline)
        self.assertEqual(backend.actions[-1].cancel_request_sequence_id, accepted_action.request_sequence_id)
        self.assertIsNone(result.report.failure)
        self.assertEqual(result.backend_result.receipt.status, "cancelled")
        self.assertIs(runtime.state, RuntimeStateV1.READY)
        self.assertEqual(runtime.observation.sequence_id, 3)

    def test_formal_timeout_is_forwarded_to_one_fixed_client_deadline(self):
        java = (ROOT / (
            "deployment/fabric-observation-probe/src/main/java/com/mc2p/deployment/"
            "DeploymentObservationProbe.java"
        )).read_text("utf-8")
        python = (ROOT / "scripts/probe_fabric_deployment_observation.py").read_text(
            "utf-8"
        )

        self.assertIn('durationMillis("MC2P_SESSION_TIMEOUT_MILLIS")', java)
        self.assertIn("deadline = Math.addExact(", java)
        self.assertIn("System.nanoTime(),", java)
        self.assertIn("Math.multiplyExact(value, 1_000_000L)", java)
        self.assertNotIn("90_000_000_000L", java)
        self.assertNotIn("deadline = System.nanoTime() + 30_000_000_000L", java)
        self.assertIn("session_timeout_seconds=timeout", python)

    def test_observation_pipeline_diagnostics_keep_stage_owners_separate(self):
        from types import SimpleNamespace
        from scripts.probe_fabric_deployment_observation import observation_pipeline_diagnostics
        from tests.deployment_fixtures import backend_peer, sample_value
        from mc2p.contracts.reset import ResetRequestV0
        from tests.test_deployment_python_transport import deadline

        java = (ROOT / (
            "deployment/fabric-observation-probe/src/main/java/com/mc2p/deployment/"
            "DeploymentObservationProbe.java"
        )).read_text("utf-8")
        surface = (ROOT / (
            "mc2p/backends/runtime_overlays/mc121_surface/com/mc2p/surface/"
            "SurfaceSensor.java"
        )).read_text("utf-8")
        self.assertIn("collectV3Diagnostic", java)
        self.assertIn("SurfacePerception.diagnostics()", java)
        for name in ("block_read_ns", "surface_pack_ns", "surface_compute_ns", "air_query_ns"):
            self.assertIn(name, surface)
        from mc2p.backends.fabric_behavior import _JVM_PIPELINE_COUNTERS
        self.assertIn("air_query_ns", _JVM_PIPELINE_COUNTERS)

        with backend_peer([sample_value()]) as (backend, _, _):
            reset = backend.reset(ResetRequestV0(
                "reset", "ep", "remote-session", 0, deadline(),
            ))
            self.assertTrue(reset.succeeded, reset.failure)
            row = observation_pipeline_diagnostics(None, backend)

            runtime = SimpleNamespace(
                last_navigation_ingest_ns=17,
                observation=SimpleNamespace(
                    perception=SimpleNamespace(
                        value=SimpleNamespace(blocks=(object(), object(), object())),
                    ),
                ),
            )
            runtime_row = observation_pipeline_diagnostics(runtime, backend)

        self.assertEqual(row["schema_version"], "mc2p.observation-pipeline-diagnostics.v1")
        self.assertEqual(row["payload_bytes"], len(json.dumps(
            sample_value(), allow_nan=False, separators=(",", ":"),
        ).encode("utf-8")))
        self.assertGreaterEqual(row["json_decode_ns"], 0)
        self.assertGreaterEqual(row["typed_decode_ns"], 0)
        self.assertGreaterEqual(row["snapshot_build_ns"], 0)
        self.assertIsNone(row["navigation_ingest_ns"])
        self.assertEqual(runtime_row["visible_block_count"], 3)
        self.assertEqual(runtime_row["navigation_ingest_ns"], 17)
        script = (ROOT / "scripts/probe_fabric_deployment_observation.py").read_text("utf-8")
        self.assertIn("if c1_probe and time_diagnostics:\n                        trace = _RuntimeDiagnosticsTrace", script)
        self.assertIn("observation_pipeline=observation_pipeline_diagnostics(runtime, backend)", script)

    def test_observation_pipeline_summary_keeps_counts_and_percentiles(self):
        from scripts.probe_fabric_deployment_observation import summarize_observation_pipeline

        rows = [{
            "observation_pipeline": {
                "schema_version": "mc2p.observation-pipeline-diagnostics.v1",
                "payload_bytes": value * 100,
                "transport_payload_bytes": value * 110,
                "json_decode_ns": value * 10,
                "typed_decode_ns": value * 20,
                "snapshot_build_ns": value * 30,
                "navigation_ingest_ns": value * 40,
                "visible_block_count": value * 8,
                "jvm": {
                    "block_read_ns": value,
                    "surface_pack_ns": value * 2,
                    "surface_compute_ns": value * 3,
                    "block_read_count": value * 4,
                    "store_record_count": value * 5,
                    "packed_block_count": value * 6,
                    "packed_box_count": value * 7,
                },
            },
        } for value in range(1, 101)]
        summary = summarize_observation_pipeline(rows)
        self.assertEqual(summary["schema_version"], "mc2p.observation-pipeline-report.v1")
        self.assertEqual(summary["frame_count"], 100)
        self.assertEqual(summary["metrics"]["block_read_ns"], {
            "p50": 50, "p95": 95, "p99": 99, "maximum": 100,
        })
        self.assertEqual(summary["metrics"]["packed_block_count"]["maximum"], 600)
        self.assertEqual(summary["metrics"]["visible_block_count"]["p95"], 760)

    def test_formal_probe_has_one_surface_depth_sensor_path(self):
        from scripts.probe_fabric_deployment_observation import (
            B03_SOURCES,
            DEPLOYMENT_BASE_SOURCES,
        )
        block_source = (ROOT / (
            "mc2p/backends/runtime_overlays/mc121_observation/"
            "ClientBlockObservationV3.java"
        )).read_text("utf-8")
        entry_source = (ROOT / (
            "deployment/fabric-observation-probe/src/main/java/"
            "com/mc2p/deployment/DeploymentObservationProbe.java"
        )).read_text("utf-8")
        build_source = (ROOT / "deployment/fabric-observation-probe/build.gradle").read_text("utf-8")
        collector_source = (ROOT / (
            "mc2p/backends/runtime_overlays/mc121_observation/"
            "ClientObservationCollector.java"
        )).read_text("utf-8")
        self.assertNotIn("MC2P_SURFACE_PERCEPTION", block_source)
        self.assertNotIn("FIRST_HIT_RAY", block_source)
        self.assertNotIn("legacyFirstHitPositions", block_source)
        self.assertIn("SurfacePerception.install()", entry_source)
        self.assertIn("mc121_surface", build_source)
        for retired in ("LEGACY_RAY", "collectBlockRay", "legacyFirstHitPositions", "block_rays"):
            self.assertNotIn(retired, collector_source)
        self.assertTrue({
            "scripts/process_tree.py",
            "scripts/formal_observation_v3_evidence.py",
            "scripts/formal_observation_v3_trace.py",
            "scripts/fabric_runtime_smoke_evidence.py",
        } <= set(DEPLOYMENT_BASE_SOURCES))
        self.assertIn("mc2p/motion_nav/observed_block_adapter.py", B03_SOURCES)

    def test_python_probe_constructs_fabric_backend_in_explicit_v3_mode(self):
        from mc2p.contracts.observation_request_v3 import OBSERVATION_V3
        from scripts.probe_fabric_deployment_observation import create_deployment_backend
        with patch("scripts.probe_fabric_deployment_observation.FabricBehaviorBackendV1") as backend:
            result = create_deployment_backend("transport", "identity", "a" * 64, 25597)
        self.assertIs(result, backend.return_value)
        self.assertEqual(backend.call_args.kwargs["observation_schema_version"], OBSERVATION_V3)

    def test_time_diagnostic_runtime_trace_captures_close_release_sample(self):
        from tempfile import TemporaryDirectory
        from scripts import probe_fabric_deployment_observation as probe
        from scripts.fabric_visibility_scenario import CloseDiagnosticsTrace
        from mc2p.runtime.trace import JsonlTraceWriterV0

        with TemporaryDirectory(prefix="mc2p-runtime-trace-") as directory:
            root = Path(directory)
            backend = object()
            trace = probe._runtime_trace(root, backend, capture_close_diagnostics=True)
            self.assertIsInstance(trace, CloseDiagnosticsTrace)
            trace.close()

            plain_root = root / "plain"
            plain_root.mkdir()
            plain = probe._runtime_trace(plain_root, backend, capture_close_diagnostics=False)
            self.assertIsInstance(plain, JsonlTraceWriterV0)
            plain.close()

        self.assertTrue(probe._captures_close_diagnostics(
            {"continuous_height"}, time_diagnostics=True,
        ))
        self.assertTrue(probe._captures_close_diagnostics(
            {"d165_material_physics"}, time_diagnostics=True,
        ))

    def test_material_probe_exports_reset_observation_pipeline(self):
        from tempfile import TemporaryDirectory
        from types import SimpleNamespace

        from scripts import d165_material_trajectories as materials
        from scripts import probe_fabric_deployment_observation as probe

        observation = SimpleNamespace(episode_id="material-episode", sequence_id=0)
        runtime = SimpleNamespace(observation=observation, last_navigation_ingest_ns=8)
        backend = SimpleNamespace(last_diagnostics={"client_tick": 17},
                                  last_observation_timing={"transport_payload_bytes": 123})
        frame = SimpleNamespace(body=SimpleNamespace(position=(0.5, 64.0, 0.5)))

        with TemporaryDirectory(prefix="mc2p-material-diagnostics-") as directory:
            root = Path(directory)
            with patch.object(materials, "NavigationObservationAdapter") as adapter, \
                    patch.object(materials, "fixture", return_value=([], [])):
                adapter.return_value.ingest.return_value = frame
                materials.run(
                    runtime, observation.episode_id, root, 1_000_000_000,
                    command_writer=lambda _commands: None,
                    record_diagnostic=lambda rows: probe._record_observation_diagnostic(
                        rows, root, runtime, backend,
                    ),
                )
            report = probe.export_observation_pipeline_evidence(root)

        self.assertEqual(report["frame_count"], 1)
        self.assertEqual(report["metrics"]["transport_payload_bytes"]["p50"], 123)

    def test_async_close_diagnostics_accepts_projected_runtime_records(self):
        from dataclasses import dataclass
        from tempfile import TemporaryDirectory
        from types import SimpleNamespace

        from mc2p.runtime.async_trace import AsyncTraceCloseStatus
        from scripts.fabric_visibility_scenario import CloseDiagnosticsTrace

        @dataclass(frozen=True)
        class Observation:
            episode_id: str
            sequence_id: int

        @dataclass(frozen=True)
        class Result:
            observation: Observation | None

        with TemporaryDirectory(prefix="mc2p-async-close-diagnostics-") as directory:
            root = Path(directory)
            trace = CloseDiagnosticsTrace(
                root, SimpleNamespace(last_diagnostics={"movement_tick": 17}),
                async_delivery=True,
            )
            trace.write("reset", {"result": Result(Observation("episode", 0))})
            trace.write("step", {"backend_result": Result(Observation("episode", 1))})
            trace.write(
                "close_release",
                {"backend_result": Result(Observation("episode", 2))},
            )

            result = trace.close()

            self.assertIs(result.status, AsyncTraceCloseStatus.SEALED)
            records = [json.loads(row) for row in (root / "trace.jsonl").read_text(
                "utf-8",
            ).splitlines()]
            self.assertEqual(
                [record["record_type"] for record in records],
                ["reset", "step", "close_release", "trace_delivery_summary"],
            )
            self.assertEqual(
                records[2]["payload"]["backend_result"]["observation"],
                {"episode_id": "episode", "sequence_id": 2},
            )
            diagnostics = [json.loads(row) for row in (
                root / "diagnostics.jsonl"
            ).read_text("utf-8").splitlines()]
            self.assertEqual(diagnostics, [{
                "diagnostics": {"movement_tick": 17},
                "episode_id": "episode",
                "observation_sequence_id": 2,
            }])

    def test_async_close_diagnostics_survives_real_runtime_backend_close(self):
        import threading
        from tempfile import TemporaryDirectory

        from mc2p.contracts.reset import ResetRequestV0
        from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
        from mc2p.runtime.trace import JsonlTraceWriterV0
        from scripts.probe_fabric_deployment_observation import _runtime_trace
        from tests.test_player_runtime_v1 import Backend

        backend_closed = threading.Event()
        caller_thread = threading.get_ident()
        reads = []

        class ClearingBackend(Backend):
            def __init__(self):
                super().__init__()
                self.diagnostics = {"client_tick": 17, "nested": {"value": 3}}

            @property
            def last_diagnostics(self):
                reads.append(threading.get_ident())
                return self.diagnostics

            def close(self):
                super().close()
                self.diagnostics["nested"]["value"] = 99
                self.diagnostics = None
                backend_closed.set()

        original_write = JsonlTraceWriterV0.write_projected

        def write_after_backend_close(sink, kind, payload):
            if kind == "close_release":
                if not backend_closed.wait(2):
                    raise TimeoutError("Runtime did not close backend before draining trace")
            original_write(sink, kind, payload)

        with TemporaryDirectory(prefix="mc2p-real-close-diagnostics-") as directory:
            root = Path(directory)
            backend = ClearingBackend()
            trace = _runtime_trace(
                root, backend, capture_close_diagnostics=True, async_delivery=True,
            )
            runtime = PlayerRuntimeV1(backend, trace, clock_ns=lambda: 10)
            with patch.object(JsonlTraceWriterV0, "write_projected", write_after_backend_close):
                self.assertTrue(runtime.reset(
                    ResetRequestV0("reset", "episode", "remote-session", 0, 100),
                ).succeeded)
                runtime.close()
            self.assertEqual(runtime.cleanup_failures, ())
            self.assertIsNone(backend.last_diagnostics)
            records = [json.loads(line) for line in (root / "trace.jsonl").read_text(
                "utf-8",
            ).splitlines()]
            diagnostics = [json.loads(line) for line in (root / "diagnostics.jsonl").read_text(
                "utf-8",
            ).splitlines()]
            close_records = [r for r in records if r["record_type"] == "close_release"]
            self.assertEqual(len(diagnostics), len(close_records))
            self.assertEqual(diagnostics, [{
                "episode_id": "episode", "observation_sequence_id": 1,
                "diagnostics": {"client_tick": 17, "nested": {"value": 3}},
            }])
            self.assertEqual(set(close_records[0]["payload"]), {"action", "backend_result"})
            self.assertEqual(set(reads), {caller_thread})

    def test_async_close_diagnostics_are_not_written_for_rejected_record(self):
        import threading
        from tempfile import TemporaryDirectory
        from types import SimpleNamespace

        from mc2p.runtime.async_trace import BoundedAsyncTraceWriter
        from mc2p.runtime.trace import JsonlTraceWriterV0
        from scripts.probe_fabric_deployment_observation import _runtime_trace

        entered, release = threading.Event(), threading.Event()
        original_write = JsonlTraceWriterV0.write_projected

        def blocked_write(sink, kind, payload):
            if kind == "reset":
                entered.set()
                if not release.wait(2):
                    raise TimeoutError("test did not release trace writer")
            original_write(sink, kind, payload)

        def small_queue(sink, *, capacity):
            return BoundedAsyncTraceWriter(sink, capacity=1)

        with TemporaryDirectory(prefix="mc2p-rejected-close-diagnostics-") as directory:
            root = Path(directory)
            with patch("mc2p.runtime.async_trace.BoundedAsyncTraceWriter", small_queue), \
                    patch.object(JsonlTraceWriterV0, "write_projected", blocked_write):
                trace = _runtime_trace(
                    root, SimpleNamespace(last_diagnostics={"client_tick": 17}),
                    capture_close_diagnostics=True, async_delivery=True,
                )
                try:
                    trace.write("reset", {})
                    self.assertTrue(entered.wait(1))
                    trace.write("step", {})
                    trace.write("close_release", {"backend_result": {
                        "observation": {"episode_id": "episode", "sequence_id": 2},
                    }})
                    self.assertEqual(trace.stats.dropped_records, 1)
                    self.assertFalse((root / "diagnostics.jsonl").exists())
                finally:
                    release.set()
                    result = trace.close()
            self.assertTrue(result.sealed)
            self.assertEqual((result.accepted, result.written, result.rejected_before_accept), (2, 2, 1))
            records = [json.loads(line) for line in (root / "trace.jsonl").read_text(
                "utf-8",
            ).splitlines()]
            self.assertEqual([r["record_type"] for r in records], ["reset", "step", "trace_delivery_summary"])
            self.assertFalse((root / "diagnostics.jsonl").exists())

    def test_async_close_diagnostics_are_not_written_when_trace_write_fails(self):
        from tempfile import TemporaryDirectory
        from types import SimpleNamespace

        from mc2p.runtime.trace import JsonlTraceWriterV0
        from scripts.probe_fabric_deployment_observation import _runtime_trace

        with TemporaryDirectory(prefix="mc2p-failed-close-diagnostics-") as directory:
            root = Path(directory)
            trace = _runtime_trace(
                root, SimpleNamespace(last_diagnostics={"client_tick": 17}),
                capture_close_diagnostics=True, async_delivery=True,
            )
            with patch.object(JsonlTraceWriterV0, "write_projected", side_effect=OSError("disk full")):
                trace.write("close_release", {"backend_result": {
                    "observation": {"episode_id": "episode", "sequence_id": 1},
                }})
                result = trace.close()
            self.assertFalse(result.sealed)
            self.assertEqual(result.accepted_indeterminate, 1)
            self.assertEqual(result.cleanup_failure.stage, "sink_write")
            self.assertEqual((root / "trace.jsonl").read_text("utf-8"), "")
            self.assertFalse((root / "diagnostics.jsonl").exists())

    def test_async_close_diagnostics_preserves_record_when_observation_is_missing(self):
        from tempfile import TemporaryDirectory
        from types import SimpleNamespace

        from mc2p.runtime.async_trace import AsyncTraceCloseStatus
        from scripts.fabric_visibility_scenario import CloseDiagnosticsTrace

        with TemporaryDirectory(prefix="mc2p-async-close-missing-") as directory:
            root = Path(directory)
            trace = CloseDiagnosticsTrace(
                root, SimpleNamespace(last_diagnostics={"movement_tick": 17}),
                async_delivery=True,
            )
            trace.write("close_release", {"backend_result": {}})

            result = trace.close()

            self.assertIs(result.status, AsyncTraceCloseStatus.SEALED)
            records = [json.loads(row) for row in (root / "trace.jsonl").read_text(
                "utf-8",
            ).splitlines()]
            self.assertEqual(records[0]["record_type"], "close_release")
            self.assertFalse((root / "diagnostics.jsonl").exists())

    def test_segmented_c1_trace_captures_diagnostics_for_every_formal_observation(self):
        import json
        from tempfile import TemporaryDirectory
        from types import SimpleNamespace
        from scripts import probe_fabric_deployment_observation as probe

        class Trace:
            def __init__(self):
                self.writes = []
                self.closed = False
                self.stats = "stats"

            def write(self, kind, payload):
                self.writes.append((kind, payload))

            def close(self):
                self.closed = True

        backend = SimpleNamespace(last_diagnostics={"client_tick": 7})
        observation = SimpleNamespace(episode_id="episode", sequence_id=3)
        with TemporaryDirectory(prefix="mc2p-c1-diagnostics-") as directory:
            delegate = Trace()
            trace = probe._RuntimeDiagnosticsTrace(Path(directory), backend, delegate)
            trace.write("step", {"backend_result": SimpleNamespace(observation=observation)})
            trace.close()
            rows = [json.loads(line) for line in
                    (Path(directory) / "diagnostics.jsonl").read_text("utf-8").splitlines()]
        self.assertEqual(delegate.writes[0][0], "step")
        self.assertTrue(delegate.closed)
        self.assertEqual(trace.stats, "stats")
        self.assertEqual(rows, [{
            "diagnostics": {"client_tick": 7},
            "episode_id": "episode",
            "observation_sequence_id": 3,
        }])

    def test_runtime_diagnostics_disk_wait_does_not_block_control_trace(self):
        import threading
        import time
        from tempfile import TemporaryDirectory
        from types import SimpleNamespace
        from unittest.mock import patch
        from scripts import probe_fabric_deployment_observation as probe

        class Trace:
            stats = "stats"
            def write(self, kind, payload): pass
            def close(self): pass

        started = threading.Event()
        release = threading.Event()
        original = probe._DiagnosticsJsonlSink.write

        def delayed_write(sink, kind, payload):
            if kind == "diagnostics":
                started.set()
                if not release.wait(5):
                    raise TimeoutError("diagnostics test sink remained blocked")
            return original(sink, kind, payload)

        backend = SimpleNamespace(last_diagnostics={"client_tick": 7})
        observation = SimpleNamespace(episode_id="episode", sequence_id=3)
        with TemporaryDirectory(prefix="mc2p-c1-diagnostics-async-") as directory, \
                patch.object(probe._DiagnosticsJsonlSink, "write", new=delayed_write):
            trace = probe._RuntimeDiagnosticsTrace(Path(directory), backend, Trace())
            started_at = time.perf_counter_ns()
            trace.write("step", {"backend_result": SimpleNamespace(observation=observation)})
            elapsed_ns = time.perf_counter_ns() - started_at
            self.assertTrue(started.wait(1))
            self.assertLess(elapsed_ns, 50_000_000)
            release.set()
            trace.close()

    def test_diagnostic_trace_does_not_hide_a_failed_reset_without_observation(self):
        from tempfile import TemporaryDirectory
        from types import SimpleNamespace
        from scripts import probe_fabric_deployment_observation as probe

        class Trace:
            stats = "stats"
            def __init__(self): self.writes = []
            def write(self, kind, payload): self.writes.append((kind, payload))
            def close(self): pass

        with TemporaryDirectory(prefix="mc2p-c1-failed-reset-") as directory:
            delegate = Trace()
            trace = probe._RuntimeDiagnosticsTrace(
                Path(directory), SimpleNamespace(last_diagnostics={}), delegate,
            )
            trace.write("reset", {"result": SimpleNamespace(observation=None)})
            self.assertEqual(delegate.writes[0][0], "reset")
            self.assertFalse((Path(directory) / "diagnostics.jsonl").exists())

    def test_collector_keeps_damage_clock_unknown_until_movement_clock_exists(self):
        source = (ROOT / (
            "mc2p/backends/runtime_overlays/mc121_observation/"
            "ClientObservationCollector.java"
        )).read_text("utf-8")
        before_sample, after_sample = source.split("if (inputSample == null) {", 1)
        null_branch, live_branch = after_sample.split("} else {", 1)

        self.assertNotIn('addProperty("hurt_animation_ticks"', before_sample[-500:])
        self.assertIn('add("hurt_animation_ticks", JsonNull.INSTANCE)', null_branch)
        self.assertIn('add("movement_tick_id", JsonNull.INSTANCE)', null_branch)
        self.assertIn('addProperty("hurt_animation_ticks", player.hurtTime)', live_branch[:500])
        self.assertIn('addProperty("movement_tick_id", inputSample.movementTickId())', live_branch[:500])

    def test_collector_reports_current_pose_eye_height(self):
        source = (ROOT / (
            "mc2p/backends/runtime_overlays/mc121_observation/"
            "ClientObservationCollector.java"
        )).read_text("utf-8")

        self.assertIn('"eye_height_blocks"', source)
        self.assertIn("getCameraPosVec(1.0f).y - player.getY()", source)

    def test_time_report_write_failure_cannot_replace_an_active_runtime_failure(self):
        from tempfile import TemporaryDirectory
        from scripts import probe_fabric_deployment_observation as probe
        self.assertTrue(callable(getattr(probe, "collect_time_evidence", None)), "exception-isolated diagnostic owner is missing")
        with TemporaryDirectory(prefix="mc2p-time-write-failure-") as directory:
            root = Path(directory)
            # A real directory at the report target makes atomic replacement fail on the filesystem.
            (root / "time-report.json").mkdir()
            try:
                try:
                    raise TimeoutError("original action timeout")
                finally:
                    check, diagnostic_failure = probe.collect_time_evidence(root, enabled=True)
            except TimeoutError as error:
                self.assertEqual(str(error), "original action timeout")
            else:
                self.fail("original Runtime failure disappeared")
            self.assertFalse(check["passed"])
            self.assertEqual(diagnostic_failure["stage"], "time_evidence_export")
            self.assertIn(diagnostic_failure["type"], {"PermissionError", "IsADirectoryError"})
            self.assertTrue((root / "time-report.json").is_dir())

    def test_failed_graceful_stop_still_terminates_the_registered_process(self):
        from scripts.probe_fabric_deployment_observation import _stop
        from mc2p.backends.deployment_transport import ClientProcessIdentity
        child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"], stdin=subprocess.PIPE)
        identity = ClientProcessIdentity(child.pid, psutil.Process(child.pid).create_time())
        try:
            # Inject only the OS pipe fault, retaining real process identity and termination.
            with patch.object(child.stdin, "write", side_effect=BrokenPipeError("fixture")):
                try:
                    result = _stop(child, identity, server=True)
                except BrokenPipeError:
                    self.fail("graceful-stop pipe failure bypassed registered process cleanup")
            self.assertIsNotNone(child.poll())
            self.assertFalse(result["passed"])
            self.assertFalse(result["graceful"])
            self.assertEqual(len(result['errors']), 1)
            self.assertEqual(result['errors'][0]['stage'], 'graceful_stop')
            self.assertEqual(result['errors'][0]['type'], 'BrokenPipeError')
            self.assertIn('BrokenPipeError: fixture', result['errors'][0]['traceback'])
            self.assertEqual(result["cleanup"]["surviving"], [])
            self.assertTrue(child.stdin.closed)
        finally:
            if child.poll() is None:
                child.terminate()
            child.wait(timeout=3)
            child.stdin.close()

    def test_runtime_close_failure_does_not_skip_listener_or_process_cleanup(self):
        from scripts import probe_fabric_deployment_observation as probe
        from mc2p.backends.deployment_transport import ClientProcessIdentity, DeploymentTransport
        self.assertTrue(callable(getattr(probe, "_close_client", None)), "exception-safe client owner cleanup is missing")
        transport = DeploymentTransport()
        port = transport.port
        child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"], stdin=subprocess.PIPE)
        identity = ClientProcessIdentity(child.pid, psutil.Process(child.pid).create_time())
        class BrokenRuntime:
            cleanup_failures = ()
            def close(self):
                # Model an interrupt while the runtime releases its backend/trace.
                raise KeyboardInterrupt()
        try:
            # An exited process permits an immediate wait; owner cleanup must
            # still seal the real listener after the earlier runtime fault.
            child.terminate()
            child.wait(timeout=3)
            cleanup, failures = probe._close_client(BrokenRuntime(), None, transport, child, identity)
            self.assertTrue(transport.closed)
            self.assertTrue(probe.port_free(port))
            self.assertIsNotNone(child.poll())
            self.assertEqual(len(failures), 1)
            self.assertEqual(failures[0]['stage'], 'runtime_close')
            self.assertEqual(failures[0]['type'], 'KeyboardInterrupt')
            self.assertIn('KeyboardInterrupt', failures[0]['traceback'])
            self.assertEqual(cleanup["cleanup"]["surviving"], [])
            self.assertTrue(child.stdin.closed)
        finally:
            transport.close()
            if child.poll() is None: child.terminate()
            child.wait(timeout=3)
            child.stdin.close()

    @unittest.skipUnless(sys.platform == "win32", "owned Popen handle fallback is Windows-specific")
    def test_registration_failure_uses_owned_process_handle_and_remains_failed(self):
        from scripts.probe_fabric_deployment_observation import _stop
        child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"], stdin=subprocess.PIPE)
        try:
            try:
                result = _stop(child, None)
            except (AttributeError, TypeError):
                self.fail("registration failure left the owned process alive")
            self.assertIsNotNone(child.poll())
            self.assertFalse(result["passed"])
            self.assertEqual(result["errors"][0]["stage"], "identity_registration")
            self.assertTrue(child.stdin.closed)
        finally:
            if child.poll() is None: child.terminate()
            child.wait(timeout=3)
            child.stdin.close()

    def test_os_identity_requires_distinct_processes_and_both_socket_directions(self):
        from scripts.probe_fabric_deployment_observation import validate_connection_evidence
        evidence = dict(server_identity={"pid": 101, "create_time": 1000.0},
            client_identity={"pid": 102, "create_time": 1001.0},
            peer_proof={"pid": 102, "create_time": 1001.0, "controller_address": ["127.0.0.1", 8140],
                        "client_address": ["127.0.0.1", 61001]},
            server_listener=["127.0.0.1", 25597],
            client_game_connection={"local": ["127.0.0.1", 61002], "remote": ["127.0.0.1", 25597]},
            server_game_connection={"local": ["127.0.0.1", 25597], "remote": ["127.0.0.1", 61002]})
        self.assertTrue(validate_connection_evidence(evidence, server_port=25597, ipc_port=8140))
        for mutate in (
            lambda value: value["client_identity"].update(pid=101),
            lambda value: value["peer_proof"].update(create_time=1001.001),
            lambda value: value["client_game_connection"].update(remote=["192.168.1.1", 25597]),
            lambda value: value["server_game_connection"].update(remote=["127.0.0.1", 61003]),
            lambda value: value.update(server_listener=["0.0.0.0", 25597]),
        ):
            changed = deepcopy(evidence)
            mutate(changed)
            self.assertFalse(validate_connection_evidence(changed, server_port=25597, ipc_port=8140))

    def test_parent_failure_or_missing_worker_evidence_cannot_be_promoted(self):
        from scripts.probe_fabric_deployment_observation import finalize_result
        from scripts.bounded_process import BoundedProcessResultV0
        supervision = BoundedProcessResultV0(0, None, (), True, ())
        worker = dict(status="passed", primary_failure=None, cleanup_failures=[],
                      checks=[{"name": "fixture", "passed": True}])
        self.assertEqual(finalize_result(worker, supervision, True)["status"], "passed")
        for changed, parent, ports in (
            ({**worker, "checks": []}, supervision, True),
            ({**worker, "checks": [{"name": "fixture", "passed": "true"}]}, supervision, True),
            ({**worker, "primary_failure": "kept"}, supervision, True),
            ({**worker, "cleanup_failures": ["kept"]}, supervision, True),
            (worker, BoundedProcessResultV0(1, None, (), True, ()), True),
            (worker, BoundedProcessResultV0(0, "watchdog", (), True, ()), True),
            (worker, BoundedProcessResultV0(0, None, ("survivor",), False, ()), True),
            (worker, supervision, False),
        ):
            self.assertEqual(finalize_result(changed, parent, ports)["status"], "failed")

        cleanup_only = finalize_result(
            {**worker, "cleanup_failures": [{"stage": "fixture_cleanup"}]},
            supervision,
            True,
        )
        self.assertIsNone(cleanup_only["primary_failure"])
        self.assertEqual(
            cleanup_only["cleanup_failures"],
            [{"stage": "fixture_cleanup"}],
        )

    def test_formal_trace_requires_real_association_and_zero_image_diagnostics(self):
        from scripts.probe_fabric_deployment_observation import evaluate_trace
        from tests.fabric_runtime_fixtures import trace_evidence
        from tests.deployment_fixtures import sample_value
        records, _ = trace_evidence()
        for record in records:
            if record["record_type"] == "reset":
                observation = record["payload"]["result"]["observation"]
            elif record["record_type"] == "step":
                observation = record["payload"]["backend_result"]["observation"]
            else:
                continue
            i = observation["sequence_id"]
            observation["source_backend"] = "fabric"
            observation["client_sample"].update(started_at_monotonic_ns=9000 + 100 * i, completed_at_monotonic_ns=9010 + 100 * i)
            observation.update(request_started_at_monotonic_ns=10 + 100 * i, received_at_monotonic_ns=20 + 100 * i)
        rows = [dict(episode_id="episode", observation_sequence_id=i, diagnostics=sample_value(i)["diagnostics"]) for i in range(29)]
        for i, row in enumerate(rows):
            row["diagnostics"]["gui_render_attempts"] = 0 if i < 20 else 3
        self.assertTrue(all(item["passed"] for item in evaluate_trace(records, rows, server_port=25599)))
        shared_render_attempt = deepcopy(rows)
        shared_render_attempt[10]["diagnostics"]["world_render_attempts"] = (
            shared_render_attempt[9]["diagnostics"]["world_render_attempts"]
        )
        self.assertTrue(all(item["passed"] for item in evaluate_trace(
            records, shared_render_attempt, server_port=25599,
        )))
        v3_records = deepcopy(records)
        for record in v3_records:
            if record["record_type"] != "step":
                continue
            receipt = record["payload"]["backend_result"]["receipt"]
            receipt["schema_version"] = "mc2p.client_action_receipt.v3"
            receipt["input_applications"] = []
        self.assertTrue(all(item["passed"] for item in evaluate_trace(
            v3_records, rows, server_port=25599,
        )))
        try:
            shorter = evaluate_trace(records[:-2], rows[:-1], server_port=25599, expected_steps=27)
        except TypeError:
            self.fail("trace audit cannot validate a bounded container lifecycle length")
        self.assertTrue(all(item["passed"] for item in shorter))
        self.assertFalse(all(item["passed"] for item in evaluate_trace(records[:-2], rows[:-1], server_port=25599)))
        self.assertFalse(all(item["passed"] for item in evaluate_trace(
            records, rows, server_port=25599, expected_steps=601,
        )))
        for count in (True, 0, 8001, 27.0):
            with self.assertRaises(ValueError):
                evaluate_trace(records, rows, server_port=25599, expected_steps=count)
        for mutate in (
            lambda trace, diag: diag[1]["diagnostics"].update(framebuffer_capture_attempts=1),
            lambda trace, diag: diag[1]["diagnostics"].update(window_visible=True),
            lambda trace, diag: diag[1]["diagnostics"].update(has_integrated_server=True),
            lambda trace, diag: diag[1]["diagnostics"].update(client_tick=100),
            lambda trace, diag: [row["diagnostics"].update(world_render_attempts=0) for row in diag],
            lambda trace, diag: [row["diagnostics"].update(gui_render_attempts=0) for row in diag],
            lambda trace, diag: [row["diagnostics"].update(gui_render_attempts=1) for row in diag],
            lambda trace, diag: [row["diagnostics"].update(world_render_attempts=-100.5+i, gui_render_attempts=True)
                                 for i, row in enumerate(diag)],
            lambda trace, diag: diag[1].update(observation_sequence_id=0),
            lambda trace, diag: trace[2]["payload"]["backend_result"]["receipt"].update(episode_id="wrong"),
            lambda trace, diag: trace[2]["payload"]["backend_result"]["observation"].update(pov="forbidden"),
            lambda trace, diag: trace[2]["payload"]["backend_result"]["observation"]["client_sample"].update(clock_id="foreign"),
            lambda trace, diag: trace.pop(),
        ):
            trace, diag = deepcopy(records), deepcopy(rows)
            mutate(trace, diag)
            self.assertFalse(all(item["passed"] for item in evaluate_trace(trace, diag, server_port=25599)))
