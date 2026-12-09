from __future__ import annotations

import argparse
from contextlib import redirect_stderr
from dataclasses import replace
import io
import json
import math
import os
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import LookV1, MineBlockV1, MovementV1, SelectHotbarV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.terrain_change_planner import TerrainChangePolicy, terrain_change_preset
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from scripts.exploration_fabric_cli import add_exploration_arguments, configure_exploration
from scripts import run_action_continuity_fabric
from tests.motion_nav.test_d156_terrain_change_phase1 import (
    CONFIG, _InlineExplorationWorker, _world_from_solids,
)
from tests.motion_nav.test_d156_terrain_change_phase2 import _VisionPlacementBackend
from tests.motion_nav.test_navigation_session import _InlinePlanner
from tests.sim.d156_scenes import d156_scene
from tests.sim.maze_scenes import u_trap_scene
from tests.sim.runner import _goal
from tests.test_player_runtime import _RecordingTrace


def _parse_args(args):
    with patch.object(run_action_continuity_fabric, "launcher_main"):
        run_action_continuity_fabric.main(args)


class MiningCliTests(unittest.TestCase):
    def test_new_options_reach_runtime_with_explicit_false_and_zero_preserved(self):
        from scripts.exploration_fabric_runtime import _terrain_change_policy_from_environment

        with patch.dict(os.environ):
            _parse_args([
                "--explore", "--explore-scene", "d156-thin-stone-wall",
                "--explore-terrain-change-preset", "direct",
                "--explore-allow-place", "false", "--explore-allow-dig", "true",
                "--explore-mining-budget", "0", "--explore-dig-equiv", "0",
            ])
            _, policy = _terrain_change_policy_from_environment()
        self.assertIsNone(policy.placement)
        self.assertIsNone(policy.mining.task_budget)
        self.assertEqual(policy.mining.dig_equiv_blocks, 0.0)

    def test_illegal_mining_options_are_rejected(self):
        for flags in (
            ["--explore-allow-place", "yes"],
            ["--explore-allow-dig", "yes"],
            ["--explore-mining-budget", "-1"],
            ["--explore-mining-budget", "577"],
            ["--explore-dig-equiv", "-0.1"],
            ["--explore-dig-equiv", "nan"],
            ["--explore-dig-equiv", "inf"],
        ):
            with self.subTest(flags=flags), patch.dict(os.environ), redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit):
                    _parse_args(["--explore", "--explore-scene", "corner", *flags])

    def test_mining_flags_require_exploration(self):
        parser = argparse.ArgumentParser()
        add_exploration_arguments(parser)
        with patch.dict(os.environ), redirect_stderr(io.StringIO()):
            args = parser.parse_args(["--explore-allow-dig", "false"])
            with self.assertRaises(SystemExit):
                configure_exploration(parser, args, [])

    def test_preset_composes_with_independent_switches_and_explicit_budget(self):
        from scripts.exploration_fabric_runtime import _terrain_change_policy_from_environment

        for place, dig in ((False, False), (True, False), (False, True), (True, True)):
            with self.subTest(place=place, dig=dig), patch.dict(os.environ):
                _parse_args([
                    "--explore", "--explore-scene", "corner",
                    "--explore-terrain-change-preset", "tunnel_and_bridge",
                    "--explore-allow-place", str(place).lower(),
                    "--explore-allow-dig", str(dig).lower(),
                    "--explore-mining-budget", "576", "--explore-dig-equiv", "2.5",
                ])
                _, policy = _terrain_change_policy_from_environment()
                self.assertEqual(policy, terrain_change_preset(
                    "tunnel_and_bridge", allow_place=place, allow_dig=dig,
                    mining_budget=576, dig_equiv_blocks=2.5,
                ))


class MiningFactsTests(unittest.TestCase):
    def test_facts_cover_client_registry_and_reuse_motion_safety(self):
        from mc2p.motion_nav.block_mining_traits import (
            default_block_mining_catalog, estimate_break_ticks,
            is_gravity_block, is_safe_mineable_block,
        )

        def load(name):
            return json.loads((CONFIG / name).read_text(encoding="utf-8"))

        facts = load("block-mining-facts-1_21.json")
        registry = load("vanilla-block-registry-1_21.json")
        motion = load("block-motion-facts-1_21.json")
        self.assertEqual(facts["source_jar_sha256"], registry["source_jar_sha256"])
        self.assertEqual(facts["block_count"], 1060)
        self.assertEqual(len(facts["blocks"]), 1060)
        self.assertEqual(set(facts["blocks"]), {
            key for key, value in motion["blocks"].items() if value["registered_block"]
        })
        self.assertIs(default_block_mining_catalog(), default_block_mining_catalog())
        for block in ("bedrock", "chest", "furnace", "spawner", "water", "lava", "tnt",
                      "infested_stone", "trial_spawner", "vault", "budding_amethyst"):
            with self.subTest(block=block):
                self.assertFalse(is_safe_mineable_block(f"minecraft:{block}"))
        self.assertTrue(is_safe_mineable_block("minecraft:stone"))
        self.assertTrue(is_gravity_block("minecraft:sand"))
        self.assertTrue(is_gravity_block("minecraft:gravel"))
        self.assertIsNone(estimate_break_ticks("minecraft:bedrock", "minecraft:iron_pickaxe"))
        self.assertEqual(estimate_break_ticks("minecraft:stone", "minecraft:iron_pickaxe"), 8)
        self.assertEqual(estimate_break_ticks("minecraft:stone", None), 150)
        self.assertEqual(estimate_break_ticks("minecraft:dirt", "minecraft:iron_shovel"), 3)

    def test_tool_selection_reserve_speed_and_no_wasted_pickaxe_durability(self):
        from mc2p.motion_nav.hand import select_mining_tool
        from mc2p.motion_nav.world_interaction import (
            MiningToolPolicy, summarize_hotbar_mining_tools,
        )

        scene, start, _, yaw = d156_scene("d156-thin-stone-wall")
        backend = _MiningVisionBackend([100_000_000], scene, start, yaw_degrees=yaw,
                                       episode="tools", hotbar={0: ("minecraft:iron_pickaxe", 1),
                                                                   3: ("minecraft:iron_shovel", 1)})
        self.addCleanup(backend.close)
        backend.hotbar[0] = replace(backend.hotbar[0], damageable=True, max_damage=250)
        backend.hotbar[3] = replace(backend.hotbar[3], damageable=True, max_damage=250)
        policy = MiningToolPolicy()

        def inventory():
            return backend.observation().inventory.value

        self.assertEqual(select_mining_tool(inventory(), "minecraft:dirt", policy).selection.slot, 3)
        backend.hotbar[3] = replace(backend.hotbar[3], damage=248)
        check = select_mining_tool(inventory(), "minecraft:dirt", policy)
        self.assertEqual((check.selection.slot, check.selection.tool_kind), (1, "hand"))
        self.assertEqual(summarize_hotbar_mining_tools(inventory(), policy),
                         ("hand", "minecraft:iron_pickaxe"))
        backend.hotbar[0] = replace(backend.hotbar[0], damage=249)
        self.assertEqual(select_mining_tool(inventory(), "minecraft:stone", policy).failure_reason,
                         "target_too_hard_for_tools")


class _MiningVisionBackend(_VisionPlacementBackend):
    """Advance held mining on sampled ticks and expose changes through native vision."""

    def __init__(self, *args, interrupt=False, **kwargs):
        super().__init__(*args, **kwargs)
        self.mined = []
        self.edits = []
        self.mining_actions = []
        self.mining_target = None
        self.mining_ticks = 0
        self.interrupt = interrupt
        self.interrupted = False

    def set_block(self, cell, block):
        solids = dict(self.scene.solids)
        if block is None:
            del solids[cell]
        else:
            solids[cell] = block
        self.scene = replace(self.scene, solids=solids)
        self._build_truth()

    def step(self, action, deadline, **kwargs):
        from mc2p.motion_nav.block_mining_traits import estimate_break_ticks

        operation = action.operation
        receipt = None
        if type(operation) is MineBlockV1:
            self.mining_actions.append(action)
            request = kwargs["observation_request"]
            cell = (operation.block_x, operation.block_y, operation.block_z)
            if request.field_profile != "interaction_v1" or cell not in request.air_positions:
                raise AssertionError(f"missing fresh mining observation for {cell}")
            if action.movement != MovementV1() or action.look != LookV1():
                raise AssertionError(f"mining mixed with controls: {action}")
            target = self._target()
            if target is None or target[1:3] != (cell, operation.face):
                receipt = ("operation_rejected", "wrong_target")
                self.mining_target = None
            else:
                if self.mining_target != cell:
                    self.mining_target, self.mining_ticks = cell, 0
                self.mining_ticks += 1
                block = self.scene.solids[cell]
                held = self._current_hotbar()[self.selected_hotbar_slot]
                duration = estimate_break_ticks(block, held.item_id)
                if self.interrupt and len(self.mined) == 1 and not self.interrupted:
                    self.set_block(cell, "minecraft:andesite")
                    self.interrupted = True
                if duration is not None and self.mining_ticks >= duration:
                    self.set_block(cell, None)
                    self.mined.append(cell)
                    self.edits.append(("mine", cell))
                    if held.damageable:
                        self.hotbar[self.selected_hotbar_slot] = replace(held, damage=held.damage + 1)
                    receipt = ("operation_rejected", "target_unavailable")
                else:
                    receipt = ("pending_confirmation", "mining_in_progress")
        else:
            self.mining_target = None
        placements = len(self.placements)
        result = super().step(action, deadline, **kwargs)
        if len(self.placements) > placements:
            self.edits.append(("place", self.placements[-1]))
        if receipt is not None:
            result = replace(result, receipt=replace(result.receipt, status=receipt[0], reason=receipt[1]))
        return result


class MiningTransactionTests(unittest.TestCase):
    target = (0, 65, 5)

    def _transaction(self, *, target=None, face="north", scene_name="d156-thin-stone-wall"):
        from mc2p.motion_nav.async_work import AsyncComputationScope
        from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter
        from mc2p.motion_nav.world_interaction import (
            BlockMiningTransaction, MiningToolPolicy, RequiredBlockMining,
        )

        scene, _, _, _ = d156_scene(scene_name)
        clock = [100_000_000]
        position = (0.5, 64.0, 4.5)
        backend = _MiningVisionBackend(clock, scene, position, yaw_degrees=0.0, episode="mining-tx",
                                       hotbar={0: ("minecraft:iron_pickaxe", 1)}, full_view_air=True)
        self.addCleanup(backend.close)
        backend.requested_profile = "interaction_v1"
        backend.state = replace(backend.state, pitch_radians=0.24)
        adapter = NavigationObservationAdapter()
        selected_target = target or self.target

        def observe(*, ticks=1, extra_block=None):
            backend.sequence += 1
            backend.movement_tick += ticks
            clock[0] += ticks * 50_000_000
            observation = backend.observation(air_positions=(selected_target,))
            if extra_block is not None:
                perception = observation.perception.value
                blocks = {block.position: block for block in perception.blocks}
                blocks[extra_block.position] = extra_block
                observation = replace(observation, perception=replace(
                    observation.perception, value=replace(
                        perception, blocks=tuple(blocks[key] for key in sorted(blocks)))))
            return observation, adapter.ingest(observation)

        observation, frame = observe()
        requirement = RequiredBlockMining(
            interaction_id="mine-transaction", request_id="request", goal_id="goal", goal_revision=1,
            world_session=frame.session.value, target=selected_target, face=face,
            expected_block_id="minecraft:stone", work_position=position,
            dependencies=tuple(sorted({(0, 63, 4), selected_target})),
            tool_policy=MiningToolPolicy(), expected_break_ticks=8, max_mining_ticks=20,
        )
        transaction = BlockMiningTransaction(
            requirement, computation_scope=AsyncComputationScope(frame.session.value, "test", 1))
        return transaction, backend, observe, transaction.propose(observation, frame)

    def _dispatch(self, transaction, proposal, status="pending_confirmation", reason="mining_in_progress"):
        self.assertIs(type(proposal.operation), MineBlockV1, proposal)
        transaction.register_dispatch(proposal, selected=True, receipt_status=status,
                                      receipt_reason=reason, control_sequence=proposal.observation_sequence)

    def test_renews_after_cooldown_and_accepts_fresh_air_before_rejection(self):
        from mc2p.motion_nav.world_interaction import MiningState

        tx, backend, observe, proposal = self._transaction()
        self._dispatch(tx, proposal, "operation_rejected", "attack_cooldown")
        self.assertIs(tx.report.state, MiningState.READY)
        self._dispatch(tx, tx.propose(*observe()))
        self.assertIs(tx.report.state, MiningState.MINING)
        proposal = tx.propose(*observe())
        self.assertEqual(proposal.operation, MineBlockV1(*self.target, "north"))
        self._dispatch(tx, proposal, "operation_rejected", "target_unavailable")
        self.assertIs(tx.report.state, MiningState.MINING)
        backend.set_block(self.target, None)
        self.assertIsNone(tx.propose(*observe()).operation)
        self.assertIs(tx.report.state, MiningState.COMPLETE)

    def test_mining_fails_when_new_sand_or_fluid_is_observed(self):
        from mc2p.motion_nav.world_interaction import MiningFailureKind, MiningState
        from tests.follow_v3_fixtures import observed_block

        for cell, block in (((0, 66, 5), "minecraft:sand"), (self.target, "minecraft:water")):
            with self.subTest(block=block):
                tx, backend, observe, proposal = self._transaction()
                self._dispatch(tx, proposal)
                backend.set_block(cell, block)
                # Supply known sand directly because the roof occludes it in this fixture.
                extra = observed_block(cell, block) if block == "minecraft:sand" else None
                observation, frame = observe(extra_block=extra)
                self.assertIsNone(tx.propose(observation, frame).operation)
                self.assertIs(tx.report.state, MiningState.FAILED)
                self.assertIs(tx.report.failure_kind, MiningFailureKind.WORLD_DEPENDENCY_CHANGED)

    def test_mining_timeout_and_consecutive_target_denials_are_terminal(self):
        from mc2p.motion_nav.world_interaction import MiningFailureKind, MiningState

        tx, _, observe, proposal = self._transaction()
        self._dispatch(tx, proposal)
        self.assertIsNone(tx.propose(*observe(ticks=21)).operation)
        self.assertIs(tx.report.state, MiningState.FAILED)
        self.assertIs(tx.report.failure_kind, MiningFailureKind.TERMINAL)
        self.assertEqual(tx.report.reason, "mining_timeout")

        tx, _, observe, proposal = self._transaction()
        self._dispatch(tx, proposal)
        for _ in range(2):
            self._dispatch(tx, tx.propose(*observe()), "operation_rejected", "target_unavailable")
        self.assertIs(tx.report.state, MiningState.MINING)
        self.assertIsNone(tx.propose(*observe()).operation)
        self.assertIs(tx.report.state, MiningState.FAILED)
        self.assertIs(tx.report.failure_kind, MiningFailureKind.TERMINAL)

    def test_never_mines_current_standing_support(self):
        tx, _, _, proposal = self._transaction(target=(0, 63, 4), face="up")
        self.assertIsNone(proposal.operation)
        self.assertIn("support", tx.report.reason)

    def test_recenter_before_mining_and_stop_if_body_overlaps_target_during_mining(self):
        from mc2p.motion_nav.world_interaction import MiningState

        target = (0, 63, 5)
        tx, backend, observe, _ = self._transaction(target=target, face="up")
        backend.state = replace(backend.state, position=(0.5, 64.0, 4.75))
        proposal = tx.propose(*observe())
        self.assertIs(proposal.state, MiningState.READY)
        self.assertEqual(proposal.reason, "work_position_not_reached")
        self.assertIsNone(proposal.operation)
        self.assertIsNone(proposal.target_hotbar_slot)

        backend.state = replace(backend.state, position=(0.5, 64.0, 4.5),
                                pitch_radians=math.atan2(1.62, 1.0))
        backend.set_block((0, 65, 5), None)
        backend.set_block((0, 64, 5), None)
        proposal = tx.propose(*observe())
        self.assertEqual(proposal.operation, MineBlockV1(*target, "up"))
        self._dispatch(tx, proposal)

        backend.state = replace(backend.state, position=(0.5, 64.0, 4.75))
        proposal = tx.propose(*observe())
        self.assertIs(proposal.state, MiningState.FAILED)
        self.assertEqual(proposal.reason, "mining_standing_support")
        self.assertIsNone(proposal.operation)

    def test_vertical_aim_and_down_face_mining_are_independent_of_yaw(self):
        from types import SimpleNamespace

        from mc2p.skills.block_mining_driver import RuntimeBlockMiningDriver

        target = (0, 66, 4)
        tx, backend, observe, proposal = self._transaction(
            target=target, face="down", scene_name="d156-headroom-ledge")
        self.assertEqual(proposal.reason, "target_not_aligned")
        driver = RuntimeBlockMiningDriver.__new__(RuntimeBlockMiningDriver)
        driver.transaction = tx
        observation, _ = observe()
        driver.runtime = SimpleNamespace(observation=observation)
        aim = driver._aim_command()
        self.assertEqual(aim, LookV1(0.0, -10.0))

        backend.state = replace(backend.state, pitch_radians=-math.pi / 2)
        for yaw in (0.0, math.pi / 2, -math.pi / 2, math.pi):
            backend.state = replace(backend.state, yaw_radians=yaw)
            observation, frame = observe()
            driver.runtime.observation = observation
            self.assertEqual(driver._aim_command().yaw_delta_degrees, 0.0)
            targeting = observation.targeting.value
            self.assertEqual((targeting.block_position, targeting.face), (target, "down"))
            self.assertAlmostEqual(targeting.distance_blocks, 0.38)
            proposal = tx.propose(observation, frame)
            self.assertEqual(proposal.operation, MineBlockV1(*target, "down"))
            self._dispatch(tx, proposal)


class PartialBlockMiningConfirmationTests(unittest.TestCase):
    def test_partial_block_confirmation_uses_current_air_and_crosshair(self):
        from mc2p.contracts.observation_request_v3 import ObservationRequestV3
        from mc2p.motion_nav.async_work import AsyncComputationScope
        from mc2p.motion_nav.world_interaction import (
            BlockMiningTransaction, MiningState, MiningToolPolicy, RequiredBlockMining,
        )
        from mc2p.motion_nav.world_model import CellKnowledge
        from mc2p.skills.block_mining_driver import RuntimeBlockMiningDriver
        from tests.sim.backend import SLAB_ID, Scene

        target = (0, 65, 6)
        position = (0.5, 64.0, 4.5)
        for case in ("through_slab", "through_slab_to_miss", "above_slab", "no_fresh_air"):
            with self.subTest(case=case):
                clock = [100_000_000]
                background = ((0, 65, 8) if case == "above_slab" else (0, 64, 8))
                solids = {(0, 63, z): "minecraft:stone" for z in range(3, 10)}
                solids[target] = SLAB_ID
                if case != "through_slab_to_miss":
                    solids[background] = "minecraft:stone"
                scene = Scene(solids, ((-3, 3), (60, 70), (0, 12)))
                backend = _MiningVisionBackend(
                    clock, scene, position, yaw_degrees=0.0, episode="partial-mining",
                    hotbar={0: ("minecraft:iron_pickaxe", 1)}, full_view_air=True,
                )
                runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
                self.addCleanup(runtime.close)
                reset = runtime.reset(ResetRequestV0(
                    "reset-slab", "partial-mining", "test", 1, 10_000_000_000))
                self.assertTrue(reset.succeeded, reset.failure)
                # At the near face the ray is at y=65.22, within the bottom half.
                backend.state = replace(backend.state, pitch_radians=math.atan(0.4 / 1.5))
                adapter = runtime.navigation_observation_adapter
                frame = adapter.latest_frame
                tx = BlockMiningTransaction(RequiredBlockMining(
                    interaction_id="mine-slab", request_id="request", goal_id="goal",
                    goal_revision=1, world_session=frame.session.value, target=target,
                    face="north", expected_block_id=SLAB_ID, work_position=position,
                    dependencies=((0, 63, 4), target), tool_policy=MiningToolPolicy(),
                    expected_break_ticks=8, max_mining_ticks=20,
                ), computation_scope=AsyncComputationScope(frame.session.value, "test", 1))
                driver = RuntimeBlockMiningDriver(runtime, tx, clock_ns=lambda: clock[0])
                driver.start()
                deadline = clock[0] + 500_000_000
                result = runtime.step(
                    driver._task(deadline), BehaviorProfileV0(), deadline,
                    observation_request=ObservationRequestV3("interaction_v1", (target,)),
                )
                self.assertIsNone(result.report.failure)
                self.assertEqual(runtime.observation.targeting.value.block_position, target)
                self.assertLess(runtime.observation.targeting.value.hit_position.y, 65.5)
                result = driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
                self.assertIsNone(result.report.failure)
                self.assertIs(tx.report.state, MiningState.MINING)
                self.assertEqual(adapter.latest_frame.world.cell(target).block.collision_kind, "boxes")

                # Keep the old geometry in memory while supplying the next visual sample.
                # The upper-gap case also models a weak AIR report on an intact slab.
                backend.set_block(target, None)
                if case == "above_slab":
                    backend.state = replace(backend.state, pitch_radians=0.02)
                observe = backend.observation

                def observe_after_mining(**kwargs):
                    observation = observe(**kwargs)
                    if case != "no_fresh_air":
                        return observation
                    perception = observation.perception.value
                    cells = perception.visible_air_cells
                    target_offset = (0, 1, 2)
                    if cells is not None:
                        cells = replace(cells, offsets=tuple(offset for offset in cells.offsets
                                                            if offset != target_offset))
                    return replace(observation, perception=replace(
                        observation.perception, value=replace(
                            perception, visible_air_cells=cells,
                            blocks=tuple(block for block in perception.blocks
                                         if block.position != target),
                            air_query_results=tuple(result for result in perception.air_query_results
                                                    if result.position != target))))

                with patch.object(backend, "observation", side_effect=observe_after_mining):
                    result = driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
                self.assertIsNone(result.report.failure)
                self.assertEqual(result.backend_result.receipt.reason, "wrong_target")
                targeting = runtime.observation.targeting.value
                if case == "through_slab_to_miss":
                    self.assertEqual(targeting.hit_kind, "miss")
                else:
                    self.assertEqual(targeting.block_position, background)
                self.assertEqual(any(result.position == target and result.status == "visible_air"
                                     for result in adapter.latest_frame.air_query_results),
                                 case != "no_fresh_air")

                current = adapter.latest_frame
                fact = current.world.cell(target)
                if case in ("through_slab", "through_slab_to_miss"):
                    self.assertIs(tx.report.state, MiningState.COMPLETE)
                    self.assertIs(fact.knowledge, CellKnowledge.AIR)
                    self.assertEqual(fact.stamp, current.body.stamp)
                    self.assertIn(target, current.changed_cells)
                    self.assertIsNotNone(fact.visual_air_evidence)
                else:
                    driver.prepare_proposal(clock[0] + 500_000_000)
                    driver.discard_prepared()
                    self.assertIs(tx.report.state, MiningState.FAILED)
                    self.assertEqual(tx.report.reason, "mining_target_lost")
                    self.assertEqual(fact.block.material_key, SLAB_ID)


class MiningPlanningTests(unittest.TestCase):
    def test_m3_only_orders_clearance_and_requires_safe_full_blocks(self):
        from mc2p.motion_nav.known_map_planner import KnownMapBounds
        from mc2p.motion_nav.support_surfaces import SurfaceNodeId
        from mc2p.motion_nav.terrain_change_planner import MiningPolicy, generate_mining_transitions
        from mc2p.motion_nav.world_model import BlockGeometry, CellFact, CellKnowledge, WorldView
        from tests.motion_nav.test_d156_terrain_change_phase1 import STAMP
        from tests.sim.backend import Scene

        stone = BlockGeometry.full_cube("minecraft:stone")
        air = CellFact(CellKnowledge.AIR, STAMP)
        support, tread, floor = (0, 66, 0), (1, 66, 0), (1, 65, 0)
        upper, lower = (1, 68, 0), (1, 67, 0)
        blocks = {support: stone, tread: stone, floor: stone, upper: stone, lower: stone}
        mining = MiningPolicy(allow_horizontal_clear=False, allow_headroom_clear=False)
        policy = TerrainChangePolicy(placement=None, mining=mining)
        bounds = KnownMapBounds(-1, 2, 66, 68, -1, 1, True)
        work = SurfaceNodeId(0, 0, 67, 0)

        def edges(changes=None, *, budget=3, current_policy=policy, **kwargs):
            facts = {
                cell: CellFact(CellKnowledge.BLOCK, STAMP, block) if block is not None else air
                for cell, block in {**blocks, **(changes or {})}.items()
            }
            world = WorldView.detached(STAMP.session, 1, 1, facts)
            return generate_mining_transitions(
                world, work, 67.0, bounds, 5.0, current_policy, budget, **kwargs,
            )

        for changes, target, face, count in (
            ({}, upper, "west", 3),
            ({upper: None}, lower, "west", 2),
            ({upper: None, lower: None}, tread, "up", 1),
        ):
            with self.subTest(target=target):
                edge, = edges(changes, budget=count)
                self.assertEqual(edge.first_step.kind, "stair_descend_clear")
                self.assertEqual(edge.end_coords, (1, 66.0, 0))
                self.assertEqual((edge.first_step.target, edge.first_step.face), (target, face))
                self.assertEqual(edge.mined_blocks, count)
                self.assertTrue({support, tread, floor, upper, lower}.issubset(edge.first_step.dependencies))
                self.assertIn((1, target[1], 1), edge.first_step.dependencies)
                self.assertEqual(edges(changes, budget=count - 1), ())

        self.assertEqual(edges(current_policy=replace(
            policy, mining=replace(mining, allow_stair_descend_clear=False))), ())
        self.assertEqual(edges(real_targets={(1, 66.0, 0): 5.0}), ())
        self.assertEqual(edges({support: None}), ())
        slab = Scene({}, ((0, 0),) * 3).geometry("minecraft:smooth_stone_slab")
        self.assertEqual(edges({tread: slab}), ())
        for material in (None, "water", "lava", "magma_block"):
            with self.subTest(floor=material):
                bad_floor = None if material is None else BlockGeometry.full_cube(
                    f"minecraft:{material}", fluid=material in ("water", "lava"),
                )
                for speculative in (False, True):
                    self.assertEqual(edges({floor: bad_floor}, allow_speculative_landing=speculative), ())
        self.assertEqual(edges({(1, 68, 1): BlockGeometry.full_cube("minecraft:water")}), ())
        self.assertEqual(edges({(1, 69, 0): BlockGeometry.full_cube("minecraft:sand")}), ())

    def test_m3_prices_hidden_floor_and_checks_speculative_exit_at_landing_height(self):
        from mc2p.motion_nav.known_map_planner import KnownMapBounds
        from mc2p.motion_nav.support_surfaces import SurfaceNodeId
        from mc2p.motion_nav.terrain_change_planner import (
            MiningPolicy, generate_mining_transitions, generate_speculative_mining_neighbors,
        )
        from mc2p.motion_nav.world_model import BlockGeometry, CellFact, CellKnowledge, WorldView
        from tests.motion_nav.test_d156_terrain_change_phase1 import STAMP

        support, tread, floor = (0, 66, 0), (1, 66, 0), (1, 65, 0)
        stone = CellFact(CellKnowledge.BLOCK, STAMP, BlockGeometry.full_cube("minecraft:stone"))
        air = CellFact(CellKnowledge.AIR, STAMP)
        facts = {support: stone, tread: stone, (1, 67, 0): air, (1, 68, 0): air,
                 (2, 66, 0): air, (2, 67, 0): air}
        world = WorldView.detached(STAMP.session, 1, 1, facts)
        supported = WorldView.detached(STAMP.session, 1, 1, {**facts, floor: stone})
        blocked_exit = WorldView.detached(STAMP.session, 1, 1, {
            **facts, floor: stone, (2, 66, 0): stone, (2, 68, 0): air,
        })
        direct = TerrainChangePolicy(placement=None, mining=MiningPolicy(
            allow_horizontal_clear=False, allow_headroom_clear=False, unknown_thickness_equiv_blocks=6.0,
        ))
        tunnel = replace(direct, mining=replace(direct.mining, require_known_exit_air=False))
        bounds = KnownMapBounds(-1, 2, 66, 68, -1, 1, True)
        work = SurfaceNodeId(0, 0, 67, 0)

        def speculative(view, policy=direct, **kwargs):
            return generate_speculative_mining_neighbors(
                view, (0, 67.0, 0), bounds, 5.0, policy, 1, **kwargs,
            )

        self.assertEqual(generate_mining_transitions(world, work, 67.0, bounds, 5.0, direct, 1), ())
        original, = generate_mining_transitions(
            world, work, 67.0, bounds, 5.0, direct, 1, allow_speculative_landing=True,
        )
        known, = speculative(supported)
        self.assertEqual(original.cost_ticks - known.cost_ticks, 30.0)
        self.assertEqual(speculative(world), ())
        self.assertEqual(speculative(blocked_exit), ())
        self.assertEqual(speculative(world, goal_position=(1.5, 68.0, 0.5)), ())
        self.assertEqual(speculative(world, goal_position=(1.5, 66.0, 0.5))[0].cost_ticks, known.cost_ticks)
        self.assertEqual(speculative(world, tunnel)[0].cost_ticks, original.cost_ticks)

    def test_headroom_edges_use_the_same_hard_safety_rules_from_real_and_virtual_nodes(self):
        from mc2p.motion_nav.known_map_planner import KnownMapBounds
        from mc2p.motion_nav.support_surfaces import SurfaceNodeId
        from mc2p.motion_nav.terrain_change_planner import (
            generate_mining_transitions, generate_speculative_mining_neighbors,
            mining_overhead_ticks, placement_overhead_ticks,
        )

        start, landing = (0, 64, 0), (1, 65, 0)
        takeoff_roof, landing_roof = (0, 66, 0), (1, 66, 0)
        stone = "minecraft:stone"
        solids = {(0, 63, 0): stone, (1, 64, 0): stone, takeoff_roof: stone, landing_roof: stone}
        bounds = KnownMapBounds(-1, 2, 63, 69, -1, 1, True)
        policy = terrain_change_preset("tunnel_and_bridge", allow_place=True, allow_dig=True)
        work = SurfaceNodeId(0, 0, 64, 0)

        for speculative in (False, True):
            def edges(*, blocks=solids, active=policy, dig=2, place=1, **kwargs):
                world = _world_from_solids(blocks, (-1, 2), (62, 69), (-1, 1)).view()
                args = (bounds, 5.0, active, dig)
                options = dict(remaining_placement_budget=place, jump_up_ticks=13.0,
                               hotbar_tools=("minecraft:iron_pickaxe",), **kwargs)
                if speculative:
                    macros = generate_speculative_mining_neighbors(world, start, *args, **options)
                else:
                    macros = generate_mining_transitions(world, work, 64.0, *args, **options)
                return {edge.first_step.kind: edge for edge in macros
                        if edge.first_step.kind.startswith("headroom_")}

            with self.subTest(speculative=speculative):
                self.assertTrue(policy.mining.allow_headroom_clear)
                result = edges()
                jump = result["headroom_jump_up"]
                self.assertEqual(jump.end_coords, landing)
                self.assertEqual((jump.mined_blocks, jump.required_placements), (2, 0))
                self.assertEqual((jump.first_step.target, jump.first_step.face), (takeoff_roof, "down"))
                self.assertEqual(jump.cost_ticks, 13.0 + mining_overhead_ticks((8, 8), 5.0, policy))
                pillar = result["headroom_pillar"]
                self.assertEqual(pillar.end_coords, (0, 65, 0))
                self.assertEqual((pillar.mined_blocks, pillar.required_placements), (1, 1))
                self.assertEqual((pillar.first_step.target, pillar.first_step.face), (takeoff_roof, "down"))
                self.assertEqual(pillar.cost_ticks, 13.0 + mining_overhead_ticks((8,), 5.0, policy)
                                 + placement_overhead_ticks(1, 5.0, policy))
                self.assertEqual(set(edges(dig=1)), {"headroom_pillar"})
                self.assertEqual(set(edges(place=0)), {"headroom_jump_up"})

                side = edges(blocks={cell: block for cell, block in solids.items() if cell != takeoff_roof},
                             dig=1, place=0)["headroom_jump_up"]
                self.assertEqual((side.first_step.target, side.first_step.face), (landing_roof, "west"))
                self.assertEqual(side.mined_blocks, 1)
                self.assertEqual(edges(active=replace(
                    policy, mining=replace(policy.mining, allow_headroom_clear=False))), {})
                headroom_only = replace(policy, mining=replace(policy.mining, allow_horizontal_clear=False))
                self.assertEqual(edges(active=headroom_only), result)
                if not speculative:
                    self.assertEqual(edges(real_targets={landing: 10.0, (0, 65, 0): 10.0}), {})
                no_wall = {cell: block for cell, block in solids.items()
                           if cell not in {(1, 64, 0), landing_roof}}
                self.assertEqual(edges(blocks=no_wall), {})
                for cell, material in (
                    ((0, 67, 0), "sand"), ((0, 67, 0), "gravel"),
                    ((-1, 66, 0), "water"), ((0, 66, 1), "lava"),
                    (takeoff_roof, "bedrock"), (takeoff_roof, "chest"),
                ):
                    with self.subTest(material=material):
                        self.assertEqual(edges(blocks={**solids, cell: f"minecraft:{material}"}), {})
                self.assertEqual(edges(recently_placed=frozenset({takeoff_roof})), {})
                self.assertEqual(set(edges(recently_placed=frozenset({landing_roof}))),
                                 {"headroom_pillar"})

    def test_overhang_route_charges_both_budgets_in_known_map_and_exploration(self):
        from mc2p.motion_nav import exploration_search as search
        from mc2p.motion_nav import known_map_planner as planner
        from mc2p.motion_nav.support_surfaces import SurfaceNodeId
        from mc2p.motion_nav.terrain_change_planner import plan_terrain_change_route
        from mc2p.motion_nav.world_model import WorldView
        from tests.motion_nav.test_d169_a1_cross_height_exploration import expander
        from tests.motion_nav.test_exploration_search_worker import worker_fixture

        scene, start, goal, _ = d156_scene("d156-overhang-shaft")
        policy = terrain_change_preset("direct", allow_place=True, allow_dig=True)
        (x0, x1), (y0, y1), (z0, z1) = scene.volume
        bounds = planner.KnownMapBounds(x0, x1, y0, y1, z0, z1, True)

        for feet_y, needed in ((64, 5), (66, 3)):
            solids = {**scene.solids, (0, feet_y - 1, 0): "minecraft:bedrock"}
            _, task = worker_fixture(body_position=(start[0], float(feet_y), start[2]), goal=goal)
            facts = _world_from_solids(solids, *scene.volume).view()
            world = WorldView.detached(task.body.session, 1, 1, {
                cell: replace(fact, stamp=task.body.stamp)
                for cell, fact in facts.known_cells((x0, x1, y0, y1, z0, z1))
            })
            request = replace(task.request_template,
                              start=SurfaceNodeId(0, 0, feet_y, 0), goal=SurfaceNodeId(0, 1, 70, 0))
            task = replace(task, request_template=request, terrain_change_policy=policy,
                           identity=replace(task.identity, enabled_actions=("walk", "jump_up")),
                           hotbar_mining_tools=("minecraft:iron_pickaxe",))
            for place, dig in ((needed, 1), (needed - 1, 1), (needed, 0)):
                with self.subTest(feet_y=feet_y, place=place, dig=dig):
                    plan = plan_terrain_change_route(
                        planner.KnownMapSnapshot(world, bounds), request,
                        task.ground_profile, task.action_profiles, policy, place,
                        remaining_mining_budget=dig, hotbar_tools=task.hotbar_mining_tools,
                    )
                    graph = expander(world, task, bounds=bounds)
                    graph.node(request.start)
                    walking = planner.seconds_to_planning_ticks(
                        1.0 / task.ground_profile.maximum_speed_blocks_per_second)
                    result = search._search_continuation(
                        replace(task, remaining_placement_budget=place, remaining_mining_budget=dig),
                        graph, request, planner.PlannerStateKey(request.start, None, None), None,
                        lambda _: 0.0, lambda state: graph.outgoing(state.node_id),
                        planner._surface_successor_states, planner._surface_edge_cost_ticks, walking, True,
                    )
                    self.assertFalse(result.timed_out)
                    if place == needed and dig == 1:
                        self.assertIsNotNone(plan)
                        self.assertEqual((plan.required_placements, plan.required_minings), (needed, 1))
                        self.assertEqual(plan.step_kind, "jump_pillar" if feet_y == 64 else "headroom_pillar")
                        self.assertEqual(result.continuation, (
                            *((0, float(y), 0) for y in range(feet_y + 1, 70)), (0, 70.0, 1),
                        ))
                        self.assertIsNotNone(result.planned_placement if feet_y == 64 else result.planned_mining)
                    else:
                        self.assertIsNone(plan)
                        self.assertFalse(result.path)

    def test_real_surface_reentry_honors_dominance_and_boundary_rejection(self):
        from mc2p.motion_nav import exploration_search as search
        from mc2p.motion_nav import known_map_planner as planner
        from mc2p.motion_nav import terrain_change_planner as terrain
        from tests.motion_nav.test_d169_a1_cross_height_exploration import expander
        from tests.motion_nav.test_exploration_search_worker import worker_fixture

        world, task = worker_fixture(length=1)
        request = task.request_template
        policy = terrain_change_preset("direct", allow_place=False, allow_dig=True)
        task = replace(task, terrain_change_policy=policy, remaining_mining_budget=1,
                       identity=replace(task.identity, enabled_actions=("walk",)))
        bounds = planner.KnownMapBounds(0, 2, 1, 4, 0, 0, True)
        graph = expander(world, task, bounds=bounds)
        graph.node(request.start)
        start = planner.PlannerStateKey(request.start, None, None)
        target = (1, 1.0, 0)
        step = terrain.MiningStep(request.start, (0, 3, 0), "down", "minecraft:stone",
                                  task.body.position, ((0, 3, 0),), 8)

        for x in (0, 2):
            # x=0 is dominated by the original label. x=2 must enter the real
            # graph, where an unproved movement candidate is offered twice.
            reentry = (x, 1.0, 0)
            macro = terrain.MiningMacroEdge(request.start, reentry, 1, 5.0, 13.0, step, ((x, 1, 0),))

            def mining(world, node, *args, **kwargs):
                return (macro,) if node == request.start else ()

            def neighbors(coords, *args, real_entry, **kwargs):
                if coords == reentry and (x != 0 or not real_entry):
                    return ((target, "walk", 5.0, 0.0),) * 2
                return ()

            with self.subTest(reentry=reentry, planner="exploration"):
                with (patch.object(search, "generate_mining_transitions", side_effect=mining),
                      patch.object(search._OptimisticTerrain, "neighbors", side_effect=neighbors),
                      patch.object(search, "_prove_boundary", wraps=search._prove_boundary) as prove):
                    result = search._search_continuation(
                        task, graph, request, start, None, lambda _: 0.0,
                        lambda _: (), None, None, 5.0, True,
                    )
                self.assertFalse(result.timed_out)
                self.assertFalse(result.path)
                self.assertEqual(prove.call_count, int(x != 0))

            with self.subTest(reentry=reentry, planner="known_map"):
                with (patch.object(terrain, "_SurfaceExpander", return_value=graph),
                      patch.object(graph, "outgoing", return_value=()),
                      patch.object(terrain, "generate_mining_transitions", side_effect=mining)):
                    plan = terrain.plan_terrain_change_route(
                        planner.KnownMapSnapshot(world, bounds), request,
                        task.ground_profile, task.action_profiles, policy, 0, remaining_mining_budget=1,
                    )
                self.assertIsNone(plan)

    def test_m1_safety_order_and_speculative_floor(self):
        from mc2p.motion_nav.known_map_planner import KnownMapBounds
        from mc2p.motion_nav.support_surfaces import SurfaceNodeId
        from mc2p.motion_nav.terrain_change_planner import generate_mining_transitions
        from mc2p.motion_nav.world_model import BlockGeometry
        from tests.motion_nav.test_d156_terrain_change_phase1 import STAMP

        work = SurfaceNodeId(0, 0, 64, 0)
        upper, lower, floor = (1, 65, 0), (1, 64, 0), (1, 63, 0)
        stone = "minecraft:stone"
        solids = {(0, 63, 0): stone, floor: stone, upper: stone, lower: stone}
        bounds = KnownMapBounds(-2, 3, 63, 68, -2, 2, True)
        policy = terrain_change_preset("tunnel_and_bridge", allow_dig=True)

        def transitions(changes=None, **kwargs):
            world = _world_from_solids({**solids, **(changes or {})}, (-2, 3), (61, 68), (-2, 2))
            return generate_mining_transitions(
                world.view(), work, 64.0, bounds, 5.0, policy, 2,
                hotbar_tools=("minecraft:iron_pickaxe",), **kwargs,
            )

        edge, = transitions()
        self.assertEqual(edge.first_step.target, upper)
        self.assertEqual(edge.first_step.face, "west")
        self.assertEqual(edge.mined_blocks, 2)
        self.assertEqual(edge.first_step.expected_break_ticks, 8)
        self.assertTrue({(0, 63, 0), lower, upper, (1, 66, 0)}.issubset(edge.first_step.dependencies))
        for cell, block in (((1, 66, 0), "sand"), ((1, 66, 0), "gravel"),
                            ((1, 64, 1), "water"), ((1, 65, 1), "lava"),
                            (upper, "chest"), (lower, "bedrock"), (floor, "magma_block")):
            with self.subTest(block=block):
                self.assertEqual(transitions({cell: f"minecraft:{block}"}), ())
        self.assertEqual(transitions(recently_placed=frozenset({lower})), ())
        self.assertEqual(transitions(real_targets={(1, 64.0, 0): 5.0}), ())

        # Explicitly observe the wall and the work support while leaving its
        # buried floor outside the known map.
        unknown_floor = _world_from_solids({}, (-2, 3), (64, 68), (-2, 2))
        unknown_floor.observe_blocks(replace(STAMP, sequence_id=2), {
            cell: BlockGeometry.full_cube(block) for cell, block in solids.items() if cell != floor
        })
        self.assertFalse(generate_mining_transitions(unknown_floor.view(), work, 64.0, bounds, 5.0, policy, 2))
        self.assertTrue(generate_mining_transitions(
            unknown_floor.view(), work, 64.0, bounds, 5.0, policy, 2, allow_speculative_landing=True))

    def test_shortcut_lower_bound_uses_the_cheapest_enabled_edit(self):
        from mc2p.motion_nav.terrain_change_planner import shortcut_lower_bound_ticks

        def lower_bound(place, dig):
            return shortcut_lower_bound_ticks(
                (0.5, 64.0, 0.5), (2.5, 64.0, 0.5), 5.0,
                TerrainChangePolicy(
                    placement=terrain_change_preset("direct").placement if place else None,
                    mining=terrain_change_preset("direct", allow_dig=True).mining if dig else None,
                ),
            )

        self.assertIsNone(lower_bound(False, False))
        self.assertEqual(lower_bound(False, True), 16.0)
        self.assertEqual(lower_bound(True, True), lower_bound(False, True))
        self.assertGreater(lower_bound(True, False), lower_bound(False, True))

    def test_m1_prices_blocked_and_unknown_exits_at_the_actual_goal_height(self):
        from mc2p.motion_nav.known_map_planner import KnownMapBounds
        from mc2p.motion_nav.support_surfaces import SurfaceNodeId
        from mc2p.motion_nav.terrain_change_planner import (
            generate_mining_transitions, generate_speculative_mining_neighbors,
        )
        from mc2p.motion_nav.world_model import BlockGeometry, CellFact, CellKnowledge, WorldView
        from tests.motion_nav.test_d156_terrain_change_phase1 import STAMP

        work = SurfaceNodeId(0, 0, 64, 0)
        bounds = KnownMapBounds(-1, 3, 63, 72, -1, 1, True)
        stone = CellFact(CellKnowledge.BLOCK, STAMP, BlockGeometry.full_cube("minecraft:stone"))
        air = CellFact(CellKnowledge.AIR, STAMP)
        flower = CellFact(CellKnowledge.BLOCK, STAMP, BlockGeometry.empty("minecraft:poppy"))
        facts = {cell: stone for cell in ((0, 63, 0), (1, 63, 0), (1, 64, 0), (1, 65, 0))}
        direct = terrain_change_preset("direct", allow_place=False, allow_dig=True)
        tunnel = terrain_change_preset("tunnel_and_bridge", allow_place=False, allow_dig=True)
        for exit_fact, clear in ((air, True), (flower, True), (stone, False), (None, False)):
            with self.subTest(exit_fact=exit_fact):
                exit_facts = {(2, 65, 0): air}
                if exit_fact is not None:
                    exit_facts[(2, 64, 0)] = exit_fact
                world = WorldView.detached(STAMP.session, 1, 1, {**facts, **exit_facts})
                options = dict(hotbar_tools=("minecraft:iron_pickaxe",), goal_column=(1, 0))
                high = dict(options, goal_position=(1.5, 71.0, 0.5))
                low = dict(options, goal_position=(1.5, 65.0, 0.5))
                edge, = generate_mining_transitions(world, work, 64.0, bounds, 5.0, direct, 2, **high)
                at_goal, = generate_mining_transitions(world, work, 64.0, bounds, 5.0, direct, 2, **low)
                self.assertEqual(edge.cost_ticks - at_goal.cost_ticks, 0.0 if clear else 30.0)
                self.assertEqual(bool(generate_speculative_mining_neighbors(
                    world, (0, 64.0, 0), bounds, 5.0, direct, 2, **high)), clear)
                self.assertTrue(generate_speculative_mining_neighbors(
                    world, (0, 64.0, 0), bounds, 5.0, tunnel, 2, **high))


class FourStatesTests(unittest.TestCase):
    def _frozen_overhang_cliff_search(self, *, allow_place):
        from mc2p.motion_nav.world_model import BlockGeometry, CellFact, CellKnowledge, WorldView
        from tests.motion_nav.test_exploration_search_worker import worker_fixture

        scene, _, goal, _ = d156_scene("d156-overhang-cliff")
        _, task = worker_fixture(body_position=(0.5, 64.0, 7.5), goal=goal)
        stamp = task.body.stamp
        air = CellFact(CellKnowledge.AIR, stamp)
        # Freeze the exterior and exposed cliff face. The mountain behind the
        # face, and the ground along the top, are still unknown to the search.
        cells = [(x, y, z) for x in range(-2, 3) for y in range(63, 73) for z in range(-1, 8)]
        cells += [(x, y, 8) for x in range(-2, 3) for y in range(63, 71)]
        world = WorldView.detached(stamp.session, 1, 1, {
            cell: CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry.full_cube(scene.solids[cell]))
            if cell in scene.solids else air for cell in cells
        })
        policy = terrain_change_preset("direct", allow_place=allow_place, allow_dig=True,
                                       placement_budget=None, mining_budget=None)
        return world, replace(
            task, terrain_change_policy=policy, remaining_placement_budget=16 if allow_place else 0,
            remaining_mining_budget=policy.initial_mining_budget(), hotbar_mining_tools=("minecraft:iron_pickaxe",),
        )

    def _search_cliff_with_quote(self, world, task):
        from mc2p.motion_nav import exploration_search as search

        quotes = []
        search_continuation = search._search_continuation

        def record_quote(*args, **kwargs):
            candidate = search_continuation(*args, **kwargs)
            quotes.append(candidate.selection_score)
            return candidate

        with patch.object(search, "_search_continuation", side_effect=record_quote):
            result = search.ExplorationSearchEngine().search(world, task)
        self.assertEqual(result.status, "complete", result.reasons)
        self.assertIsNotNone(quotes[-1])
        return result, quotes[-1]

    def test_first_unlimited_search_quotes_exterior_below_mountain_entry(self):
        from mc2p.motion_nav import exploration_search as search

        world, task = self._frozen_overhang_cliff_search(allow_place=True)
        first, exterior_quote = self._search_cliff_with_quote(world, task)
        self.assertIsNone(first.planned_mining)
        self.assertEqual(first.planned_placement[0], "jump_pillar")
        self.assertLess(first.planned_placement[4][2], 8)

        neighbors = search._OptimisticTerrain.neighbors
        clearances = search.generate_mining_transitions

        def continuation_only(terrain, *args, **kwargs):
            if kwargs.get("real_entry"):
                return ()
            return neighbors(terrain, *args, **kwargs)

        def first_cut(*args, **kwargs):
            return tuple(edge for edge in clearances(*args, **kwargs) if edge.first_step.target == (0, 65, 8))

        # Quote the best continuation conditional on the old first choice, M1 into the face.
        with (patch.object(search._OptimisticTerrain, "neighbors", continuation_only),
              patch.object(search, "generate_placement_transitions", return_value=()),
              patch.object(search, "generate_mining_transitions", side_effect=first_cut)):
            mountain_entry, mountain_quote = self._search_cliff_with_quote(world, task)
        self.assertEqual(mountain_entry.planned_mining[1], (0, 65, 8))
        self.assertLess(exterior_quote, mountain_quote)

    def test_mine_only_cliff_search_prices_the_unknown_ascent(self):
        from mc2p.motion_nav import exploration_search as search

        world, task = self._frozen_overhang_cliff_search(allow_place=False)
        with patch.object(search, "placement_overhead_ticks", side_effect=AssertionError):
            result, quote = self._search_cliff_with_quote(world, task)
        self.assertIsNone(result.planned_placement)
        self.assertEqual(result.planned_mining[1], (0, 65, 8))
        # Seven blocks of hypothetical rise must cost at least seven stone cuts.
        self.assertGreater(quote, 7 * (8 + (1 + 6) * 5))

    def _run(self, scene_name, policy, *, cobble=0, interrupt=False, max_ticks=600, known=False):
        from mc2p.skills.exploration_decisions import ExplorationState
        from mc2p.skills.exploration_driver import ExplorationDriver
        from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
        from mc2p.skills.world_change_navigation_driver import RuntimeWorldChangeNavigationDriver
        from tests.sim.runner import seed_memory

        scene, start, goal, yaw = (*u_trap_scene(), 0.0) if scene_name == "u-trap" else d156_scene(scene_name)
        clock = [100_000_000]
        episode = "mining-simulation"
        backend = _MiningVisionBackend(
            clock, scene, start, yaw_degrees=yaw, episode=episode, full_view_air=True, interrupt=interrupt,
            hotbar={2: ("minecraft:iron_pickaxe", 1), 1: ("minecraft:cobblestone", cobble)},
        )
        backend.hotbar[2] = replace(backend.hotbar[2], damageable=True, max_damage=250)
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        self.addCleanup(runtime.close)
        reset = runtime.reset(ResetRequestV0("reset-mining", episode, "test", 1, 10_000_000_000))
        self.assertTrue(reset.succeeded, reset.failure)
        profiles = NavigationSessionProfiles.load(CONFIG)
        session = NavigationSession(scene_name, profiles, planner_worker=_InlinePlanner(),
                                    clock_ns=lambda: clock[0], terrain_change_policy=policy if known else None)
        self.addCleanup(session.close)
        nav = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        if known:
            seed_memory(runtime, scene)
            driver = RuntimeWorldChangeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
            driver.start("goal-mining", 1, _goal(goal), clock[0])
        else:
            driver = ExplorationDriver(nav, task_id="test-mining", goal_id="goal-mining", goal=_goal(goal),
                                       profiles=profiles, clock_ns=lambda: clock[0],
                                       search_worker=_InlineExplorationWorker(), terrain_change_policy=policy)
            self.addCleanup(driver.close)
            driver.start(clock[0])
        trace = []
        for _ in range(max_ticks):
            clock[0] += 50_000_000
            result = driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            if result is not None:
                self.assertIsNone(result.report.failure)
                decision = result.decision
                if decision is not None and type(decision.action.operation) is MineBlockV1:
                    self.assertNotIn("look", {channel for channel, _ in decision.selected_intents})
            if known:
                if driver.report.terminal:
                    break
                continue
            trace.append((backend.state.position, backend.state.yaw_radians, backend.state.pitch_radians,
                          driver.state, len(backend.mined)))
            if driver.released:
                break
        if known:
            self.assertEqual(driver.report.state, "success", driver.report)
        else:
            self.assertEqual(driver.state, ExplorationState.ARRIVED,
                             (driver.reason, backend.state.position, backend.edits,
                              driver.search_diagnostics["adopted"]))
            self.assertTrue(driver.released)
        self.assertEqual(backend.damage_taken, 0)
        for action in backend.mining_actions:
            self.assertEqual(action.valid_for_ticks, 20)
        return driver, backend, trace

    def test_disabled_matches_none_per_frame_and_never_generates_edits(self):
        from contextlib import ExitStack
        from mc2p.motion_nav import exploration_search, terrain_change_planner

        disabled = TerrainChangePolicy(placement=None, mining=None)
        self.assertIsNone(terrain_change_preset("pure_locomotion"))
        paths = (
            (exploration_search, "generate_placement_transitions"),
            (exploration_search, "generate_speculative_placement_neighbors"),
            (exploration_search, "generate_mining_transitions"),
            (exploration_search, "generate_speculative_mining_neighbors"),
            (terrain_change_planner, "plan_terrain_change_route"),
        )
        with ExitStack() as stack:
            for module, name in paths:
                stack.enter_context(patch.object(module, name, side_effect=AssertionError(name)))
            _, stock, stock_trace = self._run("u-trap", terrain_change_preset("pure_locomotion"), cobble=16)
            _, both_off, off_trace = self._run("u-trap", disabled, cobble=16)
        self.assertEqual(off_trace, stock_trace)
        self.assertEqual(both_off.applied, stock.applied)
        self.assertEqual(both_off.edits, [])

    def test_place_only_keeps_existing_bridge_and_skips_mining(self):
        from mc2p.motion_nav import exploration_search

        policy = terrain_change_preset("direct", allow_place=True, allow_dig=False)
        with (patch.object(exploration_search, "generate_mining_transitions", side_effect=AssertionError),
              patch.object(exploration_search, "generate_speculative_mining_neighbors", side_effect=AssertionError)):
            driver, backend, _ = self._run("d156-mine-ravine-bridge", policy, cobble=16)
        self.assertEqual((driver.confirmed_placements, driver.confirmed_minings), (3, 0))
        self.assertEqual(backend.mining_actions, [])

    def test_mine_only_clears_upper_then_lower_with_empty_building_inventory(self):
        from mc2p.motion_nav import exploration_search

        policy = terrain_change_preset("direct", allow_place=False, allow_dig=True, mining_budget=4)
        with patch.object(exploration_search, "placement_overhead_ticks", side_effect=AssertionError):
            driver, backend, _ = self._run("d156-thin-stone-wall", policy)
        self.assertEqual((driver.confirmed_placements, driver.confirmed_minings), (0, 2))
        self.assertEqual(backend.mined, [(0, 65, 5), (0, 64, 5)])
        self.assertIn(SelectHotbarV1(2), [action.operation for action in backend.actions])

    def test_mine_only_resumes_after_lower_block_changes_mid_mine(self):
        policy = terrain_change_preset("direct", allow_place=False, allow_dig=True, mining_budget=4)
        driver, backend, _ = self._run("d156-thin-stone-wall", policy, interrupt=True)
        self.assertTrue(backend.interrupted)
        self.assertEqual(driver.confirmed_minings, 2)
        self.assertEqual(backend.mined, [(0, 65, 5), (0, 64, 5)])

    def test_known_map_navigation_mines_and_replans_to_the_same_goal(self):
        policy = terrain_change_preset("direct", allow_place=False, allow_dig=True, mining_budget=4)
        driver, backend, _ = self._run("d156-thin-stone-wall", policy, known=True)
        self.assertEqual(driver.report.confirmed_minings, 2)
        self.assertEqual(driver.report.confirmed_placements, 0)
        self.assertEqual(backend.mined, [(0, 65, 5), (0, 64, 5)])

    def test_direct_detours_and_tunnel_clears_six_layers(self):
        direct = terrain_change_preset("direct", allow_place=False, allow_dig=True)
        tunnel = terrain_change_preset("tunnel_and_bridge", allow_place=False, allow_dig=True)
        driver, backend, trace = self._run("d156-thick-mountain-detour", direct, max_ticks=950)
        self.assertEqual(driver.confirmed_minings, 0)
        self.assertEqual(backend.mined, [])
        self.assertGreater(max(pos[0] for pos, *_ in trace), 5)
        driver, backend, _ = self._run("d156-thick-mountain-detour", tunnel, max_ticks=950)
        self.assertEqual(driver.confirmed_minings, 12)
        self.assertEqual(backend.mined, [(0, y, z) for z in range(5, 11) for y in (65, 64)])

    def test_mining_and_bridging_charge_separate_budgets(self):
        policy = terrain_change_preset("tunnel_and_bridge", allow_place=True, allow_dig=True,
                                       placement_budget=7, mining_budget=6)
        driver, backend, _ = self._run("d156-dig-and-bridge", policy, cobble=16)
        self.assertEqual((driver.confirmed_placements, driver.confirmed_minings), (3, 2))
        self.assertEqual([kind for kind, _ in backend.edits], ["mine", "mine", "place", "place", "place"])
        self.assertTrue(set(backend.mined).isdisjoint(backend.placements))
        self.assertEqual((driver._decisions.remaining_placement_budget,
                          driver._decisions.remaining_mining_budget), (4, 4))

    def test_mine_only_clears_ledge_headroom_then_jumps(self):
        policy = terrain_change_preset("direct", allow_place=False, allow_dig=True)
        driver, backend, trace = self._run("d156-headroom-ledge", policy)
        self.assertEqual((driver.confirmed_placements, driver.confirmed_minings), (0, 1))
        self.assertEqual(backend.edits, [("mine", (0, 66, 4))])
        self.assertTrue(all(action.operation.face == "down" for action in backend.mining_actions))
        self.assertGreater(max(pos[1] for pos, *_ in trace), 65.0)

    def test_excavates_three_downward_treads_without_refilling(self):
        for preset, allow_place in (("direct", False), ("direct", True), ("tunnel_and_bridge", False)):
            with self.subTest(preset=preset, allow_place=allow_place):
                policy = terrain_change_preset(preset, allow_place=allow_place, allow_dig=True)
                driver, backend, trace = self._run("d156-stair-descend-mine", policy,
                                                   cobble=16 if allow_place else 0)
                self.assertGreaterEqual(driver.confirmed_minings, 3)
                self.assertEqual(driver.confirmed_placements, 0)
                self.assertEqual(backend.placements, [])
                self.assertEqual({y for _, y, _ in backend.mined}, {64, 65, 66})
                self.assertEqual(trace[-1][0][1], 64.0)
                self.assertEqual({action.operation.face for action in backend.mining_actions}, {"up"})

    def test_exposes_pit_from_safe_work_surface_and_reaches_lower_platform(self):
        from mc2p.motion_nav.world_interaction import BlockMiningTransaction
        from mc2p.motion_nav.world_model import CellKnowledge

        target, hidden_floor = (0, 66, 2), (0, 65, 2)
        floor_knowledge = []
        propose = BlockMiningTransaction.propose

        def observe_pit(transaction, observation, frame):
            proposal = propose(transaction, observation, frame)
            if transaction.requirement.target == target:
                floor_knowledge.append(frame.world.cell(hidden_floor).knowledge)
            return proposal

        for allow_place in (False, True):
            with self.subTest(allow_place=allow_place):
                floor_knowledge.clear()
                policy = terrain_change_preset("tunnel_and_bridge", allow_place=allow_place, allow_dig=True)
                with patch.object(BlockMiningTransaction, "propose", observe_pit):
                    driver, backend, trace = self._run("d156-stair-descend-pit-trap", policy,
                                                       cobble=16 if allow_place else 0)
                self.assertEqual(backend.mined, [target])
                self.assertEqual(driver.confirmed_minings, 1)
                self.assertIs(floor_knowledge[0], CellKnowledge.UNKNOWN)
                self.assertIs(floor_knowledge[-1], CellKnowledge.AIR)
                reveal_position = next(pos for pos, _, _, _, mined in trace if mined == 1)
                self.assertEqual(reveal_position[1], 67.0)
                self.assertLessEqual(math.dist(reveal_position, (0.5, 67.0, 1.5)), 0.20)
                self.assertEqual(trace[-1][0][1], 64.0)
                self.assertEqual({action.operation.face for action in backend.mining_actions}, {"up"})
                pit_heights = [y for (x, y, z), *_ in trace if 0.0 < x < 1.0 and 2.0 < z < 3.0]
                if not allow_place:
                    self.assertEqual(driver.confirmed_placements, 0)
                    self.assertEqual(pit_heights, [])
                if pit_heights:
                    self.assertGreaterEqual(min(pit_heights), 64.0)
                    self.assertTrue(any(x == 0 and z == 2 for x, _, z in backend.placements))
                else:
                    self.assertGreater(max(pos[0] for pos, *_ in trace), 5.0)

    def test_pillars_mines_overhead_and_resumes_pillaring(self):
        policy = terrain_change_preset("direct", allow_place=True, allow_dig=True,
                                       placement_budget=6, mining_budget=2)
        driver, backend, _ = self._run("d156-overhang-shaft", policy, cobble=6)
        self.assertEqual((driver.confirmed_placements, driver.confirmed_minings), (5, 1))
        self.assertEqual(backend.edits, [
            ("place", (0, 64, 0)), ("place", (0, 65, 0)), ("mine", (0, 68, 0)),
            ("place", (0, 66, 0)), ("place", (0, 67, 0)), ("place", (0, 68, 0)),
        ])
        self.assertTrue(backend.mining_actions)
        self.assertTrue(all(action.operation == MineBlockV1(0, 68, 0, "down")
                            for action in backend.mining_actions))
        self.assertEqual((driver._decisions.remaining_placement_budget,
                          driver._decisions.remaining_mining_budget), (1, 1))

    def test_overhang_cliff_arrives_with_or_without_mining(self):
        for dig in (False, True):
            with self.subTest(dig=dig):
                policy = terrain_change_preset("direct", allow_place=True, allow_dig=dig, mining_budget=1)
                driver, _, _ = self._run("d156-overhang-cliff", policy, cobble=16)
                self.assertGreaterEqual(driver.confirmed_placements, 5)

    def test_unlimited_direct_climbs_overhang_cliff_without_entering_mountain(self):
        policy = terrain_change_preset("direct", allow_place=True, allow_dig=True,
                                       placement_budget=None, mining_budget=None)
        driver, backend, trace = self._run("d156-overhang-cliff", policy, cobble=16)
        self.assertGreaterEqual(driver.confirmed_placements, 5)
        self.assertEqual(backend.mined, [])
        self.assertGreaterEqual(backend.state.position[1], 71.0)
        self.assertTrue(all(z < 8.0 or y >= 71.0 for (_, y, z), *_ in trace))
