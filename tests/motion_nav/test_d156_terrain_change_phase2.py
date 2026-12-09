from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import unittest

from mc2p.contracts.action_v1 import InteractBlockV1, LookV1, MovementV1, SelectHotbarV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.air_motion import AirMotionProfile
from mc2p.motion_nav.async_work import AsyncComputationScope
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds,
    KnownMapSnapshotBuilder,
    SnapshotBuildStatus,
    SurfacePlanningRequest,
)
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.motion_nav.terrain_change_planner import (
    PlacementPolicy,
    TerrainChangePolicy,
    generate_placement_transitions,
    plan_terrain_change_route,
)
from mc2p.motion_nav.world_interaction import (
    BlockPlacementTransaction,
    InteractionKind,
    PlacementMaterialPolicy,
    PlacementPosture,
    PlacementState,
    RequiredInteraction,
)
from mc2p.motion_nav.world_model import Aabb
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.block_placement_driver import RuntimeBlockPlacementDriver
from mc2p.skills.exploration_decisions import ExplorationState
from mc2p.skills.exploration_driver import ExplorationDriver
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.world_change_navigation_driver import RuntimeWorldChangeNavigationDriver
from tests.motion_nav.test_b07_step_route import step_profile
from tests.motion_nav.test_b07_surface_planning import ordinary_profile
from tests.motion_nav.test_d156_terrain_change_phase1 import (
    CONFIG,
    SESSION,
    _InlineExplorationWorker,
    _snapshot,
    _world_from_solids,
)
from tests.motion_nav.test_jump_up import jump_profile
from tests.motion_nav.test_navigation_session import _InlinePlanner
from tests.sim.backend import Scene
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.placement_backend import PlacementCalculatorBackend
from tests.sim.runner import seed_memory
from tests.test_player_runtime import _RecordingTrace


class _VisionPlacementBackend(PlacementCalculatorBackend, NativeVisionBackend):
    """Real surface-depth vision + full-view air + block placement for unknown-world tests."""
    pass


def _wall_solids(wall_height: int, *, approach_len: int = 3, z_half: int = 1) -> dict[tuple[int, int, int], str]:
    solids: dict[tuple[int, int, int], str] = {}
    for x in range(0, approach_len):
        for z in range(-z_half, z_half + 1):
            solids[(x, 63, z)] = "minecraft:stone"
    for x in range(approach_len, approach_len + 3):
        for z in range(-z_half, z_half + 1):
            for y in range(63, 64 + wall_height):
                solids[(x, y, z)] = "minecraft:stone"
    return solids


class JumpPillarLayer1Tests(unittest.TestCase):
    def test_jump_pillar_driver_selects_slot_centers_jumps_clicks_at_apex_and_lands(self):
        clock = [100_000_000]
        solids = {(x, 63, z): "minecraft:stone" for x in range(-1, 2) for z in range(-1, 2)}
        scene = Scene(solids, ((-6, 6), (60, 72), (-6, 6)))
        backend = PlacementCalculatorBackend(
            clock,
            scene,
            (0.74, 64.0, 0.5),
            yaw_degrees=-90.0,
            episode="ep-pillar-l1",
            hotbar={0: ("minecraft:iron_pickaxe", 1), 3: ("minecraft:cobblestone", 4)},
            selected_hotbar_slot=0,
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        reset = runtime.reset(ResetRequestV0("r-pl1", "ep-pillar-l1", "test", 1, 10_000_000_000))
        self.assertTrue(reset.succeeded, reset.failure)
        self.addCleanup(runtime.close)
        seed_memory(runtime, scene)

        policy = PlacementMaterialPolicy(("minecraft:dirt", "minecraft:cobblestone"))
        req = RequiredInteraction(
            interaction_id="req-pillar-1/place/0/64/0",
            request_id="req-pillar-1",
            goal_id="goal-pillar",
            goal_revision=1,
            world_session=runtime.navigation_observation_adapter.latest_frame.session.value,
            kind=InteractionKind.PLACE_BLOCK,
            support=(0, 63, 0),
            face="up",
            destination=(0, 64, 0),
            expected_item_id="minecraft:dirt",
            expected_block_id="minecraft:dirt",
            work_position=(0.5, 64.0, 0.5),
            dependencies=((0, 63, 0), (0, 64, 0), (0, 65, 0), (0, 66, 0)),
            work_position_tolerance=0.18,
            posture=PlacementPosture.JUMP_PILLAR,
            material_policy=policy,
        )
        scope = AsyncComputationScope(req.world_session, "task-pillar-l1", 1)
        tx = BlockPlacementTransaction(req, computation_scope=scope)
        profiles = NavigationSessionProfiles.load(CONFIG)
        driver = RuntimeBlockPlacementDriver(
            runtime,
            tx,
            ground_profile=profiles.ground,
            clock_ns=lambda: clock[0],
        )
        driver.start()

        dispatched_y: list[float] = []
        dispatched_actions = []
        for _ in range(90):
            clock[0] += 50_000_000
            pre_y = backend.state.position[1]
            res = driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            if res is not None and res.decision is not None:
                op = res.decision.action.operation
                if type(op) is InteractBlockV1:
                    dispatched_y.append(pre_y)
                    dispatched_actions.append(res.decision.action)
            if tx.report.terminal and driver.source is None:
                break

        self.assertEqual(tx.report.state, PlacementState.COMPLETE, tx.report)
        self.assertEqual(tx.report.attempts, 1)
        self.assertIsNone(driver.source)
        self.assertEqual(backend.placements, [(0, 64, 0)])
        self.assertEqual(backend.scene.solids.get((0, 64, 0)), "minecraft:cobblestone")
        # Clicked ONLY while airborne clear of destination [64, 65] with neutral movement & look!
        self.assertEqual(len(dispatched_y), 1)
        self.assertGreater(dispatched_y[0], 65.0)
        self.assertEqual(dispatched_actions[0].movement, MovementV1())
        self.assertEqual(dispatched_actions[0].look, LookV1())
        # Released ONLY after landing cleanly on top of the new block at y = 65.0!
        self.assertTrue(backend.state.on_ground)
        self.assertAlmostEqual(backend.state.position[1], 65.0, places=5)

    def test_jump_pillar_body_inside_destination_column_is_in_position(self):
        # D172 Fabric sealed box: the robot stood in a self-dug 1x1 pit 0.24 from the
        # cell centre, wall-limited so the approach could not get closer.
        clock = [100_000_000]
        scene = Scene({(0, 63, 0): "minecraft:stone"}, ((-4, 4), (60, 72), (-4, 4)))

        def propose_at(x, z):
            backend = PlacementCalculatorBackend(
                clock, scene, (x, 64.0, z), yaw_degrees=0.0, episode="ep-pillar-column",
                hotbar={0: ("minecraft:dirt", 3)}, selected_hotbar_slot=0,
            )
            runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
            self.assertTrue(runtime.reset(ResetRequestV0(
                "r-pc", "ep-pillar-column", "test", 1, 10_000_000_000)).succeeded)
            self.addCleanup(runtime.close)
            seed_memory(runtime, scene)
            backend.requested_profile = "interaction_v1"
            backend.state = replace(backend.state, pitch_radians=1.5707963267948966)
            req = RequiredInteraction(
                interaction_id="req-pc/place/0/64/0", request_id="req-pc", goal_id="goal-pc",
                goal_revision=1,
                world_session=runtime.navigation_observation_adapter.latest_frame.session.value,
                kind=InteractionKind.PLACE_BLOCK, support=(0, 63, 0), face="up",
                destination=(0, 64, 0), expected_item_id="minecraft:dirt",
                expected_block_id="minecraft:dirt", work_position=(0.5, 64.0, 0.5),
                dependencies=((0, 63, 0), (0, 64, 0)), work_position_tolerance=0.18,
                posture=PlacementPosture.JUMP_PILLAR,
                material_policy=PlacementMaterialPolicy(("minecraft:dirt",)),
            )
            tx = BlockPlacementTransaction(
                req, computation_scope=AsyncComputationScope(req.world_session, "task-pc", 1))
            obs = backend.observation()
            return tx.propose(obs, runtime.navigation_observation_adapter.ingest(obs)).reason

        # 0.24 off centre, footprint x 0.0..0.6 still inside the column: in position.
        self.assertNotEqual(propose_at(0.30, 0.64), "work_position_not_reached")
        # Footprint crosses into the next column: still must approach.
        self.assertEqual(propose_at(0.25, 0.64), "work_position_not_reached")

    def test_jump_pillar_transaction_rejects_ground_and_low_air_and_fast_fall(self):
        clock = [100_000_000]
        solids = {(0, 63, 0): "minecraft:stone"}
        scene = Scene(solids, ((-4, 4), (60, 72), (-4, 4)))
        backend = PlacementCalculatorBackend(
            clock,
            scene,
            (0.5, 64.0, 0.5),
            yaw_degrees=0.0,
            episode="ep-pillar-gate",
            hotbar={0: ("minecraft:dirt", 3)},
            selected_hotbar_slot=0,
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        self.assertTrue(runtime.reset(ResetRequestV0("r-pg", "ep-pillar-gate", "test", 1, 10_000_000_000)).succeeded)
        self.addCleanup(runtime.close)
        seed_memory(runtime, scene)
        backend.requested_profile = "interaction_v1"
        backend.state = replace(backend.state, pitch_radians=1.5707963267948966)

        req = RequiredInteraction(
            interaction_id="req-pg/place/0/64/0",
            request_id="req-pg",
            goal_id="goal-pg",
            goal_revision=1,
            world_session=runtime.navigation_observation_adapter.latest_frame.session.value,
            kind=InteractionKind.PLACE_BLOCK,
            support=(0, 63, 0),
            face="up",
            destination=(0, 64, 0),
            expected_item_id="minecraft:dirt",
            expected_block_id="minecraft:dirt",
            work_position=(0.5, 64.0, 0.5),
            dependencies=((0, 63, 0), (0, 64, 0)),
            work_position_tolerance=0.18,
            posture=PlacementPosture.JUMP_PILLAR,
            material_policy=PlacementMaterialPolicy(("minecraft:dirt",)),
        )
        tx = BlockPlacementTransaction(
            req, computation_scope=AsyncComputationScope(req.world_session, "task-pillar-gate", 1),
        )

        # 1. Grounded and aiming straight down -> requests jump takeoff, NOT click or terminal fail.
        obs = backend.observation()
        frame = runtime.navigation_observation_adapter.ingest(obs)
        p_ground = tx.propose(obs, frame)
        self.assertIsNone(p_ground.operation)
        self.assertEqual(p_ground.reason, "jump_pillar_takeoff_required")
        self.assertEqual(tx.report.state, PlacementState.READY)

        # 2. Airborne at y=64.75 (overlapping destination [64, 65]) -> waits ascending.
        backend.sequence += 1
        backend.movement_tick += 1
        backend.state = replace(
            backend.state,
            position=(0.5, 64.75, 0.5),
            velocity_blocks_per_tick=(0.0, 0.25, 0.0),
            on_ground=False,
        )
        obs2 = backend.observation()
        frame2 = runtime.navigation_observation_adapter.ingest(obs2)
        p_low = tx.propose(obs2, frame2)
        self.assertIsNone(p_low.operation)
        self.assertEqual(p_low.reason, "jump_pillar_ascending")

        # 3. Airborne above 65.0 but already falling fast (-3.0 b/s) -> waits for next jump.
        backend.sequence += 1
        backend.movement_tick += 1
        backend.state = replace(
            backend.state,
            position=(0.5, 65.02, 0.5),
            velocity_blocks_per_tick=(0.0, -0.15, 0.0),
            on_ground=False,
        )
        obs3 = backend.observation()
        frame3 = runtime.navigation_observation_adapter.ingest(obs3)
        p_fall = tx.propose(obs3, frame3)
        self.assertIsNone(p_fall.operation)
        self.assertEqual(p_fall.reason, "jump_pillar_ascending")

        # 4. Airborne near apex (y=65.16, vy=+3.2 b/s) -> emits InteractBlockV1!
        backend.sequence += 1
        backend.movement_tick += 1
        backend.state = replace(
            backend.state,
            position=(0.5, 65.16, 0.5),
            velocity_blocks_per_tick=(0.0, 0.16, 0.0),
            on_ground=False,
        )
        obs4 = backend.observation()
        frame4 = runtime.navigation_observation_adapter.ingest(obs4)
        p_apex = tx.propose(obs4, frame4)
        self.assertEqual(p_apex.operation, InteractBlockV1(0, 63, 0, "up"))
        self.assertEqual(p_apex.reason, "ready_to_place")


class JumpPillarLayer2Tests(unittest.TestCase):
    def setUp(self):
        self.ground = ordinary_profile()
        self.actions = ActionProfiles({"jump_up": jump_profile(), "step": step_profile()})
        self.policy = TerrainChangePolicy(placement=PlacementPolicy(
            material=PlacementMaterialPolicy(("minecraft:dirt", "minecraft:cobblestone")),
            task_budget=6,
            block_cost_equiv_blocks=8.0,
            max_chain_blocks=3,
        ))

    def test_three_and_four_block_walls_plan_jump_pillar_while_five_block_wall_is_rejected(self):
        for height, expected_k in ((3, 2), (4, 3)):
            with self.subTest(wall_height=height):
                solids = _wall_solids(height, approach_len=3, z_half=0)
                world = _world_from_solids(solids, (-1, 7), (62, 74), (-1, 1))
                snap = _snapshot(world, KnownMapBounds(-1, 7, 63, 72, -1, 1, True))
                req = SurfacePlanningRequest(
                    1, f"req-w{height}", "goal-w", 1, SESSION.value,
                    SurfaceNodeId(0, 0, 64, 0), SurfaceNodeId(4, 0, 64 + height, 0),
                )
                plan = plan_terrain_change_route(
                    snap, req, self.ground, self.actions, self.policy, 6,
                )
                self.assertIsNotNone(plan)
                assert plan is not None
                self.assertEqual(plan.step_kind, "jump_pillar")
                self.assertEqual(plan.required_placements, expected_k)
                self.assertEqual(plan.work_node, SurfaceNodeId(2, 0, 64, 0))
                self.assertIs(plan.requirement.posture, PlacementPosture.JUMP_PILLAR)
                self.assertEqual(plan.requirement.support, (2, 63, 0))
                self.assertEqual(plan.requirement.face, "up")
                self.assertEqual(plan.requirement.destination, (2, 64, 0))

        # 5-block wall needs k=4 > max_chain_blocks=3 -> rejected cleanly.
        solids_5 = _wall_solids(5, approach_len=3, z_half=0)
        world_5 = _world_from_solids(solids_5, (-1, 7), (62, 76), (-1, 1))
        snap_5 = _snapshot(world_5, KnownMapBounds(-1, 7, 63, 74, -1, 1, True))
        req_5 = SurfacePlanningRequest(
            1, "req-w5", "goal-w5", 1, SESSION.value,
            SurfaceNodeId(0, 0, 64, 0), SurfaceNodeId(4, 0, 69, 0),
        )
        self.assertIsNone(plan_terrain_change_route(
            snap_5, req_5, self.ground, self.actions, self.policy, 6,
        ))

    def test_never_generates_free_standing_pillars_in_open_air(self):
        solids = {(x, 63, z): "minecraft:stone" for x in range(-2, 3) for z in range(-2, 3)}
        world = _world_from_solids(solids, (-2, 2), (62, 72), (-2, 2))
        bounds = KnownMapBounds(-2, 2, 63, 70, -2, 2, True)
        edges = generate_placement_transitions(
            world.view(),
            SurfaceNodeId(0, 0, 64, 0),
            64.0,
            bounds,
            4.6,
            self.policy,
            6,
            allow_speculative_landing=True,
        )
        self.assertEqual([e for e in edges if e.first_step.kind == "jump_pillar"], [])

    def test_narrow_ledge_against_two_block_cliff_falls_back_to_jump_pillar(self):
        # Single column at x=0 (no room behind for P1b standing_step_assist) facing 2-block cliff at x=1.
        solids = {
            (0, 63, 0): "minecraft:stone",
            (1, 63, 0): "minecraft:stone",
            (1, 64, 0): "minecraft:stone",
            (1, 65, 0): "minecraft:stone",
            (2, 65, 0): "minecraft:stone",
        }
        world = _world_from_solids(solids, (-1, 4), (62, 70), (-1, 1))
        snap = _snapshot(world, KnownMapBounds(-1, 4, 63, 68, -1, 1, True))
        req = SurfacePlanningRequest(
            1, "req-ledge", "goal-ledge", 1, SESSION.value,
            SurfaceNodeId(0, 0, 64, 0), SurfaceNodeId(2, 0, 66, 0),
        )
        plan = plan_terrain_change_route(
            snap, req, self.ground, self.actions, self.policy, 4,
        )
        self.assertIsNotNone(plan)
        assert plan is not None
        self.assertEqual(plan.step_kind, "jump_pillar")
        self.assertEqual(plan.required_placements, 1)
        self.assertEqual(plan.requirement.destination, (0, 64, 0))


class JumpPillarEndToEndSimulationTests(unittest.TestCase):
    def _profiles(self) -> NavigationSessionProfiles:
        profiles = NavigationSessionProfiles.load(CONFIG)
        return replace(profiles, action_profiles=ActionProfiles({
            name: tuple(p for p in profiles.action_profiles.profiles_for(name)
                        if not isinstance(p, AirMotionProfile))
            for name in profiles.action_profiles
        }))

    def test_known_map_driver_pillars_up_two_blocks_and_climbs_three_block_wall(self):
        clock = [100_000_000]
        solids = _wall_solids(3, approach_len=3, z_half=1)
        scene = Scene(solids, ((-10, 14), (56, 78), (-10, 10)))
        backend = PlacementCalculatorBackend(
            clock,
            scene,
            (0.5, 64.0, 0.5),
            yaw_degrees=-90.0,
            episode="ep-pillar-wall3",
            hotbar={0: ("minecraft:iron_pickaxe", 1), 2: ("minecraft:cobblestone", 8)},
            selected_hotbar_slot=0,
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        self.assertTrue(runtime.reset(ResetRequestV0("r-pw3", "ep-pillar-wall3", "test", 1, 10_000_000_000)).succeeded)
        self.addCleanup(runtime.close)
        seed_memory(runtime, scene)

        policy = TerrainChangePolicy(placement=PlacementPolicy(
            material=PlacementMaterialPolicy(("minecraft:dirt", "minecraft:cobblestone")),
            task_budget=6,
            block_cost_equiv_blocks=8.0,
            max_chain_blocks=3,
        ))
        session = NavigationSession(
            "d156-pillar-wall3",
            self._profiles(),
            planner_worker=_InlinePlanner(),
            terrain_change_policy=policy,
            clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close)
        driver = RuntimeWorldChangeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        goal = GoalState(
            Aabb(4.2, 66.95, 0.2, 4.8, 67.05, 0.8),
            GoalSupport.SOLID,
            frozenset({MovementMode.WALK}),
            frozenset({"standing"}),
            0.6,
        )
        driver.start("goal-wall3", 1, goal, clock[0])
        for _ in range(420):
            clock[0] += 50_000_000
            driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            if driver.report.terminal:
                break

        self.assertEqual(driver.report.state, "success", driver.report)
        self.assertEqual(driver.report.confirmed_placements, 2)
        self.assertEqual(backend.placements, [(2, 64, 0), (2, 65, 0)])
        self.assertGreaterEqual(backend.state.position[1], 66.95)
        driver.release()

    def test_exploration_driver_pillars_over_u_trap_three_block_wall_in_unknown_world(self):
        # Real u_trap_scene: agent starts inside a 3-block high U-trap facing the wall
        # (z=38) with the goal behind it (z=43.5). World is completely unknown at start.
        from tests.sim.maze_scenes import u_trap_scene
        from tests.sim.runner import _goal

        scene, start, goal_pos = u_trap_scene()
        clock = [100_000_000]
        backend = _VisionPlacementBackend(
            clock,
            scene,
            start,
            yaw_degrees=0.0,
            episode="ep-exp-utrap",
            hotbar={0: ("minecraft:iron_pickaxe", 1), 1: ("minecraft:cobblestone", 16)},
            selected_hotbar_slot=0,
            full_view_air=True,
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        self.assertTrue(runtime.reset(ResetRequestV0("r-eut", "ep-exp-utrap", "test", 1, 10_000_000_000)).succeeded)
        self.addCleanup(runtime.close)

        profiles = NavigationSessionProfiles.load(CONFIG)
        session = NavigationSession(
            "d156-exp-utrap",
            profiles,
            planner_worker=_InlinePlanner(),
            clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close)
        nav = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        policy = TerrainChangePolicy(placement=PlacementPolicy(
            material=PlacementMaterialPolicy(("minecraft:dirt", "minecraft:cobblestone")),
            task_budget=6,
            block_cost_equiv_blocks=8.0,
            max_chain_blocks=3,
        ))
        driver = ExplorationDriver(
            nav,
            task_id="task-exp-utrap",
            goal_id="goal-exp-utrap",
            goal=_goal(goal_pos),
            profiles=profiles,
            clock_ns=lambda: clock[0],
            search_worker=_InlineExplorationWorker(),
            terrain_change_policy=policy,
        )
        self.addCleanup(driver.close)
        driver.start(clock[0])
        ticks = 0
        for i in range(420):
            ticks = i + 1
            clock[0] += 50_000_000
            driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            if driver.state in {ExplorationState.ARRIVED, ExplorationState.NO_ROUTE, ExplorationState.FAILED}:
                if driver.released:
                    break

        self.assertEqual(driver.state, ExplorationState.ARRIVED, driver.reason)
        self.assertEqual(driver.confirmed_placements, 2)
        self.assertEqual(len(backend.placements), 2)
        self.assertLess(ticks, 240)
        self.assertGreaterEqual(backend.state.position[2], 43.0)

    def test_exploration_with_policy_and_empty_hotbar_has_zero_regression_on_u_trap(self):
        # D156 policy enabled (default equiv=4.0), but hotbar contains ONLY a pickaxe (0 blocks).
        # Inventory pre-gating must disable placement from tick 0 so the agent matches pure movement
        # bit-for-bit without wasting ticks walking to the wall first.
        from tests.sim.maze_scenes import u_trap_scene
        from tests.sim.runner import _goal

        scene, start, goal_pos = u_trap_scene()
        profiles = NavigationSessionProfiles.load(CONFIG)

        def run_utrap(policy):
            clock = [100_000_000]
            backend = _VisionPlacementBackend(
                clock,
                scene,
                start,
                yaw_degrees=0.0,
                episode="ep-utrap-empty",
                hotbar={0: ("minecraft:iron_pickaxe", 1)},
                selected_hotbar_slot=0,
                full_view_air=True,
            )
            runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
            self.assertTrue(runtime.reset(ResetRequestV0("r-ue", "ep-utrap-empty", "test", 1, 10_000_000_000)).succeeded)
            self.addCleanup(runtime.close)
            session = NavigationSession(
                "d156-utrap-empty",
                profiles,
                planner_worker=_InlinePlanner(),
                clock_ns=lambda: clock[0],
            )
            self.addCleanup(session.close)
            nav = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
            driver = ExplorationDriver(
                nav,
                task_id="task-utrap-empty",
                goal_id="goal-utrap-empty",
                goal=_goal(goal_pos),
                profiles=profiles,
                clock_ns=lambda: clock[0],
                search_worker=_InlineExplorationWorker(),
                terrain_change_policy=policy,
            )
            self.addCleanup(driver.close)
            driver.start(clock[0])
            ticks = 0
            for i in range(420):
                ticks = i + 1
                clock[0] += 50_000_000
                driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
                if driver.state in {ExplorationState.ARRIVED, ExplorationState.NO_ROUTE, ExplorationState.FAILED}:
                    if driver.released:
                        break
            return driver.state, ticks, driver.confirmed_placements, list(backend.placements), driver._decisions.effective_placement_budget

        pure_state, pure_ticks, pure_placed, _, _ = run_utrap(None)
        d156_state, d156_ticks, d156_placed, d156_blocks, eff_budget = run_utrap(TerrainChangePolicy())
        self.assertEqual(pure_state, ExplorationState.ARRIVED)
        self.assertEqual(d156_state, ExplorationState.ARRIVED)
        self.assertEqual(pure_placed, 0)
        self.assertEqual(d156_placed, 0)
        self.assertEqual(d156_blocks, [])
        self.assertEqual(eff_budget, 0)
        self.assertEqual(d156_ticks, pure_ticks)

    def test_known_map_with_policy_and_empty_hotbar_takes_detour_with_zero_regression(self):
        from tests.motion_nav.test_d156_terrain_change_phase1 import _cliff_scene

        scene = _cliff_scene(with_long_detour=True)
        profiles = NavigationSessionProfiles.load(CONFIG)
        goal = GoalState(
            Aabb(4.2, 65.95, 0.2, 4.8, 66.05, 0.8),
            GoalSupport.SOLID,
            frozenset({MovementMode.WALK}),
            frozenset({"standing"}),
            0.6,
        )

        def run_detour(policy):
            clock = [100_000_000]
            backend = PlacementCalculatorBackend(
                clock, scene, (0.5, 64.0, 0.5), yaw_degrees=-90.0, episode="ep-km-empty",
                hotbar={0: ("minecraft:iron_pickaxe", 1)}, selected_hotbar_slot=0,
            )
            runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
            self.assertTrue(runtime.reset(ResetRequestV0("r-kme", "ep-km-empty", "test", 1, 10_000_000_000)).succeeded)
            self.addCleanup(runtime.close)
            seed_memory(runtime, scene)
            session = NavigationSession(
                "d156-km-empty", profiles, planner_worker=_InlinePlanner(),
                planning_margin_cells=12, terrain_change_policy=policy,
                clock_ns=lambda: clock[0],
            )
            self.addCleanup(session.close)
            driver = RuntimeWorldChangeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
            driver.start("goal-kme", 1, goal, clock[0])
            ticks = 0
            for _ in range(360):
                ticks += 1
                clock[0] += 50_000_000
                driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
                if driver.report.terminal:
                    break
            state = driver.report.state
            placed = driver.report.confirmed_placements
            driver.release()
            return state, ticks, placed

        pure_state, pure_ticks, _ = run_detour(None)
        d156_state, d156_ticks, d156_placed = run_detour(TerrainChangePolicy())
        self.assertEqual(pure_state, "success")
        self.assertEqual(d156_state, "success")
        self.assertEqual(d156_placed, 0)
        self.assertEqual(d156_ticks, pure_ticks)

    def test_speculative_placement_neighbors_respect_budget_and_require_visible_cliff(self):
        from mc2p.motion_nav.terrain_change_planner import (
            generate_speculative_placement_neighbors,
        )
        from mc2p.motion_nav.world_model import (
            BlockGeometry, ObservationStamp, WorldKnowledge, WorldSessionId, WorldView,
        )

        # Unvisited shelf at (0, 66, 11) (floor (0, 65, 11) is UNKNOWN) facing a visible +2 ledge at z=12.
        session = WorldSessionId("d156-speculative-test")
        world = WorldKnowledge(session)
        stamp = ObservationStamp(session, 1, 1, "test", 1)
        world.confirm_air(stamp, tuple(
            (0, y, z) for z in (11, 12) for y in (66, 67, 68, 69)
            if not (z == 12 and y in (66, 67))
        ))
        world.observe_blocks(stamp, {
            (0, 66, 12): BlockGeometry.full_cube("minecraft:stone"),
            (0, 67, 12): BlockGeometry.full_cube("minecraft:stone"),
        })
        bounds = KnownMapBounds(-2, 2, 62, 72, 8, 15, True)
        policy = TerrainChangePolicy(placement=PlacementPolicy(task_budget=6, block_cost_equiv_blocks=4.0, max_chain_blocks=3))

        # With remaining_budget=1, reaches (0, 68.0, 12) spending 1 block, never empty sky.
        edges = generate_speculative_placement_neighbors(
            world.view(), (0, 66.0, 11), bounds, 5.0, policy, remaining_budget=1,
        )
        self.assertEqual([(end, k) for end, k, _ in edges], [((0, 68.0, 12), 1)])
        # With remaining_budget=0, produces no placement continuation.
        self.assertEqual(
            generate_speculative_placement_neighbors(
                world.view(), (0, 66.0, 11), bounds, 5.0, policy, remaining_budget=0,
            ),
            (),
        )

    def test_exploration_driver_climbs_sealed_two_step_with_speculative_multi_stage_plan(self):
        from tests.sim.d156_scenes import D156_SCENE_NAMES, d156_scene
        from tests.sim.runner import _goal
        from scripts.exploration_fabric_runtime import build_fixture

        # Verify all 5 mandatory-placement scenes construct valid Fabric fixtures.
        for idx, name in enumerate(D156_SCENE_NAMES):
            fixture = build_fixture(name, idx)
            self.assertLessEqual(fixture.forceload_chunks, 256)

        scene, start, goal_pos, yaw = d156_scene("d156-sealed-two-step")
        clock = [100_000_000]
        backend = _VisionPlacementBackend(
            clock, scene, start, yaw_degrees=yaw, episode="ep-sealed-two-step",
            hotbar={0: ("minecraft:iron_pickaxe", 1), 1: ("minecraft:cobblestone", 16)},
            selected_hotbar_slot=0, full_view_air=True,
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        self.assertTrue(runtime.reset(ResetRequestV0("r-s2s", "ep-sealed-two-step", "test", 1, 10_000_000_000)).succeeded)
        self.addCleanup(runtime.close)
        profiles = NavigationSessionProfiles.load(CONFIG)
        session = NavigationSession(
            "d156-sealed-two-step", profiles, planner_worker=_InlinePlanner(), clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close)
        nav = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        driver = ExplorationDriver(
            nav, task_id="task-s2s", goal_id="goal-s2s", goal=_goal(goal_pos),
            profiles=profiles, clock_ns=lambda: clock[0],
            search_worker=_InlineExplorationWorker(),
            terrain_change_policy=TerrainChangePolicy(placement=PlacementPolicy(task_budget=6, block_cost_equiv_blocks=4.0)),
        )
        self.addCleanup(driver.close)
        driver.start(clock[0])
        for _ in range(360):
            clock[0] += 50_000_000
            driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            if driver.state in {ExplorationState.ARRIVED, ExplorationState.NO_ROUTE, ExplorationState.FAILED}:
                if driver.released:
                    break
        self.assertEqual(driver.state, ExplorationState.ARRIVED, driver.reason)
        self.assertEqual(driver.confirmed_placements, 2)


class UnboundedAtomicAndChainedPlacementTests(unittest.TestCase):
    def _run_exploration_scene(
        self,
        scene_name: str,
        *,
        cobble_count: int = 64,
        policy: TerrainChangePolicy | None = None,
        max_ticks: int = 700,
    ):
        from tests.sim.d156_scenes import d156_scene
        from tests.sim.runner import _goal

        scene, start, goal_pos, yaw = d156_scene(scene_name)
        clock = [100_000_000]
        backend = _VisionPlacementBackend(
            clock, scene, start, yaw_degrees=yaw, episode=f"ep-{scene_name}",
            hotbar={0: ("minecraft:iron_pickaxe", 1), 1: ("minecraft:cobblestone", cobble_count)},
            selected_hotbar_slot=0, full_view_air=True,
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        self.assertTrue(runtime.reset(ResetRequestV0(f"r-{scene_name}", f"ep-{scene_name}", "test", 1, 10_000_000_000)).succeeded)
        self.addCleanup(runtime.close)
        profiles = NavigationSessionProfiles.load(CONFIG)
        session = NavigationSession(
            scene_name, profiles, planner_worker=_InlinePlanner(), clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close)
        nav = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        driver = ExplorationDriver(
            nav, task_id=f"task-{scene_name}", goal_id=f"goal-{scene_name}", goal=_goal(goal_pos),
            profiles=profiles, clock_ns=lambda: clock[0],
            search_worker=_InlineExplorationWorker(),
            terrain_change_policy=(
                TerrainChangePolicy(placement=PlacementPolicy(task_budget=None, block_cost_equiv_blocks=4.0, max_chain_blocks=None))
                if policy is None else policy
            ),
        )
        self.addCleanup(driver.close)
        driver.start(clock[0])
        ticks = 0
        for ticks in range(1, max_ticks + 1):
            clock[0] += 50_000_000
            driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            if driver.state in {ExplorationState.ARRIVED, ExplorationState.NO_ROUTE, ExplorationState.FAILED}:
                if driver.released:
                    break
        return driver, ticks

    def test_known_map_unbounded_atomic_plans_10_block_cliff_12_block_chasm_and_overhang(self):
        from mc2p.motion_nav.known_map_planner import KnownMapSnapshot
        from mc2p.motion_nav.terrain_change_planner import (
            next_chained_placement_step,
            plan_terrain_change_route,
        )
        from mc2p.motion_nav.world_model import (
            BlockGeometry, ObservationStamp, WorldKnowledge, WorldSessionId, WorldView,
        )
        from tests.sim.d156_scenes import d156_scene

        profiles = NavigationSessionProfiles.load(CONFIG)
        policy = TerrainChangePolicy(placement=PlacementPolicy(task_budget=None, block_cost_equiv_blocks=4.0, max_chain_blocks=None))

        for scene_name, expected_kind, min_blocks in (
            ("d156-tall-cliff-10", "jump_pillar", 9),
            ("d156-wide-chasm-12", "sneak_bridge", 12),
            ("d156-overhang-cliff", "jump_pillar", 5),
            ("d156-cliff-descent-10", "sneak_descend", 4),
            ("d156-open-cliff-descent-8", "sneak_descend", 3),
            ("d156-irregular-cliff-descent", "sneak_descend", 2),
        ):
            scene, start, goal_pos, _ = d156_scene(scene_name)
            session = WorldSessionId(f"known-{scene_name}")
            world = WorldKnowledge(session)
            stamp = ObservationStamp(session, 1, 1, "test", 1)
            (min_x, max_x), (min_y, max_y), (min_z, max_z) = scene.volume
            blocks = {
                pos: BlockGeometry.full_cube(block_id)
                for pos, block_id in scene.solids.items()
            }
            world.observe_blocks(stamp, blocks)
            air_cells = tuple(
                (x, y, z)
                for x in range(min_x, max_x + 1)
                for y in range(min_y, max_y + 1)
                for z in range(min_z, max_z + 1)
                if (x, y, z) not in scene.solids
            )
            world.confirm_air(stamp, air_cells)
            bounds = KnownMapBounds(min_x, max_x, min_y, max_y, min_z, max_z, True)
            detached = WorldView.detached(
                session, 1, 1, dict(world.view().known_cells((min_x, max_x, min_y, max_y, min_z, max_z))),
            )
            snapshot = KnownMapSnapshot(detached, bounds)
            request = SurfacePlanningRequest(
                1, f"req-{scene_name}", f"goal-{scene_name}", 1, session.value,
                SurfaceNodeId(int(start[0]), int(start[2]), int(start[1]), 0),
                SurfaceNodeId(int(goal_pos[0]), int(goal_pos[2]), int(goal_pos[1]), 0),
            )
            plan = plan_terrain_change_route(
                snapshot, request, profiles.ground, profiles.action_profiles,
                policy, remaining_budget=64,
            )
            self.assertIsNotNone(plan, f"expected unbounded plan for {scene_name}")
            self.assertEqual(plan.step_kind, expected_kind, scene_name)
            self.assertGreaterEqual(plan.required_placements, min_blocks, scene_name)
            self.assertLess(plan.expanded_nodes, 2500, scene_name)

        # Verify next_chained_placement_step stops safely on unexpected overhang or far bank.
        session = WorldSessionId("chain-safety")
        world = WorldKnowledge(session)
        stamp = ObservationStamp(session, 1, 1, "test", 1)
        world.observe_blocks(stamp, {
            (0, 64, 6): BlockGeometry.full_cube("minecraft:cobblestone"),
            (0, 65, 7): BlockGeometry.full_cube("minecraft:stone"),
            (0, 67, 6): BlockGeometry.full_cube("minecraft:stone"),  # unexpected overhang!
        })
        world.confirm_air(stamp, ((0, 65, 6), (0, 66, 6)))
        prev_pillar = RequiredInteraction(
            "p1", "req", "goal", 1, session.value, InteractionKind.PLACE_BLOCK,
            (0, 63, 6), "up", (0, 64, 6), "minecraft:cobblestone", "minecraft:cobblestone",
            (0.5, 64.0, 6.5), ((0, 63, 6), (0, 64, 6)),
            posture=PlacementPosture.JUMP_PILLAR,
        )
        self.assertIsNone(next_chained_placement_step(world.view(), "jump_pillar", prev_pillar))

    def test_exploration_chains_10_block_cliff_12_block_chasm_and_overhang_cliff(self):
        from tests.sim.d156_scenes import D156_SCENE_NAMES
        from scripts.exploration_fabric_runtime import build_fixture

        for idx, name in enumerate(D156_SCENE_NAMES):
            fixture = build_fixture(name, idx)
            self.assertLessEqual(fixture.forceload_chunks, 256)

        cliff_driver, cliff_ticks = self._run_exploration_scene("d156-tall-cliff-10", max_ticks=600)
        self.assertEqual(cliff_driver.state, ExplorationState.ARRIVED, cliff_driver.reason)
        self.assertEqual(cliff_driver.confirmed_placements, 9)
        self.assertLess(cliff_ticks, 320, f"chained 9-block pillar should be fast, took {cliff_ticks} ticks")

        chasm_driver, chasm_ticks = self._run_exploration_scene("d156-wide-chasm-12", max_ticks=700)
        self.assertEqual(chasm_driver.state, ExplorationState.ARRIVED, chasm_driver.reason)
        self.assertEqual(chasm_driver.confirmed_placements, 12)
        self.assertLess(chasm_ticks, 450, f"chained 12-block bridge should be fast, took {chasm_ticks} ticks")

        overhang_driver, _ = self._run_exploration_scene("d156-overhang-cliff", max_ticks=600)
        self.assertEqual(overhang_driver.state, ExplorationState.ARRIVED, overhang_driver.reason)
        self.assertGreaterEqual(overhang_driver.confirmed_placements, 5)

    def test_exploration_safely_descends_10_block_canyon_and_8_block_open_cliff(self):
        canyon_driver, _ = self._run_exploration_scene("d156-cliff-descent-10", max_ticks=600)
        self.assertEqual(canyon_driver.state, ExplorationState.ARRIVED, canyon_driver.reason)
        self.assertEqual(canyon_driver.confirmed_placements, 4)

        open_driver, open_ticks = self._run_exploration_scene("d156-open-cliff-descent-8", max_ticks=600)
        self.assertEqual(open_driver.state, ExplorationState.ARRIVED, open_driver.reason)
        self.assertEqual(open_driver.confirmed_placements, 3)
        self.assertLess(open_ticks, 340, f"open cliff descent should be decisive, took {open_ticks} ticks")

        irregular_driver, _ = self._run_exploration_scene("d156-irregular-cliff-descent", max_ticks=600)
        self.assertEqual(irregular_driver.state, ExplorationState.ARRIVED, irregular_driver.reason)
        self.assertGreaterEqual(irregular_driver.confirmed_placements, 2)


if __name__ == "__main__":
    unittest.main()
