from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import unittest

from mc2p.contracts.action_v1 import InteractBlockV1, SelectHotbarV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.air_motion import AirMotionProfile
from mc2p.motion_nav.exploration_search import (
    ExplorationSearchEngine, SearchResult, _fact_scope, planning_bounds,
)
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds,
    KnownMapSnapshotBuilder,
    SnapshotBuildStatus,
    SurfacePlanningRequest,
)
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
from mc2p.motion_nav.navigation_session import (
    NavigationSession,
    NavigationSessionProfiles,
    NavigationSessionState,
)
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.motion_nav.terrain_change_planner import (
    PlacementPolicy,
    TerrainChangePolicy,
    plan_terrain_change_route,
)
from mc2p.motion_nav.world_interaction import (
    PlacementMaterialPolicy,
    PlacementPosture,
)
from mc2p.motion_nav.world_model import (
    Aabb,
    BlockGeometry,
    ObservationStamp,
    WorldKnowledge,
    WorldSessionId,
    WorldView,
)
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.exploration_decisions import ExplorationState
from mc2p.skills.exploration_driver import ExplorationDriver
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.world_change_navigation_driver import RuntimeWorldChangeNavigationDriver
from tests.motion_nav.test_b07_step_route import step_profile
from tests.motion_nav.test_b07_surface_planning import ordinary_profile
from tests.motion_nav.test_jump_up import jump_profile
from tests.motion_nav.test_navigation_session import _InlinePlanner
from tests.sim.backend import Scene
from tests.sim.placement_backend import PlacementCalculatorBackend
from tests.sim.runner import seed_memory
from tests.test_player_runtime import _RecordingTrace


CONFIG = Path(__file__).resolve().parents[2] / "config/motion-navigation"
SESSION = WorldSessionId("d156-phase1-world")
STAMP = ObservationStamp(SESSION, 1, 1, "clock", 1)


def _world_from_solids(solids: dict[tuple[int, int, int], str],
                       x_range: tuple[int, int],
                       y_range: tuple[int, int],
                       z_range: tuple[int, int]) -> WorldKnowledge:
    world = WorldKnowledge(SESSION)
    blocks = {pos: BlockGeometry.full_cube(mat) for pos, mat in solids.items()}
    air = [
        (x, y, z)
        for x in range(x_range[0], x_range[1] + 1)
        for y in range(y_range[0], y_range[1] + 1)
        for z in range(z_range[0], z_range[1] + 1)
        if (x, y, z) not in blocks
    ]
    world.observe_blocks(STAMP, blocks)
    world.confirm_air(STAMP, tuple(sorted(air)))
    return world


def _snapshot(world: WorldKnowledge, bounds: KnownMapBounds):
    builder = KnownMapSnapshotBuilder(world.view(), bounds)
    progress = builder.advance(world.view(), 50_000)
    assert progress.status is SnapshotBuildStatus.COMPLETE
    return progress.snapshot


def _detour_corridor_solids(*, detour_depth: int, pit_floor: bool) -> dict[tuple[int, int, int], str]:
    """Corridor from x=0 to x=2 with a gap at (1,63,0) and a U-shaped detour of length 2*detour_depth."""
    solids: dict[tuple[int, int, int], str] = {}
    # Start (0,63,0) and goal (2,63,0)
    solids[(0, 63, 0)] = "minecraft:stone"
    solids[(2, 63, 0)] = "minecraft:stone"
    if pit_floor:
        solids[(1, 62, 0)] = "minecraft:stone"
    # Side detour going +z to detour_depth, crossing x=1, returning to z=0.
    for z in range(1, detour_depth + 1):
        solids[(0, 63, z)] = "minecraft:stone"
        solids[(2, 63, z)] = "minecraft:stone"
    solids[(1, 63, detour_depth)] = "minecraft:stone"
    return solids


class TerrainChangeLayer2Tests(unittest.TestCase):
    def setUp(self):
        self.ground = ordinary_profile()
        self.actions = ActionProfiles({"jump_up": jump_profile(), "step": step_profile()})
        self.policy = TerrainChangePolicy(placement=PlacementPolicy(
            material=PlacementMaterialPolicy(("minecraft:dirt", "minecraft:cobblestone")),
            task_budget=4,
            block_cost_equiv_blocks=8.0,
            max_chain_blocks=3,
        ))

    def test_short_detour_prefers_pure_movement_while_long_detour_places_standing_fill(self):
        # Short detour (depth=2 -> +4 blocks < N=8): pure movement wins.
        short_world = _world_from_solids(
            _detour_corridor_solids(detour_depth=2, pit_floor=True),
            (-1, 4), (60, 68), (-1, 4),
        )
        short_snap = _snapshot(short_world, KnownMapBounds(-1, 4, 63, 66, -1, 4, True))
        req = SurfacePlanningRequest(
            1, "req-short", "goal-1", 1, SESSION.value,
            SurfaceNodeId(0, 0, 64, 0), SurfaceNodeId(2, 0, 64, 0),
        )
        self.assertIsNone(plan_terrain_change_route(
            short_snap, req, self.ground, self.actions, self.policy, 4,
        ))

        # Long detour (depth=10 -> +20 blocks > N=8 + place_ticks): standing pit fill wins!
        long_world = _world_from_solids(
            _detour_corridor_solids(detour_depth=10, pit_floor=True),
            (-1, 4), (60, 68), (-1, 12),
        )
        long_snap = _snapshot(long_world, KnownMapBounds(-1, 4, 63, 66, -1, 12, True))
        req_long = SurfacePlanningRequest(
            1, "req-long", "goal-1", 1, SESSION.value,
            SurfaceNodeId(0, 0, 64, 0), SurfaceNodeId(2, 0, 64, 0),
        )
        plan = plan_terrain_change_route(
            long_snap, req_long, self.ground, self.actions, self.policy, 4,
        )
        self.assertIsNotNone(plan)
        assert plan is not None
        self.assertEqual(plan.step_kind, "standing_fill")
        self.assertEqual(plan.required_placements, 1)
        self.assertIs(plan.requirement.posture, PlacementPosture.STANDING)
        self.assertFalse(plan.requirement.requires_sneak)
        self.assertEqual(plan.requirement.support, (1, 62, 0))
        self.assertEqual(plan.requirement.face, "up")
        self.assertEqual(plan.requirement.destination, (1, 63, 0))

    def test_deep_gap_uses_sneak_bridge_instead_of_standing_fill(self):
        deep_world = _world_from_solids(
            _detour_corridor_solids(detour_depth=10, pit_floor=False),
            (-1, 4), (60, 68), (-1, 12),
        )
        snap = _snapshot(deep_world, KnownMapBounds(-1, 4, 63, 66, -1, 12, True))
        req = SurfacePlanningRequest(
            1, "req-deep", "goal-1", 1, SESSION.value,
            SurfaceNodeId(0, 0, 64, 0), SurfaceNodeId(2, 0, 64, 0),
        )
        plan = plan_terrain_change_route(
            snap, req, self.ground, self.actions, self.policy, 4,
        )
        self.assertIsNotNone(plan)
        assert plan is not None
        self.assertEqual(plan.step_kind, "sneak_bridge")
        self.assertIs(plan.requirement.posture, PlacementPosture.SNEAK_EDGE)
        self.assertTrue(plan.requirement.requires_sneak)
        self.assertEqual(plan.requirement.support, (0, 63, 0))
        self.assertEqual(plan.requirement.face, "east")
        self.assertEqual(plan.requirement.destination, (1, 63, 0))

    def test_two_block_cliff_plans_standing_step_assist(self):
        solids: dict[tuple[int, int, int], str] = {}
        # Flat approach x=0..2 at feet y=64 (floor y=63)
        for x in range(0, 3):
            solids[(x, 63, 0)] = "minecraft:stone"
        # 2-block cliff at x=3..4 (floor tops at y=66 -> solid blocks y=63,64,65)
        for x in range(3, 5):
            for y in (63, 64, 65):
                solids[(x, y, 0)] = "minecraft:stone"
        world = _world_from_solids(solids, (-1, 6), (62, 70), (-1, 1))
        snap = _snapshot(world, KnownMapBounds(-1, 6, 63, 68, -1, 1, True))
        req = SurfacePlanningRequest(
            1, "req-cliff", "goal-cliff", 1, SESSION.value,
            SurfaceNodeId(0, 0, 64, 0), SurfaceNodeId(4, 0, 66, 0),
        )
        plan = plan_terrain_change_route(
            snap, req, self.ground, self.actions, self.policy, 4,
        )
        self.assertIsNotNone(plan)
        assert plan is not None
        self.assertEqual(plan.step_kind, "standing_step_assist")
        self.assertEqual(plan.required_placements, 1)
        self.assertEqual(plan.work_node, SurfaceNodeId(1, 0, 64, 0))
        self.assertIs(plan.requirement.posture, PlacementPosture.STANDING)
        self.assertEqual(plan.requirement.support, (2, 63, 0))
        self.assertEqual(plan.requirement.face, "up")
        self.assertEqual(plan.requirement.destination, (2, 64, 0))


def _cliff_scene(*, with_long_detour: bool = False) -> Scene:
    solids: dict[tuple[int, int, int], str] = {}
    for x in range(-1, 3):
        for z in range(-1, 2):
            solids[(x, 63, z)] = "minecraft:stone"
    for x in range(3, 6):
        for z in range(-1, 2):
            for y in (63, 64, 65):
                solids[(x, y, z)] = "minecraft:stone"
    if with_long_detour:
        # 2-step stair detour out at z=9 (total detour ~22 blocks, inside expanded scope).
        for z in range(2, 10):
            solids[(2, 63, z)] = "minecraft:stone"
            solids[(3, 65, z)] = "minecraft:stone"
            solids[(3, 64, z)] = "minecraft:stone"
            solids[(3, 63, z)] = "minecraft:stone"
        solids[(2, 64, 9)] = "minecraft:stone"
    return Scene(solids, ((-12, 16), (58, 74), (-12, 18 if with_long_detour else 12)))


class _InlineExplorationWorker:
    """Synchronous worker verifying SearchResult wire encoding without spawning."""

    def __init__(self) -> None:
        self._engine = ExplorationSearchEngine()
        self._results: list[SearchResult] = []
        self._observed_revision: int | None = None
        self.ready = True

    def bind(self, world, task) -> None:
        self._engine = ExplorationSearchEngine()
        self._results.clear()
        self._observed_revision = world.geometry_revision

    def observe_world(self, world, changed_cells=None):
        if changed_cells is not None:
            self._observed_revision = world.geometry_revision
            return changed_cells
        previous = self._observed_revision
        self._observed_revision = world.geometry_revision
        if previous is None:
            return None
        return world.changes_since(previous)

    def submit(self, task, world, changed_cells=None) -> bool:
        detached = WorldView.detached(
            world.session,
            world.geometry_revision,
            world.evidence_revision,
            dict(world.known_cells(_fact_scope(planning_bounds(task)))),
        )
        raw = self._engine.search(detached, task).to_wire()
        self._results.append(SearchResult.from_wire(raw))
        return True

    def poll(self) -> SearchResult | None:
        return self._results.pop(0) if self._results else None

    def release(self) -> None:
        self._results.clear()

    def close(self) -> None:
        self._results.clear()

    def take_timings(self) -> dict:
        return {}


class EndToEndTerrainChangeSimulationTests(unittest.TestCase):
    def _profiles(self) -> NavigationSessionProfiles:
        profiles = NavigationSessionProfiles.load(CONFIG)
        return replace(profiles, action_profiles=ActionProfiles({
            name: tuple(p for p in profiles.action_profiles.profiles_for(name)
                        if not isinstance(p, AirMotionProfile))
            for name in profiles.action_profiles
        }))

    def test_known_map_driver_places_standing_step_block_and_climbs_two_block_cliff(self):
        clock = [100_000_000]
        scene = _cliff_scene(with_long_detour=False)
        backend = PlacementCalculatorBackend(
            clock,
            scene,
            (0.5, 64.0, 0.5),
            yaw_degrees=-90.0,
            episode="ep-cliff",
            hotbar={0: ("minecraft:iron_pickaxe", 1), 2: ("minecraft:cobblestone", 4)},
            selected_hotbar_slot=0,
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        reset = runtime.reset(ResetRequestV0("reset-cliff", "ep-cliff", "test", 1, 10_000_000_000))
        self.assertTrue(reset.succeeded, reset.failure)
        self.addCleanup(runtime.close)
        seed_memory(runtime, scene)

        policy = TerrainChangePolicy(placement=PlacementPolicy(
            material=PlacementMaterialPolicy(("minecraft:dirt", "minecraft:cobblestone")),
            task_budget=3,
            block_cost_equiv_blocks=8.0,
            max_chain_blocks=3,
        ))
        session = NavigationSession(
            "d156-cliff-known",
            self._profiles(),
            planner_worker=_InlinePlanner(),
            terrain_change_policy=policy,
            clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close)
        driver = RuntimeWorldChangeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        goal = GoalState(
            Aabb(4.2, 65.95, 0.2, 4.8, 66.05, 0.8),
            GoalSupport.SOLID,
            frozenset({MovementMode.WALK}),
            frozenset({"standing"}),
            0.6,
        )
        driver.start("goal-cliff", 1, goal, clock[0])
        for _ in range(260):
            clock[0] += 50_000_000
            driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            if driver.report.terminal:
                break

        self.assertEqual(driver.report.state, "success", driver.report)
        self.assertEqual(driver.report.confirmed_placements, 1)
        self.assertEqual(session.bridge_remaining, 2)
        self.assertEqual(backend.placements, [(2, 64, 0)])
        self.assertEqual(backend.scene.solids.get((2, 64, 0)), "minecraft:cobblestone")
        self.assertGreaterEqual(backend.state.position[1], 65.95)
        driver.release()

    def test_exploration_driver_places_standing_step_block_and_climbs_cliff(self):
        clock = [100_000_000]
        scene = _cliff_scene(with_long_detour=False)
        backend = PlacementCalculatorBackend(
            clock,
            scene,
            (0.5, 64.0, 0.5),
            yaw_degrees=-90.0,
            episode="ep-exp-cliff",
            hotbar={0: ("minecraft:iron_pickaxe", 1), 3: ("minecraft:dirt", 4)},
            selected_hotbar_slot=0,
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        reset = runtime.reset(ResetRequestV0("reset-exp-cliff", "ep-exp-cliff", "test", 1, 10_000_000_000))
        self.assertTrue(reset.succeeded, reset.failure)
        self.addCleanup(runtime.close)
        seed_memory(runtime, scene)

        profiles = self._profiles()
        session = NavigationSession(
            "d156-cliff-explore",
            profiles,
            planner_worker=_InlinePlanner(),
            clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close)
        nav = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        policy = TerrainChangePolicy(placement=PlacementPolicy(
            material=PlacementMaterialPolicy(("minecraft:dirt", "minecraft:cobblestone")),
            task_budget=3,
            block_cost_equiv_blocks=8.0,
            max_chain_blocks=3,
        ))
        goal = GoalState(
            Aabb(4.2, 65.95, 0.2, 4.8, 66.05, 0.8),
            GoalSupport.SOLID,
            frozenset({MovementMode.WALK}),
            frozenset({"standing"}),
            0.6,
        )
        driver = ExplorationDriver(
            nav,
            task_id="task-exp-cliff",
            goal_id="goal-exp-cliff",
            goal=goal,
            profiles=profiles,
            clock_ns=lambda: clock[0],
            search_worker=_InlineExplorationWorker(),
            terrain_change_policy=policy,
        )
        self.addCleanup(driver.close)
        driver.start(clock[0])
        for _ in range(320):
            clock[0] += 50_000_000
            driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            if driver.state in {ExplorationState.ARRIVED, ExplorationState.NO_ROUTE, ExplorationState.FAILED}:
                if driver.released:
                    break

        self.assertEqual(driver.state, ExplorationState.ARRIVED, driver.reason)
        self.assertEqual(driver.confirmed_placements, 1)
        self.assertEqual(driver._decisions.remaining_placement_budget, 2)
        self.assertEqual(backend.placements, [(2, 64, 0)])
        self.assertGreaterEqual(backend.state.position[1], 65.95)

    def test_exploration_degrades_gracefully_when_inventory_lacks_blocks(self):
        clock = [100_000_000]
        scene = _cliff_scene(with_long_detour=False)
        backend = PlacementCalculatorBackend(
            clock,
            scene,
            (0.5, 64.0, 0.5),
            yaw_degrees=-90.0,
            episode="ep-exp-noblock",
            hotbar={0: ("minecraft:iron_pickaxe", 1)},
            selected_hotbar_slot=0,
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        reset = runtime.reset(ResetRequestV0("reset-exp-noblock", "ep-exp-noblock", "test", 1, 10_000_000_000))
        self.assertTrue(reset.succeeded, reset.failure)
        self.addCleanup(runtime.close)
        seed_memory(runtime, scene)

        profiles = self._profiles()
        session = NavigationSession(
            "d156-cliff-explore-empty",
            profiles,
            planner_worker=_InlinePlanner(),
            clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close)
        nav = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        policy = TerrainChangePolicy(placement=PlacementPolicy(
            material=PlacementMaterialPolicy(("minecraft:dirt", "minecraft:cobblestone")),
            task_budget=3,
            block_cost_equiv_blocks=8.0,
            max_chain_blocks=3,
        ))
        goal = GoalState(
            Aabb(4.2, 65.95, 0.2, 4.8, 66.05, 0.8),
            GoalSupport.SOLID,
            frozenset({MovementMode.WALK}),
            frozenset({"standing"}),
            0.6,
        )
        driver = ExplorationDriver(
            nav,
            task_id="task-exp-empty",
            goal_id="goal-exp-empty",
            goal=goal,
            profiles=profiles,
            clock_ns=lambda: clock[0],
            search_worker=_InlineExplorationWorker(),
            terrain_change_policy=policy,
        )
        self.addCleanup(driver.close)
        driver.start(clock[0])
        for _ in range(180):
            clock[0] += 50_000_000
            driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            if driver.state in {ExplorationState.ARRIVED, ExplorationState.NO_ROUTE, ExplorationState.FAILED}:
                if driver.released:
                    break

        self.assertEqual(driver.state, ExplorationState.NO_ROUTE, driver.reason)
        self.assertEqual(driver.confirmed_placements, 0)
        self.assertEqual(driver._decisions.effective_placement_budget, 0)
        self.assertEqual(backend.placements, [])

    def test_known_map_takes_placement_shortcut_over_long_detour_and_detours_without_policy(self):
        scene = _cliff_scene(with_long_detour=True)
        goal = GoalState(
            Aabb(4.2, 65.95, 0.2, 4.8, 66.05, 0.8),
            GoalSupport.SOLID,
            frozenset({MovementMode.WALK}),
            frozenset({"standing"}),
            0.6,
        )

        # 1. With terrain_change_policy: skips ~26-block detour by placing 1 step block.
        clock_a = [100_000_000]
        backend_a = PlacementCalculatorBackend(
            clock_a, scene, (0.5, 64.0, 0.5), yaw_degrees=-90.0, episode="ep-shortcut",
            hotbar={0: ("minecraft:dirt", 4)}, selected_hotbar_slot=0,
        )
        runtime_a = PlayerRuntimeV1(backend_a, _RecordingTrace(), lambda: clock_a[0])
        self.assertTrue(runtime_a.reset(ResetRequestV0("r-a", "ep-shortcut", "test", 1, 10_000_000_000)).succeeded)
        self.addCleanup(runtime_a.close)
        seed_memory(runtime_a, scene)
        policy = TerrainChangePolicy(placement=PlacementPolicy(
            material=PlacementMaterialPolicy(("minecraft:dirt",)),
            task_budget=3,
            block_cost_equiv_blocks=8.0,
            max_chain_blocks=3,
        ))
        profiles = NavigationSessionProfiles.load(CONFIG)
        session_a = NavigationSession(
            "d156-shortcut", profiles, planner_worker=_InlinePlanner(),
            planning_margin_cells=12,
            terrain_change_policy=policy, clock_ns=lambda: clock_a[0],
        )
        self.addCleanup(session_a.close)
        driver_a = RuntimeWorldChangeNavigationDriver(runtime_a, session_a, clock_ns=lambda: clock_a[0])
        driver_a.start("goal-sc", 1, goal, clock_a[0])
        ticks_a = 0
        for _ in range(260):
            ticks_a += 1
            clock_a[0] += 50_000_000
            driver_a.tick(BehaviorProfileV0(), clock_a[0] + 500_000_000)
            if driver_a.report.terminal:
                break
        self.assertEqual(driver_a.report.state, "success", driver_a.report)
        self.assertEqual(driver_a.report.confirmed_placements, 1)
        driver_a.release()

        # 2. Without policy: takes pure-movement detour with 0 placements.
        clock_b = [100_000_000]
        backend_b = PlacementCalculatorBackend(
            clock_b, scene, (0.5, 64.0, 0.5), yaw_degrees=-90.0, episode="ep-detour",
            hotbar={0: ("minecraft:dirt", 4)}, selected_hotbar_slot=0,
        )
        runtime_b = PlayerRuntimeV1(backend_b, _RecordingTrace(), lambda: clock_b[0])
        self.assertTrue(runtime_b.reset(ResetRequestV0("r-b", "ep-detour", "test", 1, 10_000_000_000)).succeeded)
        self.addCleanup(runtime_b.close)
        seed_memory(runtime_b, scene)
        session_b = NavigationSession(
            "d156-detour", profiles, planner_worker=_InlinePlanner(),
            planning_margin_cells=12,
            clock_ns=lambda: clock_b[0],
        )
        self.addCleanup(session_b.close)
        driver_b = RuntimeWorldChangeNavigationDriver(runtime_b, session_b, clock_ns=lambda: clock_b[0])
        driver_b.start("goal-dt", 1, goal, clock_b[0])
        ticks_b = 0
        for _ in range(360):
            ticks_b += 1
            clock_b[0] += 50_000_000
            driver_b.tick(BehaviorProfileV0(), clock_b[0] + 500_000_000)
            if driver_b.report.terminal:
                break
        self.assertEqual(driver_b.report.state, "success", driver_b.report)
        self.assertEqual(driver_b.report.confirmed_placements, 0)
        self.assertLess(ticks_a, ticks_b)
        driver_b.release()

    def test_exploration_driver_bridges_two_block_gap_and_reaches_goal(self):
        solids: dict[tuple[int, int, int], str] = {
            (0, 63, 0): "minecraft:stone",
            (3, 63, 0): "minecraft:stone",
            (4, 63, 0): "minecraft:stone",
        }
        scene = Scene(solids, ((-9, 13), (58, 72), (-9, 9)))
        clock = [100_000_000]
        backend = PlacementCalculatorBackend(
            clock, scene, (0.5, 64.0, 0.5), yaw_degrees=-90.0, episode="ep-exp-bridge",
            hotbar={0: ("minecraft:iron_pickaxe", 1), 4: ("minecraft:dirt", 3)},
            selected_hotbar_slot=0,
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        self.assertTrue(runtime.reset(ResetRequestV0("r-eb", "ep-exp-bridge", "test", 1, 10_000_000_000)).succeeded)
        self.addCleanup(runtime.close)
        seed_memory(runtime, scene)

        profiles = self._profiles()
        session = NavigationSession(
            "d156-exp-bridge", profiles, planner_worker=_InlinePlanner(),
            clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close)
        nav = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        policy = TerrainChangePolicy(placement=PlacementPolicy(
            material=PlacementMaterialPolicy(("minecraft:dirt",)),
            task_budget=4,
            block_cost_equiv_blocks=8.0,
            max_chain_blocks=3,
        ))
        goal = GoalState(
            Aabb(3.2, 63.95, 0.2, 3.8, 64.05, 0.8),
            GoalSupport.SOLID,
            frozenset({MovementMode.WALK}),
            frozenset({"standing"}),
            0.6,
        )
        driver = ExplorationDriver(
            nav,
            task_id="task-exp-bridge",
            goal_id="goal-exp-bridge",
            goal=goal,
            profiles=profiles,
            clock_ns=lambda: clock[0],
            search_worker=_InlineExplorationWorker(),
            terrain_change_policy=policy,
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
        self.assertEqual(driver._decisions.remaining_placement_budget, 2)
        self.assertEqual(backend.placements, [(1, 63, 0), (2, 63, 0)])


if __name__ == "__main__":
    unittest.main()
