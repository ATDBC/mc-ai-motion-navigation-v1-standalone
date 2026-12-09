from __future__ import annotations

from pathlib import Path
import unittest

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
from mc2p.motion_nav.navigation_session import (
    NavigationSession,
    NavigationSessionProfiles,
    SameTaskContinuationEvidence,
)
from mc2p.motion_nav.terrain_change_planner import (
    MiningPolicy,
    PlacementPolicy,
    TerrainChangePolicy,
    TerrainLedger,
    build_required_interaction,
    next_chained_placement_step,
    terrain_change_preset,
)
from mc2p.motion_nav.world_interaction import (
    InteractionKind,
    PlacementMaterialPolicy,
    PlacementPosture,
    PlacementState,
    RequiredInteraction,
)
from mc2p.motion_nav.world_model import Aabb
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.navigation_session_driver import (
    RuntimeNavigationDriver,
    RuntimeNavigationDriverState,
)
from mc2p.skills.placement_handoff import (
    TerrainInteractionHandoff,
    TerrainInteractionHandoffOutcome,
    TerrainInteractionHandoffStatus,
)
from tests.motion_nav.test_navigation_session import _InlinePlanner
from tests.sim.backend import Scene
from tests.sim.placement_backend import PlacementCalculatorBackend
from tests.sim.runner import seed_memory
from tests.test_player_runtime import _RecordingTrace


def _gap_scene(*, gap_width: int = 2) -> Scene:
    solids = {}
    for x in range(-1, gap_width + 3):
        if 1 <= x <= gap_width:
            continue
        for z in range(-1, 2):
            solids[(x, 63, z)] = "minecraft:stone"
    return Scene(solids, ((-2, gap_width + 4), (60, 68), (-2, 3)))


def _ready_runtime(clock: list[int], scene: Scene, episode: str, *, cobble: int = 8):
    backend = PlacementCalculatorBackend(
        clock,
        scene,
        (0.5, 64.0, 0.5),
        yaw_degrees=-90.0,
        episode=episode,
        hotbar={0: ("minecraft:cobblestone", cobble)} if cobble > 0 else {},
        selected_hotbar_slot=0,
    )
    runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
    reset = runtime.reset(ResetRequestV0(f"reset-{episode}", episode, "test", 1, clock[0] + 10_000_000_000))
    assert reset.succeeded, reset.failure
    seed_memory(runtime, scene)
    return backend, runtime


CONFIG = Path(__file__).resolve().parents[2] / "config/motion-navigation"


class _RecordingSource:
    def __init__(
        self,
        *,
        next_fn=None,
        may_continue_fn=None,
    ) -> None:
        self.events: list[tuple[str, TerrainInteractionHandoffOutcome]] = []
        self.next_calls: list[str] = []
        self.may_continue_calls = 0
        self._next_fn = next_fn
        self._may_continue_fn = may_continue_fn

    def settled(
        self,
        interaction_id: str,
        outcome: TerrainInteractionHandoffOutcome,
    ) -> None:
        self.events.append((interaction_id, outcome))

    def next_requirement(
        self,
        confirmed: RequiredInteraction,
    ) -> RequiredInteraction | None:
        self.next_calls.append(confirmed.interaction_id)
        if self._next_fn is None:
            return None
        return self._next_fn(confirmed)

    def may_continue(self) -> bool:
        self.may_continue_calls += 1
        if self._may_continue_fn is None:
            return True
        return bool(self._may_continue_fn())


def _simple_goal(x: float, y: float, z: float) -> GoalState:
    return GoalState(
        Aabb(x - 0.3, y - 0.05, z - 0.3, x + 0.3, y + 0.05, z + 0.3),
        GoalSupport.SOLID,
        frozenset({MovementMode.WALK}),
        frozenset({"standing"}),
        0.6,
    )


def _bridge_requirement(
    interaction_id: str,
    *,
    x: int,
    y: int = 63,
    z: int = 0,
    work_x: float | None = None,
    world_session: str = "world-1",
    policy: TerrainChangePolicy | None = None,
) -> RequiredInteraction:
    material = None if policy is None or policy.placement is None else policy.placement.material
    wx = (x - 1 + 0.5 + 0.62) if work_x is None else work_x
    return RequiredInteraction(
        interaction_id=interaction_id,
        request_id="req-1",
        goal_id="goal-1",
        goal_revision=1,
        world_session=world_session,
        kind=InteractionKind.PLACE_BLOCK,
        support=(x - 1, y, z),
        face="east",
        destination=(x, y, z),
        expected_item_id="minecraft:cobblestone",
        expected_block_id="minecraft:cobblestone",
        work_position=(wx, float(y + 1), z + 0.5),
        dependencies=((x - 1, y, z), (x, y, z), (x, y + 1, z), (x, y + 2, z)),
        requires_sneak=True,
        work_position_tolerance=0.08,
        posture=PlacementPosture.SNEAK_EDGE,
        material_policy=material,
    )


class TerrainLedgerUnitTests(unittest.TestCase):
    def test_settle_deduplicates_decrements_and_rejects_exhausted_budget(self):
        ledger = TerrainLedger(2, 1)
        self.assertEqual(ledger.placement_remaining, 2)
        self.assertEqual(ledger.mining_remaining, 1)
        self.assertEqual(ledger.recently_placed, frozenset())
        self.assertEqual(ledger.settled_interaction_ids, frozenset())

        self.assertTrue(ledger.settle("place-1", "placement", (1, 63, 0)))
        self.assertEqual(ledger.placement_remaining, 1)
        self.assertEqual(ledger.recently_placed, frozenset({(1, 63, 0)}))
        self.assertEqual(ledger.settled_interaction_ids, frozenset({"place-1"}))

        # Duplicate settlement returns False and does not decrement again.
        self.assertFalse(ledger.settle("place-1", "placement", (1, 63, 0)))
        self.assertEqual(ledger.placement_remaining, 1)
        self.assertEqual(ledger.recently_placed, frozenset({(1, 63, 0)}))

        self.assertTrue(ledger.settle("place-2", "placement", (2, 63, 0)))
        self.assertEqual(ledger.placement_remaining, 0)
        self.assertEqual(ledger.recently_placed, frozenset({(1, 63, 0), (2, 63, 0)}))

        with self.assertRaises(ContractViolation):
            ledger.settle("place-3", "placement", (3, 63, 0))

        self.assertTrue(ledger.settle("mine-1", "mining", None))
        self.assertEqual(ledger.mining_remaining, 0)
        self.assertFalse(ledger.settle("mine-1", "mining", None))
        with self.assertRaises(ContractViolation):
            ledger.settle("mine-2", "mining", None)

        with self.assertRaises(ContractViolation):
            ledger.settle("bad-place", "placement", None)

    def test_session_and_planning_coordinator_share_same_ledger_instance(self):
        profiles = NavigationSessionProfiles.load(CONFIG)
        clock = [100_000_000]
        policy = terrain_change_preset("direct", allow_dig=True, placement_budget=4, mining_budget=3)
        _, runtime = _ready_runtime(clock, _gap_scene(gap_width=1), "ep-shared-ledger")
        self.addCleanup(runtime.close)
        session = NavigationSession(
            "sess-shared-ledger",
            profiles,
            planner_worker=_InlinePlanner(),
            clock_ns=lambda: clock[0],
            terrain_change_policy=policy,
        )
        self.addCleanup(session.close)
        driver = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        driver.start("goal-shared", 1, _simple_goal(2.5, 64.0, 0.5), clock[0])
        coordinator = session._ensure_planning_coordinator()

        self.assertIs(coordinator.terrain_ledger, session.terrain_ledger)
        self.assertEqual(session.bridge_remaining, 4)
        self.assertEqual(coordinator.bridge_remaining, 4)

        self.assertTrue(session.terrain_ledger.settle("shared-place-1", "placement", (1, 63, 0)))
        self.assertEqual(coordinator.bridge_remaining, 3)
        self.assertEqual(coordinator.recently_placed, frozenset({(1, 63, 0)}))

        self.assertTrue(coordinator.terrain_ledger.settle("shared-mine-1", "mining", None))
        self.assertEqual(session.mining_remaining, 2)
        self.assertFalse(session.terrain_ledger.settle("shared-mine-1", "mining", None))

    def test_rebuild_same_task_preserves_ledger_and_settled_interaction_ids(self):
        profiles = NavigationSessionProfiles.load(CONFIG)
        clock = [100_000_000]
        policy = TerrainChangePolicy(
            placement=PlacementPolicy(task_budget=5),
            mining=MiningPolicy(task_budget=4),
        )
        _, runtime = _ready_runtime(clock, _gap_scene(gap_width=1), "ep-rebuild-ledger")
        self.addCleanup(runtime.close)
        session = NavigationSession(
            "sess-rebuild-1",
            profiles,
            planner_worker=_InlinePlanner(),
            clock_ns=lambda: clock[0],
        )
        session.set_terrain_authorization(policy, known_map_planning=False)
        self.assertEqual(session.bridge_remaining, 5)
        self.assertEqual(session.mining_remaining, 4)
        self.assertIsNone(session._terrain_change_policy)

        driver = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        driver.start("goal-rebuild", 1, _simple_goal(2.5, 64.0, 0.5), clock[0], task_id="task-rebuild")
        self.assertTrue(session.terrain_ledger.settle("id-p1", "placement", (1, 63, 0)))
        self.assertTrue(session.terrain_ledger.settle("id-m1", "mining", None))

        session.cancel("test_rebuild")
        self.assertTrue(driver.release("test_rebuild"))
        evidence = session.same_task_continuation_evidence()
        self.assertIsInstance(evidence, SameTaskContinuationEvidence)
        assert evidence is not None
        self.assertEqual(evidence.bridge_remaining, 4)
        self.assertEqual(evidence.mining_remaining, 3)
        self.assertEqual(evidence.recently_placed, frozenset({(1, 63, 0)}))
        self.assertEqual(evidence.settled_interaction_ids, frozenset({"id-p1", "id-m1"}))

        rebuilt = session.rebuild_same_task("sess-rebuild-2", evidence)
        self.addCleanup(rebuilt.close)
        self.assertIsNot(rebuilt.terrain_ledger, session.terrain_ledger)
        self.assertEqual(rebuilt.bridge_remaining, 4)
        self.assertEqual(rebuilt.mining_remaining, 3)
        self.assertEqual(rebuilt.terrain_ledger.recently_placed, frozenset({(1, 63, 0)}))
        self.assertEqual(
            rebuilt.terrain_ledger.settled_interaction_ids,
            frozenset({"id-p1", "id-m1"}),
        )
        # Previously settled IDs remain deduplicated after rebuild.
        self.assertFalse(rebuilt.terrain_ledger.settle("id-p1", "placement", (1, 63, 0)))
        self.assertEqual(rebuilt.bridge_remaining, 4)

    def test_set_terrain_authorization_rejects_after_goal_or_coordinator(self):
        profiles = NavigationSessionProfiles.load(CONFIG)
        clock = [100_000_000]
        policy = terrain_change_preset("conservative", placement_budget=6)
        _, runtime = _ready_runtime(clock, _gap_scene(gap_width=1), "ep-auth")
        self.addCleanup(runtime.close)
        session = NavigationSession(
            "sess-auth",
            profiles,
            planner_worker=_InlinePlanner(),
            clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close)
        session.set_terrain_authorization(policy, known_map_planning=True)
        self.assertEqual(session.bridge_remaining, 6)
        self.assertEqual(session._terrain_change_policy, policy)

        driver = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        driver.start("goal-auth", 1, _simple_goal(2.5, 64.0, 0.5), clock[0])
        with self.assertRaises(ContractViolation):
            session.set_terrain_authorization(None, known_map_planning=False)


class TerrainHandoffLifecycleTests(unittest.TestCase):
    def _gap_setup(self, *, gap_width: int = 2, cobble: int = 8):
        clock = [100_000_000]
        scene = _gap_scene(gap_width=gap_width)
        backend, runtime = _ready_runtime(
            clock, scene, f"ep-handoff-{gap_width}", cobble=cobble,
        )
        self.addCleanup(runtime.close)
        profiles = NavigationSessionProfiles.load(CONFIG)
        policy = TerrainChangePolicy(
            placement=PlacementPolicy(
                material=PlacementMaterialPolicy(),
                task_budget=6,
                max_chain_blocks=3,
            ),
        )
        session = NavigationSession(
            f"sess-handoff-{gap_width}",
            profiles,
            planner_worker=_InlinePlanner(),
            clock_ns=lambda: clock[0],
        )
        session.set_terrain_authorization(policy, known_map_planning=False)
        self.addCleanup(session.close)
        nav = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        nav.start("goal-gap", 1, _simple_goal(gap_width + 1.5, 64.0, 0.5), clock[0])
        handoff = TerrainInteractionHandoff(runtime, clock_ns=lambda: clock[0])
        return clock, backend, runtime, session, nav, handoff, policy

    def test_request_stop_before_dispatch_cancels_immediately_and_settles_once(self):
        clock, backend, runtime, session, nav, handoff, policy = self._gap_setup(gap_width=1)
        req = _bridge_requirement(
            "id-ready-stop", x=1, world_session=session.ingest(runtime.observation).world.session.value,
            policy=policy,
        )
        source = _RecordingSource()
        outcome = handoff.start(
            nav, req, source=source, computation_scope=session.current_computation_scope,
            external_suspend=True,
        )
        self.assertIs(outcome.status, TerrainInteractionHandoffStatus.ACTIVE)
        self.assertIsNotNone(handoff.placement)
        self.assertIs(handoff.placement.transaction.report.state, PlacementState.READY)

        handoff.request_stop("stop_before_dispatch")

        self.assertFalse(handoff.active)
        self.assertEqual(nav.state, RuntimeNavigationDriverState.RUNNING)
        self.assertIsNotNone(nav.source)
        self.assertEqual(len(source.events), 1)
        settled_id, settled_outcome = source.events[0]
        self.assertEqual(settled_id, "id-ready-stop")
        self.assertIs(settled_outcome.status, TerrainInteractionHandoffStatus.CANCELLED)
        self.assertEqual(backend.placements, [])

    def test_request_stop_after_dispatch_waits_for_settlement_and_blocks_chaining(self):
        clock, backend, runtime, session, nav, handoff, policy = self._gap_setup(gap_width=2, cobble=8)
        frame = session.ingest(runtime.observation)
        req1 = _bridge_requirement(
            "id-chain-1", x=1, world_session=frame.world.session.value, policy=policy,
        )

        def next_req(confirmed: RequiredInteraction) -> RequiredInteraction | None:
            latest = runtime.navigation_observation_adapter.latest_frame or frame
            step = next_chained_placement_step(latest.world, "sneak_bridge", confirmed)
            if step is None:
                return None
            return build_required_interaction(
                step,
                request_id="req-chain-2",
                goal_id=confirmed.goal_id,
                goal_revision=confirmed.goal_revision,
                world_session=confirmed.world_session,
                policy=policy,
                use_material_policy=True,
            )

        source = _RecordingSource(next_fn=next_req)
        outcome = handoff.start(
            nav, req1, source=source, computation_scope=session.current_computation_scope,
            external_suspend=True,
        )
        self.assertIs(outcome.status, TerrainInteractionHandoffStatus.ACTIVE)

        # Advance until click has been dispatched (AWAITING_CONFIRMATION).
        dispatched = False
        for _ in range(120):
            clock[0] += 50_000_000
            handoff.tick(
                nav, BehaviorProfileV0(), clock[0] + 500_000_000,
                computation_scope=session.current_computation_scope,
                resume_on_failure=True,
            )
            if (handoff.placement is not None
                    and handoff.placement.transaction.report.state
                    is PlacementState.AWAITING_CONFIRMATION):
                dispatched = True
                break
        self.assertTrue(dispatched)

        handoff.request_stop("stop_after_dispatch")
        self.assertTrue(handoff.active)
        self.assertFalse(handoff.stopping_body)

        # Finish settlement of block 1; block 2 must NOT be dispatched.
        for _ in range(60):
            clock[0] += 50_000_000
            handoff.tick(
                nav, BehaviorProfileV0(), clock[0] + 500_000_000,
                computation_scope=session.current_computation_scope,
                resume_on_failure=True,
            )
            if not handoff.active:
                break

        self.assertFalse(handoff.active)
        self.assertEqual(backend.placements, [(1, 63, 0)])
        self.assertEqual(source.next_calls, [])
        self.assertEqual(len(source.events), 1)
        self.assertEqual(source.events[0][0], "id-chain-1")
        self.assertIs(source.events[0][1].status, TerrainInteractionHandoffStatus.CONFIRMED)

    def test_late_confirmation_during_cancel_settles_exactly_once(self):
        clock, backend, runtime, session, nav, handoff, policy = self._gap_setup(gap_width=1, cobble=8)
        frame = session.ingest(runtime.observation)
        req = _bridge_requirement(
            "id-late-confirm", x=1, world_session=frame.world.session.value, policy=policy,
        )
        source = _RecordingSource()
        outcome = handoff.start(
            nav, req, source=source, computation_scope=session.current_computation_scope,
            external_suspend=True,
        )
        self.assertIs(outcome.status, TerrainInteractionHandoffStatus.ACTIVE)

        # Advance until transaction is COMPLETE while body is still releasing (STOPPING).
        stopping_complete = False
        for _ in range(120):
            clock[0] += 50_000_000
            step = handoff.tick(
                nav, BehaviorProfileV0(), clock[0] + 500_000_000,
                resume_on_failure=True,
            )
            if (step.status is TerrainInteractionHandoffStatus.STOPPING
                    and handoff.placement is not None
                    and handoff.placement.transaction.report.state is PlacementState.COMPLETE):
                stopping_complete = True
                break
        self.assertTrue(stopping_complete)
        self.assertEqual(source.events, [])

        # Hard-cancel while the already-confirmed interaction is releasing its body.
        released, _ = handoff.cancel("late_cancel")
        if not released:
            for _ in range(40):
                clock[0] += 50_000_000
                handoff.tick(nav, BehaviorProfileV0(), clock[0] + 500_000_000)
                if not handoff.active:
                    break

        self.assertFalse(handoff.active)
        self.assertEqual(len(source.events), 1)
        self.assertEqual(source.events[0][0], "id-late-confirm")
        self.assertIs(source.events[0][1].status, TerrainInteractionHandoffStatus.CONFIRMED)

    def test_inventory_unavailable_settles_once_per_interaction_id(self):
        clock, _, runtime, session, nav, handoff, policy = self._gap_setup(gap_width=1, cobble=0)
        frame = session.ingest(runtime.observation)
        req = _bridge_requirement(
            "id-no-blocks", x=1, world_session=frame.world.session.value, policy=policy,
        )
        source = _RecordingSource()

        first = handoff.start(
            nav, req, source=source, computation_scope=session.current_computation_scope,
            external_suspend=True,
        )
        second = handoff.start(
            nav, req, source=source, computation_scope=session.current_computation_scope,
            external_suspend=True,
        )
        self.assertIs(first.status, TerrainInteractionHandoffStatus.INVENTORY_UNAVAILABLE)
        self.assertIs(second.status, TerrainInteractionHandoffStatus.INVENTORY_UNAVAILABLE)
        self.assertEqual(len(source.events), 1)
        self.assertEqual(source.events[0][0], "id-no-blocks")
        self.assertIs(source.events[0][1].status, TerrainInteractionHandoffStatus.INVENTORY_UNAVAILABLE)

    def test_chained_placement_settles_each_id_once_and_respects_may_continue(self):
        for allow_continue in (True, False):
            with self.subTest(allow_continue=allow_continue):
                clock, backend, runtime, session, nav, handoff, policy = self._gap_setup(
                    gap_width=2, cobble=8,
                )
                frame = session.ingest(runtime.observation)
                req1 = _bridge_requirement(
                    "id-ch-1", x=1, world_session=frame.world.session.value, policy=policy,
                )

                def next_req(confirmed: RequiredInteraction) -> RequiredInteraction | None:
                    latest = runtime.navigation_observation_adapter.latest_frame or frame
                    step = next_chained_placement_step(latest.world, "sneak_bridge", confirmed)
                    if step is None:
                        return None
                    return build_required_interaction(
                        step,
                        request_id="req-ch-2",
                        goal_id=confirmed.goal_id,
                        goal_revision=confirmed.goal_revision,
                        world_session=confirmed.world_session,
                        policy=policy,
                        use_material_policy=True,
                    )

                source = _RecordingSource(
                    next_fn=next_req,
                    may_continue_fn=lambda: allow_continue,
                )
                outcome = handoff.start(
                    nav, req1, source=source, computation_scope=session.current_computation_scope,
                    external_suspend=True,
                )
                self.assertIs(outcome.status, TerrainInteractionHandoffStatus.ACTIVE)

                for _ in range(200):
                    clock[0] += 50_000_000
                    handoff.tick(
                        nav, BehaviorProfileV0(), clock[0] + 500_000_000,
                        computation_scope=session.current_computation_scope,
                        resume_on_failure=True,
                    )
                    if not handoff.active:
                        break

                self.assertFalse(handoff.active)
                self.assertGreaterEqual(source.may_continue_calls, 1)
                ids = [item_id for item_id, _ in source.events]
                self.assertEqual(len(ids), len(set(ids)))
                self.assertTrue(
                    all(ev.status is TerrainInteractionHandoffStatus.CONFIRMED for _, ev in source.events)
                )
                if allow_continue:
                    self.assertEqual(len(source.events), 2)
                    self.assertEqual(backend.placements, [(1, 63, 0), (2, 63, 0)])
                else:
                    self.assertEqual(len(source.events), 1)
                    self.assertEqual(source.next_calls, [])
                    self.assertEqual(backend.placements, [(1, 63, 0)])

    def test_request_stop_while_moving_waits_for_body_release_then_resumes(self):
        clock, backend, runtime, session, nav, handoff, policy = self._gap_setup(gap_width=1, cobble=8)
        frame = session.ingest(runtime.observation)
        req = _bridge_requirement(
            "id-moving-stop", x=1, world_session=frame.world.session.value, policy=policy,
        )
        source = _RecordingSource()
        outcome = handoff.start(
            nav, req, source=source, computation_scope=session.current_computation_scope,
            external_suspend=True,
        )
        self.assertIs(outcome.status, TerrainInteractionHandoffStatus.ACTIVE)

        # Advance until crouching/approaching the edge while still READY (not dispatched).
        moving = False
        for _ in range(60):
            clock[0] += 50_000_000
            handoff.tick(
                nav, BehaviorProfileV0(), clock[0] + 500_000_000,
                resume_on_failure=True,
            )
            if (handoff.placement is not None
                    and handoff.placement.transaction.report.state is PlacementState.READY
                    and backend.state.position[0] > 0.65):
                moving = True
                break
        self.assertTrue(moving)

        handoff.request_stop("stop_while_moving")
        if handoff.active:
            self.assertTrue(handoff.stopping_body)
            for _ in range(40):
                clock[0] += 50_000_000
                handoff.tick(nav, BehaviorProfileV0(), clock[0] + 500_000_000)
                if not handoff.active:
                    break

        self.assertFalse(handoff.active)
        self.assertEqual(nav.state, RuntimeNavigationDriverState.RUNNING)
        self.assertIsNotNone(nav.source)
        self.assertEqual(len(source.events), 1)
        self.assertEqual(source.events[0][0], "id-moving-stop")
        self.assertIs(source.events[0][1].status, TerrainInteractionHandoffStatus.CANCELLED)
        self.assertEqual(backend.placements, [])


if __name__ == "__main__":
    unittest.main()
