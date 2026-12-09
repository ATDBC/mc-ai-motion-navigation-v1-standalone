"""Strict terminal completion and cancellation during verified flight."""

from dataclasses import replace
from math import radians
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts import observation_v3
from mc2p.motion_nav.action_route import JumpUpSegment, WalkSegment
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor, ActionRouteState
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.execution_supervisor import ExecutionSupervisor
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds,
    SurfacePlanningRequest,
    astar_surface_plan,
    build_surface_graph,
)
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.motion_coordination import GapPreparationStatus, prepare_planned_air_transition
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET, TickInput
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.route_admission import ActiveRouteTracker, RouteAdmitter
from mc2p.motion_nav.route_body_controller import RouteControl
from mc2p.motion_nav.route_validation import (
    ActiveRouteValidationDisposition as Disposition,
    ActiveRouteValidationReason as Reason,
    DependencyOwnerKind,
    RouteProgressEvidence,
    WalkValidationQueryKind,
)
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.motion_nav.world_model import (
    Aabb,
    BlockGeometry,
    CellKnowledge,
    ObservationStamp,
    WorldKnowledge,
    WorldSessionId,
)
from scripts.exploration_gauge import load_scene
from tests.motion_nav.test_b07_step_transition import frame
from tests.motion_nav import test_b10_motion_candidate as motion_fixtures
from tests.motion_nav.test_navigation_session import _ground_anchor
from tests.sim.explore_runner import run_exploration
from tests.sim.runner import _goal


START = (.5, 64., .5)
GOAL = (.5, 66., 6.5)
SELECTION_ONLY = ((-1, 65, 7), (0, 65, 7), (1, 65, 7))
CURRENT_BLOCK = (0, 65, 4)
FUTURE_BLOCK = (0, 66, 6)
STONE = BlockGeometry.full_cube("minecraft:stone")


def stamp(world, tick):
    return ObservationStamp(world.session, tick, tick, "test-clock", tick * 50_000_000)


def ridge_route():
    scene, *_ = load_scene("d169-ridge-over-start-goal")
    world = WorldKnowledge(WorldSessionId("t336-ridge"))
    cells = {(x, y, z) for x in range(-2, 3) for y in range(61, 72) for z in range(-1, 8)}
    known = cells - set(SELECTION_ONLY)
    world.confirm_air(stamp(world, 1), tuple(sorted(known - scene.solids.keys())))
    world.observe_blocks(stamp(world, 1), {cell: STONE for cell in sorted(known & scene.solids.keys())})
    profiles = NavigationSessionProfiles.load(Path("config/motion-navigation"))
    graph = build_surface_graph(world.view(), KnownMapBounds(0, 0, 64, 66, 0, 6, True),
                                profiles.ground, ActionProfiles({"jump_up": profiles.action_profiles["jump_up"]}))
    request = SurfacePlanningRequest(
        1, "t336-ridge", "goal", 1, world.session.value,
        SurfaceNodeId(0, 0, 64, 0), SurfaceNodeId(0, 6, 66, 0),
        goal_state=replace(_goal(GOAL), region=Aabb(.25, 65.92, 6.25, .75, 66.08, 6.75)),
    )
    candidate = astar_surface_plan(graph, request)
    admitted = RouteAdmitter().admit_surface(
        candidate, frame(world, 2, START, yaw=0.), expected_request_id=request.request_id,
        goal_id=request.goal_id, goal_revision=request.goal_revision, changed_cells=(),
    )
    if admitted.route is None:
        raise AssertionError(admitted)
    return world, profiles, candidate, admitted.route


class StrictTerminalTests(unittest.TestCase):
    def test_strict_terminal_keeps_execution_and_completion_proofs_separate(self):
        world, profiles, candidate, route = ridge_route()
        actions = route.action_route.actions
        self.assertEqual(tuple(map(type, actions)), (WalkSegment, JumpUpSegment, WalkSegment, JumpUpSegment))
        self.assertEqual(actions[-1].edge.start, (0, 65, 5))
        self.assertEqual(actions[-1].edge.end, (0, 66, 6))
        self.assertTrue(all(world.view().cell(cell).knowledge is CellKnowledge.UNKNOWN
                            for cell in SELECTION_ONLY))
        strict_cells = candidate.segments[-1].dependencies
        self.assertEqual(len(strict_cells), 9)
        self.assertEqual(actions[-1].dependencies, strict_cells)
        plan = route.validation_plan
        owners = {owner.kind: owner for owner in plan.owners if owner.action_index == 3}
        strict = owners[DependencyOwnerKind.STRICT_ACTION]
        self.assertEqual(plan.dependencies_for_owner(strict.owner_id), strict_cells)
        completion = owners[DependencyOwnerKind.COMPLETION_REGION]
        recipe = plan.recipe(completion.recipe_ref)
        self.assertIs(recipe.query_kind, WalkValidationQueryKind.STANDABLE_REGION)
        self.assertEqual(len(recipe.dependencies), 18)
        self.assertTrue(set(recipe.dependencies) <= set(route.corridor.dependencies))
        self.assertTrue(set(recipe.dependencies) <= set(route.dependencies))
        self.assertTrue(set(recipe.dependencies) & set(strict_cells))
        self.assertTrue(all(cell[2] != 7 for cell in recipe.dependencies))

        def validate(*cells):
            return ActiveRouteTracker(route).validate(world.view(), cells, ground_profile=profiles.ground)

        world.observe_blocks(stamp(world, 3), dict.fromkeys(SELECTION_ONLY, STONE))
        self.assertIs(validate(*SELECTION_ONLY).disposition, Disposition.UNAFFECTED)

        completion_only = (1, 65, 6)
        self.assertIn(completion_only, recipe.dependencies)
        self.assertNotIn(completion_only, route.action_route.dependencies)
        world.observe_blocks(stamp(world, 4), {
            completion_only: BlockGeometry.full_cube("minecraft:cobblestone"),
        })
        replayed = validate(completion_only)
        self.assertIs(replayed.disposition, Disposition.CONTINUE)
        self.assertIs(replayed.reason, Reason.REVALIDATED)
        self.assertEqual(replayed.queries_used, 1)

        completion_obstacle = (1, 67, 6)
        world.observe_blocks(stamp(world, 5), {completion_obstacle: STONE})
        blocked = validate(completion_obstacle)
        self.assertIs(blocked.disposition, Disposition.STOP)
        self.assertIs(blocked.reason, Reason.BLOCKED)

        world.observe_blocks(stamp(world, 6), {FUTURE_BLOCK: STONE})
        stopped = validate(FUTURE_BLOCK)
        self.assertIs(stopped.disposition, Disposition.STOP)
        self.assertIs(stopped.reason, Reason.STRICT_OWNER_CHANGED)


class AirborneStopTests(unittest.TestCase):
    def _flight(self, *, future_first=False):
        world, profiles, _, route = ridge_route()
        plan = route.validation_plan
        strict = {owner.action_index: owner.owner_id for owner in plan.owners
                  if owner.kind is DependencyOwnerKind.STRICT_ACTION}
        if future_first:
            aliases = {strict[1]: strict[3], strict[3]: strict[1]}
            owners = (replace(owner, owner_id=aliases.get(owner.owner_id, owner.owner_id))
                      for owner in plan.owners)
            provenance = tuple(replace(item, owner_refs=tuple(sorted(
                aliases.get(ref, ref) for ref in item.owner_refs)))
                for item in plan.dependency_provenance)
            route = replace(route, validation_plan=replace(
                plan, owners=tuple(sorted(owners, key=lambda owner: owner.owner_id)),
                dependency_provenance=provenance,
            ))
        self.assertIn(CURRENT_BLOCK, route.action_route.actions[1].dependencies)
        self.assertIn(FUTURE_BLOCK, route.action_route.actions[3].dependencies)
        entry_frame = frame(world, 3, (.5, 64., 3.5), yaw=0.)
        anchor = _ground_anchor(entry_frame)
        physics_world = PhysicsWorldView(world.view(), JAVA_1_21_RULESET)
        solved = motion_fixtures.solve_planned_gap(route, 1, anchor, physics_world, 4)
        prepared = prepare_planned_air_transition(route, 1, anchor, physics_world,
            candidate_revision=1, intended_start_tick=4, precomputed=solved)
        self.assertIs(prepared.status, GapPreparationStatus.READY, prepared.reason)
        proof = prepared.candidate.proof
        self.assertNotIn(FUTURE_BLOCK, proof.world_dependencies)
        executor = ActionRouteExecutor(profiles.ground, profiles.action_profiles)
        executor.start(route.action_route, entry_frame, verified_motion=(prepared.candidate,))
        executor.action_index = 1
        executor._activate(entry_frame)
        control = RouteControl(route, executor)
        evidence = RouteProgressEvidence(0, route.action_route.actions[0].fixed_route.route_id, 3., 3)
        progress = control.tracker.record_progress(1, evidence, observation_sequence_id=3)
        self.assertIs(progress.disposition, Disposition.CONTINUE)
        supervisor = ExecutionSupervisor()
        ledger = InputApplicationLedger()
        self.assertTrue(supervisor.offer_route(control, entry_frame, ledger, anchor))
        return world, supervisor, control, ledger, anchor, proof

    def _step(self, world, control, ledger, anchor, decision, *, omit_receipt=False):
        movement = decision.movement
        tick = anchor.movement_tick_id + 1
        yaw = anchor.physics_state.yaw_radians
        if decision.look is not None:
            yaw += radians(decision.look.yaw_delta_degrees)
        if decision.verified_command_index is not None:
            control.executor.register_verified_submission(decision.verified_command_index,
                control_sequence=tick, requested_movement_tick=decision.expected_movement_tick,
                requested_latest_movement_tick=decision.latest_movement_tick)
            if not omit_receipt:
                motion_fixtures.VerifiedMotionExecutorTests.applied(ledger, anchor, tick, tick, movement)
        elif not omit_receipt:
            motion_fixtures.VerifiedMotionExecutorTests.applied(ledger, anchor, tick, tick, movement)
        state = step(anchor.physics_state,
            TickInput(movement.forward, movement.strafe, movement.jump, movement.sneak, movement.sprint, yaw),
            PhysicsWorldView(world.view(), JAVA_1_21_RULESET), JAVA_1_21_RULESET).next_state
        self.assertIsNotNone(state)
        return replace(anchor, movement_tick_id=tick, observation_sequence_id=tick, physics_state=state)

    def _frame(self, world, anchor, changes=()):
        current = motion_fixtures.VerifiedMotionRouteIntegrationTests.frame(
            world.view(), anchor.physics_state, anchor.observation_sequence_id)
        return replace(current, changed_cells=changes)

    def _advance(self, world, supervisor, ledger, anchor, changes=()):
        return supervisor.advance_body(self._frame(world, anchor, changes), ledger, anchor)

    def test_future_stop_keeps_verified_input_until_landing_and_cancels_route(self):
        world, supervisor, control, ledger, anchor, proof = self._flight()
        applied = self._advance(world, supervisor, ledger, anchor).route_advance.decision
        self.assertTrue(applied.movement.jump)
        anchor = self._step(world, control, ledger, anchor, applied)
        self.assertFalse(anchor.physics_state.on_ground)
        world.observe_blocks(stamp(world, anchor.movement_tick_id), {FUTURE_BLOCK: STONE})
        stopped = self._advance(world, supervisor, ledger, anchor, (FUTURE_BLOCK,))
        validation = stopped.route_validation.incumbent
        self.assertIs(validation.reason, Reason.STRICT_OWNER_CHANGED)
        self.assertFalse(validation.current_action_affected)
        decision = stopped.route_advance.decision
        self.assertEqual(decision.reason_code, "complete_verified_landing_after_cancel")
        self.assertGreater(decision.movement.forward, 0.)
        self.assertEqual(decision.movement, proof.commands[1].movement)

        for _ in range(30):
            self.assertEqual(decision.action_index, 1)
            if decision.state is ActionRouteState.CANCELLED:
                break
            anchor = self._step(world, control, ledger, anchor, decision)
            decision = self._advance(world, supervisor, ledger, anchor).route_advance.decision
        self.assertIs(decision.state, ActionRouteState.CANCELLED)
        self.assertTrue(anchor.physics_state.on_ground)
        self.assertAlmostEqual(anchor.physics_state.position[1], 65.)
        self.assertEqual(int(anchor.physics_state.position[2]), 4)

    def test_current_or_simultaneous_stop_discards_the_remainder(self):
        for changes in ((CURRENT_BLOCK,), tuple(sorted((CURRENT_BLOCK, FUTURE_BLOCK)))):
            with self.subTest(changes=changes):
                world, supervisor, control, ledger, anchor, _ = self._flight(future_first=True)
                jump = self._advance(world, supervisor, ledger, anchor).route_advance.decision
                anchor = self._step(world, control, ledger, anchor, jump)
                self.assertFalse(anchor.physics_state.on_ground)
                world.observe_blocks(stamp(world, anchor.movement_tick_id), dict.fromkeys(changes, STONE))
                stopped = self._advance(world, supervisor, ledger, anchor, changes)
                self.assertTrue(stopped.route_validation.incumbent.current_action_affected)
                decision = stopped.route_advance.decision
                self.assertEqual(decision.reason_code, "world_dependency_changed_retain_landing")
                self.assertIsNone(decision.verified_command_index)

    def test_same_frame_protection_retains_only_a_valid_verified_command(self):
        for proof_changed in (False, True):
            with self.subTest(proof_changed=proof_changed):
                world, supervisor, control, ledger, anchor, proof = self._flight()
                jump = self._advance(world, supervisor, ledger, anchor).route_advance.decision
                anchor = self._step(world, control, ledger, anchor, jump)
                previous = self._advance(world, supervisor, ledger, anchor)
                self.assertIsNotNone(previous.route_advance.decision.verified_command_index)
                changes = {FUTURE_BLOCK: STONE}
                if proof_changed:
                    future_support = (0, 64, 5)
                    self.assertIn(future_support, proof.world_dependencies)
                    self.assertNotIn(future_support, control.route.action_route.actions[1].dependencies)
                    changes[future_support] = BlockGeometry.full_cube("minecraft:cobblestone")
                world.observe_blocks(stamp(world, anchor.movement_tick_id), changes)
                updated = self._frame(world, anchor, tuple(sorted(changes)))
                validation = supervisor._validate_routes(updated).incumbent
                self.assertFalse(validation.current_action_affected)
                decision = supervisor.stop_protection(
                    previous, updated, ledger, anchor).route_advance.decision
                if proof_changed:
                    self.assertEqual(decision.reason_code, "retain_landing_responsibility")
                    self.assertIsNone(decision.verified_command_index)
                else:
                    self.assertEqual(decision.reason_code, "complete_verified_landing_after_cancel")
                    self.assertEqual(decision.movement, previous.route_advance.decision.movement)

    def test_future_stop_with_unverified_receipt_or_anchor_uses_recovery(self):
        for missing_receipt in (True, False):
            with self.subTest(missing_receipt=missing_receipt):
                world, supervisor, control, ledger, anchor, _ = self._flight()
                jump = self._advance(world, supervisor, ledger, anchor).route_advance.decision
                anchor = self._step(world, control, ledger, anchor, jump, omit_receipt=missing_receipt)
                self.assertFalse(anchor.physics_state.on_ground)
                if not missing_receipt:
                    x, y, z = anchor.physics_state.position
                    anchor = replace(anchor, physics_state=replace(
                        anchor.physics_state, position=(x + .3, y, z)))
                world.observe_blocks(stamp(world, anchor.movement_tick_id), {FUTURE_BLOCK: STONE})
                stopped = self._advance(world, supervisor, ledger, anchor, (FUTURE_BLOCK,))
                self.assertFalse(stopped.route_validation.incumbent.current_action_affected)
                self.assertEqual(stopped.route_advance.decision.reason_code, "retain_landing_responsibility")
                self.assertIsNone(stopped.route_advance.decision.verified_command_index)


class NativeVisionRegressionTests(unittest.TestCase):
    def test_cross_height_scenes_arrive_without_strict_owner_stops_on_ridge(self):
        names = ("d169-ridge-over-start-goal", "d169-second-floor-same-xz",
                 "d169-three-level-slope-b", "a3")
        original_validate = ActiveRouteTracker.validate

        for name in names:
            with self.subTest(scene=name), patch.object(observation_v3, "SIM_FULL_VIEW_AIR", True):
                strict_stops = []

                def validate(tracker, *args, **kwargs):
                    result = original_validate(tracker, *args, **kwargs)
                    if result.reason is Reason.STRICT_OWNER_CHANGED:
                        strict_stops.append(result.affected_cells)
                    return result

                scene, start, goal, yaw, *_ = load_scene(name)
                with patch.object(ActiveRouteTracker, "validate", validate):
                    result = run_exploration(scene, start, goal, yaw_degrees=yaw,
                                             add_floor=False, max_ticks=360)
                self.assertEqual(result.result, "arrived", (result.reason, result.final_position))
                self.assertTrue(result.trace[-1]["released"])
                self.assertTrue(all(row["damage"] == 0. for row in result.trace))
                self.assertTrue(all(row["navigation_contract_violation"] is None for row in result.trace))
                if name == names[0]:
                    self.assertEqual(strict_stops, [])
