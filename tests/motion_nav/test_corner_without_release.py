"""T197: real 1.21 physics at corners, with the old and disabled speed rule.

The ground cases keep truth separate from the controller's map.  In particular,
the unknown outside shoulder never becomes observed air during these tests.
The action cases use the complete tests.sim navigation chain and its real
planner, admission and action executors.  No game process is started.
"""
from __future__ import annotations

from contextlib import contextmanager
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.action_route import ActionRoute, WalkSegment
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor, ActionRouteState
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteConfig, RoutePoint
from mc2p.motion_nav.ground_modes import NavigationUrgency
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.movement_transition import (
    MovementStateClass, MovementTransition, ResourceChange, CancellationMode,
)
from mc2p.motion_nav.online_motion import project_movement_command
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.runtime_adapter import BodyState, NavigationFrame
from mc2p.motion_nav.world_model import Aabb, ObservationStamp, WorldKnowledge
from tests.sim.backend import CalculatorBackend, Scene
from tests.sim import runner


STONE = "minecraft:stone"
SPEEDS = (1.20, 9.0)
GROUND_CASES = ("pit", "edge", "unknown", "wall_1", "wall_2")
ACTION_CASES = ("jump_up", "jump_gap", "controlled_drop")
RESULTS: list[dict] = []


@contextmanager
def corner_threshold(speed):
    """Change only the experiment's config instances, including nested drivers."""
    original = FixedRouteConfig.__post_init__

    def initialise(config):
        object.__setattr__(config, "corner_speed_blocks_per_second", speed)
        original(config)

    with patch.object(FixedRouteConfig, "__post_init__", initialise):
        yield


def profiles():
    return runner.NavigationSessionProfiles.load(runner.CONFIG)


def stable_state(sprint):
    """Obtain terminal ground velocity by applying 80 real physics ticks."""
    scene = Scene({(x, 63, z): STONE for x in range(-2, 3)
                   for z in range(-2, 40)}, ((-2, 2), (60, 69), (-2, 40)))
    backend = CalculatorBackend([0], scene, (.5, 64., .5))
    state = backend.state
    for _ in range(80):
        movement = MovementV1(forward=1, sprint=sprint)
        state = step(state, project_movement_command(state, movement).tick_input,
                     backend.world, JAVA_1_21_RULESET).next_state
        if state is None:
            raise AssertionError("warmup physics failed")
    return state


def corner_scene(kind, *, distance=3):
    """One-cell L walkway: north along x=0, then east along z=6.

    Outside is z=7 at the turn. Pit has a one-cell trench and a floor two
    blocks down; edge has no nearby upper support beyond the L. Wall cases
    enclose a genuinely one/two-cell-wide L corridor with two-high blocks.
    """
    width = 2 if kind == "wall_2" else 1
    walkable = {(x, z) for x in range(width) for z in range(0, 7)}
    walkable |= {(x, z) for x in range(0, 10)
                 for z in range(7 - width, 7)}
    solids = {(x, 63, z): STONE for x, z in walkable}
    if kind == "pit":
        solids.update({(x, 61, 7): STONE for x in range(-1, 11)})
        solids.update({(x, 63, 8): STONE for x in range(-1, 11)})
    if kind.startswith("wall_"):
        boundary = {(x + dx, z + dz) for x, z in walkable
                    for dx, dz in ((-1, 0), (1, 0), (0, -1), (0, 1))} - walkable
        solids.update({(x, y, z): STONE for x, z in boundary for y in (63, 64, 65)})
    if kind in ACTION_CASES:
        # Entry is exactly distance blocks east of the centre of the turn.
        # A two-block drop is beyond Step's scope; a one-block gap requires
        # JumpGap. Raised support is one full block (JumpUp).
        edge_x = distance + 1
        for x in range(edge_x, 10):
            solids.pop((x, 63, 6), None)
            if kind == "jump_up":
                solids[(x, 63, 6)] = STONE
                solids[(x, 64, 6)] = STONE
            elif kind == "jump_gap":
                if x > edge_x:
                    solids[(x, 63, 6)] = STONE
            else:
                solids[(x, 61, 6)] = STONE
    return Scene(solids, ((-3, 12), (58, 70), (-3, 10)))


def frame(state, known, tick):
    x, y, z = state.position
    stamp = ObservationStamp(known.session, tick, tick, "t197", tick * 50_000_000)
    body = BodyState(known.session, tick, stamp, state.position,
        tuple(v * 20 for v in state.velocity_blocks_per_tick), state.yaw_radians,
        state.pitch_radians, state.pose, Aabb(x-.3, y, z-.3, x+.3, y+1.8, z+.3),
        state.on_ground, False, state.vertical_collision,
        is_sprinting=state.sprinting, food_points=20)
    return NavigationFrame(known.session, body, known.view(), "fabric")


def run_ground(kind, sprint, threshold):
    scene = corner_scene(kind)
    backend = CalculatorBackend([0], scene, (.5, 64., .5))
    stable = stable_state(sprint)
    state = replace(backend.state, velocity_blocks_per_tick=stable.velocity_blocks_per_tick,
                    sprinting=sprint)
    known = WorldKnowledge(backend.truth.session)
    stamp = ObservationStamp(known.session, 0, 0, "t197", 0)
    unknown = {(x, y, 7) for x in range(-1, 11) for y in (63, 64, 65, 66)}
    known.observe_blocks(stamp, {p: scene.geometry(b) for p, b in scene.solids.items()
                                if kind != "unknown" or p not in unknown})
    known.confirm_air(stamp, tuple(p for p in scene.air_cells()
                                  if kind != "unknown" or p not in unknown))
    loaded = profiles()

    def transition(mode):
        profile = loaded.ground_modes.require(mode)
        entry = MovementStateClass(mode, "standing", 0., profile.motion.maximum_speed_blocks_per_second)
        return MovementTransition("t197-" + mode.value, profile.motion.environment_id,
            mode, entry, (entry,), 1., (), ResourceChange(), CancellationMode.GROUND_STOP,
            CancellationMode.GROUND_STOP, trajectory_profile_id=profile.motion.profile_id)

    # Production Sprint routes are straight. The ordinary Walk tail owns the
    # real incoming sprint velocity and decelerates it before/during the turn.
    actions = []
    if sprint:
        prefix = FixedRoute("t197-sprint-prefix", (RoutePoint(.5, 64., .5), RoutePoint(.5, 64., 4.5)))
        actions.append(WalkSegment(prefix, ((0, 64, 0), (0, 64, 4)), (), transition(MovementMode.SPRINT)))
    start_z = 4.5 if sprint else .5
    route = FixedRoute("t197-" + kind, (RoutePoint(.5, 64., start_z),
                       RoutePoint(.5, 64., 6.5), RoutePoint(8.5, 64., 6.5)))
    actions.append(WalkSegment(route, ((0, 64, int(start_z)), (0, 64, 6), (8, 64, 6)), (),
                               transition(MovementMode.WALK)))
    with corner_threshold(threshold):
        controller = ActionRouteExecutor(loaded.ground, loaded.action_profiles, loaded.ground_modes)
        controller.start(ActionRoute("t197-ground", tuple(actions)), frame(state, known, 0))
    rows = []
    handoff_speed = None
    approach = None
    for tick in range(1, 401):
        observed_speed = math.hypot(state.velocity_blocks_per_tick[0],
                                    state.velocity_blocks_per_tick[2]) * 20
        if approach is None and math.dist(state.position, (.5, 64., 6.5)) <= 1.6:
            approach = dict(tick=tick, position=state.position, speed=observed_speed)
        with corner_threshold(threshold):
            decision = controller.decide(frame(state, known, tick))
        if sprint and handoff_speed is None and decision.action_index == 1:
            handoff_speed = observed_speed
        if decision.look is not None:
            state = replace(state, yaw_radians=state.yaw_radians
                            + math.radians(decision.look.yaw_delta_degrees))
        advanced = step(state, project_movement_command(state, decision.movement).tick_input,
                        backend.world, JAVA_1_21_RULESET)
        if advanced.next_state is None:
            raise AssertionError(f"physical step failed: {advanced}")
        state = advanced.next_state
        rows.append(dict(tick=tick, position=state.position, on_ground=state.on_ground,
            collision=state.horizontal_collision, reason=decision.reason_code,
            movement=repr(decision.movement), controller_state=decision.state.value))
        if decision.state not in {ActionRouteState.RUNNING}:
            break
    row = dict(kind=kind, sprint=sprint, threshold=threshold,
        result=decision.state.value, reason=decision.reason_code, ticks=tick,
        final=state.position, min_y=min(r["position"][1] for r in rows),
        initial_speed=math.hypot(stable.velocity_blocks_per_tick[0],
                                 stable.velocity_blocks_per_tick[2]) * 20,
        handoff_speed=handoff_speed, approach=approach,
        unsupported=sum(not r["on_ground"] for r in rows),
        collisions=sum(r["collision"] for r in rows), trace=rows)
    RESULTS.append(row)
    return row


def run_action(kind, distance, sprint, threshold):
    scene = corner_scene(kind, distance=distance)
    stable = stable_state(sprint)

    class InitialSprintBackend(CalculatorBackend):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.state = replace(self.state, sprinting=sprint)
            self.collision_ticks = []
            backend_instances.append(self)

        def advance(self, *args, **kwargs):
            super().advance(*args, **kwargs)
            if self.state.horizontal_collision:
                self.collision_ticks.append(self.movement_tick)

    backend_instances = []
    goal_y = 65. if kind == "jump_up" else 62. if kind == "controlled_drop" else 64.
    # Start two blocks before the corner so the real incoming sprint inertia
    # is still present when the body enters the 1.6-block approach region.
    scenario = runner.Scenario(f"t197-{kind}-{distance}-{sprint}", scene,
        (.5, 64., 4.5), (8.5, goal_y, 6.5), max_ticks=650,
        start_velocity_blocks_per_tick=stable.velocity_blocks_per_tick)
    with corner_threshold(threshold):
        result = runner.run(scenario, backend_factory=InitialSprintBackend,
            urgency=NavigationUrgency.URGENT if sprint else NavigationUrgency.DEFAULT)
    airborne = [r for r in result.trace if not r["on_ground"]]
    # Merely selecting an action is insufficient: its movement must be visible.
    segment_name = {"jump_up": "JumpUpSegment", "jump_gap": "JumpGapSegment",
                    "controlled_drop": "ControlledDropSegment"}[kind]
    walk_off = (kind == "controlled_drop" and airborne
                and airborne[0]["action_kind"] == "WalkSegment")
    if walk_off:
        # A proved low descent is part of Walk. Its first airborne sample
        # separates the approach from the descent within that same segment.
        begun = [airborne[0]] if airborne[0]["controller_phase"] == "running" else []
        active = begun
    else:
        begun = [r for r in airborne if r["action_kind"] == segment_name
                 and r["controller_phase"] == "running"]
        active = [r for r in result.trace if r["action_kind"] == segment_name
                  and r["controller_phase"] == "running"]
    # A drop can run while still grounded. Ground-safety checks stop when
    # that action takes ownership; jumps stop at their actual first air tick.
    ground_cutoff = active if kind == "controlled_drop" else begun
    before_action = result.trace[:result.trace.index(ground_cutoff[0])] if ground_cutoff else result.trace
    approach = next((dict(tick=r["movement_tick"], position=r["position"],
        speed=math.hypot(r["velocity"][0], r["velocity"][2]) * 20)
        for r in result.trace if math.dist(r["position"], (.5, 64., 6.5)) <= 1.6), None)
    handoff_speed = next((math.hypot(a["velocity"][0], a["velocity"][2]) * 20
        for a, b in zip(result.trace, result.trace[1:])
        if a["applied_movement"]["sprint"] and not b["applied_movement"]["sprint"]), None)
    row = dict(kind=kind, distance=distance, sprint=sprint, threshold=threshold,
        result=result.outcome, reason=result.reason, ticks=result.ticks,
        final=result.final_position, damage=result.damage, began=bool(begun),
        action_start=None if not begun else begun[0]["position"],
        action_start_tick=None if not active else active[0]["movement_tick"],
        first_air_tick=None if not begun else begun[0]["movement_tick"],
        initial_speed=math.hypot(stable.velocity_blocks_per_tick[0],
                                 stable.velocity_blocks_per_tick[2]) * 20,
        handoff_speed=handoff_speed, approach=approach,
        collisions=len(backend_instances[0].collision_ticks),
        approach_min_y=min(r["position"][1] for r in before_action),
        approach_unsupported=sum(not r["on_ground"] for r in before_action),
        trace=result.trace)
    RESULTS.append(row)
    return row


class CornerWithoutReleaseTests(unittest.TestCase):
    def check_ground(self, kind, sprint, threshold):
        row = run_ground(kind, sprint, threshold)
        detail = {k: v for k, v in row.items() if k != "trace"}
        self.assertEqual(row["unsupported"], 0, detail)
        self.assertGreaterEqual(row["min_y"], 64. - 1e-8, detail)
        self.assertEqual(row["collisions"], 0, detail)
        self.assertEqual(row["result"], "complete", detail)
        self.assertLess(math.dist(row["final"], (8.5, 64., 6.5)), .35, detail)

    def check_action(self, kind, distance, sprint, threshold):
        row = run_action(kind, distance, sprint, threshold)
        detail = {k: v for k, v in row.items() if k != "trace"}
        self.assertEqual(row["approach_unsupported"], 0, detail)
        self.assertGreaterEqual(row["approach_min_y"], 64. - 1e-8, detail)
        self.assertTrue(row["began"], detail)
        if kind == "controlled_drop":
            x, _, z = row["action_start"]
            self.assertGreaterEqual(x, distance + 1, detail)
            self.assertLess(x, distance + 2, detail)
            self.assertGreaterEqual(z, 6., detail)
            self.assertLess(z, 7., detail)
            drop = next(value for value in row["trace"]
                        if value["movement_tick"] == row["first_air_tick"])
            if not sprint:
                self.assertEqual(drop["action_kind"], "WalkSegment", detail)
            self.assertFalse(drop["sampled_input"]["jump"], detail)
            landing = next(value for value in row["trace"]
                           if value["movement_tick"] > row["first_air_tick"] and value["on_ground"])
            self.assertEqual(landing["position"][1], 62., detail)
            self.assertEqual(row["final"][1], 62., detail)
        self.assertEqual(row["damage"], 0, detail)
        self.assertEqual(row["collisions"], 0, detail)
        self.assertEqual(row["result"], "success", detail)


def _ground_test(kind, sprint, threshold):
    def test(self):
        self.check_ground(kind, sprint, threshold)
    return test


def _action_test(kind, distance, sprint, threshold):
    def test(self):
        self.check_action(kind, distance, sprint, threshold)
    return test


for _threshold in SPEEDS:
    for _sprint in (False, True):
        _suffix = ("sprint" if _sprint else "walk") + ("_base" if _threshold == 1.2 else "_off")
        for _kind in GROUND_CASES:
            setattr(CornerWithoutReleaseTests, "test_" + _kind + "_" + _suffix,
                    _ground_test(_kind, _sprint, _threshold))
        for _kind in ACTION_CASES:
            for _distance in (1, 2, 3):
                setattr(CornerWithoutReleaseTests, f"test_{_kind}_{_distance}_{_suffix}",
                        _action_test(_kind, _distance, _sprint, _threshold))


if __name__ == "__main__":
    unittest.main()
