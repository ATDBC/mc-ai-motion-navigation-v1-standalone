"""Frozen T142 LongJump exits on the original up-down-alternate supports."""

from dataclasses import replace
import math
import unittest

from mc2p.motion_nav import segment_entry
from mc2p.motion_nav.actions.long_jump import SurfaceLongJumpEdge
from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteController, FixedRouteState, RoutePoint,
)
from mc2p.motion_nav.geometry import QueryStatus, query_support
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, SurfaceWalkEdge, _SurfaceExpander,
)
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.route_joint_proof import prove_selected_turns
from mc2p.motion_nav.world_model import CellKnowledge, WorldView
from tests.motion_nav.test_b07_step_transition import frame
from tests.motion_nav.test_fixed_route_walk import ROOT
from tests.sim.backend import CalculatorBackend, Scene
from tests.sim.continuity_courses import all_courses, course_scene


BAD_EXIT = (
    45,
    (1.3259056608709114, 65., 8.109605817660515),
    (-0.05350800495444445, -0.0784000015258789, 0.13296779481967544),
    ((1.5, 65., 7.5), (0.5, 65., 7.5), (0.5, 65., 8.5)),
)
PASSING_EXIT = (
    64,
    (1.4534316493134611, 65., 11.849419761476849),
    (-0.05350800495444445, -0.0784000015258789, 0.1265650221790789),
    ((1.5, 65., 11.5), (0.5, 65., 11.5), (0.5, 65., 12.5)),
)


def frozen_long_jump_turn(exit_and_route=BAD_EXIT):
    course = next(course for course in all_courses()
                  if course.name == "up-down-alternate")
    backend = CalculatorBackend([0], course_scene(course), course.start)
    tick, position, velocity, points = exit_and_route
    state = replace(
        backend.state,
        movement_tick_id=tick, position=position,
        velocity_blocks_per_tick=velocity, yaw_radians=math.pi / 2,
        body_width=0.6000000000000001, on_ground=True, vertical_collision=True,
    )
    observed = frame(
        backend.truth, tick - 1, state.position,
        velocity=tuple(value * 20 for value in state.velocity_blocks_per_tick),
        yaw=state.yaw_radians,
    )
    observed = replace(observed, body=replace(
        observed.body, body_box=state.body_box, movement_tick_id=tick,
        food_points=state.food_points, health_points=20.,
    ))
    route = FixedRoute("frozen-t142-turn", tuple(RoutePoint(*point) for point in points))
    motion = NavigationSessionProfiles.load(ROOT / "config/motion-navigation").ground
    return state, observed, route, motion


class MotionBoundaryTests(unittest.TestCase):
    def test_wall_top_long_jump_turn_ignores_unknown_owners_below_full_blocks(self):
        # Jump along +Z over two empty columns, then turn +X on the wall top.
        tops = {(x, -60, z) for x in range(-1, 3) for z in (0, 3, 4, 5)}
        hidden = {(x, y - 1, z) for x, y, z in tops}
        volume = ((-3, 4), (-64, -52), (-3, 9))
        scene = Scene(dict.fromkeys(tops, "minecraft:stone"), volume)
        backend = CalculatorBackend([0], scene, (.5, -59., .5))
        truth = backend.truth.view()
        world = WorldView.detached(
            truth.session, truth.geometry_revision, truth.evidence_revision,
            {p: fact for p, fact in truth.known_cells((-3, 4, -64, -52, -3, 9))
             if p not in hidden},
        )
        self.assertTrue(all(world.cell(p).knowledge is CellKnowledge.UNKNOWN
                            for p in hidden))
        profiles = NavigationSessionProfiles.load(ROOT / "config/motion-navigation")
        expander = _SurfaceExpander(
            world, KnownMapBounds(-2, 3, -59, -59, -2, 8, True),
            profiles.ground, profiles.action_profiles,
        )
        start, landing, following = (
            expander.column(x, z)[0] for x, z in ((0, 0), (0, 3), (1, 3))
        )
        jump = next(edge for edge in expander.outgoing(start.node_id)
                    if type(edge) is SurfaceLongJumpEdge and edge.end == landing.node_id)
        walk = next(edge for edge in expander.outgoing(landing.node_id)
                    if type(edge) is SurfaceWalkEdge and edge.end == following.node_id)

        for facts, view in (("unknown", world), ("known air", truth)):
            with self.subTest(below_wall=facts):
                proof = prove_selected_turns(
                    view, (start, landing, following), (jump, walk),
                    backend.state, profiles.ground,
                )

                self.assertIsNone(proof.failed_index, (proof.missing_cells, proof.reasons))
                self.assertGreater(set(proof.segments[0].dependencies), set(jump.dependencies))
                self.assertFalse(hidden.intersection(
                    cell for edge in proof.segments for cell in edge.dependencies))

    def test_native_walk_reproduces_the_frozen_cross_track_rejection(self):
        state, observed, route, motion = frozen_long_jump_turn()
        support = query_support(observed.body.body_box, observed.world)
        self.assertIs(support.status, QueryStatus.FEASIBLE)
        self.assertAlmostEqual(support.support_fraction, 1.)
        controller = FixedRouteController(motion)
        controller.start(route, observed)

        first = controller.decide(observed, physics_state=state)

        self.assertIs(first.state, FixedRouteState.BLOCKED)
        self.assertEqual(first.reason, "no_safe_ground_candidate")

    def test_native_walk_still_accepts_a_frozen_long_jump_turn(self):
        state, observed, route, motion = frozen_long_jump_turn(PASSING_EXIT)
        controller = FixedRouteController(motion)
        controller.start(route, observed)

        first = controller.decide(observed, physics_state=state)

        self.assertIs(first.state, FixedRouteState.RUNNING)
        self.assertEqual(first.reason, "tracking_fixed_route")

    def test_joint_turn_contract_rejects_the_bad_exit_and_accepts_a_moving_entry(self):
        state, _, route, motion = frozen_long_jump_turn()
        points = tuple((point.x, point.y, point.z) for point in route.points)
        candidate = segment_entry.turn_exit_window(
            (0, 1), points, motion.maximum_speed_blocks_per_second,
        )
        self.assertIsNotNone(candidate)
        self.assertFalse(candidate.accepts(state))
        centered = replace(
            state, position=(1.325905660871, 65., 7.5),
            velocity_blocks_per_tick=(-.08, -.0784000015258789, 0.),
        )
        self.assertTrue(candidate.accepts(centered))
