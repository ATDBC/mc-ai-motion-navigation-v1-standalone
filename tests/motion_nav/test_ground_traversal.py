from dataclasses import replace
import math
import unittest

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteController, RoutePoint,
)
from mc2p.motion_nav.ground_traversal import (
    GroundTraversalStatus,
    verify_ground_traversal,
)
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import CalculationStatus, JAVA_1_21_RULESET, TickInput
from mc2p.motion_nav.support_surfaces import HorizontalRegion
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, ObservationStamp, WorldKnowledge, WorldSessionId,
)
from tests.motion_nav.test_b10_gap_solver import fixture as gap_fixture
from tests.motion_nav.test_fixed_route_walk import FlatFixture, profile


def traversal_fixture(*, hide=()):
    session = WorldSessionId("ground-traversal-test")
    world = WorldKnowledge(session)
    stamp = ObservationStamp(session, 1, 1, "test", 1)
    known = tuple(
        (x, y, z)
        for x in range(-2, 3)
        for y in range(-2, 6)
        for z in range(-2, 6)
        if (x, y, z) not in hide
    )
    world.confirm_air(stamp, known)
    blocks = {
        (x, 0, z): BlockGeometry.full_cube("minecraft:grass_block")
        for x in range(-2, 3) for z in range(-2, 6)
    }
    blocks[(0, 1, 1)] = BlockGeometry(
        "minecraft:smooth_stone_slab", "boxes",
        (Aabb(0, 0, 0, 1, .5, 1),),
    )
    blocks[(0, 1, 2)] = BlockGeometry.full_cube("minecraft:stone")
    world.observe_blocks(stamp, {
        position: block for position, block in blocks.items()
        if position not in hide
    })
    anchor, _, _, _ = gap_fixture()
    state = replace(
        anchor.physics_state,
        session=session,
        movement_tick_id=0,
        position=(0.5, 1.0, 0.5),
        velocity_blocks_per_tick=(0.0, -0.0784000015258789, 0.0),
        yaw_radians=0.0,
    )
    route = FixedRoute("two-natural-steps", (
        RoutePoint(0.5, 1.0, 0.5),
        RoutePoint(0.5, 1.5, 1.5),
        RoutePoint(0.5, 2.0, 2.5),
    ))
    return state, route, PhysicsWorldView(world.view(), JAVA_1_21_RULESET)


def shallow_snow_fixture():
    """A flat lane whose two 1/8-block snow rises start at the first edge."""
    session = WorldSessionId("ground-traversal-shallow-snow-test")
    world = WorldKnowledge(session)
    stamp = ObservationStamp(session, 1, 1, "test", 1)
    blocks = {
        (x, 0, 0): BlockGeometry.full_cube("minecraft:stone")
        for x in range(5)
    }
    for x in (1, 3):
        blocks[(x, 1, 0)] = BlockGeometry(
            "minecraft:snow", "boxes",
            (Aabb(0, 0, 0, 1, .125, 1),),
        )
    world.confirm_air(stamp, tuple(
        (x, y, z)
        for x in range(-2, 7)
        for y in range(-2, 7)
        for z in range(-2, 3)
        if (x, y, z) not in blocks
    ))
    world.observe_blocks(stamp, blocks)
    anchor, _, _, _ = gap_fixture()
    state = replace(
        anchor.physics_state,
        session=session,
        movement_tick_id=0,
        position=(.5, 1.0, .5),
        velocity_blocks_per_tick=(0.0, -0.0784000015258789, 0.0),
        yaw_radians=-math.pi / 2.0,
    )
    route = FixedRoute("shallow-snow-from-rest", tuple(
        RoutePoint(x + .5, 1.125 if x in (1, 3) else 1.0, .5)
        for x in range(5)
    ))
    return state, route, PhysicsWorldView(world.view(), JAVA_1_21_RULESET)


def downhill_fixture(count):
    from tests.motion_nav.test_continuous_descent import SESSION, world_and_anchor

    anchor, physics_world = world_and_anchor()
    owner = physics_world._world._owner
    stamp = ObservationStamp(SESSION, 1, 1, "test", 50_000_000)
    heights = (64, 64, 63, 63, 63, 61, 61, 61, 60, 60)
    end = 3 * count
    owner.observe_blocks(stamp, {
        (0, y - 1, z): BlockGeometry.full_cube("minecraft:grass_block")
        for z, y in enumerate(heights[:end + 1])
    })
    route = FixedRoute("low-descents", tuple(
        RoutePoint(.5, float(y), z + .5) for z, y in enumerate(heights[:end + 1])
    ))
    landings = tuple(
        (z, HorizontalRegion(0., float(z), 1., float(z + 1)))
        for z in (2, 5, 8)[:count]
    )
    return anchor.physics_state, route, PhysicsWorldView(owner.view(), JAVA_1_21_RULESET), landings


def straight_drop_fixture(height, *, pit=False, lower_layer=False):
    from tests.motion_nav.test_continuous_descent import SESSION, world_and_anchor

    anchor, world = world_and_anchor(direct_height=height, speed=2.35)
    owner = world._world._owner
    stamp = ObservationStamp(SESSION, 1, 1, "test", 50_000_000)
    feet = 64 - height
    floor = BlockGeometry.full_cube("minecraft:grass_block")
    if pit:
        lower_floor = BlockGeometry(
            "minecraft:smooth_stone_slab", "boxes", (Aabb(0, 0, 0, 1, .5, 1),),
        )
        owner.observe_blocks(stamp, {
            (x, feet - 1, z): lower_floor
            for x in range(-1, 2) for z in range(2, 6)
        })
        owner.observe_blocks(stamp, {
            (0, feet - 1, 1): BlockGeometry(
                "minecraft:oak_stairs", "boxes",
                (Aabb(0, 0, 0, 1, .5, 1), Aabb(0, .5, 0, 1, 1, .5)),
            ),
        })
    else:
        if lower_layer:
            owner.confirm_air(stamp, ((0, feet - 1, 1),))
        owner.observe_blocks(stamp, {
            (x, feet - 1 - int(lower_layer), z): floor
            for x in range(-1, 2) for z in range(1, 6)
        })
    state = replace(anchor.physics_state, position=(.5, 64., 1.25))
    route = FixedRoute("straight-drop", (
        RoutePoint(.5, 64., 1.25),
        *(RoutePoint(.5, float(feet), z) for z in (1.8, 2.5, 3.5, 4.5)),
    ))
    landings = ((1, HorizontalRegion(0., 1., 1., 2.)),)
    return state, route, PhysicsWorldView(owner.view(), JAVA_1_21_RULESET), landings


class GroundTraversalVerificationTests(unittest.TestCase):
    def test_low_descent_cannot_steer_into_the_corridor_from_outside_at_entry(self):
        state, route, world, landings = downhill_fixture(1)
        state = replace(state, position=(.01, *state.position[1:]))

        result = verify_ground_traversal(
            state, route, world, profile(), maximum_ticks=200, drop_landing=landings,
        )

        self.assertIs(result.status, GroundTraversalStatus.BLOCKED)
        self.assertEqual(result.reasons, ("ground_traversal_entry_outside_envelope",))

    def test_low_descent_from_inside_the_corridor_preserves_the_actual_entry(self):
        state, route, world, landings = downhill_fixture(1)
        state = replace(state, position=(.06, *state.position[1:]))

        result = verify_ground_traversal(
            state, route, world, profile(), maximum_ticks=200, drop_landing=landings,
        )

        self.assertIs(result.status, GroundTraversalStatus.VERIFIED)
        self.assertEqual(result.plan.trajectory[0], state)

    def test_straight_walking_can_touch_down_past_the_original_landing_column(self):
        for height in (1, 2, 3):
            with self.subTest(height=height):
                state, route, world, landings = straight_drop_fixture(height)
                result = verify_ground_traversal(
                    state, route, world, profile(), maximum_ticks=200, drop_landing=landings,
                )

                self.assertIs(result.status, GroundTraversalStatus.VERIFIED, result.reasons)
                plan = result.plan
                before, after = next(
                    (before, after) for before, after in zip(plan.trajectory, plan.trajectory[1:])
                    if not before.on_ground and after.on_ground
                )
                self.assertGreater(after.position[2], 2.)
                self.assertEqual(after.position[1], 64. - height)
                self.assertTrue(all(command.strafe == 0. for command in plan.inputs))
                self.assertTrue(all(abs(state.position[0] - .5) < 1e-9 for state in plan.trajectory))
                self.assertTrue(plan.preserves_drop_landing(before, after))
                self.assertFalse(plan.preserves_drop_landing(
                    before, replace(after, position=(.5, after.position[1] - .5, after.position[2])),
                ))

                current = state
                straight = TickInput(1., 0., False, False, False, 0.)
                for _ in range(15):
                    calculated = step(current, straight, world, JAVA_1_21_RULESET)
                    self.assertIs(calculated.status, CalculationStatus.OK)
                    next_state = calculated.next_state
                    self.assertTrue(plan.preserves_drop_landing(current, next_state))
                    if not current.on_ground and next_state.on_ground:
                        self.assertEqual(next_state.position[1], 64. - height)
                        self.assertGreater(next_state.position[2], 2.)
                        break
                    current = next_state
                else:
                    self.fail("forward walking did not touch down")

    def test_landing_beyond_a_narrow_platform_in_a_pit_is_rejected(self):
        state, route, world, landings = straight_drop_fixture(2, pit=True)

        result = verify_ground_traversal(
            state, route, world, profile(), maximum_ticks=200, drop_landing=landings,
        )

        self.assertIs(result.status, GroundTraversalStatus.BLOCKED)
        self.assertEqual(result.reasons, ("ground_traversal_missed_landing",))

    def test_landing_on_a_lower_floor_is_rejected(self):
        state, route, world, landings = straight_drop_fixture(2, lower_layer=True)

        result = verify_ground_traversal(
            state, route, world, profile(), maximum_ticks=200, drop_landing=landings,
        )

        self.assertIs(result.status, GroundTraversalStatus.BLOCKED)
        self.assertEqual(result.reasons, ("ground_traversal_left_corridor",))

    def test_two_and_three_low_descents_check_each_landing_in_order(self):
        for count in (2, 3):
            with self.subTest(count=count):
                state, route, world, landings = downhill_fixture(count)
                result = verify_ground_traversal(state, route, world, profile(),
                    maximum_ticks=200, drop_landing=landings)
                self.assertIs(result.status, GroundTraversalStatus.VERIFIED)
                contacts = [(before, after) for before, after in
                    zip(result.plan.trajectory, result.plan.trajectory[1:])
                    if not before.on_ground and after.on_ground]
                self.assertEqual([after.position[1] for _, after in contacts], [63., 61., 60.][:count])
                for before, after in contacts:
                    self.assertTrue(result.plan.preserves_drop_landing(before, after))
                    self.assertFalse(result.plan.preserves_drop_landing(
                        before, replace(after, position=(1.1, *after.position[1:]))))

    def test_middle_landing_must_match_its_waypoint_height(self):
        state, route, world, landings = downhill_fixture(3)
        points = list(route.points)
        points[5] = replace(points[5], y=61.2)
        route = replace(route, points=tuple(points))
        result = verify_ground_traversal(state, route, world, profile(),
            maximum_ticks=200, drop_landing=landings)

        self.assertIs(result.status, GroundTraversalStatus.BLOCKED)
        self.assertEqual(result.reasons, ("ground_traversal_missed_landing",))

    def test_single_landing_retains_the_complete_proof(self):
        state, route, world, landings = downhill_fixture(1)
        # This one-block drop reaches its landing waypoint before advancing
        # past it under either waypoint rule.
        reference = verify_ground_traversal(state, route, world, profile(), maximum_ticks=200)
        result = verify_ground_traversal(state, route, world, profile(),
            maximum_ticks=200, drop_landing=landings)

        self.assertIs(result.status, GroundTraversalStatus.VERIFIED)
        self.assertEqual(replace(result, plan=replace(result.plan, drop_landing=())), reference)

    def test_rest_entry_brakes_before_the_final_shallow_drop(self):
        state, route, world = shallow_snow_fixture()

        result = verify_ground_traversal(
            state, route, world, profile(), maximum_ticks=80,
        )

        self.assertIs(result.status, GroundTraversalStatus.VERIFIED)
        self.assertIsNotNone(result.plan)
        self.assertEqual(result.plan.route, route)
        self.assertLess(result.plan.trajectory[-1].position[0], 4.95)

    def test_verifies_two_natural_half_block_steps_without_static_step_actions(self):
        state, route, world = traversal_fixture()

        result = verify_ground_traversal(
            state, route, world, profile(), maximum_ticks=80,
        )

        self.assertIs(result.status, GroundTraversalStatus.VERIFIED)
        self.assertIsNotNone(result.plan)
        self.assertEqual(result.plan.route, route)
        self.assertGreater(result.plan.estimated_ticks, 0)
        self.assertTrue(any(
            "step_up" in events for events in result.plan.events_by_tick
        ))
        self.assertAlmostEqual(result.plan.trajectory[-1].position[1], 2.0)

    def test_verifies_the_same_surfaces_downhill_with_bounded_airborne_ticks(self):
        state, route, world = traversal_fixture()
        downhill = FixedRoute("two-natural-steps-down", tuple(reversed(route.points)))
        state = replace(
            state,
            position=(0.5, 2.0, 2.5),
            yaw_radians=math.pi,
        )

        result = verify_ground_traversal(
            state, downhill, world, profile(), maximum_ticks=80,
        )

        self.assertIs(result.status, GroundTraversalStatus.VERIFIED)
        self.assertAlmostEqual(result.plan.trajectory[-1].position[1], 1.0)
        self.assertLessEqual(
            max(
                sum(1 for grounded in group if not grounded)
                for group in (
                    tuple(item.on_ground for item in result.plan.trajectory),
                )
            ),
            8,
        )

    def test_unknown_clearance_does_not_become_a_traversal_proof(self):
        state, route, world = traversal_fixture(hide=((0, 3, 2),))

        result = verify_ground_traversal(
            state, route, world, profile(), maximum_ticks=80,
        )

        self.assertIs(result.status, GroundTraversalStatus.NEEDS_WORLD)
        self.assertIn((0, 3, 2), result.missing_cells)

    def test_height_above_step_rule_and_small_tick_budget_are_distinct(self):
        state, route, world = traversal_fixture()
        too_high = FixedRoute("too-high", (
            route.points[0], RoutePoint(0.5, 1.7, 1.5),
        ))

        unsupported = verify_ground_traversal(
            state, too_high, world, profile(), maximum_ticks=80,
        )
        exhausted = verify_ground_traversal(
            state, route, world, profile(), maximum_ticks=1,
        )

        self.assertIs(unsupported.status, GroundTraversalStatus.UNSUPPORTED)
        self.assertIs(exhausted.status, GroundTraversalStatus.BUDGET_EXHAUSTED)

    def test_three_block_route_rejects_damage_from_the_actual_landing_tick(self):
        from tests.motion_nav.test_continuous_descent import world_and_anchor

        anchor, world = world_and_anchor(direct_height=4)
        route = FixedRoute("drop-with-lower-than-planned-support", (
            RoutePoint(.5, 64., .5), RoutePoint(.5, 61., 1.5),
        ))
        result = verify_ground_traversal(anchor.physics_state, route, world, profile(),
            maximum_ticks=80, drop_landing=((1, HorizontalRegion(0., 1., 1., 2.)),))
        self.assertIs(result.status, GroundTraversalStatus.BLOCKED)
        self.assertEqual(result.reasons, ('ground_traversal_landing_damage',))

    def test_fixed_route_only_requires_a_traversal_proof_above_step_height(self):
        state, route, world = traversal_fixture()
        frame_fixture = FlatFixture()
        controller = FixedRouteController(profile())
        frame = frame_fixture.frame(0, PlanarBodyState(0.5, 0.5, 0.0, 0.0, 0.0))
        high_route = replace(route, points=(route.points[0], route.points[-1]))
        with self.assertRaises(ContractViolation):
            controller.start(high_route, frame)
        controller.start(route, frame)

        proof = verify_ground_traversal(
            state, route, world, profile(), maximum_ticks=80,
        ).plan
        self.assertIsNotNone(proof)
        FixedRouteController(profile()).start(
            route,
            frame_fixture.frame(
                1, PlanarBodyState(0.5, 0.5, 0.0, 0.0, 0.0),
            ),
            traversal_plan=proof,
        )


if __name__ == "__main__":
    unittest.main()
