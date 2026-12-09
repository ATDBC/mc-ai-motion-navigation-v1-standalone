import math
import unittest
from dataclasses import replace
from unittest.mock import patch

from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav.block_motion_traits import BlockMotionCatalog
from mc2p.motion_nav.geometry import occupied_cells_for_sweep
from mc2p.motion_nav.physics_1_21 import _resolve_with_step, step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView, build_physics_state
from mc2p.motion_nav.physics_types import (
    CalculationStatus, JAVA_1_21_RULESET, PhysicsEffect, ResourceStatus, TickInput,
)
from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, CellKnowledge, WorldKnowledge, WorldView,
)
from tests.motion_nav.test_exploration_search_worker import worker_fixture
from tests.observation_v3_fixtures import valid_snapshot_v3


class B09RPhysicsStepTests(unittest.TestCase):
    def _lower_owner_fixture(self, owner, *, fence=False, wall=False):
        world = WorldKnowledge(self.state.session)
        world.confirm_air(self.frame_stamp, tuple(
            (x, y, z) for x in range(-2, 3) for y in range(-64, -54)
            for z in range(-2, 3) if (x, y, z) != owner
        ))
        if wall:
            world.observe_blocks(self.frame_stamp, {
                (0, -60, 0): BlockGeometry.full_cube("minecraft:stone"),
            })
        if fence:
            world.observe_blocks(self.frame_stamp, {
                owner: BlockGeometry("minecraft:oak_fence", "boxes",
                    (Aabb(.375, 0., .375, .625, 1.5, .625),)),
            })
        return world.view()

    def test_lower_fence_remains_a_dependency_and_is_rejected_as_a_landing_owner(self):
        command = TickInput(0., 0., False, False, False, 0.)
        for owner_y in (-61, -60):
            with self.subTest(owner_y=owner_y):
                owner = (0, owner_y, 0)
                state = replace(self.state, position=(.80, owner_y + 1.60, .50),
                    velocity_blocks_per_tick=(.25, -.20, 0.),
                    on_ground=False, vertical_collision=False)
                world = PhysicsWorldView(self._lower_owner_fixture(owner, fence=True),
                                         JAVA_1_21_RULESET)
                self.assertNotIn(owner, occupied_cells_for_sweep(
                    state.body_box, state.velocity_blocks_per_tick))

                result = step(state, command, world, JAVA_1_21_RULESET)

                self.assertIs(result.status, CalculationStatus.UNSUPPORTED)
                self.assertIn("contact_material_motion_rule_not_supported",
                              result.unsupported_reasons)
                self.assertIn(owner, result.dependencies)

    def test_owners_below_wall_top_are_omitted_from_step_dependencies(self):
        owner = (1, -61, 0)
        state = replace(self.state, position=(.60, -59., .50),
            velocity_blocks_per_tick=(.25, -.20, 0.))
        command = TickInput(0., 0., False, False, False, 0.)
        unknown = self._lower_owner_fixture(owner, wall=True)
        known_fence = self._lower_owner_fixture(owner, fence=True, wall=True)
        facts = search._ActionFacts(unknown, self.frame_stamp, {owner: search._HYPOTHETICAL_SUPPORT})
        assumed = WorldView(unknown.session, unknown.geometry_revision,
                            unknown.evidence_revision, None, facts)
        self.assertIs(assumed.cell(owner).knowledge, CellKnowledge.BLOCK)
        self.assertIs(unknown.cell(owner).knowledge, CellKnowledge.UNKNOWN)
        for view in (assumed, known_fence, unknown):
            with self.subTest(geometry=view.cell(owner).block):
                world = PhysicsWorldView(view, JAVA_1_21_RULESET)
                self.assertIn(owner, world.shapes_for_sweep(
                    state.body_box, state.velocity_blocks_per_tick).dependencies)

                result = step(state, command, world, JAVA_1_21_RULESET)

                self.assertIs(result.status, CalculationStatus.OK)
                self.assertEqual(result.next_state.position, (.85, -59., .50))
                self.assertNotIn(owner, result.dependencies)
                self.assertNotIn(owner, result.missing_cells)

    def setUp(self):
        frame = NavigationObservationAdapter().ingest(valid_snapshot_v3(sequence=7))
        self.frame_stamp = frame.body.stamp
        assumptions = dict(
            jumping_cooldown_ticks=0, movement_speed_attribute=0.1,
            step_height_blocks=0.6, gravity_attribute=0.08,
            jump_strength_attribute=0.42,
        )
        self.state = build_physics_state(frame, JAVA_1_21_RULESET, assumptions).require_state()
        world = WorldKnowledge(frame.session)
        positions = tuple(
            (x, y, z) for x in range(-3, 4) for y in range(62, 68) for z in range(-3, 4)
        )
        world.confirm_air(frame.body.stamp, positions)
        world.observe_blocks(frame.body.stamp, {
            (x, 63, z): BlockGeometry.full_cube("minecraft:stone")
            for x in range(-3, 4) for z in range(-3, 4)
        })
        self.world = PhysicsWorldView(world.view(), JAVA_1_21_RULESET)
        self.state = replace(
            self.state, position=(0.5, 64.0, 0.5),
            velocity_blocks_per_tick=(0.0, -0.0784000015258789, 0.0),
            on_ground=True, vertical_collision=True, game_mode="survival",
            flying=False, allow_flying=False,
        )

    def test_ground_forward_tick_uses_vanilla_input_scaling_friction_and_gravity_order(self):
        result = step(self.state, TickInput(1, 0, False, False, False, 0), self.world, JAVA_1_21_RULESET)
        self.assertIs(result.status, CalculationStatus.OK)
        after = result.next_state
        self.assertAlmostEqual(after.position[0], 0.5, places=8)
        self.assertAlmostEqual(after.position[1], 64.0, places=8)
        self.assertAlmostEqual(after.position[2], 0.598000009, places=7)
        self.assertAlmostEqual(after.velocity_blocks_per_tick[0], 0.0, places=8)
        self.assertAlmostEqual(after.velocity_blocks_per_tick[1], -0.0784000015, places=8)
        self.assertAlmostEqual(after.velocity_blocks_per_tick[2], 0.098000009 * 0.54600006, places=7)
        self.assertTrue(after.on_ground)
        self.assertIn("vertical_collision", result.events)

    def test_noncardinal_yaw_uses_vanilla_input_rotation_and_sprint_jump_boost(self):
        # For -9.508439 degrees vanilla indexes sine 63806 and cosine 14653.
        yaw = math.radians(-9.508439)
        for jumping, expected_x, expected_z in (
                (False, .5161800213536493, .5966535528985294),
                (True, .5540544766373173, .8229017504287113)):
            with self.subTest(jumping=jumping):
                result = step(self.state, TickInput(1, 0, jumping, False, jumping, yaw),
                              self.world, JAVA_1_21_RULESET)
                self.assertIs(result.status, CalculationStatus.OK)
                self.assertAlmostEqual(result.next_state.position[0], expected_x, places=12)
                self.assertAlmostEqual(result.next_state.position[2], expected_z, places=12)

    def test_new_ordinary_full_cubes_have_identical_ground_and_jump_physics(self):
        for jump in (False, True):
            command = TickInput(1, 0, jump, False, False, 0)
            stone = step(self.state, command, self.world, JAVA_1_21_RULESET)
            self.assertIs(stone.status, CalculationStatus.OK)
            for material in ("sand", "gravel", "cobblestone"):
                with self.subTest(material=material, jump=jump):
                    world = self._world_with_extra({
                        (0, 63, 0): BlockGeometry.full_cube(f"minecraft:{material}"),
                    })
                    self.assertEqual(step(self.state, command, world, JAVA_1_21_RULESET), stone)

    def test_one_layer_snow_is_occupiable_above_known_stone(self):
        world = self._world_with_extra({
            (0, 64, 0): BlockGeometry.empty("minecraft:snow"),
        })
        result = step(self.state, TickInput(1, 0, False, False, False, 0),
                      world, JAVA_1_21_RULESET)
        self.assertIs(result.status, CalculationStatus.OK)
        self.assertTrue(result.next_state.on_ground)
        self.assertEqual(result.next_state.position[1], 64.)

    def test_jump_sets_vertical_velocity_then_moves_and_applies_gravity(self):
        result = step(self.state, TickInput(1, 0, True, False, False, 0), self.world, JAVA_1_21_RULESET)
        self.assertIs(result.status, CalculationStatus.OK)
        after = result.next_state
        self.assertAlmostEqual(after.position[1], 64.42, places=8)
        self.assertAlmostEqual(after.velocity_blocks_per_tick[1], 0.3332, places=7)
        self.assertFalse(after.on_ground)
        self.assertEqual(after.jumping_cooldown_ticks, 10)
        self.assertIn("takeoff", result.events)

    def test_airborne_release_uses_air_drag_and_does_not_need_a_goal_or_action_name(self):
        initial = replace(
            self.state, position=(0.5, 65.0, 0.5),
            velocity_blocks_per_tick=(0.1, 0.2, -0.1),
            on_ground=False, vertical_collision=False,
        )
        result = step(initial, TickInput(0, 0, False, False, False, math.pi / 3), self.world, JAVA_1_21_RULESET)
        self.assertIs(result.status, CalculationStatus.OK)
        after = result.next_state
        self.assertEqual(after.position, (0.6, 65.2, 0.4))
        self.assertAlmostEqual(after.velocity_blocks_per_tick[0], 0.091, places=8)
        self.assertAlmostEqual(after.velocity_blocks_per_tick[1], 0.1176, places=8)
        self.assertAlmostEqual(after.velocity_blocks_per_tick[2], -0.091, places=8)

    def test_airborne_forward_uses_player_flying_speed_not_ground_attribute_fraction(self):
        initial = replace(
            self.state, position=(.5, 65., .5),
            velocity_blocks_per_tick=(0., .2, .1), on_ground=False,
            vertical_collision=False,
        )
        result = step(initial, TickInput(1, 0, False, False, False, 0),
                      self.world, JAVA_1_21_RULESET)
        self.assertIs(result.status, CalculationStatus.OK)
        self.assertAlmostEqual(result.next_state.position[2], .6196000018, places=7)

    def test_unknown_collision_owner_stops_without_a_partial_next_state(self):
        unknown = PhysicsWorldView(
            WorldKnowledge(self.state.session).view(), JAVA_1_21_RULESET)
        result = step(self.state, TickInput(1, 0, False, False, False, 0), unknown, JAVA_1_21_RULESET)
        self.assertIs(result.status, CalculationStatus.NEEDS_WORLD)
        self.assertIsNone(result.next_state)
        self.assertTrue(result.missing_cells)

    def test_side_collision_clips_only_the_blocked_axis(self):
        world = self._world_with_extra({
            (0, 64, 1): BlockGeometry.full_cube("minecraft:stone"),
        })
        moving = replace(self.state, velocity_blocks_per_tick=(0.05, -0.0784000015, 0.35))
        result = step(moving, TickInput(0, 0, False, False, False, 0), world, JAVA_1_21_RULESET)
        self.assertIs(result.status, CalculationStatus.OK)
        self.assertAlmostEqual(result.next_state.position[0], 0.55, places=8)
        self.assertAlmostEqual(result.next_state.position[2], 0.7, places=8)
        self.assertEqual(result.next_state.velocity_blocks_per_tick[2], 0.0)
        self.assertTrue(result.next_state.horizontal_collision)

    def test_ceiling_collision_and_negative_coordinate_landing_are_normal_results(self):
        ceiling = self._world_with_extra({
            (0, 66, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        result = step(self.state, TickInput(0, 0, True, False, False, 0), ceiling, JAVA_1_21_RULESET)
        self.assertIs(result.status, CalculationStatus.OK)
        self.assertAlmostEqual(result.next_state.position[1], 64.2, places=8)
        self.assertTrue(result.next_state.vertical_collision)
        self.assertFalse(result.next_state.on_ground)

        landing_world = self._world_at_origin(-2, 63, -2)
        falling = replace(
            self.state, position=(-1.5, 64.25, -1.5),
            velocity_blocks_per_tick=(0, -0.4, 0), on_ground=False,
            vertical_collision=False,
        )
        landed = step(falling, TickInput(0, 0, False, False, False, 0),
                      landing_world, JAVA_1_21_RULESET)
        self.assertIs(landed.status, CalculationStatus.OK)
        self.assertEqual(landed.next_state.position, (-1.5, 64.0, -1.5))
        self.assertTrue(landed.next_state.on_ground)
        self.assertIn("landed", landed.events)

    def test_half_block_step_uses_real_height_and_keeps_ground_contact(self):
        slab = BlockGeometry(
            "minecraft:smooth_stone_slab", "boxes",
            boxes=(self._local_box(0, 0, 0, 1, 0.5, 1),),
        )
        world = self._world_with_extra({(0, 64, 1): slab})
        moving = replace(self.state, velocity_blocks_per_tick=(0, -0.0784000015, 0.35))
        result = step(moving, TickInput(0, 0, False, False, False, 0), world, JAVA_1_21_RULESET)
        self.assertIs(result.status, CalculationStatus.OK)
        self.assertAlmostEqual(result.next_state.position[1], 64.5, places=8)
        self.assertGreater(result.next_state.position[2], 0.7)
        self.assertTrue(result.next_state.on_ground)
        self.assertIn("step_up", result.events)

    def test_d118_tick_246_zero_height_step_preserves_ground_contact(self):
        world = WorldKnowledge(self.state.session)
        world.confirm_air(self.frame_stamp, tuple(
            (x, y, z)
            for x in range(13, 17)
            for y in range(-2, 4)
            for z in range(27, 32)
        ))
        world.observe_blocks(self.frame_stamp, {
            (14, -1, 28): BlockGeometry.full_cube("minecraft:grass_block"),
            (14, -1, 30): BlockGeometry.full_cube("minecraft:grass_block"),
        })
        before = replace(
            self.state, position=(14.5, 0.0, 29.505511702072333),
            velocity_blocks_per_tick=(0.0, -0.0784000015258789,
                                      -0.11737414716857816),
            yaw_radians=0.0, on_ground=True, horizontal_collision=False,
            vertical_collision=True, sprinting=False, sneaking=False,
        )

        result = step(
            before, TickInput(-1, 0, False, False, False, 0),
            PhysicsWorldView(world.view(), JAVA_1_21_RULESET), JAVA_1_21_RULESET,
        )

        self.assertIs(result.status, CalculationStatus.OK)
        after = result.next_state
        self.assertAlmostEqual(after.position[0], 14.5, places=7)
        self.assertAlmostEqual(after.position[1], 0.0, places=7)
        self.assertAlmostEqual(after.position[2], 29.29013755153609, places=7)
        self.assertAlmostEqual(after.velocity_blocks_per_tick[2],
                               -0.1175942998516743, places=7)
        self.assertTrue(after.on_ground)
        self.assertTrue(after.vertical_collision)
        self.assertFalse(after.horizontal_collision)
        self.assertEqual(result.events, ("vertical_collision",))

    def test_step_candidates_do_not_repeat_the_base_vertical_displacement(self):
        body = Aabb(.2, 0.0, .2, .8, 1.8, .8)
        floor = Aabb(0.0, -1.0, 0.0, 1.0, 0.0, 1.0)
        wall = Aabb(0.0, 0.0, 1.0, 1.0, 2.0, 2.0)
        base = (0.0, 0.0, .2)

        with patch("mc2p.motion_nav.physics_1_21._resolve") as resolve:
            applied, stepped_up = _resolve_with_step(
                body, (0.0, -.08, .35), (floor, wall), .6, True,
                base=base,
            )

        self.assertEqual(applied, base)
        self.assertFalse(stepped_up)
        resolve.assert_not_called()

    def test_landing_step_candidates_compare_with_original_base_y(self):
        body = Aabb(.2, 1.0, .2, .8, 2.8, .8)
        floor = Aabb(0.0, -.25, 0.0, 1.0, .75, 1.0)
        wall = Aabb(0.0, .75, 1.0, 1.0, 2.75, 2.0)
        obstacles = (floor, wall)
        base = (0.0, -.25, .2)

        with patch("mc2p.motion_nav.physics_1_21._resolve",
                   return_value=(0.0, 0.0, .2)) as resolve:
            applied, stepped_up = _resolve_with_step(
                body, (0.0, -.5, .35), obstacles, .6, False, base=base,
            )

        # The clipped fall moves the candidate origin down by .25. Vanilla
        # still excludes original base Y (-.25), so candidate height 0 is tried.
        resolve.assert_called_once_with(
            body.moved(0.0, -.25, 0.0), (0.0, 0.0, .35), obstacles)
        self.assertEqual(applied, base)
        self.assertFalse(stepped_up)

    def test_step_candidates_exclude_base_y_after_java_float_rounding(self):
        body = Aabb(.2, 0.0, .2, .8, 1.8, .8)
        obstacle = Aabb(0.0, -1.0, 0.0, 1.0, .125 + 3e-9, 1.0)
        base = (0.0, .125 + 1e-9, .2)

        with patch("mc2p.motion_nav.physics_1_21._resolve",
                   return_value=(0.0, .125, .2)) as resolve:
            applied, stepped_up = _resolve_with_step(
                body, (0.0, base[1], .35), (obstacle,), .6, True,
                base=base,
            )

        self.assertEqual(applied, base)
        self.assertFalse(stepped_up)
        resolve.assert_not_called()

    def test_step_candidates_keep_positive_float_heights_below_epsilon(self):
        body = Aabb(.2, 0.0, .2, .8, 1.8, .8)
        obstacle = Aabb(0.0, -1.0, 0.0, 1.0, 1e-10, 1.0)

        def resolve_candidate(candidate_body, requested, obstacles):
            return requested

        with patch("mc2p.motion_nav.physics_1_21._resolve",
                   side_effect=resolve_candidate) as resolve:
            applied, stepped_up = _resolve_with_step(
                body, (0.0, -.08, .35), (obstacle,), .6, True,
                base=(0.0, 0.0, .2),
            )

        self.assertEqual(resolve.call_count, 1)
        self.assertGreater(applied[1], 0.0)
        self.assertLess(applied[1], 1e-9)
        self.assertTrue(stepped_up)

    def test_supported_carpet_snow_and_stair_shapes_use_their_real_tread_height(self):
        shapes = (
            ("minecraft:white_carpet", (self._local_box(0, 0, 0, 1, 1 / 16, 1),), 1 / 16),
            ("minecraft:snow", (self._local_box(0, 0, 0, 1, .5, 1),), .5),
            ("minecraft:oak_stairs", (
                self._local_box(0, 0, 0, 1, .5, 1),
                self._local_box(0, .5, .5, 1, 1, 1),
            ), .5),
        )
        for material, boxes, expected_height in shapes:
            with self.subTest(material=material):
                shape = BlockGeometry(material, "boxes", boxes=boxes)
                world = self._world_with_extra({(0, 64, 1): shape})
                moving = replace(
                    self.state,
                    velocity_blocks_per_tick=(0, -0.0784000015, .35),
                )
                result = step(
                    moving, TickInput(0, 0, False, False, False, 0),
                    world, JAVA_1_21_RULESET,
                )
                self.assertIs(result.status, CalculationStatus.OK)
                self.assertAlmostEqual(
                    result.next_state.position[1], 64 + expected_height, places=8)
                self.assertIn("step_up", result.events)

    def test_nonmovement_effects_only_advance_their_countdown(self):
        effect_names = (
            "resistance", "absorption", "regeneration", "instant_health",
            "instant_damage", "fire_resistance", "night_vision", "saturation",
            "health_boost", "strength", "weakness", "haste", "mining_fatigue",
            "poison", "wither", "water_breathing", "invisibility", "glowing",
            "luck", "unluck", "bad_omen", "hero_of_the_village", "conduit_power",
            "nausea", "darkness", "trial_omen", "raid_omen",
        )
        effect_sets = [
            (PhysicsEffect(prefix + name, 4, duration),)
            for prefix in ("", "minecraft:") for name in effect_names
            for duration in (0, 1, 200)
        ]
        effect_sets.extend(
            tuple(PhysicsEffect(prefix + name, 4, 200) for name in
                  ("absorption", "regeneration", "resistance"))
            for prefix in ("", "minecraft:")
        )
        cases = (
            (self.state, TickInput(1, 0, False, False, False, 0)),
            (self.state, TickInput(1, 0, False, False, True, 0)),
            (self.state, TickInput(1, 0, True, False, True, 0)),
            (replace(self.state, velocity_blocks_per_tick=(.1, -.08, .2)),
             TickInput(0, 0, False, False, False, 0)),
            (replace(self.state, position=(.5, 65., .5), on_ground=False,
                     vertical_collision=False, velocity_blocks_per_tick=(.1, .2, .1)),
             TickInput(1, 0, False, False, False, 0)),
        )
        for state, tick_input in cases:
            baseline = step(state, tick_input, self.world, JAVA_1_21_RULESET)
            self.assertIs(baseline.status, CalculationStatus.OK)
            for effects in effect_sets:
                with self.subTest(effects=effects, tick_input=tick_input, on_ground=state.on_ground):
                    actual = step(replace(state, status_effects=effects), tick_input,
                                  self.world, JAVA_1_21_RULESET)
                    self.assertIs(actual.status, CalculationStatus.OK)
                    # Countdown changes; position, velocity, events and resources
                    # remain identical to the result without nonmovement effects.
                    expected_effects = tuple(
                        replace(effect, duration_ticks=max(0, effect.duration_ticks - 1))
                        for effect in effects
                    )
                    expected = replace(baseline, next_state=replace(
                        baseline.next_state, status_effects=expected_effects))
                    self.assertEqual(actual, expected)

    def test_effect_countdowns_advance_independently_and_remain_present_at_zero(self):
        initial_effects = (
            PhysicsEffect("minecraft:absorption", 2, 0),
            PhysicsEffect("minecraft:regeneration", 1, 2),
            PhysicsEffect("minecraft:resistance", 4, 4),
        )
        state = replace(self.state, status_effects=initial_effects)
        for expected_durations in ((0, 1, 3), (0, 0, 2), (0, 0, 1),
                                   (0, 0, 0), (0, 0, 0)):
            result = step(state, TickInput(0, 0, False, False, False, 0),
                          self.world, JAVA_1_21_RULESET)
            self.assertIs(result.status, CalculationStatus.OK)
            state = result.next_state
            self.assertEqual(state.status_effects, tuple(
                replace(effect, duration_ticks=duration)
                for effect, duration in zip(initial_effects, expected_durations)
            ))
        self.assertEqual(self.state.status_effects, ())
        self.assertEqual(initial_effects[1].duration_ticks, 2)

    def test_zero_duration_blindness_still_blocks_sprint_after_countdown(self):
        state = replace(self.state, status_effects=(
            PhysicsEffect("minecraft:blindness", 0, 1),
        ))
        for _ in range(3):
            result = step(state, TickInput(1, 0, False, False, True, 0),
                          self.world, JAVA_1_21_RULESET)
            self.assertIs(result.status, CalculationStatus.OK)
            state = result.next_state
            self.assertEqual(state.status_effects,
                             (PhysicsEffect("minecraft:blindness", 0, 0),))
            self.assertFalse(state.sprinting)
            self.assertIn("sprint_intent_refused", result.events)

    def test_movement_hunger_and_unlisted_effects_remain_unsupported(self):
        effect_names = (
            "speed", "slowness", "jump_boost", "slow_falling", "levitation",
            "dolphins_grace", "hunger", "unknown_effect",
        )
        effect_ids = [prefix + name for prefix in ("", "minecraft:") for name in effect_names]
        effect_ids.append("other:resistance")
        for effect_id in effect_ids:
            for with_resistance in (False, True):
                with self.subTest(effect_id=effect_id, with_resistance=with_resistance):
                    effects = [PhysicsEffect(effect_id, 0, 200)]
                    if with_resistance:
                        effects.append(PhysicsEffect("minecraft:resistance", 4, 200))
                    state = replace(self.state, status_effects=tuple(
                        sorted(effects, key=lambda effect: effect.effect_id)))
                    result = step(state, TickInput(1, 0, False, False, True, 0),
                                  self.world, JAVA_1_21_RULESET)
                    self.assertIs(result.status, CalculationStatus.UNSUPPORTED)
                    self.assertIsNone(result.next_state)
                    self.assertEqual(result.unsupported_reasons,
                                     ("status_effect_motion_rule_not_supported",))

    def test_blindness_still_blocks_sprint_start_but_preserves_existing_sprint(self):
        for prefix in ("", "minecraft:"):
            for already_sprinting in (False, True):
                with self.subTest(prefix=prefix, already_sprinting=already_sprinting):
                    state = replace(self.state, sprinting=already_sprinting,
                                    status_effects=(PhysicsEffect(prefix + "blindness", 0, 200),))
                    result = step(state, TickInput(1, 0, False, False, True, 0),
                                  self.world, JAVA_1_21_RULESET)
                    self.assertIs(result.status, CalculationStatus.OK)
                    self.assertEqual(result.next_state.sprinting, already_sprinting)
                    self.assertEqual("sprint_intent_refused" in result.events,
                                     not already_sprinting)

    def test_sprint_intent_only_becomes_actual_sprint_when_eligible(self):
        hungry = replace(self.state, food_points=6)
        refused = step(hungry, TickInput(1, 0, False, False, True, 0),
                       self.world, JAVA_1_21_RULESET)
        self.assertIs(refused.status, CalculationStatus.OK)
        self.assertFalse(refused.next_state.sprinting)
        self.assertIn("sprint_intent_refused", refused.events)

        allowed = step(self.state, TickInput(1, 0, False, False, True, 0),
                       self.world, JAVA_1_21_RULESET)
        self.assertIs(allowed.status, CalculationStatus.OK)
        self.assertTrue(allowed.next_state.sprinting)
        self.assertGreater(allowed.next_state.position[2], refused.next_state.position[2])
        self.assertIn("sprint_started", allowed.events)

    def test_sprint_stops_when_forward_input_or_eligibility_is_lost(self):
        sprinting = replace(self.state, sprinting=True)
        released = step(sprinting, TickInput(0, 0, False, False, True, 0),
                        self.world, JAVA_1_21_RULESET)
        self.assertIs(released.status, CalculationStatus.OK)
        self.assertFalse(released.next_state.sprinting)
        self.assertIn("sprint_stopped", released.events)

    def test_use_disallows_sprint_start_but_preserves_existing_forward_sprint(self):
        # ClientPlayerEntity.java:707–710, 744–752, 1171–1177 and Input.java:25.
        for already_sprinting, forward, wants_sprint, expected in (
                (False, 1., True, False), (True, 1., True, True),
                (True, 0., True, False), (True, 4.e-5, True, False),
                (True, 1., False, False)):
            with self.subTest(sprinting=already_sprinting, forward=forward, intent=wants_sprint):
                using = replace(self.state, is_using_item=True, sprinting=already_sprinting)
                result = step(using, TickInput(forward, 0, False, False, wants_sprint, 0),
                              self.world, JAVA_1_21_RULESET)
                self.assertIs(result.status, CalculationStatus.OK)
                self.assertEqual(result.next_state.sprinting, expected)
                self.assertEqual("sprint_intent_refused" in result.events,
                                 wants_sprint and not already_sprinting)
                self.assertEqual("sprint_stopped" in result.events,
                                 already_sprinting and not expected)

    def test_using_item_scales_both_axes_before_diagonal_normalization(self):
        for forward, strafe, x, z in ((1, 0, 0., .019600002),
                (0, 1, .019600002, 0.), (1, 1, .019600002, .019600002)):
            with self.subTest(forward=forward, strafe=strafe):
                using = replace(self.state, is_using_item=True)
                command = TickInput(forward, strafe, False, False, False, 0)
                after = step(using, command, self.world, JAVA_1_21_RULESET).next_state
                self.assertTrue(after.is_using_item)
                self.assertAlmostEqual(after.position[0], .5 + x, delta=1.e-6)
                self.assertAlmostEqual(after.position[2], .5 + z, delta=1.e-6)
                released = step(replace(after, is_using_item=False), command,
                                self.world, JAVA_1_21_RULESET).next_state
                self.assertFalse(released.is_using_item)
                self.assertGreater(math.dist(after.position, released.position), .095)

    def test_using_item_has_the_trajectory_of_slowed_axes_on_steps_and_jump(self):
        from mc2p.motion_nav.hand import movement_restriction

        scale = movement_restriction().movement_multiplier
        slab = BlockGeometry("minecraft:stone_slab", "boxes",
                             (Aabb(0., 0., 0., 1., .5, 1.),))
        terrain = self._world_with_extra({(0, 64, 1): slab})
        for label, world, position, ticks in (
                ("flat", self.world, (.5, 64., .5), 12),
                ("step_up", terrain, (.5, 64., .65), 15),
                ("step_down", terrain, (.5, 64.5, 1.9), 18),
                ("jump", self.world, (.5, 64., .5), 14)):
            with self.subTest(label=label):
                using = replace(self.state, is_using_item=True, position=position)
                slowed = replace(using, is_using_item=False)
                events = set()
                for tick in range(ticks):
                    jump = label == "jump" and tick == 0
                    command = TickInput(1., 0., jump, False, False, 0.)
                    left = step(using, command, world, JAVA_1_21_RULESET)
                    right = step(slowed, replace(command, forward=scale), world, JAVA_1_21_RULESET)
                    self.assertIs(left.status, CalculationStatus.OK, left)
                    self.assertIs(right.status, CalculationStatus.OK, right)
                    using, slowed = left.next_state, right.next_state
                    events.update(left.events)
                    self.assertEqual(left.events, right.events)
                    for actual, expected in zip(using.position + using.velocity_blocks_per_tick,
                                                slowed.position + slowed.velocity_blocks_per_tick):
                        self.assertAlmostEqual(actual, expected, delta=1.e-6)
                if label == "jump":
                    self.assertTrue({"takeoff", "left_ground", "landed"} <= events)
                elif label == "step_up":
                    self.assertIn("step_up", events)
                elif label == "step_down":
                    self.assertTrue({"left_ground", "landed"} <= events)

    def test_sprint_stops_when_intent_is_released_while_forward_is_held(self):
        sprinting = replace(self.state, sprinting=True)

        released = step(
            sprinting, TickInput(1, 0, False, False, False, 0),
            self.world, JAVA_1_21_RULESET,
        )

        self.assertIs(released.status, CalculationStatus.OK)
        self.assertFalse(released.next_state.sprinting)
        self.assertIn("sprint_stopped", released.events)

    def test_crouch_clips_motion_before_the_body_leaves_ledge_support(self):
        world = WorldKnowledge(self.state.session)
        known = tuple(
            (x, y, z)
            for x in range(-2, 3)
            for y in range(62, 67)
            for z in range(-2, 4)
        )
        world.confirm_air(self.frame_stamp, known)
        world.observe_blocks(self.frame_stamp, {
            (0, 63, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        crouching = replace(
            self.state, position=(.5, 64., 1.29), pose="crouching",
            body_height=1.5, sneaking=True,
            velocity_blocks_per_tick=(0., 0., 0.),
        )

        result = step(
            crouching, TickInput(1, 0, False, True, False, 0),
            PhysicsWorldView(world.view(), JAVA_1_21_RULESET),
            JAVA_1_21_RULESET,
        )

        self.assertIs(result.status, CalculationStatus.OK)
        self.assertLessEqual(result.next_state.position[2], 1.300000001)
        self.assertIn("sneak_edge_clipped", result.events)

    def test_landing_tick_can_step_from_clipped_vertical_position(self):
        slab = BlockGeometry(
            "minecraft:smooth_stone_slab", "boxes",
            boxes=(self._local_box(0, 0, 0, 1, .5, 1),),
        )
        world = self._world_with_extra({(0, 64, 1): slab})
        falling = replace(
            self.state, position=(.5, 64.8, .5),
            velocity_blocks_per_tick=(0., -.9, .35),
            on_ground=False, vertical_collision=False,
        )

        result = step(
            falling, TickInput(0, 0, False, False, False, 0),
            world, JAVA_1_21_RULESET,
        )

        self.assertIs(result.status, CalculationStatus.OK)
        self.assertAlmostEqual(result.next_state.position[1], 64.5, places=8)
        self.assertAlmostEqual(result.next_state.position[2], .85, places=8)
        self.assertIn("step_up", result.events)

    def test_takeoff_into_full_block_does_not_reuse_jump_height_as_step_height(self):
        world = self._world_with_extra({
            (0, 64, 1): BlockGeometry.full_cube("minecraft:stone"),
        })
        moving = replace(
            self.state, velocity_blocks_per_tick=(0., 0., .35),
        )

        result = step(
            moving, TickInput(0, 0, True, False, False, 0),
            world, JAVA_1_21_RULESET,
        )

        self.assertIs(result.status, CalculationStatus.OK)
        self.assertAlmostEqual(result.next_state.position[1], 64.42, places=8)
        self.assertAlmostEqual(result.next_state.position[2], .7, places=8)
        self.assertNotIn("step_up", result.events)

    def test_sneaking_takeoff_is_not_ledge_clipped(self):
        world = self._single_edge_world()
        crouching = replace(
            self.state, position=(.5, 64., 1.29), pose="crouching",
            body_height=1.5, sneaking=True,
            velocity_blocks_per_tick=(0., 0., 0.),
        )

        result = step(
            crouching, TickInput(1, 0, True, True, False, 0),
            world, JAVA_1_21_RULESET,
        )

        self.assertIs(result.status, CalculationStatus.OK)
        self.assertGreater(result.next_state.position[2], 1.3)
        self.assertNotIn("sneak_edge_clipped", result.events)

    def test_near_ground_sneaking_fall_still_clips_at_the_ledge(self):
        world = self._single_edge_world()
        falling = replace(
            self.state, position=(.5, 64.1, 1.29), pose="crouching",
            body_height=1.5, sneaking=True, on_ground=False,
            vertical_collision=False, fall_distance_blocks=.1,
            velocity_blocks_per_tick=(0., -.1, .1),
        )

        result = step(
            falling, TickInput(0, 0, False, True, False, 0),
            world, JAVA_1_21_RULESET,
        )

        self.assertIs(result.status, CalculationStatus.OK)
        self.assertLessEqual(result.next_state.position[2], 1.300000001)
        self.assertIn("sneak_edge_clipped", result.events)

    def test_near_ground_entry_subtracts_accumulated_fall_distance(self):
        world = self._single_edge_world()
        falling = replace(
            self.state, position=(.5, 64.5, 1.29), pose="crouching",
            body_height=1.5, sneaking=True, on_ground=False,
            vertical_collision=False, fall_distance_blocks=.3,
            velocity_blocks_per_tick=(0., -.2, .06),
        )

        result = step(
            falling, TickInput(.3, 0, False, True, False, 0),
            world, JAVA_1_21_RULESET,
        )

        self.assertIs(result.status, CalculationStatus.OK)
        self.assertAlmostEqual(result.next_state.position[2], 1.35588, places=7)
        self.assertNotIn("sneak_edge_clipped", result.events)

    def test_floating_wall_is_not_mistaken_for_ledge_support(self):
        world = self._single_edge_world({
            (0, 64, 2): BlockGeometry.full_cube("minecraft:stone"),
        })
        crouching = replace(
            self.state, position=(.5, 64., 1.29), pose="crouching",
            body_height=1.5, sneaking=True,
            velocity_blocks_per_tick=(0., 0., .5),
        )

        result = step(
            crouching, TickInput(0, 0, False, True, False, 0),
            world, JAVA_1_21_RULESET,
        )

        self.assertIs(result.status, CalculationStatus.OK)
        self.assertLessEqual(result.next_state.position[2], 1.300000001)
        self.assertIn("sneak_edge_clipped", result.events)

    def test_first_contact_with_unmodeled_surface_material_is_unsupported(self):
        falling = replace(
            self.state, position=(.5, 64.25, .5),
            velocity_blocks_per_tick=(0., -.4, 0.),
            on_ground=False, vertical_collision=False,
        )
        for material, height in (("slime_block", 1.), ("honey_block", .9375)):
            with self.subTest(material=material):
                block = (BlockGeometry.full_cube(f"minecraft:{material}") if height == 1.
                         else BlockGeometry(f"minecraft:{material}", "boxes", (
                             Aabb(.0625, 0., .0625, .9375, height, .9375),)))
                world = self._world_with_extra({(0, 63, 0): block})
                result = step(falling, TickInput(0, 0, False, False, False, 0),
                              world, JAVA_1_21_RULESET)
                self.assertIs(result.status, CalculationStatus.UNSUPPORTED)
                self.assertIn("contact_material_motion_rule_not_supported",
                              result.unsupported_reasons)

    @staticmethod
    def _bottom_slab():
        return BlockGeometry("minecraft:smooth_stone_slab", "boxes", (
            Aabb(0., 0., 0., 1., .5, 1.),))

    def test_material_classes_under_bottom_slab(self):
        classes = (
            ("stone", .6, 1., 1.), ("slime_block", .8, 1., 1.),
            ("packed_ice", .98, 1., 1.), ("blue_ice", .989, 1., 1.),
            ("soul_sand", .6, .4, 1.), ("honey_block", .6, .4, .5),
        )
        state = replace(self.state, position=(.5, 64.5, .5))
        for material, friction, multiplier, jump_multiplier in classes:
            with self.subTest(material=material):
                world = self._world_with_extra({
                    (0, 63, 0): BlockGeometry.full_cube(f"minecraft:{material}"),
                    (0, 64, 0): self._bottom_slab(),
                })
                acceleration = .98 * .1 * .21600002 / friction ** 3
                moved = step(state, TickInput(1, 0, False, False, False, 0),
                             world, JAVA_1_21_RULESET)
                self.assertIs(moved.status, CalculationStatus.OK)
                expected_velocity = acceleration * multiplier * (.91 * friction)
                self.assertAlmostEqual(moved.next_state.position[2], .5 + acceleration, places=7)
                self.assertAlmostEqual(moved.next_state.velocity_blocks_per_tick[2],
                                       expected_velocity, places=7)
                coast = step(moved.next_state, TickInput(0, 0, False, False, False, 0),
                             world, JAVA_1_21_RULESET)
                self.assertIs(coast.status, CalculationStatus.OK)
                self.assertAlmostEqual(coast.next_state.position[2],
                                       .5 + acceleration + expected_velocity, places=7)
                self.assertAlmostEqual(coast.next_state.velocity_blocks_per_tick[2],
                                       expected_velocity * multiplier * .91 * friction, places=7)
                jumped = step(state, TickInput(1, 0, True, False, False, 0),
                              world, JAVA_1_21_RULESET)
                self.assertIs(jumped.status, CalculationStatus.OK)
                self.assertAlmostEqual(jumped.next_state.position[1],
                                       64.5 + .42 * jump_multiplier, places=7)
                self.assertAlmostEqual(jumped.next_state.velocity_blocks_per_tick[1],
                                       (.42 * jump_multiplier - .08) * .9800000190734863,
                                       places=7)

    def test_landing_callback_cell_is_checked_below_thin_carpet(self):
        carpet = BlockGeometry("minecraft:white_carpet", "boxes", (
            Aabb(0., 0., 0., 1., .0625, 1.),))
        honey = BlockGeometry("minecraft:honey_block", "boxes", (
            Aabb(.0625, 0., .0625, .9375, .9375, .9375),))
        for material in (BlockGeometry.full_cube("minecraft:slime_block"), honey):
            with self.subTest(material=material.material_key):
                world = self._world_with_extra({(0, 63, 0): material, (0, 64, 0): carpet})
                state = replace(self.state, position=(.5, 64.0625, .5))
                samples = {}
                result = step(state, TickInput(0, 0, False, False, False, 0), world,
                              JAVA_1_21_RULESET, sample_positions=samples)
                self.assertIs(result.status, CalculationStatus.UNSUPPORTED)
                self.assertEqual(samples["post_supporting_block_pos"], (0, 64, 0))
                self.assertEqual(samples["landing_pos"], (0, 63, 0))

    def test_ledge_samples_slab_owner_even_with_centre_in_the_next_column(self):
        state = replace(self.state, position=(1.1, 64.5, .5))
        world = self._world_with_extra({
            (0, 63, 0): BlockGeometry.full_cube("minecraft:blue_ice"),
            (0, 64, 0): self._bottom_slab(),
        })
        samples = {}
        result = step(state, TickInput(1, 0, False, False, False, 0), world,
                      JAVA_1_21_RULESET, sample_positions=samples)
        self.assertIs(result.status, CalculationStatus.OK)
        self.assertEqual(samples["pre_supporting_block_pos"], (0, 64, 0))
        self.assertEqual(samples["pre_velocity_affecting_pos"], (0, 63, 0))
        self.assertAlmostEqual(result.next_state.position[2],
                               .5 + .98 * .1 * .21600002 / .989 ** 3, places=7)

    def test_crossing_samples_pre_move_friction_and_post_move_velocity_multiplier(self):
        world = self._world_with_extra({
            (0, 64, 0): self._bottom_slab(),
            (0, 64, 1): self._bottom_slab(),
            (0, 63, 1): BlockGeometry.full_cube("minecraft:soul_sand"),
        })
        state = replace(self.state, position=(.5, 64.5, .95))
        samples = {}
        result = step(state, TickInput(1, 0, False, False, False, 0), world,
                      JAVA_1_21_RULESET, sample_positions=samples)
        self.assertIs(result.status, CalculationStatus.OK)
        self.assertEqual(samples["pre_velocity_affecting_pos"], (0, 63, 0))
        self.assertEqual(samples["post_velocity_affecting_pos"], (0, 63, 1))
        self.assertAlmostEqual(result.next_state.position[2], 1.048, places=7)
        self.assertAlmostEqual(result.next_state.velocity_blocks_per_tick[2],
                               .098 * .4 * .546, places=7)

    def test_equal_support_distances_choose_greater_block_pos(self):
        world = self._world_with_extra({
            (0, 64, 0): self._bottom_slab(),
            (0, 64, 1): self._bottom_slab(),
            (1, 64, 0): self._bottom_slab(),
        })
        state = replace(self.state, position=(1., 64.5, 1.))
        samples = {}
        result = step(state, TickInput(0, 0, False, False, False, 0), world,
                      JAVA_1_21_RULESET, sample_positions=samples)
        self.assertIs(result.status, CalculationStatus.OK)
        self.assertEqual(samples["pre_supporting_block_pos"], (0, 64, 1))

    def test_step_off_slab_keeps_vanilla_support_for_the_departure_tick(self):
        world = self._world_with_extra({
            (0, 64, 0): self._bottom_slab(),
            (0, 63, 0): BlockGeometry.full_cube("minecraft:honey_block"),
        })
        state = replace(self.state, position=(1.27, 64.5, .5),
                        velocity_blocks_per_tick=(.06, -.0784000015, 0.))
        command = TickInput(0, 0, False, False, False, 0)
        samples = {}
        result = step(state, command, world, JAVA_1_21_RULESET, sample_positions=samples)
        self.assertIs(result.status, CalculationStatus.OK)
        self.assertTrue(result.next_state.on_ground)
        self.assertEqual(samples["post_supporting_block_pos"], (0, 64, 0))
        self.assertEqual(samples["post_velocity_affecting_pos"], (0, 63, 0))
        self.assertAlmostEqual(result.next_state.velocity_blocks_per_tick[0], .06 * .4 * .546)

        resumed = result.next_state.from_mapping(result.next_state.to_mapping())
        samples = {}
        result = step(resumed, command, world, JAVA_1_21_RULESET, sample_positions=samples)
        self.assertIs(result.status, CalculationStatus.OK)
        self.assertEqual(samples["pre_supporting_block_pos"], (0, 64, 0))
        self.assertIsNone(samples["post_supporting_block_pos"])

    def test_nondefault_body_cell_multipliers_take_precedence(self):
        world = self._world_with_extra({
            (0, 64, 0): BlockGeometry.empty("minecraft:honey_block"),
        })
        # Isolate the multiplier math by admitting synthetic body occupancy.
        # The same cell with the production contact check is rejected below.
        with patch.object(BlockMotionCatalog, "allows_occupancy", return_value=True):
            for jump in (False, True):
                with self.subTest(jump=jump):
                    result = step(self.state, TickInput(1, 0, jump, False, False, 0),
                                  world, JAVA_1_21_RULESET)
                    self.assertIs(result.status, CalculationStatus.OK)
                    self.assertAlmostEqual(result.next_state.position[1],
                                           64.21 if jump else 64., places=7)
                    self.assertAlmostEqual(result.next_state.velocity_blocks_per_tick[2],
                                           .098 * .4 * .546, places=7)
        rejected = step(self.state, TickInput(1, 0, False, False, False, 0),
                        world, JAVA_1_21_RULESET)
        self.assertIs(rejected.status, CalculationStatus.UNSUPPORTED)

    def test_fluid_and_waterlogged_material_samples_remain_unsupported(self):
        for material in (BlockGeometry.empty("minecraft:water", fluid=True),
                         replace(self._bottom_slab(), fluid=True)):
            with self.subTest(material=material.material_key):
                world = self._world_with_extra({
                    (0, 63, 0): material,
                    (0, 64, 0): self._bottom_slab(),
                })
                result = step(replace(self.state, position=(.5, 64.5, .5)),
                              TickInput(0, 0, False, False, False, 0),
                              world, JAVA_1_21_RULESET)
                self.assertIs(result.status, CalculationStatus.UNSUPPORTED)
                self.assertEqual(result.unsupported_reasons, ("surface_motion_rule_not_supported",))

    def test_bottom_slab_still_requires_the_unknown_material_below(self):
        unknown = (0, 63, 0)
        world = WorldKnowledge(self.state.session)
        world.confirm_air(self.frame_stamp, tuple(
            (x, y, z) for x in range(-1, 2) for y in range(62, 68)
            for z in range(-1, 2) if (x, y, z) != unknown
        ))
        world.observe_blocks(self.frame_stamp, {(0, 64, 0): self._bottom_slab()})
        result = step(replace(self.state, position=(.5, 64.5, .5)),
                      TickInput(0, 0, False, False, False, 0),
                      PhysicsWorldView(world.view(), JAVA_1_21_RULESET), JAVA_1_21_RULESET)
        self.assertIs(result.status, CalculationStatus.NEEDS_WORLD)
        self.assertEqual(result.missing_cells, (unknown,))
        self.assertEqual(result.missing_material_cells, (unknown,))

    def _hidden_slab_lane(self, *, floor_width, substrate=None, bare=False):
        world = WorldKnowledge(self.state.session)
        hidden = {(x, 63, z) for x in floor_width for z in range(-2, 8)}
        world.confirm_air(self.frame_stamp, tuple(
            (x, y, z) for x in range(-4, 5) for y in range(61, 68)
            for z in range(-3, 9) if (x, y, z) not in hidden
        ))
        slab = (BlockGeometry.full_cube("minecraft:blue_ice") if bare else self._bottom_slab())
        world.observe_blocks(self.frame_stamp, {
            (x, 64, z): slab for x in floor_width for z in range(-2, 8)
        })
        if substrate is not None:
            world.observe_blocks(self.frame_stamp, {
                (x, y, z): BlockGeometry.full_cube(
                    "minecraft:stone" if z < 1 else substrate)
                for x, y, z in hidden
            })
        return PhysicsWorldView(world.view(), JAVA_1_21_RULESET)

    def _verify_hidden_lane(self, state, command, world, ticks=2):
        from mc2p.motion_nav.block_motion_traits import (
            ORDINARY_GROUND_MODEL_ID, default_block_motion_catalog,
        )
        from mc2p.motion_nav.ground_motion import GroundMotionProfile
        from mc2p.motion_nav.safety import verify_ground_material_window
        profile = GroundMotionProfile(.05, 1., .546, 5.,
            ground_model_id=ORDINARY_GROUND_MODEL_ID,
            motion_catalog=default_block_motion_catalog())
        return verify_ground_material_window(state, command, world, control_ticks=ticks,
            profile=profile, allows_transition=lambda before, after: after.on_ground,
            allows_bounds=lambda *_: True)

    def test_mixed_material_window_covers_both_release_points(self):
        from mc2p.contracts.action_v1 import MovementV1
        from mc2p.motion_nav.geometry import QueryStatus
        from mc2p.motion_nav.online_motion import project_movement_command

        hidden = self._hidden_slab_lane(floor_width=range(-2, 3))
        seen = self._hidden_slab_lane(floor_width=range(-2, 3), substrate="minecraft:blue_ice")
        entry = replace(self.state, position=(.5, 64.5, .87),
                        velocity_blocks_per_tick=(.018, -.0784000015258789, .092),
                        horizontal_collision=False, sprinting=False, sneaking=False)
        command = MovementV1(forward=1)
        result = self._verify_hidden_lane(entry, command, hidden)
        self.assertIs(result.status, QueryStatus.FEASIBLE)
        proof = result.material_proof
        self.assertIsNotNone(proof)
        self.assertTrue(proof.matches(seen))
        self.assertEqual(proof.control_ticks, 2)

        for active_ticks in (1, 2):
            state = entry
            for tick in range(active_ticks + 5):
                active = tick < active_ticks
                tick_input = project_movement_command(state, command if active else MovementV1()).tick_input
                exact = step(state, tick_input, seen, JAVA_1_21_RULESET)
                self.assertIs(exact.status, CalculationStatus.OK)
                state = exact.next_state
                last_active = None if active else entry.movement_tick_id + active_ticks
                self.assertTrue(proof.contains(state, last_active_tick=last_active), state)
                self.assertFalse(proof.contains(replace(
                    state, velocity_blocks_per_tick=(0., .20, 0.)),
                    last_active_tick=last_active))

    def test_hidden_release_rejects_lateral_slide_into_nearby_pit(self):
        from mc2p.contracts.action_v1 import MovementV1
        from mc2p.motion_nav.geometry import QueryStatus
        from mc2p.motion_nav.online_motion import project_movement_command

        hidden = self._hidden_slab_lane(floor_width=range(-1, 1))
        state = replace(self.state, position=(.43, 64.5, 1.5),
                        velocity_blocks_per_tick=(.096, -.0784000015258789, 0.),
                        horizontal_collision=False, sprinting=False, sneaking=False)
        command = MovementV1(forward=1)
        stone = self._hidden_slab_lane(floor_width=range(-1, 1), substrate="minecraft:stone")
        nominal = state
        for move in (command,) + (MovementV1(),) * 10:
            tick_input = project_movement_command(nominal, move).tick_input
            exact = step(nominal, tick_input, stone, JAVA_1_21_RULESET)
            self.assertIs(exact.status, CalculationStatus.OK)
            nominal = exact.next_state
            self.assertLess(nominal.body_box.max_x, 1.)
        result = self._verify_hidden_lane(state, command, hidden, ticks=1)
        self.assertIs(result.status, QueryStatus.BLOCKED)
        self.assertIsNone(result.material_proof)


    def test_level_walk_binds_hidden_material_proof_before_dispatch(self):
        from mc2p.contracts.action_v1 import MovementV1
        from mc2p.motion_nav.block_motion_traits import (
            ORDINARY_GROUND_MODEL_ID, default_block_motion_catalog,
        )
        from mc2p.motion_nav.fixed_route import (
            FixedRoute, FixedRouteController, FixedRouteState, RoutePoint,
        )
        from mc2p.motion_nav.ground_motion import GroundMotionProfile

        catalog = default_block_motion_catalog()
        profile = GroundMotionProfile(
            .05, 37., .546, 4.317,
            catalog.materials_for_ground_model(ORDINARY_GROUND_MODEL_ID, include_shape_materials=True),
            ground_model_id=ORDINARY_GROUND_MODEL_ID, motion_catalog=catalog,
        )
        initial = NavigationObservationAdapter().ingest(valid_snapshot_v3(sequence=7))
        state = replace(self.state, position=(.5, 64.5, 1.5), yaw_radians=0.,
                        horizontal_collision=False, sprinting=False, sneaking=False)
        body = replace(initial.body, position=state.position, body_box=state.body_box,
                       is_on_ground=True, vertical_collision=True, horizontal_collision=False,
                       yaw_radians=state.yaw_radians, pitch_radians=state.pitch_radians,
                       velocity_blocks_per_second=tuple(v * 20. for v in state.velocity_blocks_per_tick))
        route = FixedRoute("level-slab", (RoutePoint(.5, 64.5, 1.5), RoutePoint(.5, 64.5, 6.5)))
        world = self._hidden_slab_lane(floor_width=range(-2, 3))
        frame = replace(initial, world=world._world, body=body)
        controller = FixedRouteController(profile)
        controller.start(route, frame)

        decision = controller.decide(frame, physics_state=state)

        self.assertIs(decision.state, FixedRouteState.RUNNING)
        self.assertEqual(decision.movement, MovementV1(forward=1))
        self.assertIsNotNone(decision.material_proof)
        self.assertEqual(decision.material_proof.command, decision.movement)
        self.assertEqual(decision.material_proof.control_ticks, decision.input_lease_ticks)

        missing = FixedRouteController(profile)
        missing.start(route, frame)
        self.assertEqual(missing.decide(frame).movement, MovementV1())

    def test_level_walk_uses_safe_diagonal_when_direct_input_would_slide_off_deck(self):
        from mc2p.contracts.action_v1 import MovementV1
        from mc2p.motion_nav.block_motion_traits import (
            ORDINARY_GROUND_MODEL_ID, default_block_motion_catalog,
        )
        from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteController, RoutePoint
        from mc2p.motion_nav.ground_motion import GroundMotionProfile

        catalog = default_block_motion_catalog()
        profile = GroundMotionProfile(.05, 37., .546, 4.317,
            catalog.materials_for_ground_model(ORDINARY_GROUND_MODEL_ID, include_shape_materials=True),
            ground_model_id=ORDINARY_GROUND_MODEL_ID, motion_catalog=catalog)
        initial = NavigationObservationAdapter().ingest(valid_snapshot_v3(sequence=7))
        world = self._hidden_slab_lane(floor_width=range(-2, 3))
        state = replace(self.state, position=(2.318, 64.5, 3.816), yaw_radians=-.85844,
                        velocity_blocks_per_tick=(0., -.0784000015258789, 0.),
                        horizontal_collision=False, sprinting=False, sneaking=False)
        frame = replace(initial, world=world._world, body=replace(initial.body,
            position=state.position, body_box=state.body_box,
            is_on_ground=True, vertical_collision=True, horizontal_collision=False,
            yaw_radians=state.yaw_radians, pitch_radians=state.pitch_radians,
            velocity_blocks_per_second=tuple(v * 20. for v in state.velocity_blocks_per_tick)))
        route = FixedRoute("pit-approach", (RoutePoint(2.5, 64.5, 3.5), RoutePoint(2.5, 64.5, 7.5)))
        controller = FixedRouteController(profile)
        controller.start(route, frame)

        decision = controller.decide(frame, physics_state=state, heading_bound_input=True)

        self.assertEqual(decision.movement, MovementV1(forward=1, strafe=-1))
        self.assertIsNotNone(decision.material_proof)
        self.assertEqual(decision.material_proof.command, decision.movement)
        self.assertEqual(decision.input_lease_ticks, 1)

    def test_hidden_material_release_can_coast_past_prefix_but_respects_completion(self):
        from mc2p.contracts.action_v1 import MovementV1
        from mc2p.motion_nav.block_motion_traits import (
            ORDINARY_GROUND_MODEL_ID, default_block_motion_catalog,
        )
        from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteController, RoutePoint
        from mc2p.motion_nav.geometry import QueryStatus
        from mc2p.motion_nav.ground_motion import GroundMotionProfile
        from mc2p.motion_nav.ground_route_execution import (
            GroundCompletionRegion, GroundRouteExecutionContract,
        )
        from mc2p.motion_nav.ground_traversal import _corridor

        catalog = default_block_motion_catalog()
        profile = GroundMotionProfile(.05, 37., .546, 4.317,
            ground_model_id=ORDINARY_GROUND_MODEL_ID, motion_catalog=catalog)
        world = self._hidden_slab_lane(floor_width=range(-2, 3))
        state = replace(self.state, position=(.5, 64.5, 2.5), yaw_radians=0.,
                        velocity_blocks_per_tick=(0., -.0784000015258789, .15),
                        horizontal_collision=False, sprinting=False, sneaking=False)
        initial = NavigationObservationAdapter().ingest(valid_snapshot_v3(sequence=7))
        frame = replace(initial, world=world._world, body=replace(initial.body,
            position=state.position, body_box=state.body_box,
            is_on_ground=True, vertical_collision=True, horizontal_collision=False,
            yaw_radians=state.yaw_radians, pitch_radians=state.pitch_radians,
            velocity_blocks_per_second=tuple(v * 20. for v in state.velocity_blocks_per_tick)))

        prefix = FixedRoute("slab-prefix", (RoutePoint(.5, 64.5, 2.5), RoutePoint(.5, 64.5, 3.5)))
        completion = GroundCompletionRegion(Aabb(.4, 64.45, 3.4, .6, 64.55, 3.6),
                                            (.5, 64.5, 3.5), 64.5, (0, 3, 64, 0), ())
        contract = GroundRouteExecutionContract.for_completion(completion, (), profile.profile_id)
        destination = replace(prefix, execution_contract=contract)
        controller = FixedRouteController(profile)
        corridor = _corridor(prefix, controller.config.maximum_cross_track_blocks)
        command = MovementV1(forward=1)

        controller.start(prefix, frame)
        prefix_window = controller._material_route_proof(
            state, command, world, corridor, 1, limit_goal=False)
        self.assertIs(prefix_window.status, QueryStatus.FEASIBLE)
        self.assertIsNotNone(prefix_window.material_proof)
        self.assertGreater(prefix_window.material_proof.releases[0].maximum[2], corridor[-1].max_z)

        terminal_controller = FixedRouteController(profile)
        terminal_controller.start(destination, frame)
        terminal_window = terminal_controller._material_route_proof(
            state, command, world, corridor, 1, limit_goal=False)
        self.assertIs(terminal_window.status, QueryStatus.BLOCKED)
        self.assertIsNone(terminal_window.material_proof)

    def test_hidden_window_does_not_open_bare_ice_or_strict_jump(self):
        from mc2p.contracts.action_v1 import MovementV1
        from mc2p.motion_nav.geometry import QueryStatus

        state = replace(self.state, position=(.5, 64.5, .5),
                        horizontal_collision=False, sprinting=False, sneaking=False)
        slab = self._hidden_slab_lane(floor_width=range(-1, 2))
        self.assertIs(self._verify_hidden_lane(
            state, MovementV1(forward=1, jump=True), slab).status, QueryStatus.UNSUPPORTED)
        ice = self._hidden_slab_lane(floor_width=range(-1, 2), bare=True)
        self.assertIs(self._verify_hidden_lane(
            replace(state, position=(.5, 65., .5)), MovementV1(forward=1), ice).status,
            QueryStatus.UNSUPPORTED)

    def test_plain_motion_does_not_require_unused_step_clearance(self):
        world = WorldKnowledge(self.state.session)
        required = tuple(
            (x, y, z)
            for x in range(-1, 2)
            for y in range(62, 66)
            for z in range(-1, 3)
        )
        world.confirm_air(self.frame_stamp, required)
        world.observe_blocks(self.frame_stamp, {
            (x, 63, z): BlockGeometry.full_cube("minecraft:stone")
            for x in range(-1, 2) for z in range(-1, 3)
        })

        result = step(
            self.state, TickInput(1, 0, False, False, False, 0),
            PhysicsWorldView(world.view(), JAVA_1_21_RULESET),
            JAVA_1_21_RULESET,
        )

        self.assertIs(result.status, CalculationStatus.OK)

    def test_crouch_and_legal_crawl_keep_the_sampled_input_without_double_slowing(self):
        crouching = replace(
            self.state, pose="crouching", body_height=1.5, sneaking=True,
        )
        crouch = step(crouching, TickInput(.3, 0, False, True, False, 0),
                      self.world, JAVA_1_21_RULESET)
        self.assertIs(crouch.status, CalculationStatus.OK)
        self.assertAlmostEqual(crouch.next_state.position[2], .5294000027, places=7)
        self.assertEqual(crouch.next_state.pose, "crouching")

        crawling = replace(
            self.state, pose="swimming", body_height=.6, sneaking=False,
            swimming=False, submerged_in_water=False,
        )
        low_ceiling = self._world_with_extra({
            (0, 65, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        crawl = step(crawling, TickInput(.3, 0, False, False, False, 0),
                     low_ceiling, JAVA_1_21_RULESET)
        self.assertIs(crawl.status, CalculationStatus.OK)
        self.assertEqual(crawl.next_state.pose, "swimming")
        self.assertEqual(crawl.next_state.body_height, .6)

    def test_crawl_exits_only_when_standing_body_is_clear(self):
        crawling = replace(
            self.state, pose="swimming", body_height=.6, sneaking=False,
            swimming=False, submerged_in_water=False,
        )
        result = step(crawling, TickInput(0, 0, False, False, False, 0),
                      self.world, JAVA_1_21_RULESET)
        self.assertIs(result.status, CalculationStatus.OK)
        self.assertEqual(result.next_state.pose, "standing")
        self.assertEqual(result.next_state.body_height, 1.8)
        self.assertIn("crawl_exited", result.events)

    def test_crouch_pose_follows_the_previous_sampled_sneak_state(self):
        pressed = step(
            self.state, TickInput(.3, 0, False, True, False, 0),
            self.world, JAVA_1_21_RULESET,
        )
        self.assertEqual(pressed.next_state.pose, "standing")
        self.assertTrue(pressed.next_state.sneaking)
        entered = step(
            pressed.next_state, TickInput(.3, 0, False, True, False, 0),
            self.world, JAVA_1_21_RULESET,
        )
        self.assertEqual(entered.next_state.pose, "crouching")
        self.assertIn("crouch_entered", entered.events)

        released = step(
            entered.next_state, TickInput(.3, 0, False, False, False, 0),
            self.world, JAVA_1_21_RULESET,
        )
        self.assertEqual(released.next_state.pose, "crouching")
        exited = step(
            released.next_state, TickInput(.3, 0, False, False, False, 0),
            self.world, JAVA_1_21_RULESET,
        )
        self.assertEqual(exited.next_state.pose, "standing")
        self.assertIn("crouch_exited", exited.events)

    def test_resource_update_reports_exact_jump_cost_and_incomplete_server_state(self):
        jumped = step(self.state, TickInput(0, 0, True, False, False, 0),
                      self.world, JAVA_1_21_RULESET)
        self.assertIs(jumped.resource_update.status, ResourceStatus.CONDITIONAL)
        self.assertAlmostEqual(jumped.resource_update.exhaustion_delta, .05)
        self.assertIn("server_hunger_clock_not_in_physics_state",
                      jumped.resource_update.incomplete_reasons)

    @staticmethod
    def _local_box(*values):
        from mc2p.motion_nav.world_model import Aabb
        return Aabb(*values)

    def _world_with_extra(self, extra):
        return self._world_at_origin(0, 63, 0, extra)

    def _single_edge_world(self, extra=None):
        world = WorldKnowledge(self.state.session)
        positions = tuple(
            (x, y, z)
            for x in range(-2, 3)
            for y in range(61, 68)
            for z in range(-2, 5)
        )
        world.confirm_air(self.frame_stamp, positions)
        blocks = {(0, 63, 0): BlockGeometry.full_cube("minecraft:stone")}
        blocks.update(extra or {})
        world.observe_blocks(self.frame_stamp, blocks)
        return PhysicsWorldView(world.view(), JAVA_1_21_RULESET)

    def _world_at_origin(self, center_x, floor_y, center_z, extra=None):
        world = WorldKnowledge(self.state.session)
        positions = tuple(
            (x, y, z)
            for x in range(center_x - 3, center_x + 4)
            for y in range(floor_y - 2, floor_y + 6)
            for z in range(center_z - 3, center_z + 4)
        )
        world.confirm_air(self.frame_stamp, positions)
        blocks = {
            (x, floor_y, z): BlockGeometry.full_cube("minecraft:stone")
            for x in range(center_x - 3, center_x + 4)
            for z in range(center_z - 3, center_z + 4)
        }
        blocks.update(extra or {})
        world.observe_blocks(self.frame_stamp, blocks)
        return PhysicsWorldView(world.view(), JAVA_1_21_RULESET)


if __name__ == "__main__":
    unittest.main()
