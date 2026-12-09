from __future__ import annotations

from dataclasses import replace
import itertools
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.body_state import (
    BODY_STATE_DECLARATIONS, POSE_HEIGHTS, BodyStateKind, classify_body_state,
)
from mc2p.motion_nav.evidence.physics_validation import state_from_tick_evidence
from mc2p.motion_nav.ground_modes import (
    GroundModeProfile, _observed_b08_ground_mode, observed_ground_mode,
)
from mc2p.motion_nav.known_map_planner import KnownMapBounds, _SurfaceExpander
from mc2p.motion_nav.movement_transition import MovementMode, MovementStateClass
from mc2p.motion_nav.navigation_session import NavigationSession
from mc2p.motion_nav.planning_coordinator import PlanningCoordinator
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView, build_physics_state
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET, TickInput
from mc2p.motion_nav.route_admission import RouteAdmitter
from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter
from mc2p.motion_nav.segment_entry import SegmentEntryWindow, body_fits_segment_entry
from mc2p.motion_nav.support_surfaces import _solid_surface_for_body, surface_for_body
from mc2p.motion_nav.world_model import Aabb, BlockGeometry
from tests.motion_nav.test_b07_support_surfaces import surface_world
from tests.motion_nav.test_b07_step_transition import profile as step_profile
from tests.motion_nav.test_fixed_route_walk import profile as ground_profile
from tests.observation_v3_fixtures import valid_snapshot_v3


class BodyStateTests(unittest.TestCase):
    def setUp(self):
        self.frame = NavigationObservationAdapter().ingest(valid_snapshot_v3(sequence=7))
        self.state = build_physics_state(self.frame, JAVA_1_21_RULESET, dict(
            jumping_cooldown_ticks=0, movement_speed_attribute=.1,
            step_height_blocks=.6, gravity_attribute=.08,
            jump_strength_attribute=.42,
        )).require_state()

    def test_every_state_declares_motion_consumer_queries(self):
        self.assertEqual(set(BODY_STATE_DECLARATIONS), set(BodyStateKind))
        for kind in BodyStateKind:
            with self.subTest(kind=kind):
                declaration = BODY_STATE_DECLARATIONS[kind]
                self.assertIs(type(declaration.physics_supported), bool)
                self.assertEqual(set(declaration.pose_heights), {
                    "standing", "crouching", "swimming", "fall_flying",
                    "spin_attack", "sleeping", "dying",
                })
                self.assertTrue(callable(declaration.observed_mode))
                self.assertTrue(callable(declaration.start_surface))
                self.assertTrue(callable(declaration.can_start_route))

    def test_motion_consumers_preserve_all_1792_body_combinations(self):
        known = surface_world({(0, 0, 0): BlockGeometry.full_cube("minecraft:stone")}).view()
        unknown = surface_world({}, known_y=()).view()
        flags = (
            "is_on_ground", "is_swimming", "is_submerged_in_water", "is_climbing",
            "is_fall_flying", "is_flying", "is_sprinting", "is_sneaking",
        )
        poses = (
            "standing", "crouching", "swimming", "fall_flying",
            "spin_attack", "sleeping", "dying",
        )
        position = (.5, 1., .5)
        window = SegmentEntryWindow(
            position, (1., 0.), -.25, .25, .25, .9, 1.1,
            0., .2, math.pi, frozenset(poses), frozenset({
                MovementMode.WALK, MovementMode.SPRINT,
                MovementMode.CROUCH, MovementMode.CRAWL,
            }), None, None, "body-state-equivalence",
        )
        action = object()
        route = SimpleNamespace(action_route=SimpleNamespace(actions=(action,)))
        entry_queries = []
        def route_entry_window(first):
            self.assertIs(first, action)
            return entry_queries[-1]
        spec = SimpleNamespace(route_entry_window=route_entry_window)
        combinations = 0
        with patch("mc2p.motion_nav.route_admission.action_spec", return_value=spec):
            for pose in poses:
                box = Aabb(.2, 1., .2, .8, 1. + POSE_HEIGHTS[pose], .8)
                old_surfaces = tuple(_solid_surface_for_body(world, position, box)
                                     for world in (known, unknown))
                for values in itertools.product((False, True), repeat=len(flags)):
                    changes = dict(zip(flags, values))
                    body = replace(self.frame.body, position=position, body_box=box,
                                   pose=pose, velocity_blocks_per_second=(0., 0., 0.),
                                   **changes)
                    frame = replace(self.frame, body=body, world=known)
                    old_mode = _observed_b08_ground_mode(body)
                    state_entry = MovementStateClass(old_mode or MovementMode.WALK,
                                                    pose, 0., .2)
                    with self.subTest(pose=pose, flags=values):
                        self.assertIs(observed_ground_mode(body), old_mode)
                        for world, old_surface in zip((known, unknown), old_surfaces):
                            self.assertEqual(surface_for_body(world, body), old_surface)
                        for contract in ((window, None), (None, state_entry), (None, None)):
                            entry_queries.append(contract)
                            if not body.is_on_ground or old_mode is None:
                                old_entry = False
                            elif contract[0] is not None:
                                old_entry = body_fits_segment_entry(window, body, old_mode)
                            elif contract[1] is None:
                                old_entry = False
                            else:
                                speed = math.hypot(body.velocity_blocks_per_second[0],
                                                   body.velocity_blocks_per_second[2])
                                old_entry = (old_mode is state_entry.mode
                                    and body.pose == state_entry.pose
                                    and state_entry.minimum_speed_blocks_per_second
                                    <= speed + 1.e-12
                                    and speed <= state_entry.maximum_speed_blocks_per_second
                                    + 1.e-12)
                            self.assertIs(RouteAdmitter._body_meets_route_entry(route, frame),
                                          old_entry)
                    combinations += 1
        self.assertEqual(combinations, 1792)

    def test_motion_consumers_use_the_classified_state_declaration(self):
        body = replace(self.frame.body, is_swimming=True)
        calls = []
        def mode_query(current):
            calls.append(("mode", current))
            return MovementMode.SWIM
        def surface_query(world, current):
            calls.append(("surface", world, current))
            return None, ((4, 5, 6),)
        def entry_query(current):
            calls.append(("entry", current))
            return False
        declaration = replace(
            BODY_STATE_DECLARATIONS[BodyStateKind.SWIMMING],
            observed_mode=mode_query, start_surface=surface_query,
            can_start_route=entry_query,
        )
        table = {BodyStateKind.SWIMMING: declaration}
        with patch("mc2p.motion_nav.ground_modes.BODY_STATE_DECLARATIONS", table), \
                patch("mc2p.motion_nav.support_surfaces.BODY_STATE_DECLARATIONS", table), \
                patch("mc2p.motion_nav.route_admission.BODY_STATE_DECLARATIONS", table):
            self.assertIs(observed_ground_mode(body), MovementMode.SWIM)
            self.assertEqual(surface_for_body(self.frame.world, body), (None, ((4, 5, 6),)))
            self.assertFalse(RouteAdmitter._body_meets_route_entry(
                None, replace(self.frame, body=body),
            ))
        self.assertEqual(calls, [("mode", body), ("surface", self.frame.world, body),
                                 ("entry", body)])

    def test_contact_and_special_states_are_classified_in_both_representations(self):
        for grounded, kind in ((True, BodyStateKind.GROUND), (False, BodyStateKind.AIR)):
            with self.subTest(grounded=grounded):
                self.assertIs(classify_body_state(replace(self.state, on_ground=grounded)), kind)
                self.assertIs(classify_body_state(replace(self.frame.body, is_on_ground=grounded)), kind)
        for flag, kind in (
            ("swimming", BodyStateKind.SWIMMING),
            ("submerged_in_water", BodyStateKind.SUBMERGED),
            ("climbing", BodyStateKind.CLIMBING),
            ("fall_flying", BodyStateKind.FALL_FLYING),
            ("flying", BodyStateKind.FLYING),
        ):
            for grounded in (True, False):
                with self.subTest(flag=flag, grounded=grounded):
                    self.assertIs(classify_body_state(replace(
                        self.state, on_ground=grounded, **{flag: True},
                    )), kind)
                    self.assertIs(classify_body_state(replace(
                        self.frame.body, is_on_ground=grounded, **{"is_" + flag: True},
                    )), kind)
                    self.assertFalse(BODY_STATE_DECLARATIONS[kind].physics_supported)

    def test_crawling_shape_does_not_mean_swimming(self):
        for grounded, kind in ((True, BodyStateKind.GROUND), (False, BodyStateKind.AIR)):
            self.assertIs(classify_body_state(replace(
                self.state, pose="swimming", on_ground=grounded,
            )), kind)
            self.assertTrue(BODY_STATE_DECLARATIONS[kind].physics_supported)

    def test_observation_represents_poses_that_physics_still_rejects(self):
        for pose, height in (
            ("standing", 1.8), ("crouching", 1.5), ("swimming", .6),
            ("fall_flying", .6), ("spin_attack", .6), ("sleeping", .2), ("dying", .2),
        ):
            with self.subTest(pose=pose):
                snapshot = valid_snapshot_v3(sequence=7)
                own = replace(snapshot.self_state.value, pose=pose)
                frame = NavigationObservationAdapter().ingest(replace(
                    snapshot, self_state=replace(snapshot.self_state, value=own),
                ))
                self.assertAlmostEqual(frame.body.body_box.max_y - frame.body.body_box.min_y,
                                       height)
                state = replace(self.state, pose=pose)
                result = step(state, TickInput(0, 0, False, False, False, 0),
                              PhysicsWorldView(frame.world, JAVA_1_21_RULESET),
                              JAVA_1_21_RULESET)
                self.assertEqual("pose_not_supported" in result.unsupported_reasons,
                                 pose not in ("standing", "crouching", "swimming"))
        snapshot = valid_snapshot_v3(sequence=7)
        with self.assertRaisesRegex(ContractViolation, "self pose is invalid"):
            NavigationObservationAdapter().ingest(replace(
                snapshot, self_state=replace(snapshot.self_state,
                                            value=replace(snapshot.self_state.value, pose="unknown")),
            ))

    def test_surface_planning_accepts_only_the_original_three_shapes(self):
        motion = ground_profile()
        for pose, height in (("standing", 1.8), ("crouching", 1.5), ("swimming", .6)):
            mode = GroundModeProfile(MovementMode.WALK, motion, frozenset((pose,)),
                                     False, False, 0, 0)
            expander = _SurfaceExpander(
                self.frame.world, KnownMapBounds(0, 1, 64, 64, 0, 0, True),
                motion, ActionProfiles({"step": step_profile()}), ground_mode_profile=mode,
            )
            self.assertEqual(expander.body_height, height)
        for pose in ("fall_flying", "spin_attack", "sleeping", "dying", "unknown"):
            with self.subTest(pose=pose):
                mode = GroundModeProfile(MovementMode.WALK, motion, frozenset((pose,)),
                                         False, False, 0, 0)
                with self.assertRaisesRegex(ContractViolation, "ground pose has no body height"):
                    _SurfaceExpander(
                        self.frame.world, KnownMapBounds(0, 1, 64, 64, 0, 0, True),
                        motion, ActionProfiles({"step": step_profile()}), ground_mode_profile=mode,
                    )

    def test_evidence_reader_keeps_unsupported_pose_key_error(self):
        world = PhysicsWorldView(self.frame.world, JAVA_1_21_RULESET)
        for pose in ("fall_flying", "spin_attack", "sleeping", "dying", "unknown"):
            with self.subTest(pose=pose), self.assertRaises(KeyError) as caught:
                state_from_tick_evidence({"pre_state": {"pose": pose}}, world, JAVA_1_21_RULESET)
            self.assertEqual(caught.exception.args, (pose,))

    def test_start_surface_prefers_feet_height_before_horizontal_distance(self):
        world = surface_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
            (1, 0, 0): BlockGeometry("minecraft:smooth_stone_slab", "boxes",
                                    (Aabb(0, 0, 0, 1, .5, 1),)),
        })
        body = replace(self.frame.body, position=(1.2, 1., .5),
                       body_box=Aabb(.9, 1., .2, 1.5, 2.8, .8))
        node, missing = surface_for_body(world.view(), body)
        self.assertEqual(missing, ())
        self.assertIsNotNone(node)
        self.assertEqual((node.column_x, node.vertical_band), (0, 1))
        frame = replace(self.frame, world=world.view(), body=replace(
            self.frame.body, position=(1.2, 1., .5),
            body_box=Aabb(.9, 1., .2, 1.5, 2.8, .8),
        ))
        for caller in (NavigationSession, PlanningCoordinator):
            self.assertEqual(caller._surface_for_body(frame), (node, missing))

    def test_start_surface_without_support_preserves_missing_cells(self):
        world = surface_world({}, known_y=())
        body = replace(self.frame.body, position=(.5, 1., .5),
                       body_box=Aabb(.2, 1., .2, .8, 2.8, .8))
        node, missing = surface_for_body(world.view(), body)
        self.assertIsNone(node)
        self.assertTrue(missing)
        self.assertEqual(missing, tuple(sorted(set(missing))))


if __name__ == "__main__":
    unittest.main()
