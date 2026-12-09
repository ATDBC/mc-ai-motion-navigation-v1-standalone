"""Opt-in native simulation sensor: direct perception and cold-map boundaries."""
from __future__ import annotations

import json
import math
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.world_model import Aabb, CellKnowledge
from tests.sim.backend import Perturbations, Scene
from tests.sim.maze_scenes import maze_scene
from tests.sim.runner import Scenario, run


ROOT = Path(__file__).resolve().parents[2]
STONE = "minecraft:stone"


class MazeSceneTests(unittest.TestCase):
    def test_all_six_layouts_have_floor_walls_and_standing_start(self):
        for number in range(1, 7):
            name = f"maze_{number:02d}"
            with self.subTest(name=name):
                scene, start, goal = maze_scene(name)
                family = ("navigation-mazes-v1" if number <= 3
                          else "navigation-maze-boundaries-v1")
                layout = json.loads((ROOT / "experiments" / family / "layouts"
                                     / f"{name}.json").read_text(encoding="utf-8"))
                floor_y = layout["floor_y"]
                self.assertEqual(scene.volume[1][0], floor_y)
                self.assertGreater(scene.volume[1][1], floor_y + layout["wall_height_blocks"])
                self.assertEqual(start, tuple(layout["proposed_initial_pose"]["position"]))
                self.assertEqual(goal, tuple(layout["proposed_actor_task"]["position"]))
                self.assertEqual(start[1], floor_y + 1)
                for x, z in layout["privileged_layout"]["wall_columns"]:
                    for y in range(floor_y + 1, floor_y + layout["wall_height_blocks"] + 1):
                        self.assertEqual(scene.solids[(x, y, z)], layout["wall_block"])
                x, _, z = map(int, start)
                self.assertEqual(scene.solids[(x, floor_y, z)], layout["floor_block"])
                self.assertNotIn((x, floor_y + 1, z), scene.solids)
                self.assertNotIn((x, floor_y + 2, z), scene.solids)
                # The runner closes the volume at its minimum y, not at y-1.
                grounded = scene.with_floor()
                self.assertEqual(grounded.solids[(x, floor_y, z)], layout["floor_block"])
                self.assertNotIn((x, floor_y + 1, z), grounded.solids)


class NativeVisionTests(unittest.TestCase):
    def backend(self, solids=None, *, start=(.5, 1., .5), perturbations=None):
        from tests.sim.native_vision import NativeVisionBackend
        scene = Scene(solids or {}, ((-3, 3), (-2, 8), (-4, 30)))
        backend = NativeVisionBackend([100_000_000], scene, start,
                                      perturbations=perturbations)
        self.addCleanup(backend.close)
        return backend

    def assert_air_results_equal(self, expected, actual):
        by_cell = {tuple(row["position"]): row for row in actual}
        self.assertEqual(set(by_cell), {tuple(row["position"]) for row in expected})
        for row in expected:
            observed = by_cell[tuple(row["position"])]
            self.assertEqual(observed["status"], row["status"])
            self.assertEqual(observed["lower_region_visible"], row["lower_region_visible"])
            distance = row["observer_distance_blocks"]
            if distance is None:
                self.assertIsNone(observed["observer_distance_blocks"])
            else:
                self.assertAlmostEqual(observed["observer_distance_blocks"], distance, delta=1e-9)

    def test_frozen_fabric_surface_contact_and_air_frames(self):
        from tests.sim.native_vision import NativeVisionBackend
        from tests.sim.native_vision_frames import REPLAY_FRAMES, scene_from_courses
        backends = {}
        for frame in REPLAY_FRAMES:
            names = frame["scene_courses"]
            if names not in backends:
                backend = NativeVisionBackend([100_000_000], scene_from_courses(names), frame["position"])
                backends[names] = backend
                self.addCleanup(backend.close)
            with self.subTest(trial=frame["trial"], line=frame["line"], tick=frame["tick"]):
                blocks, air = backends[names].sense(frame["position"], frame["eye_height"],
                    frame["yaw"], frame["pitch"], frame["requested"], body_box=frame["body_box"])
                def inside(cell):
                    return all(low <= value <= high for value, (low, high)
                               in zip(cell, frame["bounds"]))
                for field, source in (("expected_surface", "surface_depth"),
                                      ("expected_contacts", "body_contact")):
                    actual = {block.position for block in blocks
                              if source in block.sources and inside(block.position)}
                    self.assertEqual(actual, set(frame[field]))
                self.assert_air_results_equal(frame["expected_air"],
                    [row for row in air if inside(row["position"])])

    def test_t45_original_sixteen_air_queries_include_crouching(self):
        from tests.sim.native_vision import NativeVisionBackend
        from tests.sim.native_vision_frames import FABRIC_FRAMES, REPLAY_FRAMES, t45_scene
        self.assertEqual(len(FABRIC_FRAMES), 16)
        self.assertLessEqual(len(FABRIC_FRAMES) + len(REPLAY_FRAMES), 60)
        self.assertIn("crouching", {frame[2] for frame in FABRIC_FRAMES})
        backend = NativeVisionBackend([100_000_000], t45_scene(), FABRIC_FRAMES[0][1])
        self.addCleanup(backend.close)
        for tick, feet, pose, yaw, pitch, cell, status, lower, distance in FABRIC_FRAMES:
            with self.subTest(tick=tick, position=cell, pose=pose):
                # Minecraft EntityDimensions/eye heights are floats promoted to doubles.
                eye_height = 1.2699999809265137 if pose == "crouching" else 1.6200000047683716
                _, air = backend.sense(feet, eye_height, yaw, pitch, (cell,))
                self.assert_air_results_equal((dict(position=cell, status=status,
                    lower_region_visible=lower, observer_distance_blocks=distance),), air)

    def test_air_statuses_use_occlusion_view_and_distance(self):
        backend = self.backend({(0, 2, 2): STONE})
        _, air = backend.sense((.5, 1., 0.), 1.5, 0., 0.,
                               ((0, 2, 3), (0, 2, -3), (0, 2, 18)))
        self.assertEqual({tuple(row["position"]): row["status"] for row in air},
                         {(0, 2, 3): "occluded", (0, 2, -3): "outside_view",
                          (0, 2, 18): "out_of_range"})

    def test_unseen_block_appears_only_after_it_is_visible(self):
        target = (0, 1, 20)
        backend = self.backend({target: STONE})
        distant, _ = backend.sense((.5, 1., .5), 1.62, 0., 0., ())
        nearby, _ = backend.sense((.5, 1., 10.5), 1.62, 0., 0., ())
        self.assertNotIn(target, {block.position for block in distant})
        self.assertIn(target, {block.position for block in nearby
                               if "surface_depth" in block.sources})

    def test_yaw_uses_minecraft_sign_and_occluded_blocks_are_absent(self):
        west = (-4, 2, 0)
        east = (4, 2, 0)
        hidden = (0, 2, 4)
        backend = self.backend({west: STONE, east: STONE, hidden: STONE,
                                (0, 2, 2): STONE})
        blocks, _ = backend.sense((.5, 1., .5), 1.5, 90., 0., ())
        surfaces = {block.position for block in blocks if "surface_depth" in block.sources}
        self.assertIn(west, surfaces)
        self.assertNotIn(east, surfaces)
        blocks, _ = backend.sense((.5, 1., .5), 1.5, 0., 0., ())
        surfaces = {block.position for block in blocks if "surface_depth" in block.sources}
        self.assertNotIn(hidden, surfaces)

    def test_visible_air_distance_and_lower_region(self):
        backend = self.backend()
        cell = (2, 2, 4)
        blocks, air = backend.sense((.5, 1., .5), 1.62, 0., 0., (cell,))
        self.assertEqual(len(air), 1)
        self.assertEqual(air[0]["status"], "visible_air")
        self.assertTrue(air[0]["lower_region_visible"])
        self.assertAlmostEqual(air[0]["observer_distance_blocks"], math.sqrt(1.5 ** 2 + 3.5 ** 2),
                               delta=1e-9)
        by_position = {block.position: block for block in blocks}
        self.assertEqual(by_position[cell].block_id, "minecraft:air")
        self.assertEqual(by_position[cell].sources, ("air_query",))

    def test_body_air_and_support_are_reported_and_suppress_air_result(self):
        backend = self.backend({(0, 0, 0): STONE})
        cells = ((0, 0, 0), (0, 1, 0), (0, 2, 0))
        blocks, air = backend.sense((.5, 1., .5), 1.62, 0., 0., cells)
        by_position = {block.position: block for block in blocks}
        self.assertEqual(air, [])
        for cell in cells:
            self.assertIn("body_contact", by_position[cell].sources)
        for cell in cells[1:]:
            self.assertEqual(by_position[cell].block_id, "minecraft:air")
            self.assertEqual(by_position[cell].collision.kind, "empty")

    def test_world_edit_refreshes_native_geometry(self):
        target = (0, 1, 4)
        backend = self.backend({(0, 0, 0): STONE}, perturbations=Perturbations(
            world_edits={2: {target: STONE}, 3: {target: None}}))
        def visible():
            return {block.position for block in backend.observation().perception.value.blocks}
        self.assertNotIn(target, visible())
        backend.advance(MovementV1())
        self.assertIn(target, visible())
        backend.advance(MovementV1())
        self.assertNotIn(target, visible())

    def test_crouching_body_box_does_not_contact_upper_air(self):
        backend = self.backend()
        standing, _ = backend.sense((.5, 1.3, .5), 1.62, 0., 0., ())
        crouching, _ = backend.sense((.5, 1.3, .5), 1.27, 0., 0., (),
                                     body_box=Aabb(.2, 1.3, .2, .8, 2.8, .8))
        self.assertIn((0, 3, 0), {b.position for b in standing if "body_contact" in b.sources})
        self.assertNotIn((0, 3, 0), {b.position for b in crouching if "body_contact" in b.sources})

    def test_preload_false_never_seeds_oracle_memory(self):
        from tests.sim.native_vision import NativeVisionBackend
        scene = Scene({(x, 0, z): STONE for x in range(-1, 2)
                       for z in range(-3, 4)}, ((-2, 2), (0, 5), (-3, 6)))
        scenario = Scenario("native-empty-memory", scene, (.5, 1., .5), (.5, 1., 2.5),
                            preload_map=False, max_ticks=1)
        behind_knowledge = []
        def capture(context):
            frame = context.driver.runtime.navigation_observation_adapter.latest_frame
            behind_knowledge.append(frame.world.cell((0, 0, -3)).knowledge)
        with patch("tests.sim.runner.seed_memory") as seed:
            run(scenario, backend_factory=NativeVisionBackend, control_step=capture)
        seed.assert_not_called()
        self.assertEqual(behind_knowledge, [CellKnowledge.UNKNOWN])

    def test_capacity_culling_keeps_exposed_surface(self):
        from tests.sim.native_vision import NativeVisionBackend
        scene = Scene({(x, y, z): STONE for x in range(30)
                       for y in range(30) for z in range(30)},
                      ((-3, 30), (0, 32), (0, 30)))
        backend = NativeVisionBackend([100_000_000], scene, (-2., 14., 14.5))
        self.addCleanup(backend.close)
        blocks, _ = backend.sense((-2., 14., 14.5), 1.5, -90., 0., ())
        surfaces = {block.position for block in blocks if "surface_depth" in block.sources}
        self.assertIn((0, 15, 14), surfaces)
        self.assertNotIn((29, 15, 14), surfaces)


if __name__ == "__main__":
    unittest.main()
