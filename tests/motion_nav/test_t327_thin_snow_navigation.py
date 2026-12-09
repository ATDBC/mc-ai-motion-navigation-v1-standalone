"""Thin snow navigation through the formal observation and input path."""
import math
import unittest

from mc2p.motion_nav.world_model import CellKnowledge
from tests.sim.backend import Scene
from tests.sim.explore_runner import run_exploration
from tests.sim.material_scenes import thin_snow_scene
from tests.sim.native_vision import NativeVisionBackend


class _FullViewBackend(NativeVisionBackend):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, full_view_air=True, **kwargs)


class ThinSnowNavigationTests(unittest.TestCase):
    def test_walk_into_single_layer_snow_with_hidden_foundation(self):
        terrain = {}
        for x in range(-3, 4):
            for z in range(32):
                terrain[x, 63, z] = "minecraft:stone"
                terrain[x, 64, z] = "minecraft:snow[layers=1]"
        scene = Scene(terrain, ((-5, 5), (61, 70), (-2, 34)))
        start, goal = (.5, 64., 2.5), (.5, 64., 28.5)
        observed_unknown_floors = set()
        frames = []

        def observe(_tick, _explorer, runtime, _session, backend):
            x, _, z = backend.state.position
            world = runtime.snapshot_world_port.view()
            for ahead in (1, 2, 3):
                floor = math.floor(x), 63, math.floor(z) + ahead
                cover = world.cell((floor[0], 64, floor[2]))
                if (cover.knowledge is CellKnowledge.BLOCK and cover.block.material_key == "minecraft:snow"
                        and world.cell(floor).knowledge is CellKnowledge.UNKNOWN):
                    observed_unknown_floors.add(floor)

        result = run_exploration(scene, start, goal, max_ticks=320, add_floor=False,
                                 backend_factory=_FullViewBackend, frame_hook=observe,
                                 trace_sink=frames.append)

        self.assertEqual(result.result, "arrived", (result.reason, result.distance, frames[-1]["position"]))
        crossed = {(math.floor(row["position"][0]), 63, math.floor(row["position"][2]))
                   for row in frames}
        self.assertGreater(len(crossed & observed_unknown_floors), 10)
        self.assertTrue(all(not (row["applied_movement"] or {}).get("jump") for row in frames))
        self.assertEqual(max(row["damage"] for row in frames), 0.)
        self.assertTrue(all(abs(row["position"][1] - 64.) < 1.e-6 for row in frames))

    def test_crosses_two_four_and_five_layer_snow_at_observed_collision_heights(self):
        scene, start, goal, yaw = thin_snow_scene("t327-snow-transitions")
        frames = []
        result = run_exploration(
            scene, start, goal, yaw_degrees=yaw, max_ticks=360, add_floor=False,
            backend_factory=_FullViewBackend, trace_sink=frames.append,
        )

        self.assertEqual(result.result, "arrived", (result.reason, frames[-1]["position"]))
        self.assertTrue(all(not (row["applied_movement"] or {}).get("jump") for row in frames))
        self.assertEqual(max(row["damage"] for row in frames), 0.)
        for z0, z1, feet in ((6, 12, 64.125), (14, 20, 64.375), (22, 28, 64.5)):
            samples = [row["position"][1] for row in frames if z0 <= row["position"][2] <= z1]
            self.assertTrue(samples, (z0, z1))
            self.assertTrue(all(abs(y - feet) < 1.e-6 for y in samples), (z0, samples))
