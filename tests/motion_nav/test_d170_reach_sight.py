"""Unit tests for D170 Reach.sight_clear line-of-sight checks."""
from __future__ import annotations

from types import SimpleNamespace
import unittest

from mc2p.contracts.observation import Vec3V0
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, CellFact, CellKnowledge, ObservationStamp,
    WorldSessionId, WorldView,
)
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.reach import Reach


STAMP = ObservationStamp(WorldSessionId("d170-sight"), 1, 1, "test-clock", 100_000_000)
SOLID = CellFact(CellKnowledge.BLOCK, STAMP, BlockGeometry.full_cube("minecraft:stone"))
BOTTOM_SLAB = CellFact(
    CellKnowledge.BLOCK,
    STAMP,
    BlockGeometry("minecraft:stone_slab", "boxes", (Aabb(0.0, 0.0, 0.0, 1.0, 0.5, 1.0),)),
)
EMPTY_PLANT = CellFact(
    CellKnowledge.BLOCK,
    STAMP,
    BlockGeometry("minecraft:short_grass", "empty", ()),
)
AIR = CellFact(CellKnowledge.AIR, STAMP)


class _SightNavigationStub(RuntimeNavigationDriver):
    def __init__(self, world: WorldView) -> None:
        self._world = world
        self.ingest_calls = 0
        self.runtime = SimpleNamespace(
            observation=SimpleNamespace(episode_id="ep-1", sequence_id=1),
        )
        self.session = SimpleNamespace(
            report=SimpleNamespace(session_id="sight-test"),
            ingest=self._ingest,
        )

    def _ingest(self, _observation):
        self.ingest_calls += 1
        return SimpleNamespace(world=self._world)


def _reach_with_cells(cells: dict[tuple[int, int, int], CellFact]) -> tuple[_SightNavigationStub, Reach]:
    world = WorldView.detached(WorldSessionId("d170-sight"), 1, 1, cells)
    nav = _SightNavigationStub(world)
    return nav, Reach(nav, task_id="sight-task", goal_id="sight-goal")


class ReachSightTests(unittest.TestCase):
    def test_full_cube_blocks_and_air_or_unknown_or_empty_do_not(self):
        # Stand at (0.5, 0, 0.5) -> eye y=1.62; target at (0.5, 0, 4.5) -> target mid y=0.9.
        # At z=2.5 (midpoint), ray height is (1.62 + 0.9) / 2 = 1.26 (inside cell (0, 1, 2)).
        stand = Vec3V0(0.5, 0.0, 0.5)
        target = Vec3V0(0.5, 0.0, 4.5)

        nav_solid, reach_solid = _reach_with_cells({(0, 1, 2): SOLID})
        self.assertFalse(reach_solid.sight_clear(stand, target, 1.8))
        # Second call on the same observation sequence reuses cached world.
        self.assertFalse(reach_solid.sight_clear(stand, target, 1.8))
        self.assertEqual(nav_solid.ingest_calls, 1)

        _, reach_air = _reach_with_cells({(0, 1, 2): AIR})
        self.assertTrue(reach_air.sight_clear(stand, target, 1.8))

        _, reach_unknown = _reach_with_cells({})
        self.assertTrue(reach_unknown.sight_clear(stand, target, 1.8))

        _, reach_empty = _reach_with_cells({(0, 1, 2): EMPTY_PLANT})
        self.assertTrue(reach_empty.sight_clear(stand, target, 1.8))

    def test_half_slab_blocks_only_inside_box(self):
        # Bottom slab at (0, 1, 2) occupies y in [1.0, 1.5].
        _, reach = _reach_with_cells({(0, 1, 2): BOTTOM_SLAB})

        # Stand (0.5, 0, 0.5) -> eye y=1.62; target feet y=-0.6 -> eye y=1.02.
        # Through z in [2, 3] the ray runs at y 1.25-1.40, inside [1.0, 1.5] -> blocked.
        self.assertFalse(reach.sight_clear(Vec3V0(0.5, 0.0, 0.5), Vec3V0(0.5, -0.6, 4.5), 1.8))

        # Target on the same floor (eye y=1.62): the ray passes above the slab box
        # while still inside cell y=1 -> clear.
        self.assertTrue(reach.sight_clear(Vec3V0(0.5, 0.0, 0.5), Vec3V0(0.5, 0.0, 4.5), 1.8))

if __name__ == "__main__":
    unittest.main()
