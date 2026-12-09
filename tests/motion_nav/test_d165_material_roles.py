"""Material roles at route validation and completion boundaries."""
from dataclasses import replace
from pathlib import Path
import unittest

from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.geometry import QueryStatus, query_support
from mc2p.motion_nav.known_map_planner import KnownMapBounds, build_surface_graph
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.route_validation import (
    GroundCapabilityIdentity, SurfaceEdgeQueryArgs, WalkValidationQueryKind,
    WalkValidationRecipe, replay_walk_validation_recipe,
)
from mc2p.motion_nav.support_surfaces import query_support_surfaces, standable_region_in_goal
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, CellFact, CellKnowledge, ObservationStamp, WorldSessionId, WorldView,
)


class MaterialRoleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        config = Path(__file__).resolve().parents[2] / "config/motion-navigation"
        cls.profile = NavigationSessionProfiles.load(config).ground

    def world(self, cover, floor="minecraft:stone"):
        session = WorldSessionId("d165-material-roles")
        stamp = ObservationStamp(session, 0, 0, "fixture", 0)
        air = CellFact(CellKnowledge.AIR, stamp)
        solid = CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry.full_cube(floor))
        facts = {(x, y, z): solid if y == 0 else air
                 for x in range(-1, 2) for z in range(-1, 3) for y in range(-1, 4)}
        facts[0, 1, 1] = CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry.empty(cover))
        return WorldView.detached(session, 0, 0, facts)

    def replay(self, world, profile=None, *, height=1.):
        profile = profile or self.profile
        start, end = (
            query_support_surfaces(world, 0, z, height, height).surfaces[0] for z in (0, 1)
        )
        recipe = WalkValidationRecipe(
            "d165-flower-edge", WalkValidationQueryKind.SURFACE_EDGE,
            SurfaceEdgeQueryArgs(start, end, 1.8), None, profile,
            GroundCapabilityIdentity.from_profile(profile), (),
        )
        return replay_walk_validation_recipe(recipe, world)

    def test_walk_replay_allows_known_flower_over_stone(self):
        world = self.world("minecraft:poppy")
        status, dependencies = self.replay(world)
        self.assertIs(status, QueryStatus.FEASIBLE)
        self.assertIn((0, 1, 1), dependencies)
        self.assertEqual(world.cell((0, 1, 1)).block.material_key, "minecraft:poppy")

    def test_walk_replay_rejects_a_real_support_outside_its_profile(self):
        profile = replace(self.profile, support_materials=frozenset({"minecraft:grass_block"}))
        self.assertIs(self.replay(self.world("minecraft:poppy"), profile)[0], QueryStatus.UNSUPPORTED)

    def test_walk_replay_rejects_unsupported_support_and_empty_hazard(self):
        self.assertIs(self.replay(self.world("minecraft:poppy", "minecraft:magma_block"))[0],
                      QueryStatus.UNSUPPORTED)
        self.assertIs(self.replay(self.world("minecraft:wither_rose"))[0], QueryStatus.UNSUPPORTED)

    def test_geometry_dependencies_below_contact_keep_their_real_facts(self):
        session = WorldSessionId("d165-carpet-owner")
        stamp = ObservationStamp(session, 0, 0, "fixture", 0)
        air = CellFact(CellKnowledge.AIR, stamp)
        floor = CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry.full_cube("minecraft:stone"))
        carpet = CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry(
            "minecraft:white_carpet", "boxes", (Aabb(0, 0, 0, 1, .0625, 1),)))
        facts = {(x, y, z): floor if y == -1 else air
                 for x in range(-1, 2) for z in range(-1, 3) for y in range(-3, 4)}
        facts[0, 0, 0] = facts[0, 0, 1] = carpet
        lower_owner = (0, -1, 1)
        facts[lower_owner] = CellFact(
            CellKnowledge.BLOCK, stamp, BlockGeometry.full_cube("minecraft:magma_block"))
        world = WorldView.detached(session, 0, 0, facts)

        status, dependencies = self.replay(world, height=.0625)
        self.assertIs(status, QueryStatus.FEASIBLE)
        self.assertIn(lower_owner, dependencies)

        graph = build_surface_graph(
            world, KnownMapBounds(0, 0, 0, 0, 0, 1, True), self.profile, ActionProfiles({}))
        target = next(node for node in graph.nodes if node.position == (.5, .0625, 1.5))
        self.assertEqual(target.surface.materials, ("minecraft:white_carpet",))
        self.assertIn(lower_owner, target.dependencies)

    def test_one_layer_snow_can_be_occupied_and_the_known_base_supports_the_feet(self):
        world = self.world("minecraft:snow")
        self.assertIs(self.replay(world)[0], QueryStatus.FEASIBLE)
        self.assertEqual(query_support(Aabb(.2, 1., 1.2, .8, 2.8, 1.8), world).support_materials,
                         ("minecraft:stone",))
        surface = query_support_surfaces(world, 0, 1, 1., 1.).surfaces[0]
        self.assertEqual(surface.position[1], 1.)
        self.assertEqual(surface.materials, ("minecraft:stone",))
        goal = Aabb(.3, .99, 1.3, .7, 1.01, 1.7)
        self.assertIs(standable_region_in_goal(
            world, surface, goal, ground_profile=self.profile,
        ).status, QueryStatus.FEASIBLE)
