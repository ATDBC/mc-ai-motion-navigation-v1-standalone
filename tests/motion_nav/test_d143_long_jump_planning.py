"""Long-jump graph edges preserve physical clearance and landing dependencies."""
from dataclasses import replace
from pathlib import Path
import unittest

from mc2p.motion_nav.actions.long_jump import LONG_JUMP_SPEC, SurfaceLongJumpEdge
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.known_map_planner import _SurfaceExpander, KnownMapBounds
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp, WorldKnowledge, WorldSessionId
from tests.motion_nav.test_d143_long_jump_solver import long_jump_fixture


def expander_for(gap, *, landing_tail=True, middle=False, obstacle=False, unknown=False):
    world = WorldKnowledge(WorldSessionId('long-jump-planning'))
    stamp = ObservationStamp(world.session, 0, 0, 'test', 0)
    world.confirm_air(stamp, tuple((x, y, z)
        for x in range(-2, 3) for y in range(61, 70) for z in range(-2, gap+5)
        if not (unknown and (x, y, z) == (0, 66, 2))))
    blocks = {(x, 63, z): BlockGeometry.full_cube('minecraft:stone')
        for x in range(-1, 2) for z in (0, gap+1, *((gap+2,) if landing_tail else ())) }
    if middle:
        blocks[(0, 63, 1)] = BlockGeometry.full_cube('minecraft:stone')
    if obstacle:
        blocks[(0, 65, 2)] = BlockGeometry.full_cube('minecraft:stone')
    world.observe_blocks(stamp, blocks)
    profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
    return _SurfaceExpander(world.view(), KnownMapBounds(-1, 1, 64, 64, -1, gap+3, True, 2),
                            profiles.ground, profiles.action_profiles)


class LongJumpPlanningTests(unittest.TestCase):
    def test_both_profiles_generate_cardinal_edges_and_depend_on_second_landing_block(self):
        for gap in (2, 3):
            with self.subTest(gap=gap):
                expander = expander_for(gap)
                start = expander.column(0, 0)[0]
                end = expander.column(0, gap+1)[0]
                edges = LONG_JUMP_SPEC.build_edges(expander.edge_context, start, end)
                self.assertEqual(len(edges), 1)
                self.assertIs(type(edges[0]), SurfaceLongJumpEdge)
                self.assertIn((0, 63, gap+2), edges[0].dependencies)
                self.assertIn((0, 64, 2), edges[0].dependencies)
                self.assertIn(edges[0], expander.outgoing(start.node_id))

    def test_missing_tail_walkable_middle_obstacle_and_unknown_sweep_refuse_edge(self):
        for kwargs in ({'landing_tail':False}, {'middle':True}, {'obstacle':True}, {'unknown':True}):
            with self.subTest(kwargs=kwargs):
                expander = expander_for(3, **kwargs)
                self.assertEqual(LONG_JUMP_SPEC.build_edges(expander.edge_context,
                    expander.column(0, 0)[0], expander.column(0, 4)[0]), ())

    def test_stopping_geometry_owns_exactly_two_landing_blocks_in_all_directions(self):
        segment, anchor, _, _ = long_jump_fixture(3)
        geometry = LONG_JUMP_SPEC.solve_geometry(segment, anchor)
        self.assertEqual((geometry.landing.min_x, geometry.landing.max_x), (.3, .7))
        self.assertEqual((geometry.landing.min_z, geometry.landing.max_z), (4.3, 5.7))
        # Rotation preserves the block union; no other capability is involved.
        from mc2p.motion_nav.actions.long_jump import LongJumpEdge
        from mc2p.motion_nav.support_surfaces import SurfaceNodeId, HorizontalRegion
        source = segment.start_surface
        for x, z in ((4,0), (-4,0), (0,-4)):
            target = replace(segment.end_surface, node_id=SurfaceNodeId(x,z,64,0),
                position=(x+.5,64.,z+.5), region=HorizontalRegion(x,z,x+1,z+1))
            action = replace(segment, end_surface=target,
                edge=LongJumpEdge(source.node_id,target.node_id,'test-long',.75,()))
            value = LONG_JUMP_SPEC.solve_geometry(action,anchor).landing
            dx, dz = x//4, z//4
            self.assertAlmostEqual(value.min_x, x+.3+min(0,dx))
            self.assertAlmostEqual(value.max_x, x+.7+max(0,dx))
            self.assertAlmostEqual(value.min_z, z+.3+min(0,dz))
            self.assertAlmostEqual(value.max_z, z+.7+max(0,dz))

    def test_profile_variants_flatten_without_changing_mapping_values(self):
        values = ActionProfiles({'one':1, 'variants':(2,3), 'absent':None})
        self.assertEqual(values['variants'], (2,3))
        self.assertEqual(tuple(values.all_profiles()), (1,2,3))


if __name__ == '__main__': unittest.main()
