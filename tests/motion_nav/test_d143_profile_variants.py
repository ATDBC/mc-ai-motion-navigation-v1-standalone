"""Profile variants are enumerated for planning and resolved by id for execution."""
from dataclasses import replace
from pathlib import Path
import pickle
from types import SimpleNamespace
import unittest

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
from mc2p.motion_nav.known_map_planner import KnownMapBounds, _SurfaceExpander
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.world_model import Aabb, BlockGeometry
from tests.motion_nav.test_b09_air_transitions import known_world, frame
from tests.motion_nav.test_d143_long_jump_planning import expander_for


def variant_edges(kind):
    loaded = NavigationSessionProfiles.load(Path('config/motion-navigation'))
    profile = loaded.action_profiles.profiles_for(kind)[0]
    alternate = replace(profile, profile_id=profile.profile_id+'-alternate',
        maximum_entry_speed_blocks_per_second=profile.maximum_entry_speed_blocks_per_second/2)
    profiles = ActionProfiles({kind:(profile, alternate)})
    cube = BlockGeometry.full_cube('minecraft:grass_block')
    if kind == 'long_jump':
        original = expander_for(2)
        world, bounds, ground = original.world, original.bounds, original.ground_profile
        start_column, end_column = (0,0), (0,3)
    else:
        if kind == 'step':
            blocks = {(0,0,0):BlockGeometry('minecraft:smooth_stone_slab','boxes',
                (Aabb(0,0,0,1,.5,1),)), (0,0,1):cube}
        elif kind == 'jump_up':
            blocks = {(0,0,0):cube,(0,1,1):cube}
        elif kind == 'jump_gap':
            blocks = {(0,0,0):cube,(0,0,2):cube}
        elif kind == 'controlled_drop':
            blocks = {(0,1,0):cube,(0,0,1):cube}
        world = known_world(blocks).view()
        bounds, ground = KnownMapBounds(-1,1,0,2,-1,3,True,2), loaded.ground
        start_column, end_column = (0,0),(0,2 if kind == 'jump_gap' else 1)
    expander = _SurfaceExpander(world,bounds,ground,profiles)
    spec = next(spec for spec in ACTION_REGISTRY.specs if spec.kind_name == kind)
    start, end = expander.column(*start_column)[0], expander.column(*end_column)[0]
    edges = spec.build_edges(expander.edge_context,start,end)
    return spec, profiles, profile, alternate, start, end, edges


class ProfileVariantTests(unittest.TestCase):
    def test_explicit_queries_preserve_order_empty_values_and_mapping_storage(self):
        first, second = SimpleNamespace(profile_id='first'), SimpleNamespace(profile_id='second')
        profiles = ActionProfiles((('empty',None),('one',first),('many',(second,None))))
        self.assertEqual(profiles.profiles_for('missing'),())
        self.assertEqual(profiles.profiles_for('empty'),())
        self.assertEqual(profiles.profiles_for('one'),(first,))
        self.assertEqual(profiles.profiles_for('many'),(second,))
        self.assertEqual(tuple(profiles.all_profiles()),(first,second))
        self.assertIs(profiles.profile_by_id('second'),second)
        self.assertIsNone(profiles.profile_by_id('missing'))
        self.assertIs(profiles['one'],first)
        self.assertEqual(profiles['many'],(second,None))

    def test_duplicate_ids_are_rejected_within_and_between_capabilities(self):
        profile = SimpleNamespace(profile_id='duplicate')
        for entries in ({'one':(profile,profile)}, {'one':profile,'two':profile}):
            with self.subTest(entries=entries), self.assertRaisesRegex(ContractViolation,'globally unique'):
                ActionProfiles(entries)
        self.assertEqual(tuple(ActionProfiles({'fake':(1,2),'empty':None}).all_profiles()),(1,2))

    def test_storage_and_pickle_keep_one_field_and_original_profile_shapes(self):
        for entries in ((('empty',None),('fake',7)), (('many',(1,2)),)):
            profiles = ActionProfiles(entries)
            before = pickle.dumps(profiles)
            restored = pickle.loads(before)
            self.assertEqual(restored.entries,entries)
            self.assertEqual(restored.__getstate__(),[entries])
            self.assertEqual(pickle.dumps(restored),before)

    def test_every_profile_variant_generates_its_own_edge_and_transition(self):
        for kind in ('step','jump_up','jump_gap','controlled_drop','long_jump'):
            with self.subTest(kind=kind):
                spec, profiles, first, second, start, end, edges = variant_edges(kind)
                self.assertEqual(len(edges),2)
                self.assertEqual({spec.edge_identity_profile_id(e) for e in edges},
                    {first.profile_id,second.profile_id})
                self.assertEqual({e.transition.trajectory_profile_id for e in edges},
                    {first.profile_id,second.profile_id})

    def test_entry_limits_select_the_exact_edge_id_and_reject_other_capabilities(self):
        for kind in ('step','jump_up','jump_gap','controlled_drop','long_jump'):
            with self.subTest(kind=kind):
                spec, profiles, first, second, start, end, edges = variant_edges(kind)
                selected = next(edge for edge in edges if spec.edge_identity_profile_id(edge)==second.profile_id)
                segment = spec.edge_to_segment(selected,SimpleNamespace(
                    previous=start,next_node=end,entry_window=lambda *args:None))
                limits = spec.entry_limits(segment,SimpleNamespace(action_profiles=profiles),None,None)
                self.assertEqual(limits.stopped_speed_blocks_per_second,
                    second.maximum_entry_speed_blocks_per_second)
                wrong_owner = ActionProfiles({'other_capability':(first,second)})
                with self.assertRaises(ContractViolation):
                    spec.entry_limits(segment,SimpleNamespace(action_profiles=wrong_owner),None,None)

    def test_step_controller_uses_the_exact_variant_and_rejects_wrong_owner(self):
        spec, profiles, first, second, start, end, edges = variant_edges('step')
        selected = next(edge for edge in edges if edge.profile_id==second.profile_id)
        segment = spec.edge_to_segment(selected,SimpleNamespace(previous=start,next_node=end,
            entry_window=lambda *args:None))
        world = known_world({(0,0,0):BlockGeometry('minecraft:smooth_stone_slab','boxes',
            (Aabb(0,0,0,1,.5,1),)), (0,0,1):BlockGeometry.full_cube('minecraft:grass_block')})
        context = SimpleNamespace(route=SimpleNamespace(actions=(segment,)),action_index=0,
            action_profiles=profiles,frame=frame(world,1,start.position,(0.,0.,0.),on_ground=True))
        self.assertIs(spec.create_controller(context).profile,second)
        context.action_profiles = ActionProfiles({'step':first,'other_capability':second})
        with self.assertRaisesRegex(ContractViolation,'another calibrated profile'):
            spec.create_controller(context)


if __name__ == '__main__': unittest.main()
