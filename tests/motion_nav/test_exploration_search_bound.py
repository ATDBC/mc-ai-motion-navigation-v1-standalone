"""The exploration-only bound uses enabled physical capability prices."""
from dataclasses import replace
from pathlib import Path
import unittest

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav import known_map_planner as kp
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.actions.walk import WALK_SPEC
from mc2p.motion_nav.actions.long_jump import LONG_JUMP_SPEC
from mc2p.motion_nav.actions.jump_up import JUMP_UP_SPEC
from mc2p.motion_nav.air_motion import AirMotionProfile
from mc2p.motion_nav.ground_modes import MovementMode
from mc2p.motion_nav.movement_transition import ResourceState
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.world_model import WorldView
from tests.motion_nav.test_b07_surface_planning import flat_surface_world
from tests.motion_nav.test_d143_long_jump_planning import expander_for


class ExplorationSearchBoundTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))

    def expander(self, *, specs=(WALK_SPEC,), profiles=None, ground=None, mode=None, tight=True, priced=True):
        return kp._SurfaceExpander(
            flat_surface_world(5).view(), kp.KnownMapBounds(0, 4, 1, 1, 0, 4, True, 2),
            ground or self.profiles.ground,
            self.profiles.action_profiles if profiles is None else profiles,
            ground_mode_profile=mode,
            options=kp.SurfacePlannerOptions(tight_lower_bound=tight, first_layer_pricing=priced),
            enabled_action_specs=specs,
        )

    def test_default_is_disabled_and_requires_a_boolean(self):
        self.assertFalse(kp.SurfacePlannerOptions().tight_lower_bound)
        for value in (None, 0, 1, 'true'):
            with self.subTest(value=value), self.assertRaises(ContractViolation):
                kp.SurfacePlannerOptions(tight_lower_bound=value)

    def test_walk_only_price_follows_the_supplied_ground_profile(self):
        for speed in (2.5, 4.37, 7.1):
            ground = replace(self.profiles.ground, maximum_speed_blocks_per_second=speed)
            ex = self.expander(ground=ground)
            expected = kp.seconds_to_planning_ticks(1.0 / speed)
            self.assertEqual(ex.horizontal_cost_lower_bound_ticks(), expected)
            self.assertEqual(ex.horizontal_cost_lower_bound(), expected * .05)

    def test_disabled_or_absent_profiles_do_not_constrain_enabled_bound(self):
        ex = self.expander(specs=(WALK_SPEC, JUMP_UP_SPEC), profiles=ActionProfiles())
        expected = kp.seconds_to_planning_ticks(1.0 / ex.ground_profile.maximum_speed_blocks_per_second)
        self.assertEqual(ex.horizontal_cost_lower_bound_ticks(), expected)
        self.assertEqual(self.expander(specs=(JUMP_UP_SPEC,), profiles=ActionProfiles()).horizontal_cost_lower_bound_ticks(), 0.)
        self.assertEqual(self.expander(specs=()).horizontal_cost_lower_bound_ticks(), 0.)
        mode = self.profiles.ground_modes.require(MovementMode.CROUCH)
        self.assertEqual(self.expander(specs=(LONG_JUMP_SPEC,), mode=mode, ground=mode.motion).horizontal_cost_lower_bound_ticks(), 0.)

    def test_unexpanded_long_jump_variants_constrain_the_bound_and_price_floor(self):
        profiles = self.profiles.action_profiles.profiles_for('long_jump')
        self.assertGreaterEqual(len(profiles), 2)
        native = self.expander(specs=(LONG_JUMP_SPEC,), priced=False)
        self.assertEqual(native.edge_cache, {})
        ratios = [kp.seconds_to_planning_ticks(p.cost_seconds) / p.horizontal_cells for p in profiles]
        self.assertEqual(native.horizontal_cost_lower_bound_ticks(), min(ratios))
        priced = self.expander(specs=(WALK_SPEC, LONG_JUMP_SPEC))
        walking = kp.seconds_to_planning_ticks(1.0 / priced.ground_profile.maximum_speed_blocks_per_second)
        self.assertEqual(priced.horizontal_cost_lower_bound_ticks(), min([walking] + [
            max(kp.seconds_to_planning_ticks(p.cost_seconds), walking*p.horizontal_cells)/p.horizontal_cells
            for p in profiles]))

    def test_default_bound_retains_disabled_profile_effect(self):
        ex = self.expander(tight=False)
        profiles = tuple(ex.action_profiles.all_profiles())
        expected = min([kp.seconds_to_planning_ticks(1./ex.ground_profile.maximum_speed_blocks_per_second)] + [
            max(1, kp.seconds_to_planning_ticks(p.cost_seconds)//(max(1,p.horizontal_cells) if type(p) is AirMotionProfile else 1))
            for p in profiles])
        self.assertEqual(ex.horizontal_cost_lower_bound_ticks(), expected)
        expected_seconds = min([1./ex.ground_profile.maximum_speed_blocks_per_second] + [
            p.cost_seconds/(max(1,p.horizontal_cells) if type(p) is AirMotionProfile else 1) for p in profiles])
        self.assertEqual(ex.horizontal_cost_lower_bound(), expected_seconds)

    def test_generated_edges_obey_bound_with_both_pricing_policies(self):
        fixtures = [self.expander(specs=None), expander_for(2), expander_for(3)]
        tested = 0
        for ex in fixtures:
            for priced in (False, True):
                ex.options = replace(ex.options, tight_lower_bound=True, first_layer_pricing=priced)
                walking = kp.seconds_to_planning_ticks(1./ex.ground_profile.maximum_speed_blocks_per_second) if priced else None
                for x in range(ex.bounds.min_x, ex.bounds.max_x + 1):
                    for z in range(ex.bounds.min_z, ex.bounds.max_z + 1):
                        for node in ex.column(x,z):
                            for edge in ex.outgoing(node.node_id):
                                tested += 1
                                span = abs(edge.start.column_x-edge.end.column_x)+abs(edge.start.column_z-edge.end.column_z)
                                self.assertGreaterEqual(kp._surface_edge_planning_ticks(edge, walking)+1.e-9,
                                                        ex.horizontal_cost_lower_bound_ticks()*span)
        self.assertGreater(tested, 50)

    def test_complete_optimal_price_and_physical_edges_are_unchanged(self):
        for ex in (self.expander(specs=None), expander_for(2), expander_for(3)):
            start = ex.column(0,0)[0].node_id
            goal = ex.column(0, ex.bounds.max_z-1)[0].node_id
            snapshot = kp.KnownMapSnapshotBuilder(ex.world, ex.bounds).advance(ex.world, 100000).snapshot
            request = kp.SurfacePlanningRequest(1,'bound-request','bound-goal',0,ex.world.session.value,start,goal,
                initial_resources=ResourceState((('food_points',20.),)), maximum_planning_seconds=60.)
            def solve(options=None):
                world = snapshot.world
                copied = WorldView.detached(world.session,world.geometry_revision,world.evidence_revision,
                                            world._snapshot_facts)
                kw = {} if options is None else {'options':options}
                return kp.plan_known_surface_snapshot(replace(snapshot,world=copied),ex.ground_profile,ex.action_profiles,request,**kw)
            default = solve()
            disabled = solve(kp.SurfacePlannerOptions(tight_lower_bound=False))
            enabled = solve(kp.SurfacePlannerOptions(tight_lower_bound=True))
            self.assertEqual(default.status,kp.SurfacePlanningStatus.COMPLETE)
            self.assertEqual(default, disabled)
            self.assertEqual((enabled.status,enabled.selection_score),(default.status,default.selection_score))
            self.assertEqual(enabled.final_resources, default.final_resources)


    def test_switch_keeps_real_resource_requirements_and_search_kind(self):
        for specs in ((WALK_SPEC,), None):
            ex = self.expander(specs=specs, tight=False)
            request = kp.SurfacePlanningRequest(1,'resource-bound','resource-goal',0,ex.world.session.value,
                ex.column(0,0)[0].node_id,ex.column(0,3)[0].node_id,
                initial_resources=ResourceState((('food_points',20.),)),maximum_planning_seconds=60.)
            old = ex.resource_neutral(request)
            ex.options = replace(ex.options,tight_lower_bound=True)
            self.assertEqual(ex.resource_neutral(request),old)
            self.assertFalse(ex.resource_neutral(replace(request,minimum_resources=ResourceState((('food_points',5.),)))))

if __name__ == '__main__':
    unittest.main()