"""D161 selection rules preserve physical edges and resource contracts."""
from collections import Counter
from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav import known_map_planner as kp
from mc2p.motion_nav.actions.walk import WALK_SPEC
from mc2p.motion_nav.actions.step import STEP_SPEC
from mc2p.motion_nav.actions.jump_up import JUMP_UP_SPEC
from mc2p.motion_nav.actions.long_jump import LONG_JUMP_SPEC
from mc2p.motion_nav.actions.controlled_drop import CONTROLLED_DROP_SPEC
from mc2p.motion_nav.ground_modes import MovementMode
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, ResourceState
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.world_model import Aabb
from tests.motion_nav.test_b07_surface_planning import flat_surface_world
from tests.motion_nav.test_d143_long_jump_planning import expander_for


EVIDENCE = {key: Counter(comparisons=0, differences=0, heuristic_violations=0)
            for key in ("first_layer_pricing", "enabled_resources")}


class D161PlannerRuleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = NavigationSessionProfiles.load(Path("config/motion-navigation"))

    def equal(self, feature, left, right):
        EVIDENCE[feature]["comparisons"] += 1
        EVIDENCE[feature]["differences"] += left != right
        self.assertEqual(left, right)

    def expander(self, world=None, *, specs=None, options=None, profiles=None, bounds=None):
        world = world or flat_surface_world(4).view()
        return kp._SurfaceExpander(
            world, bounds or kp.KnownMapBounds(0, 3, 1, 1, 0, 3, True, 2),
            self.profiles.ground, self.profiles.action_profiles if profiles is None else profiles,
            options=options or kp.SurfacePlannerOptions(), enabled_action_specs=specs,
        )

    def request(self, expander, *, minimum=ResourceState()):
        return kp.SurfacePlanningRequest(
            1, "d161-request", "d161-goal", 0, expander.world.session.value,
            expander.column(0, 0)[0].node_id, expander.column(0, 2)[0].node_id,
            initial_resources=ResourceState((("food_points", 20.),)),
            minimum_resources=minimum, maximum_planning_seconds=60.,
        )


    def test_each_long_jump_has_admissible_price_and_native_ticks_resources(self):
        for gap in (2, 3):
            with self.subTest(gap=gap):
                ex = expander_for(gap)
                start, end = ex.column(0, 0)[0], ex.column(0, gap+1)[0]
                edge, = LONG_JUMP_SPEC.build_edges(ex.edge_context, start, end)
                native = (edge.cost_seconds, edge.transition, edge.resource_change)
                walking = kp.seconds_to_planning_ticks(1. / ex.ground_profile.maximum_speed_blocks_per_second)
                price = kp._surface_edge_planning_ticks(edge, walking)
                self.equal("first_layer_pricing", price, max(kp._surface_edge_cost_ticks(edge), walking*(gap+1)))
                self.equal("first_layer_pricing", native, (edge.cost_seconds, edge.transition, edge.resource_change))
                valid = price + 1.e-9 >= ex.horizontal_cost_lower_bound_ticks()*(gap+1)
                EVIDENCE["first_layer_pricing"]["comparisons"] += 1
                EVIDENCE["first_layer_pricing"]["heuristic_violations"] += not valid
                self.assertTrue(valid)
                graph = kp.SurfaceGraph(ex.world.session.value, ex.world.geometry_revision, ex.bounds, (start,end), (edge,), False, ex.ground_profile)
                request = kp.SurfacePlanningRequest(1,"price-request","price-goal",0,ex.world.session.value,start.node_id,end.node_id,
                    initial_resources=ResourceState((("food_points",20.),)))
                candidate = kp._surface_candidate(request,graph,kp.SurfacePlanningStatus.COMPLETE,
                    (start.node_id,end.node_id),(edge,),edge.cost_seconds,kp._surface_edge_cost_ticks(edge),
                    final_resources=request.initial_resources)
                priced = kp.rescore_surface_candidate(replace(candidate,planning_walk_ticks=walking),None)
                self.equal("first_layer_pricing", priced.selection_score, price)
                self.equal("first_layer_pricing", kp.rescore_surface_candidate(priced,None), priced)
                self.equal("first_layer_pricing", (priced.total_cost_ticks,priced.total_cost_seconds,priced.final_resources,priced.segments),
                    (candidate.total_cost_ticks,candidate.total_cost_seconds,candidate.final_resources,candidate.segments))
                costs = kp.RouteCostSnapshot("d161-spatial-costs",1,0,0,0,
                    (0,0,64,64,0,gap+1),(2.5,)*(gap+2),bytes(gap+2))
                scored = kp.rescore_surface_candidate(priced,costs)
                self.equal("first_layer_pricing",scored.selection_score,price+2.5*(gap+1))
                self.equal("first_layer_pricing",kp.rescore_surface_candidate(scored,costs),scored)
                self.equal("first_layer_pricing",(scored.total_cost_ticks,scored.total_cost_seconds,scored.initial_resources,scored.final_resources,scored.segments),
                    (candidate.total_cost_ticks,candidate.total_cost_seconds,candidate.initial_resources,candidate.final_resources,candidate.segments))
                self.equal("first_layer_pricing",(scored.cost_snapshot_id,scored.cost_snapshot_version),costs.identity)

    def test_enabled_resource_free_subsets_ignore_inventory_and_disabled_sprint(self):
        for specs in ((WALK_SPEC,), (WALK_SPEC,STEP_SPEC,JUMP_UP_SPEC), (WALK_SPEC,CONTROLLED_DROP_SPEC)):
            with self.subTest(actions=[s.kind_name for s in specs]):
                ex = self.expander(specs=specs)
                request = self.request(ex)
                self.equal("enabled_resources", ex.resource_neutral(request), True)
                self.equal("enabled_resources", ex.resource_neutral(replace(request,minimum_resources=ResourceState((("food_points",5.),)))), False)
                self.equal("enabled_resources", ex.resource_neutral(replace(request,minimum_resources=ResourceState((("food_points",0.),)))), True)
        ex = self.expander(specs=(WALK_SPEC,LONG_JUMP_SPEC))
        self.equal("enabled_resources", ex.resource_neutral(self.request(ex)), False)

    def test_snapshot_pricing_and_later_rescore_preserve_physical_route(self):
        for gap in (2,3):
            ex=expander_for(gap)
            snapshot=kp.KnownMapSnapshotBuilder(ex.world,ex.bounds).advance(ex.world,100000).snapshot
            request=kp.SurfacePlanningRequest(1,"snapshot-price","snapshot-goal",0,ex.world.session.value,
                ex.column(0,0)[0].node_id,ex.column(0,gap+1)[0].node_id,
                initial_resources=ResourceState((("food_points",20.),)),maximum_planning_seconds=60.)
            current=kp.plan_known_surface_snapshot(snapshot,ex.ground_profile,ex.action_profiles,request)
            old_price=kp.plan_known_surface_snapshot(snapshot,ex.ground_profile,ex.action_profiles,request,
                options=kp.SurfacePlannerOptions(first_layer_pricing=False))
            self.assertEqual(current.status,kp.SurfacePlanningStatus.COMPLETE)
            self.assertIsNotNone(current.planning_walk_ticks)
            for field in ("path","segments","total_cost_ticks","total_cost_seconds","final_resources","dependencies"):
                self.equal("first_layer_pricing",getattr(current,field),getattr(old_price,field))
            self.equal("first_layer_pricing",kp.rescore_surface_candidate(current,None).selection_score,current.selection_score)
            self.equal("first_layer_pricing",current.selection_score,sum(
                kp._surface_edge_planning_ticks(edge,current.planning_walk_ticks) for edge in current.segments))
            if gap==3:self.equal("first_layer_pricing",current.selection_score,20.)

    def test_goal_minimum_is_an_effective_resource_requirement(self):
        ex = self.expander(specs=(WALK_SPEC,STEP_SPEC))
        minimum = ResourceState((("food_points",5.),))
        goal = GoalState(Aabb(0.,1.,2.,1.,1.1,3.),GoalSupport.SOLID,
            frozenset({MovementMode.WALK}),frozenset({"standing"}),.1,minimum)
        request = replace(self.request(ex,minimum=minimum),goal_state=goal)
        self.equal("enabled_resources", ex.resource_neutral(request), False)


    def test_plain_and_resource_search_return_identical_complete_fields(self):
        for specs in ((WALK_SPEC,), (WALK_SPEC,STEP_SPEC,JUMP_UP_SPEC)):
            ex = self.expander(specs=specs)
            snapshot = kp.KnownMapSnapshotBuilder(ex.world,ex.bounds).advance(ex.world,100000).snapshot
            request = self.request(ex)
            with patch.object(kp,"_plain_search",wraps=kp._plain_search) as plain:
                current = kp.plan_known_surface_snapshot(snapshot,ex.ground_profile,ex.action_profiles,request,enabled_action_specs=specs)
            self.assertTrue(plain.called)
            original = kp.plan_known_surface_snapshot(snapshot,ex.ground_profile,ex.action_profiles,request,enabled_action_specs=specs,
                options=kp.SurfacePlannerOptions(enabled_action_resources=False))
            self.equal("enabled_resources", current, original)

    def test_damage_consumption_and_ground_mode_minimum_keep_resource_search(self):
        from mc2p.motion_nav.motion_risk import TaskDamageBudget
        ex = self.expander(specs=(WALK_SPEC,CONTROLLED_DROP_SPEC))
        ex.damage_budget = TaskDamageBudget(maximum_expected_damage_points=2.)
        self.equal("enabled_resources", ex.resource_neutral(self.request(ex)), False)
        ex = self.expander(specs=(WALK_SPEC,))
        ex.ground_mode_profile = replace(self.profiles.ground_modes.require(MovementMode.WALK),minimum_food_points=5)
        self.equal("enabled_resources", ex.resource_neutral(self.request(ex)), False)


    def test_options_and_enabled_declarations_are_explicit(self):
        with self.assertRaises(ContractViolation):kp.SurfacePlannerOptions(first_layer_pricing=1)
        with self.assertRaises(ContractViolation):self.expander(specs=(WALK_SPEC,WALK_SPEC))
        with self.assertRaises(ContractViolation):self.expander(specs=(replace(WALK_SPEC,edge_generation_order=99),))
        copied = replace(WALK_SPEC)
        self.assertEqual(self.expander(specs=(copied,)).edge_generation_specs,(WALK_SPEC,))


if __name__ == "__main__":unittest.main()
