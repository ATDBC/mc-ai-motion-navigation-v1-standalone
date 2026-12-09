"""Local known-ground prefixes use real Runtime without changing the frontier."""
from types import SimpleNamespace
import math
import unittest
from unittest.mock import Mock, patch

from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.goal_observation import ObservedGoalStatus
from mc2p.motion_nav.retry_ledger import TaskDemandState
from mc2p.motion_nav.support_surfaces import query_support_surfaces, surface_for_body
from mc2p.motion_nav.world_model import Aabb
from tests.motion_nav.test_t190b_exploration_driver import _LiveExploration
from tests.sim.backend import Scene
from tests.sim.runner import seed_memory
from tests.motion_nav import test_t190b_exploration_driver as driver_fixtures


class LocalExplorationDirectTests(unittest.TestCase):
    def test_same_frontier_does_not_revise_goal_for_navigation_optimization(self):
        explorer,navigation,node,_=driver_fixtures.ExplorationHoldTests().explorer(position=(6.5,64.,.5))
        explorer.tick(None,2_000_000_000)
        navigation.session.ingest.return_value.body.movement_tick_id=21
        explorer.tick(None,2_000_000_000)
        navigation.replace_goal.assert_not_called()
        self.assertEqual(navigation.update_route_advice.call_count, 1)

    def test_missing_or_blocked_local_line_keeps_original_frontier_and_requests_information(self):
        for missing in ((),((8,65,1),)):
            with self.subTest(missing=missing):
                explorer,navigation,node,_=driver_fixtures.ExplorationHoldTests().explorer(position=(6.5,64.,.5))
                navigation.session.ground_progress.local_missing=missing
                explorer.tick(None,2_000_000_000)
                navigation.replace_goal.assert_not_called()
                navigation.session.ingest.return_value.body.movement_tick_id=21
                explorer.tick(None,2_000_000_000)
                self.assertEqual(explorer._request_air.call_args.args[2],missing)
                navigation.replace_goal.assert_not_called()
                self.assertEqual(navigation.update_route_advice.call_count, 1)
                self.assertNotIn(node,explorer._decisions._watch)
                self.assertNotIn(node,explorer._decisions._excluded)

    def test_satisfied_local_navigation_prefix_is_not_global_arrival(self):
        explorer,navigation,_,_=driver_fixtures.ExplorationHoldTests().explorer()
        navigation.session.report.goal_revision=navigation.goal_revision
        navigation.session.report.observed_goal_status=ObservedGoalStatus.SATISFIED
        self.assertFalse(explorer._goal_stably_satisfied())
        navigation.session.task_demand_state=TaskDemandState.STABLE_SATISFIED
        self.assertTrue(explorer._goal_stably_satisfied())

    def fixture(self):
        start=(23.074,64.,27.113)
        frontier=(29.5,64.,41.5)
        final=(62.5,64.,62.5)
        solids={(x,63,z):'minecraft:stone' for x in range(18,35) for z in range(22,46)}
        solids.update({(32,y,z):'minecraft:stone' for y in range(64,67) for z in range(6,66)})
        scene=Scene(solids,((18,34),(63,68),(22,45)))
        class KnownLocalSegment(_LiveExploration):
            def new_session(self,*args,**kwargs):
                seed_memory(self.runtime,self.backend.scene)
                return super().new_session(*args,**kwargs)
        live=KnownLocalSegment(scene,start,final)
        self.addCleanup(live.close)
        # Let navigation prove a known straight prefix on the real world.
        from mc2p.motion_nav import exploration_search as search
        frame = live.explorer.navigation.session.ingest(live.runtime.observation)
        engine = search.ExplorationSearchEngine()
        start_face, _ = surface_for_body(frame.world, frame.body)
        end_face = query_support_surfaces(frame.world, 29, 41, 64., 64.).surfaces[0]
        origin = search.SearchPoint(start, search.face_id(start_face))
        finish = search.SearchPoint(frontier, search.face_id(end_face.node_id))
        rest = (search.SearchPoint((31.5,64.,67.5),(31,67,64,0)),
                search.SearchPoint((33.5,64.,67.5),(33,67,64,0)),
                search.SearchPoint(final,(62,62,64,0)))
        faces = engine._route_faces(frame.world, (origin, finish), {})
        self.assertTrue(faces)
        self.assertFalse(any(face.synthetic_positions for face in faces))
        node = finish.surface_id
        view = search.ExplorationSearchView(status='complete', sequence=1,
            prefix_points=(origin, finish), route=(origin, finish, *rest),
            prefix_faces=faces, questions=(((30,64,46),node),),
            prefix_boundary=1,valid_boundary=4, route_bounds=(start[0],final[0],start[2],67.5))
        live.explorer._decisions._search.close()
        client = SimpleNamespace(view=view, pending=False, last_parts_ns={},
            diagnostics={'requests':[], 'submitted':0}, observe=Mock(return_value=view),
            body_displaced=Mock(), route_rejected=Mock(), needs_route_extension=Mock(), close=Mock())
        live.explorer._decisions._search = client
        return live,start,frontier,node

    def test_formal_runtime_applies_non_axis_local_prefix_while_final_goal_is_blocked(self):
        live,start,frontier,node=self.fixture()
        routes=[];applied=[];offers=[]
        original_forward=live.explorer.navigation.update_route_advice
        def forward(*args, **kwargs):
            points = kwargs.get('points')
            if points:
                offers.append((points[0], points[-1]))
            return original_forward(*args, **kwargs)
        live.explorer.navigation.update_route_advice = forward
        for _ in range(24):
            live.step(live.explorer)
            route=live.explorer.navigation.session.body_route_snapshot
            if route is not None and route.action_route.actions:
                points=(route.action_route.actions[0].fixed_route.points[0],
                        route.action_route.actions[-1].fixed_route.points[-1])
                routes.append(((points[0].x,points[0].z),(points[-1].x,points[-1].z)))
                applied.extend(r for r in live.runtime.input_ledger.snapshot()
                               if r.applied_ticks and r.action.movement is not None
                               and (r.action.movement.forward or r.action.movement.strafe))
        self.assertTrue(routes,'known same-side local route still used the four-neighbor L')
        a,b=routes[0]
        dx,dz=b[0]-a[0],b[1]-a[1]
        self.assertGreater(dx,0.)
        self.assertGreater(dz,0.)
        self.assertGreater(abs(dx-dz),.5)
        self.assertIn((start, frontier), offers)
        self.assertLessEqual(math.dist(a, b), 8. + 1.e-6)
        self.assertTrue(applied,'no admitted local-prefix movement reached the Runtime ledger')
        actual=live.backend.state.position
        self.assertGreater((actual[0]-start[0])/(actual[2]-start[2]),.25)
        self.assertEqual(live.explorer._decisions._route_source, node)

    def test_prefix_completion_keeps_frontier_and_budget_and_rolls_next_prefix(self):
        live,start,frontier,node=self.fixture()
        explorer=live.explorer
        retry=explorer.navigation.session._retry_ledger
        risk=explorer.navigation.session._risk_ledger
        submitted=[]
        for _ in range(65):
            live.step(explorer)
            point=explorer.navigation.session.ground_progress.accepted_position
            if point not in submitted:
                submitted.append(point)
            self.assertEqual(explorer._decisions._route_source, node)
            self.assertEqual(explorer.navigation.goal_revision, 1)
            self.assertIs(explorer.navigation.session._retry_ledger,retry)
            self.assertIs(explorer.navigation.session._risk_ledger,risk)
            if math.dist(live.backend.state.position,frontier)>.8:
                self.assertNotIn(node,explorer._decisions._watch)
                self.assertNotIn(node,explorer._decisions._excluded)
        prefixes=[p for p in submitted if p is not None]
        self.assertGreaterEqual(len(prefixes),2,'same frontier did not receive rolling local prefixes')
        self.assertIs(explorer.navigation.session.report.planning_policy,
                      GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE)


if __name__=='__main__':
    unittest.main()
