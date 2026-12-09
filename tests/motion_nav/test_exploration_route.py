"""Route behavior is checked through the navigation graph's worker advice."""
from unittest.mock import patch
import unittest
from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav.world_model import WorldView
from mc2p.motion_nav.geometry import QueryStatus
from tests.motion_nav.exploration_fixtures import Fixture, STONE
from tests.motion_nav.test_exploration_search_worker import worker_fixture


def worker_case(fixture, goal, body=(.5,1.,.5)):
    _, task = worker_fixture(facts={}, body_position=body, goal=goal)
    facts = {p:search.decode_fact(search.fact_value(f), task.body.stamp)
             for p,f in fixture.world.view().known_cells((-1000,1000,-10,20,-1000,1000))}
    return WorldView.detached(task.body.session,1,1,facts), task


class PlannerAdviceBehaviorTests(unittest.TestCase):
    def test_known_straightening_cannot_cross_wall_or_known_gap(self):
        for obstacle in ('wall', 'gap'):
            with self.subTest(obstacle=obstacle):
                fixture = Fixture((x,z) for x in range(-1,8) for z in range(-1,5))
                if obstacle=='wall':fixture.blocks({(2,1,0):STONE})
                else:fixture.air((2,1,0),(2,0,0))
                world,task=worker_case(fixture,(4.5,1.,.5))
                result=search.ExplorationSearchEngine().search(world,task)
                self.assertEqual(result.status,'complete')
                self.assertGreater(len(result.route),2)
                proof,status,missing=search._prove_polyline(world,task.body,
                    tuple(p.position for p in result.prefix_points))
                self.assertIs(status,QueryStatus.FEASIBLE)
                self.assertFalse(missing)
                self.assertEqual(len(proof),len(result.prefix_points)-1)

    def test_margin_strip_catches_obstacle_beside_center_ray(self):
        fixture=Fixture((x,z) for x in range(-1,8) for z in range(-1,5))
        fixture.blocks({(2,1,1):STONE})
        world,task=worker_case(fixture,(4.5,1.,.8),body=(.5,1.,.8))
        result=search.ExplorationSearchEngine().search(world,task)
        self.assertEqual(result.status,'complete')
        self.assertEqual(dict(result.metrics)['normal_path'],'astar')
        self.assertGreater(dict(result.metrics)['astar_calls'],0)

    def test_known_goal_route_has_no_optimistic_part(self):
        fixture=Fixture((x,z) for x in range(6) for z in range(-1,2))
        world,task=worker_case(fixture,(4.5,1.,.5))
        result=search.ExplorationSearchEngine().search(world,task)
        self.assertEqual(result.status,'complete')
        self.assertTrue(result.all_known)
        self.assertEqual(result.prefix_boundary,len(result.legs))
        self.assertEqual(result.prefix_points[-1].position,task.goal_position)
        self.assertFalse(result.questions)

    def test_known_wall_beyond_64_keeps_search_when_body_crosses_old_horizon(self):
        fixture=Fixture((x,z) for x in range(71) for z in range(-1,2))
        fixture.blocks({(65,1,0):STONE})
        decisions=[]
        for x in (.5,1.5,2.5):
            world,task=worker_case(fixture,(100.5,1.,.5),body=(x,1.,.5))
            result=search.ExplorationSearchEngine().search(world,task)
            decisions.append(dict(result.metrics)['normal_path']=='direct')
        self.assertEqual(decisions,[False,False,False])

    def test_unknown_gap_does_not_hide_a_distant_known_island_wall(self):
        fixture=Fixture((x,z) for x in range(5) for z in range(-1,2))
        fixture.blocks({(96,1,0):STONE})
        world,task=worker_case(fixture,(200.5,1.,.5))
        native=search.planner.plan_known_surface_snapshot
        with patch.object(search.planner,'plan_known_surface_snapshot',wraps=native) as plan:
            result=search.ExplorationSearchEngine().search(world,task)
        self.assertEqual(dict(result.metrics)['normal_path'],'astar')
        self.assertEqual(plan.call_count,1)

    def test_open_ray_returns_direct_route_without_search_and_stops_known_at_unknown(self):
        fixture=Fixture((x,z) for x in range(5) for z in range(-1,2))
        world,task=worker_case(fixture,(20.5,1.,.5))
        with patch.object(search.planner,'plan_known_surface_snapshot',side_effect=AssertionError('searched')):
            result=search.ExplorationSearchEngine().search(world,task)
        self.assertEqual(dict(result.metrics)['normal_path'],'direct')
        self.assertLess(result.prefix_points[-1].position[0],5.)
        proof,status,missing=search._prove_polyline(world,task.body,tuple(p.position for p in result.prefix_points))
        self.assertIs(status,QueryStatus.FEASIBLE)
        self.assertEqual(result.route[-1], result.prefix_points[-1])
        self.assertEqual(dict(result.metrics)['continuation'][-1], (20, 1., 0))
        self.assertTrue(result.questions)
        self.assertEqual({p[0] for p,_ in result.questions},{5})

    def test_unknown_body_footprint_keeps_known_part_at_body(self):
        fixture=Fixture([(0,0)])
        fixture.unknown((0,2,0))
        world,task=worker_case(fixture,(10.5,1.,.5))
        result=search.ExplorationSearchEngine().search(world,task)
        self.assertEqual(dict(result.metrics)['normal_path'],'direct')
        self.assertEqual(result.prefix_points,())
        self.assertEqual(result.route[0].position,task.body.position)
        self.assertEqual(result.prefix_boundary,0)
        self.assertTrue(result.start_missing)


if __name__=='__main__':unittest.main()
