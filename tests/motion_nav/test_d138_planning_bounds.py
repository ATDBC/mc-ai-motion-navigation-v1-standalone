"""D138 表面规划不把动作范围之外的高度关系记作不支持。"""
import unittest
from unittest.mock import patch

from mc2p.motion_nav import known_map_planner
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.runner import Scenario, run


class D138PlanningBoundsTests(unittest.TestCase):
    def test_height_relations_do_not_mark_surface_planning_unsupported(self):
        original_candidate = known_map_planner._surface_candidate
        for name in ("steps-up", "hill-pyramid"):
            with self.subTest(course=name):
                graphs = []

                def record_candidate(request, graph, *args, **kwargs):
                    graphs.append(graph)
                    return original_candidate(request, graph, *args, **kwargs)

                course = next(course for course in all_courses() if course.name == name)
                with patch.object(known_map_planner, "_surface_candidate", record_candidate):
                    run(Scenario(
                        course.name, course_scene(course), course.start, course.goal,
                        yaw_degrees=course.yaw_degrees, max_ticks=5,
                    ))
                self.assertTrue(graphs, "the first surface planning job must finish")
                self.assertFalse(graphs[0].has_unsupported)


if __name__ == "__main__":
    unittest.main()
