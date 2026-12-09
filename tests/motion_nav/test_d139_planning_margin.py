"""D139：显式比较首轮水平余量，并保留失败后扩大范围的行为。"""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.planning_coordinator import PlanningCoordinator
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from scripts.d138_continuity_fabric_runtime import ROOT
from tests.motion_nav.test_d138_planning_scope_expansion import _course_scenario, _run_with_scopes


class D139PlanningMarginTests(unittest.TestCase):
    def test_margin_two_expands_horizontal_bounds_without_changing_height_or_fallback(self):
        profiles = NavigationSessionProfiles.load(ROOT / 'config/motion-navigation')
        owner = SimpleNamespace(capabilities=profiles, _planning_scope_expanded=False,
                                _planning_margin=1)
        owner._route_bounds = lambda request: PlanningCoordinator._route_bounds(owner, request)
        request = SimpleNamespace(start=SurfaceNodeId(-2, 0, 64, 0),
                                  goal=SurfaceNodeId(3, 8, 67, 0), cost_recipe=None,
                                  scope_columns=None)
        one = PlanningCoordinator._bounds(owner, request)
        owner._planning_margin = 2
        two = PlanningCoordinator._bounds(owner, request)
        self.assertEqual((two.min_x, two.max_x, two.min_z, two.max_z), (-4, 5, -2, 10))
        self.assertEqual((two.min_feet_y, two.max_feet_y, two.extra_top_clearance_cells),
                         (one.min_feet_y, one.max_feet_y, one.extra_top_clearance_cells))
        owner._planning_scope_expanded = True
        expanded_two = PlanningCoordinator._bounds(owner, request)
        owner._planning_margin = 1
        self.assertEqual(PlanningCoordinator._bounds(owner, request), expanded_two)
        self.assertEqual((expanded_two.min_x, expanded_two.max_x), (-10, 11))

    def test_switchback_with_two_cell_margin_needs_no_scope_retry(self):
        original = PlanningCoordinator._bounds

        def bounds(owner, request):
            owner._planning_margin = 2
            return original(owner, request)

        with patch.object(PlanningCoordinator, '_bounds', bounds):
            result, scopes = _run_with_scopes(_course_scenario('hill-switchback'))
        self.assertEqual((result.outcome, result.reason), ('success', 'goal_state_satisfied'))
        self.assertEqual([margin for margin, _ in scopes], [2])
        self.assertEqual(result.damage, 0.)


if __name__ == '__main__':
    unittest.main()
