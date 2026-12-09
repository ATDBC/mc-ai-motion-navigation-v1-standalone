"""Observations used to distinguish checkpoint submission and body takeover."""
from types import SimpleNamespace
import unittest

from tests.sim.explore_runner import _body_route_snapshot


class BodyRouteSnapshotTests(unittest.TestCase):
    def test_pending_route_is_not_reported_as_body_takeover(self):
        session = SimpleNamespace(body_route_snapshot=None,
                                  active_route=SimpleNamespace(goal_revision=4))
        self.assertIsNone(_body_route_snapshot(session))

    def test_body_owned_request_and_revision_are_retained(self):
        route = SimpleNamespace(route_id="body-route", route_revision=2,
            source_request_id="request-3", goal_id="goal", goal_revision=3,
            fixed_route_length_blocks=8.0, connection_length_blocks=.25)
        session = SimpleNamespace(body_route_snapshot=route,
                                  active_route=SimpleNamespace(goal_revision=4))
        self.assertEqual(_body_route_snapshot(session), dict(
            route_id="body-route", route_revision=2, source_request_id="request-3",
            goal_id="goal", goal_revision=3, fixed_route_length_blocks=8.0,
            connection_length_blocks=.25))


class LegacyNeedBasisTests(unittest.TestCase):
    def test_current_gate_requires_strict_lead_and_no_selected_successor(self):
        from tests.sim.explore_runner import _legacy_need_reason

        self.assertEqual(_legacy_need_reason(None, 5, 3.5), 'no_executable_prefix')
        self.assertIsNone(_legacy_need_reason(5, 5, 4.))
        self.assertEqual(_legacy_need_reason(5, 5, 3.5), 'checkpoint_lead')
        self.assertIsNone(_legacy_need_reason(6, 5, 3.5))

    def test_after_tick_uses_input_only_when_gate_was_already_short(self):
        from tests.sim.explore_runner import _legacy_after_tick_start

        self.assertEqual(_legacy_after_tick_start('checkpoint_lead', (4, 100), (5, 160), 4.0),
                         (5, 160))
        self.assertEqual(_legacy_after_tick_start('checkpoint_lead', (4, 100), (5, 160), 3.9),
                         (4, 100))
        self.assertEqual(_legacy_after_tick_start('no_executable_prefix', (4, 100), (5, 160), 8.),
                         (4, 100))


if __name__ == "__main__":
    unittest.main()
