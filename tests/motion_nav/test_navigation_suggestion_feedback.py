"""Versioned advice distinguishes rejection, missing information and adoption."""
import unittest
from unittest.mock import patch

from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.online_motion import InputApplicationLedger
from tests.motion_nav import test_navigation_suggested_segment as examples
from tests.motion_nav.test_navigation_session import _ground_anchor


class SuggestionFeedbackTests(unittest.TestCase):
    def session(self):
        helper = examples.SuggestedSegmentTests()
        fixture = helper.fixture()
        session, frame = helper.session(fixture)
        self.addCleanup(session.close)
        session.update_route_advice('destination', 1, route_version=2,
                                    points=examples.POINTS, reaches_destination=False)
        return session, frame

    def advance(self, session, frame):
        session._advance_route_advice(frame, _ground_anchor(frame), InputApplicationLedger())
        return session.route_advice_progress

    def test_blocked_advice_reports_the_goal_revision_and_exact_advice_version(self):
        session, frame = self.session()
        with patch.object(session._ground_navigation, 'prove_route_advice',
                          return_value=((), QueryStatus.BLOCKED, ())):
            progress = self.advance(session, frame)
        self.assertEqual((progress.goal_revision, progress.version), (1, 2))
        self.assertEqual(progress.reason, 'route_advice_not_attachable')
        self.assertIsNone(progress.accepted_version)
        self.assertFalse(session.planning_in_progress)

    def test_missing_information_reports_cells_without_rejection(self):
        session, frame = self.session()
        missing = ((1, 2, 3),)
        with patch.object(session._ground_navigation, 'prove_route_advice',
                          return_value=((), QueryStatus.NEEDS_INFORMATION, missing)):
            progress = self.advance(session, frame)
        self.assertEqual(progress.reason, 'ground_segment_requires_information')
        self.assertEqual(progress.missing_cells, missing)
        self.assertIsNone(progress.accepted_version)
        self.assertFalse(session.planning_in_progress)

    def test_successful_admission_records_the_accepted_version_at_the_boundary(self):
        session, frame = self.session()
        progress = self.advance(session, frame)
        self.assertIsNotNone(session.active_route)
        self.assertEqual(progress.accepted_version, 2)
        self.assertEqual(progress.reason, 'route_advice_extension_required')


if __name__ == '__main__':
    unittest.main()
