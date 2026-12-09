"""Lazy D149 tracking must choose the same control as complete enumeration."""
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteConfig, FixedRouteController, RiskTieredTrackingConfig, RoutePoint,
    _Candidate, _MOVEMENTS,
)
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.ground_route_execution import GroundCompletionRegion, GroundRouteExecutionContract
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.world_model import Aabb, WorldQueryCache
from tests.motion_nav.test_fixed_route_walk import FlatFixture, profile


class CompleteController(FixedRouteController):
    """The frozen abc reference: nine evaluations in original input order."""

    def _ranked_tracking_candidates(self, frame, body, target, query_cache,
                                    *, deceleration_state=None, **kwargs):
        rollouts = [self._prepare_candidate_rollout(body, movement, target, braking=False)
                    for movement in _MOVEMENTS]
        candidates = [self._evaluate_candidate(frame, body, rollout.movement, target,
                      braking=False, query_cache=query_cache, rollout=rollout)
                      for rollout in rollouts]
        return (self._verify_walking_deceleration(frame, deceleration_state, candidates)
                if deceleration_state is not None else candidates)


class LazyTrackingTests(unittest.TestCase):
    def controller(self, cls=FixedRouteController, *, body=None, points=None,
                   config=FixedRouteConfig()):
        fixture = FlatFixture()
        body = body or PlanarBodyState(.5, .5, 0., 0., 0.)
        points = points or (RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 8.5))
        controller = cls(profile(), config)
        frame = fixture.frame(0, body)
        controller.start(FixedRoute("lazy-test", points,
            risk_tiered_tracking=RiskTieredTrackingConfig(True, True, True, True)), frame)
        return controller, fixture, body

    def test_open_ground_matches_complete_input_with_fewer_validations(self):
        choices = []
        counts = []
        for cls in (CompleteController, FixedRouteController):
            controller, fixture, body = self.controller(cls)
            with patch.object(controller, "_evaluate_candidate",
                              wraps=controller._evaluate_candidate) as evaluations:
                decision = controller.decide(fixture.frame(1, body))
            choices.append((decision.movement, decision.state, decision.reason,
                            controller._progress))
            counts.append(evaluations.call_count)
        self.assertEqual(choices[0], choices[1])
        self.assertLess(counts[1], counts[0])

    def test_corner_ignores_lower_scored_neutral_and_unqualified_controls(self):
        points = (RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 2.5), RoutePoint(6.5, 1., 2.5))
        body = PlanarBodyState(.5, 1.6, 0., 2., 0.)
        decisions = []
        wanted = MovementV1(forward=1, strafe=-1)
        for cls in (CompleteController, FixedRouteController):
            controller, fixture, _ = self.controller(cls, body=body, points=points,
                config=FixedRouteConfig(corner_speed_blocks_per_second=1.20))
            original_prepare = controller._prepare_candidate_rollout

            def prepare(body, movement, target, *, braking):
                rollout = original_prepare(body, movement, target, braking=braking)
                score = (0. if movement == MovementV1() else
                         1. if movement == MovementV1(forward=-1) else
                         2. if movement == wanted else 20.)
                return replace(rollout, base_score=score, progress_gain=.1)

            def evaluate(frame, body, movement, target, *, braking, **kwargs):
                rollout = prepare(body, movement, target, braking=braking)
                return _Candidate(movement, rollout.base_score, (), False, False, .1,
                                  relaxed_eligible=movement != MovementV1(forward=-1))

            with patch.object(controller, "_prepare_candidate_rollout", side_effect=prepare), \
                 patch.object(controller, "_evaluate_candidate", side_effect=evaluate), \
                 patch.object(controller, "_lookahead_tracking_score",
                              side_effect=lambda body, rollout: (rollout.base_score, .1), create=True):
                decisions.append(controller.decide(fixture.frame(1, body)))
        self.assertEqual(decisions[0].movement, wanted)
        self.assertEqual(decisions[1].movement, decisions[0].movement)

    def test_equal_strict_and_forward_scores_preserve_original_input_order(self):
        selected = []
        for cls in (CompleteController, FixedRouteController):
            controller, fixture, body = self.controller(cls)
            original_prepare = controller._prepare_candidate_rollout

            def prepare(body, movement, target, *, braking):
                return replace(original_prepare(body, movement, target, braking=braking),
                               base_score=1., progress_gain=.1)

            def evaluate(frame, body, movement, target, **kwargs):
                return _Candidate(movement, 1., (), False, False, .1, relaxed_eligible=True)

            with patch.object(controller, "_prepare_candidate_rollout", side_effect=prepare), \
                 patch.object(controller, "_evaluate_candidate", side_effect=evaluate), \
                 patch.object(controller, "_lookahead_tracking_score", return_value=(1., .1)):
                selected.append(controller.decide(fixture.frame(1, body)).movement)
        self.assertEqual(selected, [MovementV1(forward=-1, strafe=-1)] * 2)

    def test_deceleration_rejection_cannot_prune_the_next_feasible_input(self):
        selected = []
        wanted = MovementV1(forward=1, strafe=-1)
        for cls in (CompleteController, FixedRouteController):
            controller, fixture, body = self.controller(cls)
            frame = fixture.frame(1, body)
            original_prepare = controller._prepare_candidate_rollout

            def prepare(body, movement, target, *, braking):
                score = (0. if movement == MovementV1() else 1. if movement == wanted else 20.)
                return replace(original_prepare(body, movement, target, braking=braking),
                               base_score=score, progress_gain=.1)

            def evaluate(frame, body, movement, target, *, braking, rollout=None, **kwargs):
                return _Candidate(movement, rollout.base_score, (), False, False, .1,
                                  relaxed_eligible=True)

            def verify(frame, state, candidates):
                return [replace(c, blocked=c.movement == MovementV1()) for c in candidates]

            with patch.object(controller, "_prepare_candidate_rollout", side_effect=prepare), \
                 patch.object(controller, "_evaluate_candidate", side_effect=evaluate), \
                 patch.object(controller, "_verify_walking_deceleration", side_effect=verify), \
                 patch.object(controller, "_lookahead_tracking_score",
                              side_effect=lambda body, rollout: (rollout.base_score, .1), create=True):
                candidates = controller._ranked_tracking_candidates(frame, body, (.5, 3.),
                    WorldQueryCache(frame.world), deceleration_state=object())
            selected.append(min((c for c in candidates if not c.blocked),
                                key=controller._candidate_key).movement)
        self.assertEqual(selected, [wanted, wanted])

    def test_sync_approach_uses_only_advancing_candidates_as_pruning_winners(self):
        selected = []
        wanted = MovementV1(forward=1, strafe=-1)
        for cls in (CompleteController, FixedRouteController):
            controller, fixture, body = self.controller(cls)
            frame = fixture.frame(1, body)
            original_prepare = controller._prepare_candidate_rollout

            def prepare(body, movement, target, *, braking):
                score = 0. if movement == MovementV1() else 2. if movement == wanted else 20.
                return replace(original_prepare(body, movement, target, braking=braking),
                               base_score=score, progress_gain=.1)

            def evaluate(frame, body, movement, target, *, rollout=None, **kwargs):
                return _Candidate(movement, rollout.base_score, (), False, False, .1,
                                  relaxed_eligible=True)

            with patch.object(controller, "_prepare_candidate_rollout", side_effect=prepare), \
                 patch.object(controller, "_evaluate_candidate", side_effect=evaluate), \
                 patch.object(controller, "_sync_takeoff_approach_active", return_value=True), \
                 patch.object(controller, "_sync_takeoff_advances",
                              side_effect=lambda candidate, body, target: candidate.movement == wanted), \
                 patch.object(controller, "_lookahead_tracking_score",
                              side_effect=lambda body, rollout: (rollout.base_score, .1)):
                candidates = controller._ranked_tracking_candidates(frame, body, (.5, 3.),
                    WorldQueryCache(frame.world))
            advancing = [c for c in candidates if c.movement == wanted]
            self.assertTrue(advancing)
            selected.append(min(advancing, key=controller._candidate_key).movement)
        self.assertEqual(selected, [wanted, wanted])

    def test_completion_replay_can_beat_winner_despite_a_higher_geometric_bound(self):
        selected = []
        calls = []
        wanted = MovementV1(forward=1)
        for cls in (CompleteController, FixedRouteController):
            controller, fixture, body = self.controller(cls)
            frame = fixture.frame(1, body)
            region = GroundCompletionRegion(Aabb(.3, .9, 8.4, .7, 1.1, 8.6),
                (.5, 1., 8.5), 1., (0, 8, 1, 0), ())
            controller._route = replace(controller._route,
                execution_contract=GroundRouteExecutionContract.for_completion(
                    region, (), controller.profile.profile_id))
            original_prepare = controller._prepare_candidate_rollout

            def prepare(body, movement, target, *, braking):
                return replace(original_prepare(body, movement, target, braking=braking),
                               base_score=5. if movement == MovementV1() else 10., progress_gain=.1)

            def evaluate(frame, body, movement, target, *, rollout=None, **kwargs):
                return _Candidate(movement, 5. if movement == MovementV1() else float("inf"),
                    (), movement != MovementV1(), False, .1,
                    full_replay_eligible=movement == wanted, relaxed_eligible=movement == MovementV1())

            trajectory = tuple(SimpleNamespace(position=(.5, 1., z), horizontal_collision=False)
                               for z in (.5, .65, .8))
            replay_result = SimpleNamespace(status=QueryStatus.FEASIBLE, tracking_end=trajectory[-1],
                trajectory=trajectory, minimum_support=1., physics_steps=2)
            with patch.object(controller, "_prepare_candidate_rollout", side_effect=prepare), \
                 patch.object(controller, "_evaluate_candidate", side_effect=evaluate), \
                 patch.object(controller, "_lookahead_tracking_score",
                              side_effect=lambda body, rollout: (rollout.base_score, .1)), \
                 patch("mc2p.motion_nav.fixed_route.ground_route_state_matches", return_value=True), \
                 patch("mc2p.motion_nav.fixed_route.verified_ground_route_candidate",
                       return_value=replay_result) as replay:
                candidates = controller._ranked_tracking_candidates(frame, body, (.5, 3.),
                    WorldQueryCache(frame.world), replay_state=object())
                candidates = controller._replay_rejected_candidates(candidates, frame, body,
                    (.5, 3.), object(), WorldQueryCache(frame.world))
                calls.append(replay.call_count)
            selected.append(min((c for c in candidates if not c.blocked),
                                key=controller._candidate_key).movement)
        self.assertEqual(selected, [wanted, wanted])
        self.assertEqual(calls, [1, 1])

    def test_lookahead_progress_is_checked_when_strict_progress_is_zero(self):
        # The reference chooses a progressing control after neutral stalls.
        # Strict projection is deliberately stuck at the preceding corner.
        selected = []
        wanted = MovementV1(forward=1)
        for cls in (CompleteController, FixedRouteController):
            controller, fixture, body = self.controller(cls, body=PlanarBodyState(.5, .5, 0., 2., 0.))
            region = GroundCompletionRegion(Aabb(.3, .9, 8.4, .7, 1.1, 8.6),
                (.5, 1., 8.5), 1., (0, 8, 1, 0), ())
            controller._route = replace(controller._route,
                execution_contract=GroundRouteExecutionContract.for_completion(
                    region, (), controller.profile.profile_id))
            original_prepare = controller._prepare_candidate_rollout

            def prepare(body, movement, target, *, braking):
                score = 0. if movement == MovementV1() else 10.
                return replace(original_prepare(body, movement, target, braking=braking),
                               base_score=score, progress_gain=0., raw_progress_gain=0.)

            def evaluate(frame, body, movement, target, *, braking, **kwargs):
                gain = (.006 if movement == wanted else .004 if movement == MovementV1() else 0.)
                return _Candidate(movement, 0. if movement == MovementV1() else 10.,
                    (), False, False, gain, relaxed_eligible=True)

            with patch.object(controller, "_prepare_candidate_rollout", side_effect=prepare), \
                 patch.object(controller, "_evaluate_candidate", side_effect=evaluate), \
                 patch.object(controller, "_lookahead_tracking_score",
                    side_effect=lambda body, rollout: (rollout.base_score,
                        .006 if rollout.movement == wanted else
                        .004 if rollout.movement == MovementV1() else 0.), create=True):
                selected.append(controller.decide(fixture.frame(1, body)).movement)
        self.assertEqual(selected, [wanted, wanted])


if __name__ == "__main__":
    unittest.main()
