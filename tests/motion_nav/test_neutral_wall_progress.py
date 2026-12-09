"""Zero-input coasting must not hide a safe, wall-penalized advance."""
from types import SimpleNamespace
from unittest.mock import patch
import unittest

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteController, RoutePoint, _Candidate
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.world_model import WorldQueryCache
from tests.motion_nav.test_fixed_route_walk import FlatFixture, profile


class NeutralWallProgressTests(unittest.TestCase):
    def setup_controller(self):
        fixture=FlatFixture(); body=PlanarBodyState(.5,1.5,0.,1.,0.)
        frame=fixture.frame(1,body)
        controller=FixedRouteController(profile())
        controller.start(FixedRoute('neutral-wall',(RoutePoint(.5,1.,.5),RoutePoint(.5,1.,12.5))),frame)
        return controller,frame,body

    def test_safe_advance_replaces_zero_input_even_while_body_coasts(self):
        controller,frame,_=self.setup_controller()
        neutral=_Candidate(MovementV1(),2.,(),False,False,.2)
        advance=_Candidate(MovementV1(forward=1),5.,(),False,False,.3,wall_score=4.)
        with patch.object(controller,'_ranked_tracking_candidates',return_value=[neutral,advance]):
            result=controller.decide(frame)
        self.assertEqual(result.movement,advance.movement)

    def test_replacement_keeps_safety_and_score_conditions(self):
        for kwargs in (dict(blocked=True),dict(unsupported=True),dict(missing=((0,1,2),)),dict(wall_score=1.)):
            with self.subTest(kwargs=kwargs):
                controller,frame,_=self.setup_controller()
                neutral=_Candidate(MovementV1(),2.,(),False,False,.2)
                values=dict(movement=MovementV1(forward=1),score=5.,missing=(),blocked=False,
                            unsupported=False,progress_gain=.3,wall_score=4.)
                values.update(kwargs)
                with patch.object(controller,'_ranked_tracking_candidates',return_value=[neutral,_Candidate(**values)]):
                    result=controller.decide(frame)
                self.assertEqual(result.movement,MovementV1())

    def ranked(self, moving_wins):
        controller,frame,body=self.setup_controller()
        neutral,forward=MovementV1(),MovementV1(forward=1)
        winner=forward if moving_wins else neutral
        def rollout(body,movement,target,**kwargs):
            score=0. if movement==winner else 5. if movement in (neutral,forward) else 100.
            gain=.2 if movement==neutral else .1 if movement==forward else 0.
            return SimpleNamespace(movement=movement,base_score=score,progress_gain=gain)
        def evaluate(frame,body,movement,target,**kwargs):
            r=kwargs['rollout']
            return _Candidate(movement,r.base_score,(),False,False,r.progress_gain,
                wall_score=6. if movement==forward and not moving_wins else 0.)
        with patch.object(controller,'_prepare_candidate_rollout',side_effect=rollout), \
                patch.object(controller,'_evaluate_candidate',side_effect=evaluate) as checked:
            candidates=controller._ranked_tracking_candidates(frame,body,(.5,3.),WorldQueryCache(frame.world))
        return candidates,checked.call_count

    def test_lazy_selection_keeps_advancing_alternative_to_coasting_neutral(self):
        candidates,count=self.ranked(False)
        self.assertIn(MovementV1(forward=1),[c.movement for c in candidates])
        self.assertLessEqual(count,9)
        self.assertEqual(len({c.movement for c in candidates}),len(candidates))

    def test_nonzero_winner_retains_single_candidate_fast_path(self):
        candidates,count=self.ranked(True)
        self.assertEqual(count,1)
        self.assertEqual([c.movement for c in candidates],[MovementV1(forward=1)])
