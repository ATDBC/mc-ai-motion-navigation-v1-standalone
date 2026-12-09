"""Pure observation of T187c no-forward-control decisions.

The wrapper reads the already-created decide() locals only for the requested
failure. It never evaluates, ranks, replaces or mutates a motion candidate.
Use ``with capture_candidates() as probe: ...`` and attach ``probe.take()`` to
individual trace frames. ``probe.samples`` retains all captured failures.
"""
from __future__ import annotations

from contextlib import contextmanager
from dataclasses import fields, is_dataclass
from enum import Enum
import inspect
import math
from pathlib import Path
import sys
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from mc2p.motion_nav.fixed_route import FixedRouteController


REASON = 'fixed_route_has_no_forward_control'


def _plain(value):
    if value is None or isinstance(value, (str, bool, int)):
        return value
    if isinstance(value, Enum):
        return value.value
    if isinstance(value, float):
        return value if math.isfinite(value) else str(value)
    if is_dataclass(value):
        return {field.name: _plain(getattr(value, field.name)) for field in fields(value)}
    if isinstance(value, dict):
        return {str(k): _plain(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [_plain(v) for v in value]
    if hasattr(value, 'as_tuple'):
        return _plain(value.as_tuple())
    raise TypeError(f'unhandled telemetry value: {type(value).__name__}')


def _candidate(value):
    row = _plain(value)
    row['feasible'] = not value.blocked and not value.unsupported and not value.missing
    row['advancing_over_005'] = value.progress_gain > .005
    row['rejection_flags'] = [name for name, present in (
        ('blocked', value.blocked), ('unsupported', value.unsupported),
        ('missing_information', bool(value.missing))) if present]
    return row


def _snapshot(controller, caller):
    local = caller.f_locals
    frame = local['frame']
    body = frame.body
    candidates = local['candidates']
    feasible = local['feasible']
    selected = local['selected']
    geometry = controller._geometry
    completion = local.get('completion')
    # Snapshot the exact list after the final ranking/replay/fallback pass.
    # Indices identify selected and feasible without conflating equal values.
    return dict(
        reason=REASON,
        observed_movement_tick=body.movement_tick_id,
        observation_sequence_id=body.sequence_id,
        source_file='mc2p/motion_nav/fixed_route.py',
        source_line=caller.f_lineno,
        position=_plain(body.position),
        velocity_blocks_per_second=_plain(body.velocity_blocks_per_second),
        horizontal_speed_blocks_per_second=local.get('speed'),
        yaw_radians=body.yaw_radians,
        yaw_degrees=math.degrees(body.yaw_radians),
        pitch_radians=body.pitch_radians,
        is_on_ground=body.is_on_ground,
        horizontal_collision=body.horizontal_collision,
        planar_body=_plain(local['body']),
        route_id=controller._route.route_id,
        route_endpoint=_plain(geometry.goal),
        route_points=_plain(controller._route.points),
        completion_region=_plain(completion),
        target=_plain(local.get('target')),
        route_progress=controller._progress,
        route_total_length=geometry.total_length,
        at_goal=local.get('at_goal'),
        stopped_speed_blocks_per_second=controller.config.stopped_speed_blocks_per_second,
        candidates=[_candidate(candidate) for candidate in candidates],
        feasible_candidate_indices=[i for i, candidate in enumerate(candidates)
                                    if any(candidate is found for found in feasible)],
        selected_candidate_index=next((i for i, candidate in enumerate(candidates)
                                       if candidate is selected), None),
        selected=_candidate(selected),
        deferred_candidates=[_candidate(candidate) for candidate in local.get('deferred', ())],
        advancing_candidates=[_candidate(candidate) for candidate in local.get('advancing', ())],
    )


class CandidateProbe:
    def __init__(self):
        self.samples = []
        self._pending = []

    def take(self):
        """Return only newly observed failures; safe to call once per trace frame."""
        pending = self._pending
        self._pending = []
        return pending


@contextmanager
def capture_candidates():
    probe = CandidateProbe()
    original = FixedRouteController._decision

    def observed(controller, started, movement, reason, *args, **kwargs):
        # Let the original method produce the exact normal return value first.
        result = original(controller, started, movement, reason, *args, **kwargs)
        if reason == REASON:
            caller = inspect.currentframe().f_back
            try:
                sample = _snapshot(controller, caller)
            finally:
                del caller
            probe.samples.append(sample)
            probe._pending.append(sample)
        return result

    with patch.object(FixedRouteController, '_decision', observed):
        yield probe


def _self_check():
    """Check transparent return/restore and exact candidate capture without I/O."""
    from types import SimpleNamespace
    from mc2p.contracts.action_v1 import MovementV1
    from mc2p.motion_nav.fixed_route import _Candidate, RoutePoint
    from mc2p.motion_nav.ground_motion import PlanarBodyState

    calls = []
    returned = object()
    def original(controller, started, movement, reason, *args, **kwargs):
        calls.append((controller, started, movement, reason, args, kwargs))
        return returned
    method_before = FixedRouteController._decision
    config = SimpleNamespace(stopped_speed_blocks_per_second=.1)
    geometry = SimpleNamespace(goal=RoutePoint(.5, 64., 5.5), total_length=4.)
    controller = SimpleNamespace(_geometry=geometry, config=config, _progress=3.9,
        _route=SimpleNamespace(route_id='check-route', points=(RoutePoint(.5,64.,1.5), geometry.goal)))
    observed_body = SimpleNamespace(movement_tick_id=12, sequence_id=13,
        position=(.5,64.,5.2), velocity_blocks_per_second=(0.,0.,.01),
        yaw_radians=.1, pitch_radians=.2, is_on_ground=True, horizontal_collision=False)

    def decide():
        frame = SimpleNamespace(body=observed_body)
        body = PlanarBodyState(.5, 5.2, 0., .01, .1)
        speed = .01
        at_goal = False
        completion = None
        target = (.5, 5.5)
        neutral = _Candidate(MovementV1(), 1., (), False, False, .001)
        missing = _Candidate(MovementV1(forward=1), .5, ((0,64,6),), False, False, .003)
        blocked = _Candidate(MovementV1(strafe=1), 2., (), True, False, -.01)
        candidates = [neutral, missing, blocked]
        feasible = [neutral]
        selected = neutral
        deferred = []
        advancing = []
        return FixedRouteController._decision(controller, 7, MovementV1(), REASON)

    with patch.object(FixedRouteController, '_decision', original):
        with capture_candidates() as probe:
            assert decide() is returned
            sample = probe.take()[0]
            assert sample['observed_movement_tick'] == 12
            assert sample['selected_candidate_index'] == 0
            assert sample['feasible_candidate_indices'] == [0]
            assert sample['candidates'][1]['missing'] == [[0,64,6]]
            assert sample['candidates'][2]['blocked'] is True
            assert sample['route_endpoint'] == dict(x=.5,y=64.,z=5.5)
            assert len(probe.samples) == 1 and probe.take() == []
            assert FixedRouteController._decision(None, 8, MovementV1(), 'tracking_fixed_route') is returned
            assert len(probe.samples) == 1 and probe.take() == []
        assert FixedRouteController._decision is original
    assert FixedRouteController._decision is method_before and len(calls) == 2
    print('candidate telemetry self-check passed')


if __name__ == '__main__':
    _self_check()
