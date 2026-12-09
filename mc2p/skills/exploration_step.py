"""Apply one exploration decision without owning navigation or its lifecycle."""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
import time

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, LookV1
from mc2p.contracts.intent_source import (
    ControlFrameProposalV1, OrderedIntentV1, ordered_intent_id,
)
from mc2p.contracts.task import ComparisonOperatorV0, SuccessCriterionV0, TaskIntentV0
from mc2p.motion_nav.navigation_session import NavigationSessionState


_LOOK_STEP_DEGREES = 36.0


@dataclass(frozen=True)
class ExplorationStepResult:
    result: object
    control_path: str


class ExplorationStep:
    def __init__(self, *, task_id, goal_id, clock_ns=time.perf_counter_ns):
        self.task_id = task_id
        self.goal_id = goal_id
        self._clock = clock_ns
        self._look_source = None
        self._look_sequence = 0
        self._control_path = None
        self._advice_destination = None
        self._route_version = 0

    @property
    def look_source(self):
        return self._look_source

    def release(self, navigation):
        self.release_look(navigation)
        navigation.set_parent_air_positions(())

    def release_look(self, navigation):
        if self._look_source is not None:
            runtime = navigation.runtime
            runtime.cancel_source(self._look_source.source_id)
            runtime.unregister_ordered_source(self._look_source)
            self._look_source = None

    def clear_advice(self, navigation):
        if navigation.goal is None or navigation.goal_revision is None:
            return
        identity = navigation.session.report.session_id, navigation.goal_revision
        if self._advice_destination != identity:
            self._advice_destination = identity
            self._route_version = 0
        if navigation.update_route_advice(
            self.goal_id, navigation.goal_revision,
            route_version=self._route_version + 1,
            points=(),
            reaches_destination=False,
        ):
            self._route_version += 1

    @staticmethod
    def request_air(navigation, decisions, frame, view, forward_missing=()):
        runtime = navigation.runtime
        requested = decisions.request_air(
            frame, view, forward_missing, observation=runtime.observation,
            air_request=lambda *args, **kwargs:
                runtime.navigation_observation_adapter.air_request(*args, **kwargs))
        navigation.set_parent_air_positions(requested)

    @staticmethod
    def look_target(navigation, decisions, cells, *, target=None):
        return decisions.look_target(
            cells, observation=navigation.runtime.observation, target=target)

    def tick(self, navigation, decisions, decision, frame, tick, profile,
             owner_deadline_ns, *, next_revision, request_air=None,
             look_target=None, control=None):
        if navigation.goal != decisions.goal and decisions.destination_ready(tick):
            if navigation.replace_goal(
                    self.goal_id, next_revision(), decisions.goal, self._clock()):
                decisions.destination_submitted(frame, tick)
        submission = decision.submission
        if submission is not None and navigation.goal == submission.goal:
            identity = navigation.session.report.session_id, navigation.goal_revision
            if self._advice_destination != identity:
                self._advice_destination = identity
                self._route_version = 0
            if navigation.update_route_advice(
                    self.goal_id, navigation.goal_revision,
                    route_version=self._route_version + 1,
                    points=submission.suggested_points,
                    reaches_destination=submission.reaches_destination,
                    scope_columns=submission.scope_columns,
                    strict_legs=submission.strict_legs,
                    traversal_groups=submission.traversal_groups,
                    **({} if submission.endpoint_half_width is None else
                       {'endpoint_half_width': submission.endpoint_half_width}),
            ):
                self._route_version += 1
                decisions.submitted(frame, tick, submission)
        goal_missing = decisions.goal_missing(frame)
        missing = tuple(dict.fromkeys((
            *decision.forward_missing,
            *navigation.session.ground_progress.local_missing)))
        # The standalone driver's existing instrumentation hooks remain at the
        # same points; approach uses the shared operations directly.
        if request_air is None:
            self.request_air(navigation, decisions, frame, decisions.view, missing)
        else:
            request_air(frame, decisions.view, missing)
        cells, target = decisions.look_request(frame, goal_missing, missing)
        aim = (self.look_target(navigation, decisions, cells, target=target)
               if look_target is None else look_target(cells, target=target))
        if control is None:
            return self.control(navigation, profile, owner_deadline_ns, aim)
        self._control_path = None
        result = control(profile, owner_deadline_ns, aim)
        return ExplorationStepResult(result, self._control_path)

    def _look_envelope(self, navigation, aim, deadline):
        runtime = navigation.runtime
        observation = runtime.observation
        own = observation.self_state.value
        if aim is None or own is None or own.eye_height_blocks is None:
            return None
        if self._look_source is None:
            self._look_source = runtime.register_ordered_source("exploration-look")
            self._look_sequence = 0
        self._look_sequence += 1
        dx, dy, dz = (aim[0] - own.position.x,
                      aim[1] - own.position.y - own.eye_height_blocks,
                      aim[2] - own.position.z)
        yaw = math.degrees(math.atan2(-dx, dz))
        pitch = -math.degrees(math.atan2(dy, math.hypot(dx, dz)))
        yaw_delta = (yaw - own.yaw_degrees + 180.) % 360. - 180.
        clip = lambda value: max(-_LOOK_STEP_DEGREES, min(_LOOK_STEP_DEGREES, value))
        source = self._look_source
        return OrderedIntentV1(source, self._look_sequence, ActionIntentV1(
            ordered_intent_id(source, self._look_sequence), source.source_id,
            observation.episode_id, observation.sequence_id, ActionPriorityV0.TASK,
            self._clock(), deadline,
            look=LookV1(clip(yaw_delta), clip(pitch - own.pitch_degrees)), valid_for_ticks=1))

    def _result(self, result, path):
        self._control_path = path
        return ExplorationStepResult(result, path)

    def control(self, navigation, profile, owner_deadline_ns, aim, *, before_control=None):
        session = navigation.session
        if (session.current_action_requires_route_look()
                or session.report.state is NavigationSessionState.NEEDS_INFORMATION):
            self.release_look(navigation)
            return self._result(navigation.tick(profile, owner_deadline_ns), 'route_look')
        deadline = min(owner_deadline_ns, self._clock() + 500_000_000)
        envelope = self._look_envelope(navigation, aim, deadline)
        if envelope is None:
            self.release_look(navigation)
            return self._result(navigation.tick(profile, owner_deadline_ns), 'no_look')
        proposals = navigation.prepare_proposals(
            deadline, conditioned_look=envelope, conditioned_look_priority="preferred")
        if (not navigation.prepared_proposal.caller_look_accepted
                or session.current_action_requires_route_look()):
            self.release_look(navigation)
            return self._result(navigation.advance_prepared(profile, proposals=proposals),
                                'prepared_route')
        if before_control is not None:
            before_control()
        task = TaskIntentV0(
            self.task_id, "exploration",
            json.dumps({"goal_id": self.goal_id, "goal_revision": navigation.goal_revision},
                       sort_keys=True, separators=(",", ":")),
            (SuccessCriterionV0("target_reached", ComparisonOperatorV0.EQUAL, 1, "boolean"),),
            100, deadline, True, .5,
        )
        try:
            result = navigation.runtime.control_frame(
                task, profile, deadline,
                proposals=(ControlFrameProposalV1((envelope,)), *proposals))
        except BaseException:
            if navigation.has_prepared_frame:
                navigation.discard_prepared()
            raise
        navigation.adopt_result(result)
        return self._result(result, 'conditioned_look')
