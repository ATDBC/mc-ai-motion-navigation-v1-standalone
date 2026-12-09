"""The single per-frame composition point for entity tasks (D170 §3.5).

Order: knockback check -> (recovery owns the body) or Reach prepares with the
arbitrated look -> optional strike proposals -> one ``control_frame`` ->
everyone adopts, or everyone discards on error.
"""
from __future__ import annotations

from typing import Callable, Iterable, Protocol

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.intent_source import ControlFrameProposalV1
from mc2p.motion_nav.external_motion import ExternalMotionEventV1
from mc2p.runtime.player_runtime_v1 import RuntimeStateV1, RuntimeStepResultV1
from mc2p.skills.gaze_arbiter import GazeArbiter
from mc2p.skills.reach import ExternalMotionOutcome, Reach


class FrameContributor(Protocol):
    """A skill part that adds proposals to Reach's frame (the strike driver, D170 step 2)."""

    def prepare(self, look_accepted: bool, deadline_ns: int) -> tuple[ControlFrameProposalV1, ...]: ...
    def adopt(self, result: RuntimeStepResultV1) -> None: ...
    def discard(self) -> None: ...


class EntityFrame:
    def __init__(self, reach: Reach, gaze: GazeArbiter) -> None:
        self.reach = reach
        self.gaze = gaze
        self.frames = 0
        self.recovery_frames = 0
        self.idle_frames = 0

    def _release_gaze(self) -> tuple[str, ...]:
        return self.gaze.release(self.reach.runtime)

    def _interaction_step(self, profile, owner_deadline_ns, target_revision, handoff, on_event):
        """A terrain interaction owns the body this frame (D170 §3.5 exception 3)."""
        reach = self.reach
        self._release_gaze()
        result = reach.tick_interaction(profile, owner_deadline_ns)
        if reach.runtime.state is RuntimeStateV1.READY:
            reach.observe_external_motion(
                task_deadline_ns=owner_deadline_ns, target_revision=target_revision,
                before_handoff=handoff, on_event=on_event)
        return result

    def step(self, profile: BehaviorProfileV0, owner_deadline_ns: int, *,
             contributor: FrameContributor | None = None,
             target_revision: int = 0,
             before_handoff: Callable[[], Iterable[str]] | None = None,
             on_event: Callable[[ExternalMotionEventV1], None] | None = None,
             after_recovery_step: Callable[[], None] | None = None,
             defer_motion_check: bool = False) -> RuntimeStepResultV1 | None:
        reach = self.reach
        runtime = reach.runtime
        if runtime.state is not RuntimeStateV1.READY:
            navigation = reach.navigation
            if navigation.source is not None and not navigation.has_prepared_frame:
                return navigation.tick(profile, owner_deadline_ns)
            return None
        handoff = self._release_gaze if before_handoff is None else before_handoff
        outcome = reach.observe_external_motion(
            task_deadline_ns=owner_deadline_ns, target_revision=target_revision,
            before_handoff=handoff, on_event=on_event)
        if outcome is ExternalMotionOutcome.RECOVERY_STARTED or reach.recovery_driver is not None:
            self._release_gaze()
            self.recovery_frames += 1
            return reach.tick_external_recovery(
                profile, owner_deadline_ns, after_step=after_recovery_step).result
        if reach.interaction_active:
            return self._interaction_step(profile, owner_deadline_ns, target_revision, handoff, on_event)
        if reach.needs_transport_completion:
            return reach.navigation.tick(profile, owner_deadline_ns)
        prepared = reach.prepare(profile, owner_deadline_ns, self.gaze)
        if reach.interaction_active:
            return self._interaction_step(profile, owner_deadline_ns, target_revision, handoff, on_event)
        if not prepared.proposals:
            return None
        proposals = prepared.proposals
        deadline = prepared.deadline_ns
        try:
            if contributor is not None:
                proposals = (*proposals, *contributor.prepare(prepared.look_accepted, deadline))
            result = runtime.control_frame(reach.task(deadline), profile, deadline, proposals=proposals)
        except BaseException:
            reach.discard()
            if contributor is not None:
                contributor.discard()
            raise
        reach.adopt(result)
        if contributor is not None:
            contributor.adopt(result)
        self.frames += 1
        if prepared.reason in ("idle", "waiting"):
            self.idle_frames += 1
        if runtime.state is RuntimeStateV1.READY and not defer_motion_check:
            # Detect on the new observation; recovery takes the next frame.
            reach.observe_external_motion(
                task_deadline_ns=owner_deadline_ns, target_revision=target_revision,
                before_handoff=handoff, on_event=on_event)
        return result
