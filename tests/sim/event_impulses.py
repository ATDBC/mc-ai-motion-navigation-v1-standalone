"""Observe actual jump flights and add one impulse relative to their events.

The backend calls ``observe`` after this tick's physics step, before either
event-relative or fixed-tick impulses and before landing damage settlement.
Action metadata identifies eligible actions; it never decides takeoff/landing.
"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import replace
import math
from typing import Callable

from mc2p.motion_nav.physics_types import PhysicsState


class EventImpulse:
    """One target jump, or a passive flight recorder when target_jump is None.

    ``target_jump`` counts physical departures belonging to JumpUp/LongJump in
    chronological order, starting at one. Ordinary JumpGap is excluded. The
    supplied action context is copied at departure, landing, and injection.
    A due impulse blocked by the backend's guard is recorded and never retried.
    """

    def __init__(self, target_jump: int | None = None, timing: str = "takeoff",
                 offset: int = 0, impulse: tuple[float, float, float] = (0., 0., 0.),
                 action_context_provider: Callable[[], dict] | None = None):
        if target_jump is not None and (type(target_jump) is not int or target_jump < 1):
            raise ValueError("target_jump must be a positive integer or None")
        if timing not in {"takeoff", "landing"}:
            raise ValueError("timing must be takeoff or landing")
        if type(offset) is not int or offset not in ({0, 2, 6} if timing == "takeoff" else {1}):
            raise ValueError("expected takeoff + 0/2/6 or landing + 1")
        if len(impulse) != 3 or not all(math.isfinite(v) for v in impulse):
            raise ValueError("impulse must contain three finite values")
        self.target_jump = target_jump
        self.timing = timing
        self.offset = offset
        self.impulse = tuple(impulse)
        self.action_context_provider = action_context_provider
        self.events: list[dict] = []
        self.injections: list[dict] = []
        self._active_flight: dict | None = None

    @property
    def status(self) -> str:
        if self.target_jump is None:
            return "observing"
        if self.injections:
            return "applied" if self.injections[0]["applied"] else "guard_blocked"
        if len(self.events) < self.target_jump:
            return "event_missing"
        target = self.events[self.target_jump - 1]
        return "event_missing" if target[f"{self.timing}_tick"] is None else "pending"

    @staticmethod
    def _is_jump(action: dict) -> bool:
        return (action.get("action_kind") in {"JumpUp", "JumpUpSegment", "LongJump", "LongJumpSegment"}
                or action.get("motion_kind") in {"jump_up", "long_jump"})

    def observe(self, tick: int, previous: PhysicsState, next_state: PhysicsState,
                *, enabled: bool = True) -> tuple[float, float, float] | None:
        """Return the impulse due now; ``before`` is the unperturbed next state."""
        action = deepcopy(self.action_context_provider() if self.action_context_provider else {})
        if previous.on_ground and not next_state.on_ground:
            self._active_flight = None
            if self._is_jump(action):
                event = {"ordinal": len(self.events) + 1, "takeoff_tick": tick,
                         "landing_tick": None, "takeoff_state": next_state.to_mapping(),
                         "landing_state": None, "action": action}
                self.events.append(event)
                self._active_flight = event
        elif not previous.on_ground and next_state.on_ground and self._active_flight is not None:
            self._active_flight.update(landing_tick=tick, landing_state=next_state.to_mapping(),
                                       landing_action=action)
            self._active_flight = None
        if self.target_jump is None or self.injections or len(self.events) < self.target_jump:
            return None
        event = self.events[self.target_jump - 1]
        event_tick = event[f"{self.timing}_tick"]
        if event_tick is None or tick != event_tick + self.offset:
            return None
        after = replace(next_state, velocity_blocks_per_tick=tuple(
            velocity + added for velocity, added in zip(next_state.velocity_blocks_per_tick, self.impulse)
        )) if enabled else next_state
        self.injections.append({"tick": tick, "ordinal": self.target_jump,
                                "timing": self.timing, "offset": self.offset,
                                "event_tick": event_tick, "action": deepcopy(event["action"]),
                                "current_action": action, "before": next_state.to_mapping(),
                                "after": after.to_mapping(), "applied": enabled})
        return self.impulse if enabled else None
