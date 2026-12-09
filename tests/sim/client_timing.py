"""CalculatorBackend's bounded v2 client sampler, before calculator physics.

No route/proof logic lives here. This is the same current/pending/default table
as the Java sampler; a response can remain held while movement keeps advancing.
"""
from dataclasses import dataclass

from mc2p.contracts.action_v1 import ActionSnapshotV1, LookV1, MovementV1
from mc2p.contracts.action_receipt import (
    ClientTimingEventV1,
    ClientTimingStatusV1,
)
from mc2p.contracts.common import ContractViolation


@dataclass(frozen=True, slots=True)
class TimingSelection:
    owner: ActionSnapshotV1 | None
    movement: MovementV1
    look: LookV1
    state: str


class ClientTimingSampler:
    def __init__(self, episode: str):
        self.episode = episode
        self.last_sequence = -1
        self.current = None
        self.remaining = 0
        self.pending = None
        self.default_parent = None
        self.default_remaining = 0
        self.default_wall_deadline = None
        self.events = []
        self.admissions = 0
        self.activation_checks = 0
        self.permitted = True
        self._missed = False
        self._one_shot = False
        self._parent_sampled = False
        self._default_active = False
        self._window_awaiting_sample = None

    def clear(self):
        self.current = self.pending = self.default_parent = None
        self.remaining = self.default_remaining = 0
        self.default_wall_deadline = None
        self._missed = self._one_shot = False
        self._parent_sampled = self._default_active = False
        self._window_awaiting_sample = None

    def reset(self, episode: str):
        self.clear()
        self.events.clear()
        self.episode = episode
        self.last_sequence = -1

    def event(self, status: str, tick: int, action: ActionSnapshotV1):
        self.events.append(ClientTimingEventV1(ClientTimingStatusV1(status), tick,
                                               action.episode_id, action.request_sequence_id))

    def admit(self, action: ActionSnapshotV1, tick: int, now: int, observation: int):
        self._consume_admission(action, now, observation)
        if action.cancel_request_sequence_id is not None:
            members = {item.request_sequence_id for item in
                       (self.current, self.pending, self.default_parent) if item is not None}
            if action.cancel_request_sequence_id not in members:
                raise ContractViolation("client cancel target is not in its current arrangement")
            self.clear()
            return
        self._validate_timing(action, tick, now)
        if action.first_effect_window is not None:
            self.pending = action
            self._missed = False
            self.event("window_pending", tick, action)
            return
        self._activate(action, tick, now)

    def reject_admission(
        self, action: ActionSnapshotV1, tick: int, now: int,
        observation: int,
    ) -> None:
        """Consume one explicitly rejected request without clearing fallback."""
        self._consume_admission(action, now, observation)
        self.report_rejection(action, tick)

    def report_rejection(self, action: ActionSnapshotV1, tick: int) -> None:
        """Executor rejection after its request identity has been consumed."""
        if action.first_effect_window is not None:
            self._missed = True
            self.event("not_applied", tick, action)

    def _consume_admission(
        self, action: ActionSnapshotV1, now: int, observation: int,
    ) -> None:
        if action.episode_id != self.episode or action.request_sequence_id <= self.last_sequence:
            raise ContractViolation("client rejected duplicate or foreign request")
        # Sequence/observation admission runs once, never again at activation.
        self.last_sequence = action.request_sequence_id
        self.admissions += 1
        if action.observation_sequence_id != observation or now >= action.deadline_monotonic_ns:
            raise ContractViolation("client rejected stale observation or expired request")

    def _activate(self, action, tick, now):
        self.clear()
        self.current = action
        self.remaining = action.valid_for_ticks
        self._one_shot = True
        if action.safe_default is not None:
            self.default_parent = action
            self.default_remaining = action.safe_default.valid_for_ticks

    def _validate_timing(self, action, tick, now):
        window = action.first_effect_window
        if window is not None and action.operation is not None:
            raise ContractViolation("windowed_operation_unsupported")
        default = action.safe_default
        if default is None:
            return
        if window is not None and window.earliest_tick != window.latest_tick:
            raise ContractViolation("safe_default_requires_exact_window")
        base = tick if window is None else window.earliest_tick
        if default.activation_tick != base + action.valid_for_ticks:
            raise ContractViolation("safe_default_activation_mismatch")
        # Match the executor's installation budget check, before staging.
        start_wait = max(0, default.activation_tick - tick) * 50_000_000
        if now + start_wait + default.wall_budget_ns > action.deadline_monotonic_ns:
            raise ContractViolation("safe_default_budget_insufficient")


    @property
    def response_ready(self):
        if self.pending is not None:
            return False
        return not self._missed or self.default_parent is None

    def sample(self, tick: int, now: int) -> TimingSelection:
        neutral = TimingSelection(None, MovementV1(), LookV1(), "disallowed")
        if not self.permitted:
            if self.pending is not None:
                self.event("window_missed", tick, self.pending)
                if self.pending.safe_default is not None:
                    self.event("not_applied", tick, self.pending)
            if self.default_parent is not None and not self._parent_sampled:
                self.event("not_applied", tick, self.default_parent)
            self.clear()
            return neutral
        exhausted_parent = None
        parent = self.default_parent
        if (parent is not None and self._default_active
                and self.default_remaining == 0):
            exhausted_parent = parent
            self.default_parent = None
            self.default_wall_deadline = None
            self.event("default_exhausted", tick, parent)
        if self.pending is not None:
            action = self.pending
            self.activation_checks += 1
            window = action.first_effect_window
            if action.episode_id != self.episode or now >= action.deadline_monotonic_ns or tick > window.latest_tick:
                self.pending = None
                self._missed = True
                self.event("window_missed", tick, action)
                if action.safe_default is not None:
                    self.event("not_applied", tick, action)
            elif tick >= window.earliest_tick:
                self.pending = None
                if (action.request_sequence_id != self.last_sequence
                        or action.safe_default is not None
                        and action.safe_default.activation_tick != tick + action.valid_for_ticks):
                    self._missed = True
                    self.event("window_missed", tick, action)
                    if action.safe_default is not None:
                        self.event("not_applied", tick, action)
                else:
                    self._activate(action, tick, now)
                    self._window_awaiting_sample = action
        parent = self.default_parent
        if parent is not None and not self._parent_sampled:
            action = self.current
            if (action is None or self.remaining == 0
                    or now >= action.deadline_monotonic_ns):
                self.event("not_applied", tick, parent)
                self.default_parent = None
                self.default_remaining = 0
                parent = None
        if (parent is not None and tick >= parent.safe_default.activation_tick
                and self._parent_sampled
                and (self.remaining == 0 or now >= parent.deadline_monotonic_ns)):
            if not self._default_active:
                self._default_active = True
                self.default_wall_deadline = min(parent.deadline_monotonic_ns,
                                                  now + parent.safe_default.wall_budget_ns)
                self.current = None
                self.event("default_active", tick, parent)
            # Armed safety input is measured in real samples. Wall expiry
            # bounds response waiting, never truncates a proved suffix.
            if self.default_remaining > 0:
                self.default_remaining -= 1
                return TimingSelection(parent, parent.safe_default.movement, LookV1(), "default_active")
            raise AssertionError("exhausted default must be retired before pending activation")
        action = self.current
        if action is None:
            if exhausted_parent is not None:
                return TimingSelection(
                    exhausted_parent, MovementV1(), LookV1(), "lease_exhausted",
                )
            return neutral
        if now >= action.deadline_monotonic_ns:
            return TimingSelection(action, MovementV1(), LookV1(), "expired")
        if self.remaining == 0:
            return TimingSelection(action, MovementV1(), LookV1(), "lease_exhausted")
        self.remaining -= 1
        if self._window_awaiting_sample is not None:
            self.event("window_applied", tick, self._window_awaiting_sample)
            self._window_awaiting_sample = None
        if (self.default_parent is action and not self._parent_sampled
                and tick < action.safe_default.activation_tick):
            self._parent_sampled = True
            self.event("fallback_armed", tick, action)
        look = action.look if self._one_shot else LookV1()
        self._one_shot = False
        state = "neutral" if action.movement == MovementV1() else "leased"
        return TimingSelection(action, action.movement, look, state)
