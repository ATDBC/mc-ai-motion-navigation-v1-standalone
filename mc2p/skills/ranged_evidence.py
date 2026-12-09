"""Build shot evidence from the actor's formal client observations."""
from __future__ import annotations

from dataclasses import dataclass, replace

from mc2p.contracts.common import ContractViolation
from mc2p.contracts.observation_v3 import DamageEventV3, ObservationSnapshotV3
from mc2p.motion_nav import hand
from mc2p.skills.ranged_shot import AimSolution, ShotAttemptV1, ShotOutcome, ShotPhase


_FLIGHT_MARGIN_TICKS = 4
_ABORT_WINDOW_TICKS = 8
_ARROW_ENTITIES = frozenset({"minecraft:arrow", "minecraft:spectral_arrow"})


def _ammo(observation: ObservationSnapshotV3) -> int | None:
    inventory = observation.inventory.value
    return None if inventory is None else hand.arrow_count(inventory)


def _visible_arrows(observation: ObservationSnapshotV3) -> frozenset[str]:
    perception = observation.perception.value
    if perception is None:
        return frozenset()
    return frozenset(entity.track_id for entity in perception.visible_entities
                     if entity.entity_type in _ARROW_ENTITIES)


@dataclass(slots=True)
class _PendingShot:
    attempt: ShotAttemptV1
    after_sequence_id: int = -1
    prior_event_sequence_id: int = 0
    prior_arrow_ids: frozenset[str] = frozenset()
    charged_projectiles: int = 0
    projectile_ids: set[str] | None = None


class ShotEvidence:
    """Track attempts for one episode. The caller feeds each new observation."""

    def __init__(self, episode_id: str) -> None:
        self._episode_id = episode_id
        self._pending: dict[str, _PendingShot] = {}
        self._observation_sequence_id = -1
        self._event_sequence_id = 0
        self._duplicate_launches = 0

    def begin_draw(
        self, shot_id: str, target_identity: str, weapon_item_id: str, observation: ObservationSnapshotV3,
    ) -> ShotAttemptV1:
        self._check_episode(observation)
        if shot_id in self._pending:
            raise ContractViolation("shot already pending")
        attempt = ShotAttemptV1(
            shot_id, self._episode_id, target_identity, weapon_item_id, ShotPhase.DRAWING,
            observation.world_time_ticks.value,
        )
        self._pending[shot_id] = _PendingShot(attempt)
        return attempt

    @property
    def pending(self) -> bool:
        return any(pending.attempt.phase is not ShotPhase.SETTLED for pending in self._pending.values())

    @property
    def duplicate_launches(self) -> int:
        """Confirmed excess self-sourced projectile IDs in exclusive charged-shot windows."""
        return self._duplicate_launches

    def record_fire_loaded(
        self, shot_id: str, target_identity: str, aim: AimSolution,
        request_sequence_id: int, observation: ObservationSnapshotV3,
    ) -> ShotAttemptV1:
        """Record a single use of the selected charged crossbow."""
        self._check_episode(observation)
        if shot_id in self._pending:
            raise ContractViolation("shot already pending")
        inventory = observation.inventory.value
        if (inventory is None or inventory.main_hand.item_id != hand.CROSSBOW_ITEM
                or not hand.crossbow_loaded(inventory.main_hand)):
            raise ContractViolation("crossbow fire requires an observed loaded crossbow")
        tick = observation.world_time_ticks.value
        attempt = ShotAttemptV1(
            shot_id, self._episode_id, target_identity, hand.CROSSBOW_ITEM, ShotPhase.RELEASED, tick,
            aim=aim, release_tick=tick, release_request_sequence_id=request_sequence_id,
            pull_at_release=1., ammo_before=hand.arrow_count(inventory),
            confirmation_deadline_tick=tick + aim.flight_ticks + _FLIGHT_MARGIN_TICKS,
        )
        self._pending[shot_id] = _PendingShot(
            attempt, observation.sequence_id,
            observation.damage_events[-1].event_sequence_id if observation.damage_events else 0,
            charged_projectiles=inventory.main_hand.charged_projectile_count, projectile_ids=set(),
        )
        return attempt

    def record_release(
        self, shot_id: str, aim: AimSolution, request_sequence_id: int, observation: ObservationSnapshotV3,
    ) -> ShotAttemptV1:
        """Record the dispatched release using the pre-action observation."""
        pending = self._prepare_end(shot_id, observation)
        tick = observation.world_time_ticks.value
        pending.attempt = replace(
            pending.attempt, phase=ShotPhase.RELEASED, aim=aim, release_tick=tick,
            release_request_sequence_id=request_sequence_id, pull_at_release=hand.current_pull(observation),
            ammo_before=_ammo(observation), confirmation_deadline_tick=tick + aim.flight_ticks + _FLIGHT_MARGIN_TICKS,
        )
        return pending.attempt

    def record_abort(
        self, shot_id: str, reason: str, observation: ObservationSnapshotV3,
    ) -> ShotAttemptV1:
        """Record the dispatched slot switch using the pre-action observation."""
        pending = self._prepare_end(shot_id, observation)
        pending.prior_arrow_ids = _visible_arrows(observation)
        pending.attempt = replace(
            pending.attempt, phase=ShotPhase.ABORTED, abort_reason=reason, ammo_before=_ammo(observation),
            confirmation_deadline_tick=observation.world_time_ticks.value + _ABORT_WINDOW_TICKS,
        )
        return pending.attempt

    def observe(self, observation: ObservationSnapshotV3) -> tuple[ShotAttemptV1, ...]:
        """Advance pending attempts and return newly settled reports exactly once."""
        self._check_episode(observation)
        if observation.sequence_id <= self._observation_sequence_id:
            return ()
        self._observation_sequence_id = observation.sequence_id
        tick = observation.world_time_ticks.value
        ammo = _ammo(observation)
        active = [
            pending for pending in self._pending.values()
            if pending.attempt.phase is not ShotPhase.DRAWING
            and pending.after_sequence_id < observation.sequence_id
        ]
        for pending in active:
            attempt = pending.attempt
            if ammo is None or attempt.phase is ShotPhase.SETTLED:
                continue
            # A crossbow spends its arrow at load time. Bows allow a delayed
            # decrement, but a later reload must not change a crossbow report.
            bow_ammo_synced = (not pending.charged_projectiles and attempt.ammo_after == attempt.ammo_before
                               and ammo != attempt.ammo_after)
            if attempt.ammo_after is None or bow_ammo_synced:
                pending.attempt = replace(pending.attempt, ammo_after=ammo)

        settled = []
        for event in observation.damage_events:
            if event.event_sequence_id <= self._event_sequence_id:
                continue
            self._event_sequence_id = event.event_sequence_id
            if not event.source_is_self or event.damage_type != "minecraft:arrow":
                continue
            candidates = [
                pending for pending in active
                if (pending.attempt.phase is ShotPhase.RELEASED or (
                    pending.charged_projectiles and pending.attempt.phase is ShotPhase.SETTLED
                ))
                and pending.prior_event_sequence_id < event.event_sequence_id
                and pending.attempt.release_tick <= event.world_tick <= pending.attempt.confirmation_deadline_tick
                and event.world_tick <= tick
            ]
            if len(candidates) > 1:
                # The packet can identify a direct entity without linking it to a release.
                for pending in candidates:
                    if pending.attempt.phase is ShotPhase.RELEASED:
                        settled.append(self._settle(pending, ShotOutcome.UNATTRIBUTED))
            elif candidates:
                pending = candidates[0]
                projectile = event.direct_source_entity_ref
                projectiles = pending.projectile_ids
                if projectiles is not None and projectile is not None and projectile not in projectiles:
                    projectiles.add(projectile)
                    if len(projectiles) > pending.charged_projectiles:
                        self._duplicate_launches += 1
                if pending.attempt.phase is ShotPhase.SETTLED:
                    continue
                victim = event.target_entity_ref
                outcome = (ShotOutcome.HIT_TARGET if victim == pending.attempt.target_identity
                           else ShotOutcome.HIT_OTHER)
                settled.append(self._settle(pending, outcome, event))

        for pending in active:
            attempt = pending.attempt
            if attempt.phase is ShotPhase.ABORTED:
                ammo_spent = (attempt.ammo_before is not None and attempt.ammo_after is not None
                              and attempt.ammo_after < attempt.ammo_before)
                if ammo_spent or _visible_arrows(observation) - pending.prior_arrow_ids:
                    settled.append(self._settle(pending, ShotOutcome.ABORTED_LAUNCHED))
                elif tick >= attempt.confirmation_deadline_tick:
                    settled.append(self._settle(pending, ShotOutcome.ABORTED_NO_LAUNCH))
            elif attempt.phase is ShotPhase.RELEASED and tick >= attempt.confirmation_deadline_tick:
                settled.append(self._settle(pending, ShotOutcome.MISSED))
            if pending.charged_projectiles and tick >= attempt.confirmation_deadline_tick:
                del self._pending[attempt.shot_id]
        return tuple(settled)

    def _check_episode(self, observation: ObservationSnapshotV3) -> None:
        if observation.episode_id != self._episode_id:
            raise ContractViolation("shot evidence observation belongs to a different episode")

    def _prepare_end(self, shot_id: str, observation: ObservationSnapshotV3) -> _PendingShot:
        self._check_episode(observation)
        pending = self._pending[shot_id]
        if pending.attempt.phase is not ShotPhase.DRAWING:
            raise ContractViolation("only a drawing shot can release or abort")
        pending.after_sequence_id = observation.sequence_id
        if observation.damage_events:
            pending.prior_event_sequence_id = observation.damage_events[-1].event_sequence_id
        return pending

    def _settle(
        self, pending: _PendingShot, outcome: ShotOutcome, event: DamageEventV3 | None = None,
    ) -> ShotAttemptV1:
        pending.attempt = replace(
            pending.attempt, phase=ShotPhase.SETTLED, outcome=outcome,
            damage_event_sequence_id=None if event is None else event.event_sequence_id,
            damage_victim_identity=None if event is None else event.target_entity_ref,
        )
        if not pending.charged_projectiles:
            del self._pending[pending.attempt.shot_id]
        return pending.attempt
