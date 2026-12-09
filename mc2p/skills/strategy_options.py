"""Rule selection and execution references for encounter-level options (D177)."""
from __future__ import annotations

from dataclasses import asdict, dataclass
from enum import StrEnum
import math
from typing import TYPE_CHECKING

from mc2p.motion_nav.geometry import QueryStatus

if TYPE_CHECKING:
    from mc2p.skills.reach import Destination

DECISION_INTERVAL_TICKS = 10
EVADE_START_TICKS = 30
CALM_FRAMES = 10
REENGAGE_FRAMES = 5
HURT_IMMUNITY_TICKS = 10
SCHEMA_VERSION = "mc2p.tactical-option.v1"
RULE_VERSION = "d177.approach.v3"
COVER_MAX_TIME_RATIO = 1.5
COVER_EXECUTION_MARGIN_TICKS = 20
SHIELD_MOVE_SCALE = .2
BOW_ADVANTAGE_TICKS = 16


class OptionKind(StrEnum):
    ENGAGE = "engage"
    RETREAT = "retreat"
    COVER_APPROACH = "cover_approach"


@dataclass(slots=True)
class CoverExecution:
    identity: str
    shared: bool = False
    attack_started_tick: int | None = None
    attack: Destination | None = None
    remaining_route: tuple = ()
    route_requested: bool = False


@dataclass(frozen=True, slots=True)
class TacticalOption:
    option_id: str
    generation: int
    kind: OptionKind
    params: dict[str, object]
    feasibility: QueryStatus
    eta_ticks: int | None
    expected_hp_loss: tuple[float, float]
    abort_conditions: tuple[str, ...]
    valid_until_tick: int
    resource_use: int = 0

    def accepts(self, selection: tuple[int, str], generation: int, tick: int) -> bool:
        return (selection == (self.generation, self.option_id)
                and self.generation == generation and tick <= self.valid_until_tick
                and self.feasibility is QueryStatus.FEASIBLE)


@dataclass(frozen=True, slots=True)
class ThreatEstimate:
    identity: str
    entity_type: str
    position: tuple[float, float, float]
    distance: float
    contact_ticks: int | None
    health_points: float | None
    has_aggro: bool
    attack_allowed: bool
    damage: float
    interval_ticks: int | None
    melee: bool
    guarded: bool = False


def short_horizon_loss_with_sources(
    threats: tuple[ThreatEstimate, ...], response_ticks: int, hurt_ticks: int, *,
    upper_sources: bool = False,
) -> tuple[tuple[float, float], tuple[ThreatEstimate, ...]]:
    """Keep both bounds and the tied sources for the requested bound in each window."""
    hits = sorted((threat for threat in threats if threat.contact_ticks is not None
                   and threat.contact_ticks <= response_ticks and threat.damage > 0),
                  key=lambda threat: threat.contact_ticks)
    window_start = -HURT_IMMUNITY_TICKS
    observed_hit = unguarded_hit = upper = lower = 0.0
    sources = []
    window_sources = []
    for threat in hits:
        tick = threat.contact_ticks
        if tick >= window_start + HURT_IMMUNITY_TICKS:
            upper += observed_hit
            lower += unguarded_hit
            sources.extend(window_sources)
            window_sources.clear()
            window_start = tick
            observed_hit = unguarded_hit = 0.0
        unguarded = not threat.guarded and (tick >= hurt_ticks or not hurt_ticks)
        if upper_sources or unguarded:
            previous = observed_hit if upper_sources else unguarded_hit
            if threat.damage > previous:
                window_sources.clear()
            if threat.damage >= previous:
                window_sources.append(threat)
        observed_hit = max(observed_hit, threat.damage)
        if unguarded:
            unguarded_hit = max(unguarded_hit, threat.damage)
    sources.extend(window_sources)
    return (lower + unguarded_hit, upper + observed_hit), tuple(sources)


def short_horizon_loss(
    threats: tuple[ThreatEstimate, ...], response_ticks: int, hurt_ticks: int,
) -> tuple[float, float]:
    loss, _ = short_horizon_loss_with_sources(threats, response_ticks, hurt_ticks)
    return loss


@dataclass(frozen=True, slots=True)
class RetreatOpening:
    opening_hp_after: float | None
    horizon_ticks: int | None
    sources: tuple[str, ...] = ()


def estimate_retreat_opening(
    threats: tuple[ThreatEstimate, ...], *, focus: ThreatEstimate | None, health: float, hurt_ticks: int,
    closing_ticks: float, weapon_ready_ticks: float, contact_horizon_ticks: int,
) -> RetreatOpening:
    """Preview the first strike and next defensive input, using stationary contacts."""
    if not math.isfinite(closing_ticks):
        return RetreatOpening(None, None)
    horizon = math.ceil(closing_ticks) + math.ceil(weapon_ready_ticks) + 2
    melee_focus = focus is not None and focus.melee and focus.attack_allowed
    if melee_focus and focus.contact_ticks is not None:
        # Count the focus's first hit so the same contact cannot immediately justify retreating again.
        horizon = max(horizon, focus.contact_ticks)
    # A focus beyond the contact model is farther away, not less safe: other threats are counted
    # over the model horizon and the focus's first hit is still charged (lead, T427 resume 1).
    horizon = min(horizon, contact_horizon_ticks)
    loss, sources = short_horizon_loss_with_sources(threats, horizon, hurt_ticks, upper_sources=True)
    upper = loss[1]
    if melee_focus and (focus.contact_ticks is None or focus.contact_ticks > horizon):
        upper += focus.damage
        sources += (focus,)
    return RetreatOpening(health - upper, horizon, tuple(source.identity for source in sources))


def opening_loss(
    threats: tuple[ThreatEstimate, ...], weapon_damage: float, weapon_interval: int, *,
    shield: bool,
) -> float:
    """Estimate group pressure during the fastest reduction to a kiteable pair.

    Credit the existing two-enemy footwork indefinitely. Credit cover/defense
    against ranged and explosive attacks, ignore travel and armour, assume an
    immediately ready swing for each target and skip two opening attack cycles.
    Remaining melee pressure shares a single damage window.
    """
    melee = [threat for threat in threats if threat.melee and threat.interval_ticks is not None
             and threat.contact_ticks is not None and (threat.attack_allowed or threat.has_aggro)]
    covered = 3 if shield else 2
    count = len(melee) - covered
    if count <= 0 or weapon_damage <= 0:
        return 0.0
    strike_ticks = sorted(
        max(0, math.ceil(threat.health_points / weapon_damage) - 1) * weapon_interval
        for threat in melee if threat.attack_allowed and threat.health_points is not None
    )
    if len(strike_ticks) < count:
        return 0.0
    contact = sorted(threat.contact_ticks for threat in melee)[covered]
    cadence = max(HURT_IMMUNITY_TICKS, max(threat.interval_ticks for threat in melee))
    windows = max(0, (sum(strike_ticks[:count]) - contact) // cadence - 2)
    return windows * min(threat.damage for threat in melee)


@dataclass(frozen=True, slots=True)
class ApproachEstimate:
    eta_ticks: int
    hp_loss: float

    @classmethod
    def for_route(cls, route: tuple[int, float], damage_per_tick: float, shield_ticks: int):
        ticks, hp_loss = route
        # The existing guard can advance only one fifth as far in the
        # exposed part of the route. Credit its remaining guarded ticks.
        guarded = min(hp_loss / damage_per_tick, shield_ticks * SHIELD_MOVE_SCALE)
        eta = math.ceil(ticks + guarded * (1 / SHIELD_MOVE_SCALE - 1))
        return cls(eta, max(0., hp_loss - guarded * damage_per_tick))


@dataclass(frozen=True, slots=True)
class EngageEstimate:
    params: dict[str, object]
    feasibility: QueryStatus
    first_hit_ticks: int | None
    expected_hp_loss: tuple[float, float]


class StrategySelector:
    """Owns commitment, decision cadence and the stable executing option reference."""

    def __init__(self, *, resident: bool) -> None:
        self.resident = resident
        self.generation = 0
        self.active: TacticalOption | None = None
        self.active_since: tuple[int, float] | None = None
        self._last_tick: int | None = None
        self._last_tactical_tick: int | None = None
        self._identities: frozenset[str] = frozenset()
        self._below_reserve: bool | None = None
        self._route: bool | None = None
        self._route_ending = False
        self._reflex_active = False
        self._calm_sequence: int | None = None
        self.calm_frames = 0
        self.cover_attempted = False
        self.cover: CoverExecution | None = None
        self._weapon_target: str | None = None
        self._committed_weapon: str | None = None
        self._retreat_identities: frozenset[str] = frozenset()
        self._opening_infeasible = False
        self._opening_streak = 0

    @property
    def bowing(self) -> bool:
        return self.active is not None and self.active.option_id == "engage/bow"

    @property
    def crossbowing(self) -> bool:
        return self.active is not None and self.active.option_id == "engage/crossbow"

    @property
    def shooting(self) -> bool:
        return self.bowing or self.crossbowing

    def reconsider_weapon(self) -> None:
        self._committed_weapon = None

    def fall_back_to_melee(self) -> None:
        self._committed_weapon = "melee"

    def _select_weapon(self, target, melee, bow, crossbow, unresolved_can_yield):
        if target != self._weapon_target:
            self._weapon_target = target
            self.reconsider_weapon()
        if self._committed_weapon == "melee" and melee.feasibility is not QueryStatus.BLOCKED:
            return melee, "melee_committed"
        if bow is not None and self._committed_weapon == "bow":
            return bow, "bow_committed"
        if crossbow is not None and self._committed_weapon == "crossbow":
            return crossbow, "crossbow_committed"
        ranged = bow
        if crossbow is not None and (bow is None or crossbow.eta_ticks < bow.eta_ticks):
            ranged = crossbow
        if ranged is not None:
            weapon = ranged.params["weapon"]
            if melee.feasibility is QueryStatus.BLOCKED or (
                    melee.feasibility is QueryStatus.NEEDS_INFORMATION and unresolved_can_yield):
                return ranged, f"{weapon}_only_feasible"
            if (melee.eta_ticks is not None
                    and ranged.eta_ticks + BOW_ADVANTAGE_TICKS < melee.eta_ticks
                    and ranged.expected_hp_loss[1] <= melee.expected_hp_loss[1]):
                return ranged, f"{weapon}_faster_first_hit"
        return melee, "continue_engaging"

    @property
    def retreating(self) -> bool:
        return self.active is not None and self.active.kind is OptionKind.RETREAT

    @property
    def covering(self) -> bool:
        return self.active is not None and self.active.kind is OptionKind.COVER_APPROACH

    def cover_outcome(self, tick: int, *, workable_swing: bool, arrived: bool, blocked: bool) -> str | None:
        if not self.covering:
            return None
        if workable_swing or arrived:
            return "cover_approach_complete"
        start = self.active_since[0] if self.cover is None else (self.cover.attack_started_tick or self.active_since[0])
        if tick - start >= self.active.eta_ticks + COVER_EXECUTION_MARGIN_TICKS:
            return "cover_approach_timeout"
        return "cover_route_unavailable" if blocked else None

    def decided_at(self, tick: int) -> bool:
        return tick == self._last_tick

    def triggers(self, tick: int, identities: frozenset[str], below_reserve: bool,
                 route: bool, *, immediate: bool | None, finished: bool = False,
                 route_ending: bool | None = None, approach_ready: bool = False) -> tuple[str, ...]:
        if self.decided_at(tick):
            return ()
        triggers = []
        if self._last_tick is None:
            triggers.append("fight_started")
        if identities - self._identities:
            triggers.append("new_threat")
        if self._identities - identities:
            triggers.append("threat_removed")
        if self._below_reserve is not None and below_reserve != self._below_reserve:
            triggers.append("reserve_crossed")
        if self._route is not None and route != self._route:
            triggers.append("route_appeared" if route else "route_disappeared")
        if immediate and not self._reflex_active:
            triggers.append("reflex")
        if immediate is not None:
            self._reflex_active = immediate
        if route_ending and not self._route_ending:
            triggers.append("route_ending")
        if route_ending is not None:
            self._route_ending = route_ending
        if finished:
            triggers.append("option_finished")
        if approach_ready:
            triggers.append("approach_routes_ready")
        if self._last_tactical_tick is not None and tick - self._last_tactical_tick >= DECISION_INTERVAL_TICKS:
            triggers.append("periodic")
        return tuple(triggers)

    def calm(self, sequence: int, safe: bool) -> bool:
        if sequence != self._calm_sequence:
            self._calm_sequence = sequence
            self.calm_frames = self.calm_frames + 1 if safe else 0
        return self.calm_frames >= CALM_FRAMES

    def reidentify_threat(self, old_identity: str, new_identity: str) -> None:
        if self.retreating and old_identity in self._retreat_identities:
            self._retreat_identities = (self._retreat_identities - {old_identity}) | {new_identity}

    def _reengagement(self, estimate, *, fresh, health, reserve, identities):
        feasible = estimate.opening_hp_after is not None and estimate.opening_hp_after >= reserve
        if fresh:
            self._opening_streak = self._opening_streak + 1 if feasible else 0
            self._opening_infeasible |= estimate.opening_hp_after is not None and not feasible
        improvement = None
        if health >= self.active_since[1] + 1.0:
            improvement = "hp_recovered"
        elif self._retreat_identities - identities:
            improvement = "threat_dropped"
        elif feasible and self._opening_infeasible:
            improvement = "opening_opened"
        return asdict(estimate) | {"feasible_streak": self._opening_streak, "improvement": improvement}

    def decide(
        self, *, tick: int, health: float, reserve: float, identities: frozenset[str],
        route: bool, triggers: tuple[str, ...], engage_ready: bool,
        retreat_status: QueryStatus, retreat_params: dict[str, object],
        retreat_ticks: int | None, improves_exposure: bool, loss: tuple[float, float],
        opening: float | None, danger: bool, finished: bool = False,
        engage_ticks: int | None = None,
        approach: tuple[dict[str, object], ApproachEstimate, ApproachEstimate] | None = None,
        concealed_approach: tuple[dict[str, object], int] | None = None,
        weapons: tuple[str | None, EngageEstimate, EngageEstimate | None, bool] | None = None,
        crossbow_estimate: EngageEstimate | None = None,
        retreat_opening: RetreatOpening | None = None,
        trapped: bool = False,
    ) -> dict:
        fresh = self._last_tick is None or tick > self._last_tick
        self._last_tick = tick
        if triggers != ("retreat_opening",):
            self._last_tactical_tick = tick
        self._identities = identities
        self._below_reserve = health <= reserve
        self._route = route
        self.generation += 1
        generation = self.generation
        validity = tick + DECISION_INTERVAL_TICKS
        retreat = TacticalOption(
            "retreat", generation, OptionKind.RETREAT, retreat_params, retreat_status,
            retreat_ticks, (0.0, loss[1]), ("exit_blocked", "safe_stop", "died"), validity,
        )
        options = [retreat]
        engage = None
        if not self.resident:
            engage = TacticalOption(
                "engage", generation, OptionKind.ENGAGE, {},
                QueryStatus.FEASIBLE if engage_ready else QueryStatus.NEEDS_INFORMATION,
                engage_ticks, loss, ("encounter_over", "retreat_committed"), validity,
            )
            options.insert(0, engage)
        cover = None
        if approach is not None and engage is not None:
            params, direct, sheltered = approach
            engage = TacticalOption("engage", generation, OptionKind.ENGAGE, params,
                QueryStatus.FEASIBLE, direct.eta_ticks, (direct.hp_loss, direct.hp_loss),
                engage.abort_conditions, validity)
            options[0] = engage
            if sheltered.hp_loss < direct.hp_loss - 1e-9:
                cover = TacticalOption("cover_approach", generation, OptionKind.COVER_APPROACH, params,
                    QueryStatus.FEASIBLE, sheltered.eta_ticks, (sheltered.hp_loss, sheltered.hp_loss),
                    ("workable_swing", "attack_position_reached", "timeout", "route_unavailable"), validity)
        elif concealed_approach is not None:
            params, eta = concealed_approach
            cover = TacticalOption("cover_approach", generation, OptionKind.COVER_APPROACH, params,
                QueryStatus.FEASIBLE, eta, (0., 0.), ("timeout", "route_unavailable"), validity)
        elif self.covering:
            cover = TacticalOption("cover_approach", generation, OptionKind.COVER_APPROACH,
                self.active.params, QueryStatus.FEASIBLE, self.active.eta_ticks,
                self.active.expected_hp_loss, self.active.abort_conditions, validity)
        if cover is not None:
            options.append(cover)
        target = bow = crossbow = None
        if weapons is not None:
            target, melee_estimate, bow_estimate, unresolved_can_yield = weapons
            def option(estimate, weapon, abort):
                return TacticalOption("engage/" + weapon, generation, OptionKind.ENGAGE,
                                      estimate.params, estimate.feasibility, estimate.first_hit_ticks,
                                      estimate.expected_hp_loss, abort, validity)
            engage = option(melee_estimate, "melee", engage.abort_conditions)
            options[0] = engage
            ranged_abort = ("target_lost", "no_clear_stand", "no_ammo", "melee_contact", "retreat_committed")
            if bow_estimate is not None:
                bow = option(bow_estimate, "bow", ranged_abort)
                options.insert(1, bow)
            if crossbow_estimate is not None:
                crossbow = option(crossbow_estimate, "crossbow", ranged_abort)
                options.insert(1 if bow is None else 2, crossbow)
        selected, reason = engage, "continue_engaging"
        if weapons is not None:
            selected, reason = self._select_weapon(target, engage, bow, crossbow, unresolved_can_yield)
        reserve_at_risk = loss[0] > 0 and health - loss[0] < reserve
        reengagement = None
        if self.retreating:
            reengagement = self._reengagement(
                retreat_opening or RetreatOpening(None, None),
                fresh=fresh, health=health, reserve=reserve, identities=identities,
            )
        if finished:
            selected, reason = None, "option_finished"
        elif self.retreating:
            if (reengagement is not None and not self.resident and fresh and not (reserve_at_risk or trapped)
                    and reengagement["feasible_streak"] >= REENGAGE_FRAMES
                    and reengagement["improvement"] is not None
                    and selected is not None and selected.feasibility is QueryStatus.FEASIBLE):
                reason = "reengage_" + reengagement["improvement"]
            else:
                selected, reason = retreat, "retreat_committed"
        elif self.resident:
            selected, reason = (retreat, "evade_danger") if danger else (None, "idle")
        elif reserve_at_risk and improves_exposure:
            selected, reason = retreat, "unguarded_damage_below_reserve"
        elif selected is not bow and selected is not crossbow and cover is not None and (self.covering or (
                not self.cover_attempted and (concealed_approach is not None
                    or engage.eta_ticks is not None
                    and cover.eta_ticks <= COVER_MAX_TIME_RATIO * engage.eta_ticks))):
            reason = ("cover_committed" if self.covering else "concealed_aggro_approach"
                      if concealed_approach is not None else "lower_approach_exposure")
            selected = cover
        selection = None if selected is None else (generation, selected.option_id)
        if selected is not None and not selected.accepts(selection, generation, tick):
            selection = None
            reason = "observe_first" if selected.feasibility is QueryStatus.NEEDS_INFORMATION else reason
        if weapons is not None:
            if selection is not None and selected.kind is OptionKind.ENGAGE:
                self._committed_weapon = selected.params["weapon"]
            elif not finished and (self.bowing and bow is None or self.crossbowing and crossbow is None):
                self.active = None
                self.active_since = None
                self.reconsider_weapon()
        elif self.shooting:
            self.reconsider_weapon()
        if selection is not None and (
                self.active is None or self.active.option_id != selected.option_id
                or weapons is not None and selected.kind is OptionKind.ENGAGE
                and self.active.params.get("target") != target):
            self.active = selected
            self.cover = None
            if selected.kind is OptionKind.COVER_APPROACH:
                self.cover_attempted = True
            if selected.kind is OptionKind.RETREAT:
                self._retreat_identities = identities
                self._opening_infeasible = False
                self._opening_streak = 0
            self.active_since = tick, health
        return {
            "generation": generation,
            "triggers": triggers,
            "options": [asdict(option) | {
                "score": {"expected_hp_loss": option.expected_hp_loss, "eta_ticks": option.eta_ticks},
                "observe_first": option.feasibility is QueryStatus.NEEDS_INFORMATION,
            } for option in options],
            "eligible": [option.option_id for option in options if option.feasibility is QueryStatus.FEASIBLE],
            "selector": "rule",
            # D177 §8.9 (user 12-08): the whole-fight opening estimate is logged for later
            # calibration only. Fabric: the old robot won the six-zombie fight it predicted lost.
            "advisory": {
                "opening_loss": opening,
                "would_retreat": opening is not None and opening > 0 and health - opening < reserve,
            },
            "selected": selection,
            "reason": reason,
            "executed": self.execution_ref,
            **({"reengage": reengagement} if reengagement is not None else {}),
        }

    @property
    def execution_ref(self) -> tuple[int, str] | None:
        return None if self.active is None else (self.active.generation, self.active.option_id)

    def finish(self, tick: int, health: float, outcome: str) -> dict | None:
        if self.active_since is None:
            return None
        start, start_health = self.active_since
        result = {
            "executed": self.execution_ref, "outcome": outcome,
            "elapsed_ticks": max(0, tick - start), "actual_hp_loss": max(0.0, start_health - health),
        }
        self.active = None
        self.active_since = None
        self.cover = None
        self.calm_frames = 0
        self.reconsider_weapon()
        return result

