"""C1-B orchestration for pursuit, repeated strikes and explicit death (D170)."""
from __future__ import annotations

from contextlib import ExitStack, contextmanager
from dataclasses import asdict, dataclass, replace
import json
import math
import time
from typing import Callable

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, SelectHotbarV1, UseItemV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation, FieldStatusV0, require_nonnegative_int
from mc2p.contracts.intent_source import (
    ControlFrameProposalV1, IntentSourceV1, OrderedIntentV1, ordered_intent_id,
)
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.contracts.observation_v3 import ObservationSnapshotV3
from mc2p.contracts.server_aggro import usable_server_aggro
from mc2p.contracts.task import ComparisonOperatorV0, SuccessCriterionV0, TaskIntentV0
from mc2p.motion_nav import hand
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.external_motion import (
    ExternalMotionDetection, ExternalMotionEventV1, ExternalMotionSource,
)
from mc2p.motion_nav.navigation_session import NavigationSessionPort
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.terrain_change_planner import entity_terrain_change_policy
from mc2p.motion_nav.world_model import CellKnowledge
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1, RuntimeStateV1, RuntimeStepResultV1
from mc2p.skills.attack_evidence import (
    AttackAttemptOutcome,
    AttackRetryLedgerV1,
    AttackTaskOutcome,
    advance_attack_retry,
)
from mc2p.skills.engagement_memory import (
    EngagementEventKind, EngagementEventV1, EngagementStateV1,
    POSITION_FRESHNESS_NS, RETALIATION_GRANT, TargetPositionFactV1,
    TargetPositionSource, advance_engagement,
)
from mc2p.skills.entity_frame import EntityFrame
from mc2p.skills.external_motion_recovery_driver import ExternalMotionRecoveryDriver
from mc2p.skills.fixed_melee import (
    COMBAT_GOAL_RADIUS_BLOCKS, COMBAT_STAND_DISTANCE_BLOCKS,
    CombatTargetV1, MAX_COARSE_ATTACK_DISTANCE_BLOCKS, MeleeEncounterV1,
)
from mc2p.skills.gaze_arbiter import FAST_STEP_DEGREES, GazeArbiter, GazeKind, ScanPlan, sweep_plan
from mc2p.skills.melee_strike_driver import (
    MeleeStrikeDriver, MeleeStrikeOutcome, MeleeStrikeYield, TASK_LIMIT_NS,
)
from mc2p.skills.moving_melee import MovingMeleePhase, decide_moving_melee
from mc2p.skills.navigation_look import (
    OBSERVATION_AIM_PITCH_DEGREES_PER_TICK, wrap,
)
from mc2p.skills.navigation_memory import MemoryLimits
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.reach import (
    WAITING_STATUSES, Destination, ExternalMotionOutcome, Reach, ReachStatus, segment_sight_clear,
)
from mc2p.skills.combat_aim import combat_aim_angles, has_visible_aim_point, select_visible_aim_point
from mc2p.skills import combat_tactics
from mc2p.skills.ballistics import ranged_profile_for, solve_aim
from mc2p.skills.combat_tactics import INTENT_HOLD, INTENT_RETREAT
from mc2p.skills.safe_travel_driver import KnownWorldThreatGeometry
from mc2p.skills.ranged_evidence import ShotEvidence
from mc2p.skills.ranged_shot import BOW_MAX_FLIGHT_TICKS, AimBlock, AimRequest, AimSolution
from mc2p.skills.stand_policy import Body, DistanceSpec, EscapeThreat, StandDecision, StandPolicy, StandStatus
from mc2p.skills.standoff import StandoffHeight, standoff_region
from mc2p.skills.threat_cost_recipe import ThreatCostRecipe
from mc2p.skills.threat_spatial_risk import arrow_exposure
from mc2p.skills.strategy_options import (
    ApproachEstimate, CoverExecution, DECISION_INTERVAL_TICKS, EngageEstimate,
    EVADE_START_TICKS, RULE_VERSION, SCHEMA_VERSION, StrategySelector, ThreatEstimate,
    estimate_retreat_opening, opening_loss, short_horizon_loss, short_horizon_loss_with_sources,
)
from mc2p.skills.target_track import GroundStatus, TargetSample, TargetTrack
from mc2p.skills.threat_assessment import SpeciesProfile
from mc2p.skills.projectile_motion import ARROW_ENTITY_TYPE
from mc2p.skills.threat_facts import (
    ThreatFact, ThreatFacts, ThreatFactsSnapshot, ThreatSourceSample,
)
from mc2p.skills.threat_reaction import (
    REACTION_HORIZON_TICKS, PreparedAttackEvaluation, ReactionBody, ReactionEvidence,
    evaluate_earliest_attacks_by_identity, prepare_attack_evaluation, ranged_cover_at_stands,
    stationary_contact_ticks,
)


MAX_CONFIRMED_STRIKES = 16
MAX_UNCONFIRMED_STRIKES = 2
MAX_REACQUIRE_LOOKS = 20
UNREACHABLE_WAIT_NS = 5_000_000_000
LOST_TARGET_SEARCH_NS = 10_000_000_000
_HOLD_REFRESH_BLOCKS = .5
_DEFAULT_TARGET_HEIGHT_BLOCKS = 1.95
TARGET_SELF_DESTRUCTED = "target_self_destructed"
CROSSBOW_BLOCKED_TICKS = 10
CROSSBOW_RELOAD_RESPONSE_TICKS = 2


# D159 §13 T262 / D170: combat geometry retains the existing 2.2/.5 stand;
# fallback width follows follow's 1.0 block, with no combat retreat.
COMBAT_DISTANCE_SPEC = DistanceSpec(
    stand_distance_blocks=COMBAT_STAND_DISTANCE_BLOCKS,
    arrival_half_extent_blocks=COMBAT_GOAL_RADIUS_BLOCKS,
    fallback_arrival_half_extent_blocks=1.0,
    resume_distance_blocks=2.8,
    retreat_distance_blocks=0.0,
    target_still_displacement_blocks=1.0,
    standoff_source="line",
    track_moving_target=True,
    height_policy="span_self_and_stand",
    max_stand_to_target_blocks=2.95,
)
RANGED_COMBAT_DISTANCE_SPEC = replace(COMBAT_DISTANCE_SPEC, stand_distance_blocks=1.65)
def _flat_direct_path_clear(
    world, own_pos: Vec3V0, target_pos: Vec3V0, *, known_only: bool = False, cell_cache=None,
) -> bool:
    """True when the straight flat-ground line to target has no known obstacle or pit."""
    if world is None:
        return not known_only
    dx = target_pos.x - own_pos.x
    dz = target_pos.z - own_pos.z
    dist = math.hypot(dx, dz)
    if dist <= 0.5 and cell_cache is None:
        return True
    if dist > 12.0:
        return False
    def cell(key):
        if cell_cache is None:
            return world.cell(key)
        if key not in cell_cache:
            cell_cache[key] = world.cell(key)
        return cell_cache[key]

    body_y = math.floor(own_pos.y)
    steps = max(1, int(math.ceil(dist / 0.5)))
    seen: set[tuple[int, int]] = set()
    for i in range(steps + 1):
        frac = i / steps
        bx = math.floor(own_pos.x + dx * frac)
        bz = math.floor(own_pos.z + dz * frac)
        if (bx, bz) in seen:
            continue
        seen.add((bx, bz))
        for cy in (body_y, body_y + 1):
            fact = cell((bx, cy, bz))
            if known_only and fact.knowledge is CellKnowledge.UNKNOWN:
                return False
            if (fact.knowledge is CellKnowledge.BLOCK
                    and fact.block is not None
                    and fact.block.collision_kind != "empty"):
                return False
        floor_fact = cell((bx, body_y - 1, bz))
        if known_only and floor_fact.knowledge is CellKnowledge.UNKNOWN:
            return False
        if floor_fact.knowledge is CellKnowledge.AIR:
            return False
        if (floor_fact.knowledge is CellKnowledge.BLOCK
                and floor_fact.block is not None
                and floor_fact.block.collision_kind in {"empty", "unsupported"}):
            return False
    return True


def _aim_turn_ticks(angles: tuple[float, float], yaw: float, pitch: float) -> int:
    return max(
        1,
        math.ceil(abs(wrap(angles[0] - yaw)) / FAST_STEP_DEGREES),
        math.ceil(abs(angles[1] - pitch) / OBSERVATION_AIM_PITCH_DEGREES_PER_TICK),
    )


def _strike_snapshot(strike_driver: MeleeStrikeDriver) -> dict:
    """Read-only snapshot of strike driver state/reason/receipt for task evidence."""
    report = strike_driver.report
    req_seq = None
    receipt_status = None
    try:
        attempt = strike_driver.attempt_report
        req_seq = attempt.action_request_sequence_id
        receipt_status = attempt.receipt_status
    except ContractViolation:
        pass
    reason = report.reason
    receipt_reason = (
        reason.removeprefix("client_rejected/")
        if isinstance(reason, str) and reason.startswith("client_rejected/")
        else None
    )
    return {
        "state": report.state,
        "reason": reason,
        "request_seq": req_seq,
        "receipt_reason": receipt_reason,
        "receipt_status": receipt_status,
    }


PURSUIT_DEADLINE_RESERVE_NS = 100_000_000
INITIAL_TARGET_FACT_WAIT_NS = 1_000_000_000
TERMINAL_RELEASE_LEASE_NS = 3_000_000_000


class MovingMeleeFrameTiming:
    """Measure mutually exclusive spans within one opt-in driver tick."""

    COMPONENTS = (
        "observe_ms", "stand_update_ms", "reach_prepare_ms",
        "strike_ms", "runtime_outside_backend_ms", "other_driver_ms",
    )

    def __init__(self, clock_ns=time.perf_counter_ns) -> None:
        self._clock_ns = clock_ns
        self.reset()

    def reset(self) -> None:
        self._elapsed_ns = dict.fromkeys(self.COMPONENTS, 0)
        self._nested_ns = 0

    def measure(self, component, call, *args, **kwargs):
        parent_nested = self._nested_ns
        self._nested_ns = 0
        started = self._clock_ns()
        try:
            return call(*args, **kwargs)
        finally:
            elapsed = self._clock_ns() - started
            self._elapsed_ns[component] += elapsed - self._nested_ns
            self._nested_ns = parent_nested + elapsed

    @contextmanager
    def _track(self, owner, name, component):
        original = getattr(owner, name)
        saved = vars(owner).get(name)
        had_override = name in vars(owner)

        def measured(*args, **kwargs):
            return self.measure(component, original, *args, **kwargs)

        setattr(owner, name, measured)
        try:
            yield
        finally:
            if had_override:
                setattr(owner, name, saved)
            else:
                delattr(owner, name)

    @contextmanager
    def track_driver(self, driver: MovingMeleeDriver):
        with ExitStack() as spans:
            if isinstance(driver, MovingMeleeDriver):
                spans.enter_context(self._track(driver, "_observe", "observe_ms"))
                spans.enter_context(self._track(driver, "_update_distance", "stand_update_ms"))
                reach = driver.reach
                if reach is not None:
                    spans.enter_context(self._track(reach, "prepare", "reach_prepare_ms"))
                for name in ("control_frame", "step"):
                    spans.enter_context(self._track(driver.runtime, name, "runtime_outside_backend_ms"))
                driver._frame_timing = self
                spans.callback(setattr, driver, "_frame_timing", None)
            yield

    def components_ms(self, outside_backend_ns: int, backend_elapsed_ns: int) -> dict[str, float]:
        values = self._elapsed_ns.copy()
        runtime = "runtime_outside_backend_ms"
        values[runtime] = max(0, values[runtime] - backend_elapsed_ns)
        values["other_driver_ms"] = max(0, outside_backend_ns - sum(values.values()))
        return {name: ns / 1_000_000 for name, ns in values.items()}


@dataclass(frozen=True, slots=True)
class MovingMeleeReportV2:
    state: str
    reason: str
    target_revision: int
    confirmed_hits: int
    attack_submissions: int
    reapproaches: int
    engagement_position_uses: int
    last_health_points: float | None
    external_motion_events: int
    external_recoveries_completed: int
    active_recovery_generation: int | None
    attack_retry: AttackRetryLedgerV1
    task_outcome: AttackTaskOutcome | None
    terminal: bool
    schema_version: str = "mc2p.moving-melee-report.v2"
    navigation_reason: str | None = None
    navigation_continuation_detail: str | None = None
    strike_yield_frames: int = 0
    reacquire_yield_frames: int = 0
    continuous_recoveries_completed: int = 0
    weapon_switches: int = 0


class _SightReactionGeometry:
    """Read-only ReactionGeometry adapter backed by Reach.point_sight_clear."""

    __slots__ = ("_sight_clear",)

    def __init__(self, sight_clear: Callable[[Vec3V0, Vec3V0], bool]) -> None:
        self._sight_clear = sight_clear

    def separation(self, sample, body, trajectory, horizon_ticks, *, now_ns):
        return ReactionEvidence(None, (), ("unknown_geometric_separation",))

    def line_of_sight(self, start, end) -> ReactionEvidence:
        clear = self._sight_clear(Vec3V0(*start), Vec3V0(*end))
        return ReactionEvidence(bool(clear), ("known_world_sight",))

    def known_line_of_fire(self, start, end) -> bool:
        return self._sight_clear(Vec3V0(*start), Vec3V0(*end), require_known=True)


@dataclass(frozen=True, slots=True)
class _EncounterAuth:
    """Target authorisation: a species/radius encounter or a single track_id."""

    encounter: MeleeEncounterV1 | None = None
    track_id: str | None = None

    @property
    def is_single_identity(self) -> bool:
        return self.encounter is None

    def allows_entity_sample(self, sample: ThreatSourceSample) -> bool:
        if self.encounter is not None:
            return sample.entity_type in self.encounter.entity_types
        return self.track_id is not None and sample.visual_track_id == self.track_id

    def allows_position(self, position: tuple[float, float, float]) -> bool:
        return True if self.encounter is None else self.encounter.contains_position(position)

    def includes_threat(self, entity_type: str | None) -> bool:
        scope = None if self.encounter is None else self.encounter.threat_entity_types
        return scope is None or entity_type == ARROW_ENTITY_TYPE or entity_type in scope


@dataclass(slots=True)
class _TargetRecord:
    """Per-identity combat tracking, engagement memory and hit accounting (D174)."""

    identity: str
    track_id: str | None
    entity_type: str | None
    track: TargetTrack
    combat_target: CombatTargetV1 | None = None
    engagement: EngagementStateV1 | None = None
    fact: TargetPositionFactV1 | None = None
    last_direct_sighting: tuple[int, int] | None = None
    last_engagement_sequence: int | None = None
    last_health: float | None = None
    confirmed_hits: int = 0
    last_hit_tick: int | None = None
    target_airborne_since_hit: bool = False
    reacquire_attempts: int = 0
    seen_in_range: bool = False
    dead: bool = False
    dead_reason: str | None = None
    lost: bool = False
    last_tactics: combat_tactics.TacticsDecision | None = None
    last_explosion_signal: combat_tactics.ExplosionSignal | None = None
    last_explosion_world_tick: int | None = None
    sound_explosion_signal: combat_tactics.ExplosionSignal | None = None


@dataclass(frozen=True, slots=True)
class _CrossbowShot:
    slot: int
    target: str
    aim: AimSolution
    request: int
    before: ObservationSnapshotV3


class _HandContributor:
    """One operation at a time through the task's hand source."""

    def __init__(self, runtime: PlayerRuntimeV1, clock_ns: Callable[[], int]) -> None:
        self._runtime = runtime
        self._clock = clock_ns
        self._source: IntentSourceV1 | None = None
        self._sequence = 0
        self._operation = None
        self._if_look_rejected = None
        self._require_look = False
        self._intent_id: str | None = None
        self.switches = 0
        self.block_facing_yields = 0
        self.owns_use = False
        self.applied_request = None

    def arm(self, operation, *, if_look_rejected=None, require_look=False) -> _HandContributor:
        self.applied_request = None
        self._operation = operation
        self._if_look_rejected = if_look_rejected
        self._require_look = require_look
        return self

    def _ensure_source(self) -> IntentSourceV1:
        if self._source is None or not self._runtime.has_ordered_source(self._source):
            self._source = self._runtime.register_ordered_source("melee-hand")
        return self._source

    def prepare(self, look_accepted: bool, deadline_ns: int) -> tuple[ControlFrameProposalV1, ...]:
        assert self._operation is not None
        if self._require_look and not look_accepted:
            return ()
        if not look_accepted and self._if_look_rejected is not None:
            self._operation = self._if_look_rejected
        if isinstance(self._operation, UseItemV1) and not look_accepted:
            self.block_facing_yields += 1
        source = self._ensure_source()
        self._runtime.cancel_source(source.source_id)
        self._sequence += 1
        now_ns = self._clock()
        observation = self._runtime.observation
        intent_id = ordered_intent_id(source, self._sequence)
        intent = ActionIntentV1(
            intent_id=intent_id,
            source_id=source.source_id,
            episode_id=observation.episode_id,
            observation_sequence_id=observation.sequence_id,
            priority=ActionPriorityV0.TASK,
            submitted_at_monotonic_ns=now_ns,
            expires_at_monotonic_ns=deadline_ns,
            operation=self._operation,
        )
        self._intent_id = intent_id
        return (ControlFrameProposalV1((OrderedIntentV1(source, self._sequence, intent),)),)

    def adopt(self, result: RuntimeStepResultV1) -> None:
        intent_id = self._intent_id
        self._intent_id = None
        if (intent_id is not None and result.decision is not None
                and ("operation", intent_id) in result.decision.selected_intents):
            if result.observation is not None:
                self.applied_request = result.decision.action.request_sequence_id
            if isinstance(self._operation, SelectHotbarV1):
                self.switches += 1
            elif result.observation is not None:
                own = result.observation.self_state.value
                self.owns_use = own is not None and own.is_using_item and own.active_hand == "off_hand"
        self.release()

    def discard(self) -> None:
        self._intent_id = None
        self._operation = None
        self.release()

    def release(self) -> tuple[str, ...]:
        source = self._source
        self._source = None
        self._intent_id = None
        self._operation = None
        if source is None:
            return ()
        if self._runtime.state is RuntimeStateV1.READY and self._runtime.has_ordered_source(source):
            self._runtime.cancel_source(source.source_id)
            self._runtime.unregister_ordered_source(source)
        return (source.source_id,)


class MovingMeleeDriver:
    def __init__(
        self,
        runtime: PlayerRuntimeV1,
        navigation_session: NavigationSessionPort,
        *,
        clock_ns: Callable[[], int] = time.perf_counter_ns,
        profiles=None,
        search_worker=None,
        terrain_change: str = "off",
        strategy_record: Callable[[dict], None] | None = None,
        strategy_context: dict | None = None,
        evade_task: tuple[str, str] | None = None,
    ) -> None:
        if (type(runtime) is not PlayerRuntimeV1
                or not isinstance(navigation_session, NavigationSessionPort)):
            raise ContractViolation("moving melee requires Runtime/navigation session")
        if runtime.state is not RuntimeStateV1.READY \
                or type(runtime.observation) is not ObservationSnapshotV3:
            raise ContractViolation("moving melee requires ready V3 Runtime")
        self._terrain_change_policy = entity_terrain_change_policy(terrain_change)
        self.terrain_change = terrain_change
        self.runtime = runtime
        self.navigation_session = navigation_session
        self._clock = clock_ns
        self._profiles = profiles
        self._search_worker = search_worker
        self.reach: Reach | None = None
        self.gaze: GazeArbiter | None = None
        self.frame: EntityFrame | None = None
        self.stand: StandPolicy | None = None
        self._frame_timing: MovingMeleeFrameTiming | None = None
        self._distance_sample: tuple[str, int, int, str | None] | None = None
        self._distance_started = False
        self._discarded_observation: tuple[str, int] | None = None
        self._initial_fact_deadline_ns = 0
        self._initial_fact_pending = False
        self._pending_terminal: tuple[MovingMeleePhase, str] | None = None
        self._navigation_reason: str | None = None
        self._unreachable_since_ns: int | None = None
        self._search_started_ns: int | None = None
        self._search_sweep: ScanPlan | None = None
        self._was_in_attack_distance: bool | None = None
        self._left_attack_distance = False
        self._target: CombatTargetV1 | None = None
        self._deadline_ns = 0
        self._phase = MovingMeleePhase.ACQUIRE_VISIBLE_TARGET
        self._reason = "not_started"
        self._confirmed_hits = 0
        self._completed_attack_submissions = 0
        self._strike_yield_frames = 0
        self._attack_attempt_sequence = 0
        self._attack_retry = AttackRetryLedgerV1()
        self._attack_task_outcome: AttackTaskOutcome | None = None
        self._reapproaches = 0
        self._engagement_position_uses = 0
        self._reacquire_yield_frames = 0
        self._seen_terrain_confirmations = 0
        self._pending_target: CombatTargetV1 | None = None
        self.strike_driver: MeleeStrikeDriver | None = None
        self._strike_interrupted_for_continuous_recovery = False
        self._weapon_profiles = hand.default_weapon_profiles()
        self._hand_switch = _HandContributor(runtime, clock_ns)
        self._timed_defense: combat_tactics.TimedDefense | None = None
        self._dodge_side = 1
        self._last_block_event = 0
        self._last_strike_snapshot: dict | None = None
        self._started = False
        self._auth: _EncounterAuth | None = None
        self._task_id: str | None = None
        self._goal_id: str | None = None
        self._episode_id: str | None = None
        self._target_revision = 0
        self._threat_facts: ThreatFacts | None = None
        self._threat_snapshot: ThreatFactsSnapshot | None = None
        self._identities: dict[str, _TargetRecord] = {}
        self._current_identity: str | None = None
        self._strike_identity: str | None = None
        self._pending_switch_reason = "initial"
        self._last_target_track_id: str | None = None
        self._target_switches: list[tuple[int, str | None, str, str]] = []
        self._target_choice_sequence: int | None = None
        self._footwork_sequence: int | None = None
        self._killed_track_ids: list[str] = []
        self._killed_reasons: dict[str, str] = {}
        self._lost_track_ids: list[str] = []
        self._last_contact_by_id: dict[str, int | None] = {}
        self._initial_scan_sweep: ScanPlan | None = None
        self._initial_scan_done = False
        self.strategy: StrategySelector | None = None
        self._approach_probe = None
        self._strategy_record = strategy_record
        self._strategy_context = strategy_context or {}
        self._strategy_initial: dict | None = None
        self._shot_evidence: ShotEvidence | None = None
        self._bow_draw: tuple[str, str] | None = None
        self._bow_aim_observation: int | None = None
        self._bow_abort_slot: int | None = None
        self._bow_stand = None
        self._crossbow_load_target: str | None = None
        self._crossbow_load_released = False
        self._crossbow_aim_observation: int | None = None
        self._crossbow_blocked_since: int | None = None
        self._crossbow_shot: _CrossbowShot | None = None
        self._crossbow_after_fire = False
        self._crossbow_needs_reload = False
        self._encounter_outcome: str | None = None
        self._evade_task = evade_task

    @property
    def track(self) -> TargetTrack | None:
        rec = self._current_record()
        return None if rec is None else rec.track

    @property
    def _engagement(self) -> EngagementStateV1 | None:
        rec = self._current_record()
        return None if rec is None else rec.engagement

    @property
    def _fact(self) -> TargetPositionFactV1 | None:
        rec = self._current_record()
        return None if rec is None else rec.fact

    @property
    def _last_direct_sighting(self) -> tuple[int, int] | None:
        rec = self._current_record()
        return None if rec is None else rec.last_direct_sighting

    @property
    def _last_health(self) -> float | None:
        rec = self._current_record()
        return None if rec is None else rec.last_health

    @property
    def _reacquire_attempts(self) -> int:
        rec = self._current_record()
        return 0 if rec is None else rec.reacquire_attempts

    @property
    def current_target_track_id(self) -> str | None:
        return None if self._target is None else self._target.track_id

    @property
    def target_switches(self) -> tuple[tuple[int, str | None, str, str], ...]:
        return tuple(self._target_switches)

    @property
    def killed_track_ids(self) -> tuple[str, ...]:
        return tuple(self._killed_track_ids)

    @property
    def killed_reasons(self) -> dict[str, str]:
        return dict(self._killed_reasons)

    @property
    def lost_track_ids(self) -> tuple[str, ...]:
        return tuple(self._lost_track_ids)

    @property
    def lost_target_count(self) -> int:
        return len(self._lost_track_ids)

    @property
    def approach_driver(self) -> RuntimeNavigationDriver | None:
        """Current distance navigation owner for existing evidence readers."""
        if self.reach is None or self.reach.navigation.source is None:
            return None
        return self.reach.navigation

    @property
    def recovery_driver(self) -> ExternalMotionRecoveryDriver | None:
        return None if self.reach is None else self.reach.recovery_driver

    @property
    def encounter_outcome(self) -> str | None:
        return self._encounter_outcome

    @property
    def report(self) -> MovingMeleeReportV2:
        revision = self._target_revision if self._target is None else self._target.revision
        active_attacks = 0 if self.strike_driver is None else self.strike_driver.report.attack_submissions
        reach = self.reach
        recovery = None if reach is None else reach.recovery_driver
        active_recovery = None if recovery is None else recovery.report.active_generation
        return MovingMeleeReportV2(
            self._phase.value, self._reason, revision, self._confirmed_hits,
            self._completed_attack_submissions + active_attacks,
            self._reapproaches, self._engagement_position_uses, self._last_health,
            0 if reach is None else reach.external_motion_events,
            0 if reach is None else reach.external_recoveries_completed,
            active_recovery, self._attack_retry, self._attack_task_outcome,
            self._phase in {
                MovingMeleePhase.COMPLETE, MovingMeleePhase.FAILED,
                MovingMeleePhase.CANCELLED, MovingMeleePhase.NEEDS_TASK_DECISION,
            },
            navigation_reason=self._navigation_reason,
            navigation_continuation_detail=(None if reach is None
                                            else reach.navigation_continuation_detail),
            strike_yield_frames=self._strike_yield_frames,
            reacquire_yield_frames=self._reacquire_yield_frames,
            continuous_recoveries_completed=(
                0 if reach is None else reach.continuous_recoveries_completed),
            weapon_switches=self._hand_switch.switches,
        )

    @property
    def last_external_motion_observation(self) -> ObservationSnapshotV3 | None:
        """The exact formal sample that produced the newest external event."""
        return None if self.reach is None else self.reach.last_external_motion_observation

    @property
    def last_external_motion_detected_at_ns(self) -> int | None:
        return None if self.reach is None else self.reach.last_external_motion_detected_at_ns

    def diagnostics(self) -> dict:
        reach = self.reach
        report = None if reach is None else reach.report
        goal = None if reach is None else reach.active_goal
        blocked = reach is not None and reach.status in WAITING_STATUSES
        return {
            "state": self._phase.value,
            "status": self._reason,
            "blocked": blocked,
            "blocked_reason": reach.wait_reason if blocked else None,
            "revision": 0 if reach is None else reach.revision,
            "mode": None if reach is None else reach.mode,
            "reach": None if reach is None else reach.status.value,
            "nav_state": None if report is None else report.state.value,
            "nav_reason": None if report is None else report.reason,
            "goal": None if goal is None else [round(v, 3) for v in goal.region.as_tuple()],
            "destination": (None if reach is None or reach.destination is None
                            else reach.destination.kind),
            "gaze": (None if self.gaze is None or self.gaze.last_kind is None
                     else self.gaze.last_kind.name.lower()),
            "hits": self._confirmed_hits,
        }

    def _update_threat_facts(
        self, observation: ObservationSnapshotV3, decision_time_ns: int,
    ) -> None:
        facts = self._threat_facts
        if facts is None or observation.episode_id != self._episode_id:
            return
        if (decision_time_ns < observation.received_at_monotonic_ns
                or decision_time_ns < facts._last_now
                or observation.sequence_id < facts._last_sequence):
            return
        delta = facts.update(observation, now_ns=decision_time_ns)
        self._threat_snapshot = facts.snapshot(decision_time_ns)
        if delta.reidentified:
            self._reidentify_records(delta.reidentified)
        for identity in delta.self_destructed:
            record = self._identities.get(identity)
            if record is not None and not record.dead:
                self._mark_identity_dead(record, reason=TARGET_SELF_DESTRUCTED)

    def _reidentify_records(self, reidentified: tuple[tuple[str, str], ...]) -> None:
        for old_id, new_id in reidentified:
            if old_id == new_id:
                continue
            if self.strategy is not None:
                self.strategy.reidentify_threat(old_id, new_id)
            old_rec = self._identities.pop(old_id, None)
            if old_rec is not None:
                existing = self._identities.get(new_id)
                if existing is None:
                    old_rec.identity = new_id
                    self._identities[new_id] = old_rec
                else:
                    existing.confirmed_hits = max(existing.confirmed_hits, old_rec.confirmed_hits)
                    existing.seen_in_range = existing.seen_in_range or old_rec.seen_in_range
                    existing.dead = existing.dead or old_rec.dead
                    if existing.dead_reason is None and old_rec.dead_reason is not None:
                        existing.dead_reason = old_rec.dead_reason
                    if old_rec.track_id is not None and existing.track_id is None:
                        existing.track_id = old_rec.track_id
                    if old_rec.entity_type is not None and existing.entity_type is None:
                        existing.entity_type = old_rec.entity_type
                    if old_rec.engagement is not None and (
                        existing.engagement is None or old_rec.engagement.engagement_granted
                    ):
                        existing.engagement = old_rec.engagement
                        existing.combat_target = old_rec.combat_target
                    if old_rec.last_hit_tick is not None and (
                        existing.last_hit_tick is None or old_rec.last_hit_tick > existing.last_hit_tick
                    ):
                        existing.last_hit_tick = old_rec.last_hit_tick
                        existing.target_airborne_since_hit = old_rec.target_airborne_since_hit
            if self._current_identity == old_id:
                self._current_identity = new_id
            if self._strike_identity == old_id:
                self._strike_identity = new_id

    def _threat_fact_for(
        self, identity: str | None, track_id: str | None = None,
    ) -> ThreatFact | None:
        snapshot = self._threat_snapshot
        if snapshot is None:
            return None
        if identity is not None:
            for entry in snapshot.entries:
                if entry.identity == identity:
                    return entry
        if track_id is not None:
            for entry in snapshot.entries:
                if track_id in entry.visual_track_ids:
                    return entry
        return None

    def _valid_sample_for(
        self, identity: str | None, source: str, track_id: str | None = None,
    ) -> ThreatSourceSample | None:
        entry = self._threat_fact_for(identity, track_id)
        if entry is None:
            return None
        for sample in entry.sources:
            if sample.source == source and sample.validity == "valid":
                return sample
        return None

    def _ensure_record(
        self,
        identity: str,
        *,
        track_id: str | None,
        entity_type: str | None,
        seen_in_range: bool = False,
    ) -> _TargetRecord:
        record = self._identities.get(identity)
        if record is None:
            record = _TargetRecord(
                identity=identity,
                track_id=track_id,
                entity_type=entity_type,
                track=TargetTrack(still_displacement_blocks=1.0),
                seen_in_range=seen_in_range,
            )
            self._identities[identity] = record
        else:
            if track_id is not None:
                record.track_id = track_id
            if entity_type is not None:
                record.entity_type = entity_type
            if seen_in_range:
                record.seen_in_range = True
                if record.lost:
                    record.lost = False
                    if record.track_id in self._lost_track_ids:
                        self._lost_track_ids.remove(record.track_id)
        return record

    def _record_by_track_id(self, track_id: str) -> _TargetRecord | None:
        for record in self._identities.values():
            if record.track_id == track_id:
                return record
        return None

    def _current_record(self) -> _TargetRecord | None:
        if self._current_identity is None:
            return None
        return self._identities.get(self._current_identity)

    def _sync_navigation_track_id(self, track_id: str | None) -> None:
        if self.reach is None:
            return
        record = None if track_id is None else self._record_by_track_id(track_id)
        use_targeting = record is not None and record.last_explosion_signal is not None
        self.reach.navigation._observation_request = ObservationRequestV3(
            "interaction_v1" if use_targeting else "navigation_v1", entity_track_id=track_id,
        )

    @staticmethod
    def _observed_dead_track_ids(observation: ObservationSnapshotV3) -> frozenset[str]:
        dead: set[str] = set()
        if (observation.perception.status is FieldStatusV0.VALID
                and observation.perception.value is not None):
            for entity in observation.perception.value.visible_entities:
                if entity.pose == "dying":
                    dead.add(entity.track_id)
        tracked = observation.tracked_entity.value
        if tracked is not None and (tracked.is_dead or tracked.pose == "dying"):
            dead.add(tracked.track_id)
        return frozenset(dead)

    def _mark_identity_dead(
        self, record: _TargetRecord, *, reason: str = "target_dead",
    ) -> None:
        was_dead = record.dead
        record.dead = True
        if record.dead_reason is None:
            record.dead_reason = reason
        if record.lost:
            record.lost = False
            if record.track_id is not None and record.track_id in self._lost_track_ids:
                self._lost_track_ids.remove(record.track_id)
        if record.dead_reason == TARGET_SELF_DESTRUCTED:
            return
        # A dying entity can reappear under its visual identity after aggro ends.
        if not was_dead and record.track_id not in self._killed_track_ids:
            self._initial_scan_done = False
            self._initial_scan_sweep = None
        if record.track_id is not None and record.track_id not in self._killed_track_ids:
            self._killed_track_ids.append(record.track_id)
        if record.track_id is not None and record.track_id not in self._killed_reasons:
            self._killed_reasons[record.track_id] = record.dead_reason

    def _mark_identity_lost(self, record: _TargetRecord) -> None:
        record.lost = True
        if record.track_id is not None and record.track_id not in self._lost_track_ids:
            self._lost_track_ids.append(record.track_id)

    def _has_fresh_live_threat_in_range(self) -> bool:
        if self._auth is None or self._auth.is_single_identity or self._threat_snapshot is None:
            return False
        for entry in self._threat_snapshot.entries:
            rec = self._identities.get(entry.identity)
            if rec is not None and rec.dead:
                continue
            for sample in entry.sources:
                if (sample.validity == "valid"
                        and self._auth.allows_entity_sample(sample)
                        and self._auth.allows_position(sample.position)):
                    return True
        return False

    def _check_encounter_completion(self) -> tuple[MovingMeleePhase, str] | None:
        if self._auth is None:
            return None
        if self._auth.is_single_identity:
            rec = self._current_record()
            if rec is not None and rec.dead:
                reason = TARGET_SELF_DESTRUCTED if rec.dead_reason == TARGET_SELF_DESTRUCTED else "target_dead"
                return MovingMeleePhase.COMPLETE, reason
            return None
        seen = [r for r in self._identities.values() if r.seen_in_range]
        alive_unlost = [r for r in seen if not r.dead and not r.lost]
        if alive_unlost or self._has_fresh_live_threat_in_range():
            return None
        if seen and all(r.dead for r in seen) and any(
                r.dead_reason == TARGET_SELF_DESTRUCTED for r in seen):
            return MovingMeleePhase.COMPLETE, TARGET_SELF_DESTRUCTED
        if not self._initial_scan_done:
            return None
        if not seen:
            return MovingMeleePhase.COMPLETE, "encounter_complete"
        if not self._killed_track_ids:
            return MovingMeleePhase.FAILED, "encounter_targets_lost"
        return MovingMeleePhase.COMPLETE, "encounter_complete"

    def _observe_explosion(self, record: _TargetRecord, observation: ObservationSnapshotV3) -> None:
        if record.dead:
            return
        fact = self._threat_fact_for(record.identity, record.track_id)
        fuse_ticks = None if fact is None else fact.ignition_fuse_ticks
        last = record.last_explosion_signal
        record.sound_explosion_signal = None if fuse_ticks is None else combat_tactics.ExplosionSignal(
            1, None, last is not None and last.charged, fuse_ticks,
        )
        if record.track_id is None:
            return
        tracked = observation.tracked_entity.value
        same_track = tracked is not None and tracked.track_id == record.track_id
        vision = self._current_vision_sample(record, observation)
        entity = tracked if same_track else vision
        world_tick = observation.world_time_ticks.value
        if entity is not None:
            record.last_explosion_signal = combat_tactics.ExplosionSignal.from_entity(entity)
            if record.last_explosion_signal.direction is not None:
                record.sound_explosion_signal = None
            record.last_explosion_world_tick = world_tick
        last = record.last_explosion_signal
        linked_blast = any(
            event.damage_type in {"minecraft:explosion", "minecraft:player_explosion"}
            and record.track_id in (event.source_entity_ref, event.direct_source_entity_ref)
            and world_tick is not None and 0 <= world_tick - event.world_tick <= 2
            for event in observation.damage_events
        )
        # A normal strike leaves a client living entity in the dying pose.
        # A near-full fuse followed by removal and loss of aggro also identifies
        # a detonation outside damage range, where no damage packet is sent.
        vanished_at_full_fuse = (
            entity is None and last is not None and last.direction == 1
            and last.progress is not None and last.progress >= .9
            and world_tick is not None and record.last_explosion_world_tick is not None
            and 0 <= world_tick - record.last_explosion_world_tick <= 4
            and self._target is not None and self._target.track_id == record.track_id
            and observation.tracked_entity.reason_code == "entity_unavailable"
            and self._valid_sample_for(record.identity, "server_aggro", record.track_id) is None
        )
        if linked_blast or vanished_at_full_fuse:
            self._mark_identity_dead(record, reason=TARGET_SELF_DESTRUCTED)

    def _movement_tick_of(self, observation: ObservationSnapshotV3) -> int:
        own = observation.self_state.value
        if own is None or own.movement_tick_id is None:
            return 0
        return own.movement_tick_id

    def _held_weapon(self, observation: ObservationSnapshotV3) -> hand.WeaponProfile:
        inventory = (
            observation.inventory.value
            if observation.inventory.status is FieldStatusV0.VALID else None
        )
        held_item_id = (
            None if inventory is None or inventory.main_hand.empty
            else inventory.main_hand.item_id
        )
        return self._weapon_profiles.profile_for(held_item_id)

    def _current_vision_sample(
        self, record: _TargetRecord, observation: ObservationSnapshotV3,
    ) -> ThreatSourceSample | None:
        vision = self._valid_sample_for(record.identity, "vision", record.track_id)
        if vision is None or vision.sampling_basis[0] != observation.sequence_id:
            return None
        return vision

    @staticmethod
    def _vision_relative(vision: ThreatSourceSample, own) -> tuple[Vec3V0, Vec3V0] | None:
        if vision.relative_position is not None and vision.relative_velocity is not None:
            return Vec3V0(*vision.relative_position), Vec3V0(*vision.relative_velocity)
        if own is None:
            return None
        return (
            Vec3V0(
                vision.position[0] - own.position.x,
                vision.position[1] - own.position.y,
                vision.position[2] - own.position.z,
            ),
            Vec3V0(
                vision.velocity[0] - own.velocity.x,
                vision.velocity[1] - own.velocity.y,
                vision.velocity[2] - own.velocity.z,
            ),
        )

    def _engagement_event_for(
        self,
        record: _TargetRecord,
        observation: ObservationSnapshotV3,
        *,
        kind: EngagementEventKind,
        requested_track_id: str | None,
        observed_dead: bool = False,
    ) -> EngagementEventV1:
        assert record.combat_target is not None
        target = record.combat_target
        vision = self._current_vision_sample(record, observation)
        rel = None if vision is None else self._vision_relative(vision, observation.self_state.value)
        visible_rel = None if rel is None else rel[0]
        tracked = observation.tracked_entity.value
        same_tracked = tracked is not None and tracked.track_id == target.track_id
        unavailable = (
            visible_rel is None
            and not same_tracked
            and requested_track_id == target.track_id
            and observation.tracked_entity.reason_code in {
                "entity_unavailable", "not_living_entity", "player_or_world_missing",
            }
        )
        return EngagementEventV1(
            kind, target.task_id, target.goal_id, target.revision, target.episode_id,
            observation.episode_id, target.track_id, observation.sequence_id,
            observation.client_sample.completed_at_monotonic_ns,
            observation.received_at_monotonic_ns,
            visible_rel,
            not unavailable,
            bool((same_tracked and (tracked.is_dead or tracked.pose == "dying")) or observed_dead),
        )

    def _resolve_record_fact(
        self,
        record: _TargetRecord,
        observation: ObservationSnapshotV3,
        decision_time_ns: int,
    ) -> TargetPositionFactV1 | None:
        state = record.engagement
        target = record.combat_target
        if state is None or target is None:
            return None
        if (not state.active or state.awaiting_continuity_reanchor
                or (target.task_id, target.goal_id, target.revision,
                    target.episode_id, target.track_id)
                != (state.task_id, state.goal_id, state.target_revision,
                    state.episode_id, state.track_id)
                or observation.episode_id != state.episode_id
                or observation.sequence_id != state.last_observation_sequence_id
                or observation.client_sample.completed_at_monotonic_ns
                    != state.last_client_completed_at_monotonic_ns
                or observation.received_at_monotonic_ns != state.last_received_at_monotonic_ns
                or decision_time_ns < observation.received_at_monotonic_ns
                or decision_time_ns - observation.received_at_monotonic_ns > POSITION_FRESHNESS_NS):
            return None
        tracked = observation.tracked_entity.value
        same_tracked = tracked is not None and tracked.track_id == target.track_id
        vision = self._current_vision_sample(record, observation)
        rel = None if vision is None else self._vision_relative(vision, observation.self_state.value)
        if rel is not None:
            return TargetPositionFactV1(
                target.track_id, TargetPositionSource.VISION,
                rel[0], rel[1],
                observation.sequence_id, observation.received_at_monotonic_ns,
                tracked.health_points if same_tracked else None,
                tracked.max_health_points if same_tracked else None,
                tracked.is_dead if same_tracked else None,
            )
        if (not state.engagement_granted or state.grant_basis != RETALIATION_GRANT
                or not same_tracked or tracked.is_dead or not tracked.is_loaded):
            return None
        return TargetPositionFactV1(
            target.track_id, TargetPositionSource.ENGAGEMENT,
            tracked.relative_position, tracked.relative_velocity,
            observation.sequence_id, observation.received_at_monotonic_ns,
            tracked.health_points, tracked.max_health_points, tracked.is_dead,
        )

    def _record_sample_details(
        self,
        record: _TargetRecord,
        observation: ObservationSnapshotV3,
        own,
    ) -> tuple[TargetSample, str | None, Vec3V0 | None, int]:
        assert record.fact is not None
        fact = record.fact
        tracked = observation.tracked_entity.value
        same_tracked = tracked is not None and tracked.track_id == record.track_id
        vision = self._current_vision_sample(record, observation)
        if fact.source is TargetPositionSource.VISION and vision is not None:
            position = Vec3V0(*vision.position)
            on_ground = vision.on_ground
            size_tuple = vision.size
            height = size_tuple[1]
            entity_type = vision.entity_type
            bbox = Vec3V0(*size_tuple)
            hurt_ticks = 0 if vision.hurt_animation_ticks is None else vision.hurt_animation_ticks
            seq = vision.sampling_basis[0]
        else:
            relative = fact.relative_position
            position = Vec3V0(
                own.position.x + relative.x,
                own.position.y + relative.y,
                own.position.z + relative.z,
            )
            on_ground = tracked.is_on_ground if same_tracked else None
            bbox = (
                tracked.bounding_box_size
                if same_tracked and tracked.bounding_box_size is not None
                else None
            )
            height = _DEFAULT_TARGET_HEIGHT_BLOCKS if bbox is None else bbox.y
            entity_type = tracked.entity_type if same_tracked else record.entity_type
            hurt_ticks = 0
            seq = fact.observation_sequence_id
        sample = TargetSample(
            position,
            "vision" if fact.source is TargetPositionSource.VISION else "engagement",
            seq,
            own.movement_tick_id,
            on_ground,
            height,
        )
        return sample, entity_type, bbox, hurt_ticks

    def _feed_record_track(
        self,
        record: _TargetRecord,
        observation: ObservationSnapshotV3,
        world,
        now_ns: int,
    ) -> None:
        own = observation.self_state.value
        if record.fact is None or own is None:
            record.track.observe(None, None, now_ns)
            return
        sample, _, _, _ = self._record_sample_details(record, observation, own)
        record.track.observe(sample, world, now_ns)

    def _observe(
        self,
        kind: EngagementEventKind = EngagementEventKind.OBSERVED,
        *,
        update_distance: bool = True,
        target_identity: str | None = None,
    ) -> None:
        observation = self.runtime.observation
        if type(observation) is not ObservationSnapshotV3:
            self._phase, self._reason = MovingMeleePhase.FAILED, "observation_unavailable"
            return
        assert self._auth is not None
        decision_time_ns = self._clock()
        self._update_threat_facts(observation, decision_time_ns)
        if self._target is not None:
            linked = self._threat_fact_for(self._current_identity, self._target.track_id)
            if (linked is not None and self._current_identity is not None
                    and linked.identity != self._current_identity):
                self._reidentify_records(((self._current_identity, linked.identity),))
        snapshot = self._threat_snapshot
        if snapshot is not None:
            for entry in snapshot.entries:
                valid = [
                    s for s in entry.sources
                    if s.validity == "valid" and self._auth.allows_entity_sample(s)
                ]
                if not valid:
                    continue
                in_range = any(self._auth.allows_position(s.position) for s in valid)
                if not in_range and entry.identity not in self._identities:
                    continue
                track_id = next(
                    (s.visual_track_id for s in valid if s.visual_track_id is not None),
                    entry.visual_track_ids[0] if entry.visual_track_ids else None,
                )
                self._ensure_record(
                    entry.identity,
                    track_id=track_id,
                    entity_type=valid[0].entity_type,
                    seen_in_range=in_range,
                )
        dead_track_ids = self._observed_dead_track_ids(observation)
        requested_track_id = None if self._target is None else self._target.track_id
        world = None
        for identity, record in tuple(self._identities.items()):
            observed_dead = False
            if dead_track_ids:
                if record.track_id is not None and record.track_id in dead_track_ids:
                    observed_dead = True
                else:
                    entry = self._threat_fact_for(identity, record.track_id)
                    observed_dead = (
                        entry is not None
                        and any(tid in dead_track_ids for tid in entry.visual_track_ids)
                    )
            if observed_dead and not record.dead:
                self._mark_identity_dead(record, reason="observed_dead")
            species = combat_tactics.species_profile_for(record.entity_type)
            if species is not None and species.explosion is not None:
                self._observe_explosion(record, observation)
            if ((record.dead and identity != self._current_identity)
                    or record.lost or record.track_id is None):
                record.fact = None
                if record.dead and identity != self._current_identity:
                    record.track.observe(None, None, decision_time_ns)
                continue
            if record.combat_target is None:
                record.combat_target = CombatTargetV1(
                    self._task_id or "melee-encounter",
                    self._goal_id or "melee-encounter-goal",
                    1,
                    self._episode_id or observation.episode_id,
                    record.track_id,
                )
            elif record.combat_target.track_id != record.track_id:
                record.combat_target = CombatTargetV1(
                    record.combat_target.task_id,
                    record.combat_target.goal_id,
                    record.combat_target.revision + 1,
                    record.combat_target.episode_id,
                    record.track_id,
                )
                record.engagement = EngagementStateV1.for_target(record.combat_target)
            if record.engagement is None:
                record.engagement = EngagementStateV1.for_target(record.combat_target)
            rec_kind = (
                kind
                if (kind is EngagementEventKind.CANCELLED
                    or (kind is EngagementEventKind.CONFIRMED_HIT
                        and identity == (target_identity or self._strike_identity or self._current_identity)))
                else EngagementEventKind.OBSERVED
            )
            event = None
            if not (rec_kind is EngagementEventKind.OBSERVED
                    and observation.sequence_id == record.engagement.last_observation_sequence_id):
                event = self._engagement_event_for(
                    record, observation, kind=rec_kind,
                    requested_track_id=requested_track_id,
                    observed_dead=observed_dead,
                )
                record.engagement = advance_engagement(record.engagement, event)
            record.fact = self._resolve_record_fact(record, observation, decision_time_ns)
            if event is not None and identity == self._current_identity:
                self.runtime.record_task_event("moving_engagement", {
                    "schema_version": "mc2p.moving-engagement.v1",
                    "episode_id": observation.episode_id,
                    "task_id": record.combat_target.task_id,
                    "goal_id": record.combat_target.goal_id,
                    "target_revision": record.combat_target.revision,
                    "track_id": record.combat_target.track_id,
                    "decision_time_ns": decision_time_ns,
                    "event": event,
                    "state": record.engagement,
                    "fact": record.fact,
                })
            if record.fact is not None:
                if record.fact.source is TargetPositionSource.VISION:
                    record.last_direct_sighting = (
                        record.fact.received_at_monotonic_ns,
                        record.fact.observation_sequence_id,
                    )
                if record.track_id == requested_track_id or record.fact.health_points is not None:
                    record.last_health = record.fact.health_points
                if (record.fact.source is TargetPositionSource.ENGAGEMENT
                        and record.fact.observation_sequence_id != record.last_engagement_sequence):
                    self._engagement_position_uses += 1
                    record.last_engagement_sequence = record.fact.observation_sequence_id
                if identity != self._current_identity:
                    if world is None and self.reach is not None:
                        world = self.reach.navigation.session.ingest(observation).world
                    self._feed_record_track(record, observation, world, decision_time_ns)
            else:
                record.track.observe(None, None, decision_time_ns)
        if self._fact is not None:
            self._clear_search()
            self._initial_fact_pending = False
            if update_distance:
                self._update_distance(observation)

    def _new_navigation_driver(self) -> RuntimeNavigationDriver:
        track_id = None if self._target is None else self._target.track_id
        return RuntimeNavigationDriver(
            self.runtime, self.navigation_session, clock_ns=self._clock,
            observation_request=ObservationRequestV3(
                "navigation_v1", entity_track_id=track_id,
            ),
        )

    def _hold(self, position: Vec3V0, reason: str, now_ns: int) -> None:
        current = self.reach.destination
        if (current is None or current.kind != "hold"
                or math.dist((position.x, position.y, position.z),
                             (current.anchor.x, current.anchor.y, current.anchor.z)) > _HOLD_REFRESH_BLOCKS):
            self.reach.set_destination(self.reach.hold_destination(position, reason), now_ns)
        else:
            self.reach.set_destination(current, now_ns)

    def _self_damaged_on_observation(self, observation: ObservationSnapshotV3) -> bool:
        if self.reach is None:
            return False
        if self.reach.self_damage_pending:
            return True
        event = self.reach.last_external_motion_event
        return (
            event is not None
            and event.episode_id == observation.episode_id
            and event.observation_sequence_id == observation.sequence_id
            and event.source in {
                ExternalMotionSource.DAMAGE_KNOCKBACK,
                ExternalMotionSource.DAMAGE_WITH_UNVERIFIED_MOTION,
            }
        )

    def _prepare_contact_evaluation(
        self, observation: ObservationSnapshotV3, now_ns: int,
    ) -> PreparedAttackEvaluation | None:
        own = observation.self_state.value
        snapshot = self._threat_snapshot
        if own is None or snapshot is None or not snapshot.entries:
            return None
        if (self._auth is not None and self._auth.encounter is not None
                and self._auth.encounter.threat_entity_types is not None):
            snapshot = replace(snapshot, entries=tuple(
                fact for fact in snapshot.entries
                if any(self._auth.includes_threat(sample.entity_type) for sample in fact.sources)
            ))
        own_pos = (own.position.x, own.position.y, own.position.z)
        body = ReactionBody(
            position=own_pos,
            velocity=(own.velocity.x, own.velocity.y, own.velocity.z),
            candidate_speed_upper=None,
            on_ground=own.is_on_ground,
        )
        geometry = (
            None if self.reach is None
            else _SightReactionGeometry(self.reach.point_sight_clear)
        )
        return prepare_attack_evaluation(
            snapshot, body, now_ns=max(now_ns, snapshot.decision_ns), geometry=geometry,
        )

    def _compute_contact_estimates(
        self, prepared: PreparedAttackEvaluation | None,
    ) -> dict[str, int | None]:
        if prepared is None:
            self._last_contact_by_id = {}
            return {}
        own_pos = prepared.body.position
        trajectory = ((0, own_pos), (REACTION_HORIZON_TICKS, own_pos))
        by_id = evaluate_earliest_attacks_by_identity(prepared, trajectory=trajectory)
        self._last_contact_by_id = by_id
        return by_id


    def _strategy_samples(self):
        for fact in self._threat_snapshot.entries:
            record = self._identities.get(fact.identity)
            if record is not None and record.dead:
                continue
            valid = tuple(s for s in fact.sources if s.validity == "valid")
            if not valid:
                continue
            sample = next((s for s in valid if s.source == "vision"), valid[0])
            if not self._auth.includes_threat(sample.entity_type):
                continue
            species = combat_tactics.species_profile_for(sample.entity_type)
            if sample.entity_type != ARROW_ENTITY_TYPE and (species is None or not species.attack_damage_points):
                continue
            aggro = any(s.source == "server_aggro" for s in valid)
            attack = (self._auth.allows_entity_sample(sample)
                      and self._auth.allows_position(sample.position))
            yield fact, sample, species, record, aggro, attack

    def _stopping_contacts(self, prepared, own):
        if prepared is None:
            return {}
        body = prepared.body
        retention = self.reach.navigation.session.profiles.ground.velocity_retention_per_tick
        x, y, z = body.position
        vx, vz = own.velocity.x, own.velocity.z
        path = [(0, body.position)]
        for tick in range(1, 6):
            x, z = x + vx, z + vz
            vx, vz = vx * retention, vz * retention
            path.append((tick, (x, y, z)))
        path.append((REACTION_HORIZON_TICKS, path[-1][1]))
        return evaluate_earliest_attacks_by_identity(prepared, trajectory=tuple(path))

    def _strategy_notice(self, observation, own, **values):
        if self._strategy_record is None:
            return
        if self._strategy_initial is None:
            self._strategy_initial = {
                "position": [own.position.x, own.position.y, own.position.z],
                "health": own.health_points, "yaw": own.yaw_degrees,
            }
        encounter = self._auth.encounter
        self._strategy_record({
            "schema_version": SCHEMA_VERSION, "rule_version": RULE_VERSION,
            "run": observation.episode_id, "seed": None,
            **self._strategy_context, "initial_conditions": self._strategy_initial,
            "task_id": self._task_id,
            "observation": {"episode_id": observation.episode_id, "sequence_id": observation.sequence_id,
                            "tick": self._movement_tick_of(observation),
                            "world_tick": observation.world_time_ticks.value},
            "authorization": {"attack": sorted(encounter.entity_types),
                              "threats": (None if encounter.threat_entity_types is None
                                          else sorted(encounter.threat_entity_types)),
                              "center": encounter.center, "radius_blocks": encounter.radius_blocks,
                              "reserve_health": encounter.reserve_health,
                              "terrain_change": self.terrain_change},
            **values,
        })

    def _finish_strategy(self, observation, outcome):
        if self.strategy is None or type(observation) is not ObservationSnapshotV3:
            return
        own = observation.self_state.value
        if own is None:
            return
        result = self.strategy.finish(self._movement_tick_of(observation), own.health_points, outcome)
        if result is not None:
            self._strategy_notice(observation, own, event="outcome", **result)

    def _bow_choice(self, observation):
        inventory = observation.inventory.value
        if observation.inventory.status is not FieldStatusV0.VALID or inventory is None:
            return None
        return hand.bow_choice(inventory)

    def _crossbow_choice(self, observation):
        inventory = observation.inventory.value
        if observation.inventory.status is not FieldStatusV0.VALID or inventory is None:
            return None
        return hand.crossbow_choice(inventory)

    def _ranged_target(self, observation, own, profile):
        record = self._current_record()
        if (record is None or record.dead or record.track_id is None or record.fact is None
                or own is None or own.eye_height_blocks is None
                or observation.perception.status is not FieldStatusV0.VALID):
            return None
        vision = self._current_vision_sample(record, observation)
        if (vision is None or not self._auth.allows_entity_sample(vision)
                or not self._auth.allows_position(vision.position)):
            return None
        world = self.reach._current_world()
        self._feed_record_track(record, observation, world, self._clock())
        estimate = record.track.estimate
        position = estimate.position
        vx, vz = estimate.velocity_blocks_per_tick
        sample_tick = estimate.sample_movement_tick
        age = 0 if sample_tick is None else max(0, self._movement_tick_of(observation) - sample_tick)

        def box(x, y, z, width, height, depth):
            return (x - width / 2, y, z - depth / 2, x + width / 2, y + height, z + depth / 2)

        feet = own.position
        entities = {
            entity.track_id: box(feet.x + entity.relative_position.x, feet.y + entity.relative_position.y,
                                 feet.z + entity.relative_position.z, entity.bounding_box_size.x,
                                 entity.bounding_box_size.y, entity.bounding_box_size.z)
            for entity in observation.perception.value.visible_entities
            if entity.entity_type not in (ARROW_ENTITY_TYPE, "minecraft:spectral_arrow")
        }
        inherited = (own.velocity.x, 0. if own.is_on_ground else own.velocity.y, own.velocity.z)
        request = AimRequest(
            (feet.x, feet.y + own.eye_height_blocks, feet.z), profile.full_launch_speed,
            box(position.x, position.y, position.z, *vision.size), (vx, 0., vz), age, BOW_MAX_FLIGHT_TICKS,
            inherited if profile.inherits_shooter_velocity else (0., 0., 0.),
        )
        return request, world, entities, record.track_id

    def _melee_first_hit(self, observation, own, record, weapon, world, walk_speed):
        """Use a proven flat approach or the admitted Reach route to a swing stand."""
        if record is None or record.dead or record.fact is None:
            return QueryStatus.NEEDS_INFORMATION, None, ()
        origin = (own.position.x, own.position.y, own.position.z)
        rel = record.fact.relative_position
        target = Vec3V0(own.position.x + rel.x, own.position.y + rel.y, own.position.z + rel.z)
        strike = combat_tactics.estimate_strike_ticks(
            weapon=weapon, attack_cooldown=1. if own.attack_cooldown is None else own.attack_cooldown,
            target_hurt_ticks=0,
        ) + 2
        if (abs(rel.y) <= .6 and self._within_attack_distance(record.fact)
                and self._has_visible_aim_point(observation)):
            return QueryStatus.FEASIBLE, math.ceil(strike), ()
        distance = math.hypot(rel.x, rel.z)
        if abs(rel.y) <= .6 and distance > 0.0:
            scale = max(0., distance - COMBAT_STAND_DISTANCE_BLOCKS) / distance
            stand = Vec3V0(own.position.x + rel.x * scale, own.position.y, own.position.z + rel.z * scale)
            end = (stand.x, stand.y, stand.z)
            if (KnownWorldThreatGeometry(world).flat_path((origin, end))
                    and self.reach.sight_clear(stand, target, record.track.estimate.height_blocks)):
                travel = max(1, math.ceil(distance * scale / walk_speed) + 2)
                return QueryStatus.FEASIBLE, math.ceil(max(strike, travel) + 1), ((travel, end),)
        state = self.reach.status
        destination = self.reach.destination
        if (state in (ReachStatus.UNREACHABLE, ReachStatus.BLOCKED) and destination is not None
                and destination.kind not in ("hold", "bow_stand")):
            if self.reach.wait_reason == "search_timeout":
                return QueryStatus.NEEDS_INFORMATION, None, ()
            return QueryStatus.BLOCKED, None, ()
        route = self.reach.navigation.session.body_route_snapshot
        if route is not None and state is ReachStatus.MOVING and route.goal_state == self.reach.active_goal:
            end = self.reach.goal_surface(route.goal_state)
            if (end is not None and abs(end[1] - target.y) <= .6
                    and math.hypot(end[0] - target.x, end[2] - target.z) <= MAX_COARSE_ATTACK_DISTANCE_BLOCKS
                    and self.reach.sight_clear(Vec3V0(*end), target, record.track.estimate.height_blocks)):
                actions = route.action_route.actions[self.reach.report.action_index or 0:]
                path = []
                previous = origin
                elapsed = 0
                for action in actions:
                    fixed = getattr(action, "fixed_route", None)
                    if fixed is None:
                        surface = getattr(action, "end_surface", None)
                        point = (surface.position if surface is not None else
                                 (action.edge.end[0] + .5, action.edge.end[1], action.edge.end[2] + .5))
                        elapsed += math.ceil(action.edge.cost_seconds * 20)
                        path.append((elapsed, point))
                        previous = point
                    else:
                        for waypoint in fixed.points:
                            point = (waypoint.x, waypoint.y, waypoint.z)
                            if point != previous:
                                elapsed += math.ceil(math.dist(previous, point) / walk_speed)
                                path.append((elapsed, point))
                                previous = point
                return QueryStatus.FEASIBLE, math.ceil(max(strike, elapsed)), tuple(path)
        return QueryStatus.NEEDS_INFORMATION, None, ()

    @staticmethod
    def _first_hit_loss(prepared, threats, eta, hurt, path=()):
        if prepared is not None and path:
            last_tick, end = path[-1]
            if eta > last_tick:
                path = (*path, (eta, end))
            contacts = evaluate_earliest_attacks_by_identity(prepared, trajectory=path)
            threats = tuple(replace(threat, contact_ticks=contacts.get(threat.identity)) for threat in threats)
        return short_horizon_loss(threats, eta, hurt)

    def _ranged_stand(self, own, profile, context, walk_speed):
        request, world, entities, identity = context
        geometry = KnownWorldThreatGeometry(world)
        return self.stand.bow_stand(
            Body(own.position, own.yaw_degrees, own.is_on_ground), own.eye_height_blocks, world,
            target_box=request.target_box, velocity=request.target_velocity,
            sample_age_ticks=request.sample_age_ticks, entities=entities, target_identity=identity,
            profile=profile, walk_speed=walk_speed,
            flat_reachable=lambda a, b: geometry.flat_path(((a.x, a.y, a.z), (b.x, b.y, b.z))),
            unreachable=self.reach.unreachable_keys,
        )

    def _crossbow_estimate(self, observation, own, choice, walk_speed, prepared, threats):
        inventory = observation.inventory.value
        loaded = hand.crossbow_loaded(inventory.main[choice.slot])
        if self.strike_driver is not None or (
                not loaded and own.game_mode != "creative" and not hand.arrow_count(inventory)):
            return None
        profile = ranged_profile_for(choice.item_id)
        context = self._ranged_target(observation, own, profile)
        if context is None:
            return None
        stand = self._ranged_stand(own, profile, context, walk_speed)
        if stand is None:
            return None
        switch = int(not hand.holding(inventory, choice))
        load = 0 if loaded else profile.full_draw_ticks
        ticks = switch + load + stand.travel_ticks + 1 + stand.aim.flight_ticks
        path = ()
        if stand.destination is not None:
            feet, end = own.position, stand.destination.anchor
            start = (feet.x, feet.y, feet.z)
            finish = (end.x, end.y, end.z)
            # Reach can advance toward the shot stand during loading, using
            # vanilla's reduced movement input until the charge is observed.
            travel = stand.travel_ticks
            path = ((switch, start),) if switch else ()
            if load:
                progress = min(travel, load * profile.movement_multiplier)
                point = tuple(a + (b - a) * progress / travel for a, b in zip(start, finish))
                path += ((switch + load, point),)
                travel = math.ceil(travel - progress)
            if travel:
                path += ((switch + load + travel, finish),)
        hurt = own.hurt_animation_ticks or 0
        if self._crossbow_needs_reload and load:
            _, upper = self._first_hit_loss(prepared, threats, load + CROSSBOW_RELOAD_RESPONSE_TICKS, hurt, path)
            if own.health_points - upper < self._auth.encounter.reserve_health:
                return None
        return EngageEstimate(
            {"weapon": "crossbow", "item_id": profile.item_id, "target": context[3], "slot": choice.slot,
             "destination": None if stand.destination is None else stand.destination.goal.region.as_tuple(),
             "switch_ticks": switch, "travel_ticks": stand.travel_ticks, "load_ticks": load,
             "flight_ticks": stand.aim.flight_ticks},
            QueryStatus.FEASIBLE, ticks, self._first_hit_loss(prepared, threats, ticks, hurt, path),
        )

    def _engage_weapons(self, observation, own, choice, crossbow_choice, prepared, threats):
        inventory = observation.inventory.value
        record = self._current_record()
        world = self.reach._current_world()
        profiles = self.reach.navigation.session.profiles
        walk = profiles.ground
        walk_speed = walk.maximum_speed_blocks_per_second * walk.tick_seconds
        sprint = walk if profiles.ground_modes is None else profiles.ground_modes.require(MovementMode.SPRINT).motion
        sprint_speed = sprint.maximum_speed_blocks_per_second * sprint.tick_seconds
        melee_choice = hand.choose_weapon(inventory, self._weapon_profiles)
        melee_weapon = (self._weapon_profiles.default if melee_choice is None
                        else self._weapon_profiles.profile_for(melee_choice.item_id))
        status, eta, path = self._melee_first_hit(observation, own, record, melee_weapon, world, sprint_speed)
        hurt = own.hurt_animation_ticks or 0
        target = None if record is None else record.track_id
        melee = EngageEstimate({"weapon": "melee", "item_id": melee_weapon.item_id, "target": target,
                                "reach_status": self.reach.status.value, "reach_reason": self.reach.wait_reason},
                               status, eta, self._first_hit_loss(prepared, threats, eta or EVADE_START_TICKS,
                                                                hurt, path))
        profile = None if choice is None else ranged_profile_for(choice.item_id)
        context = (self._ranged_target(observation, own, profile)
                   if profile is not None and self.strike_driver is None
                   and hand.can_fire_bow(inventory, game_mode=own.game_mode)
                   else None)
        bow = None
        self._bow_stand = None if context is None else self._ranged_stand(own, profile, context, walk_speed)
        stand = self._bow_stand
        if stand is not None:
            switch = int(not hand.holding(inventory, choice))
            draw = max(0, profile.full_draw_ticks - hand.bow_draw_ticks(observation))
            ticks = switch + stand.travel_ticks + draw + 1 + stand.aim.flight_ticks
            path = ()
            if stand.destination is not None:
                point = stand.destination.anchor
                path = ((stand.travel_ticks, (point.x, point.y, point.z)),)
            bow = EngageEstimate(
                {"weapon": "bow", "item_id": profile.item_id, "target": target, "slot": choice.slot,
                 "destination": None if stand.destination is None else stand.destination.goal.region.as_tuple(),
                 "switch_ticks": switch, "travel_ticks": stand.travel_ticks,
                 "draw_ticks": draw, "flight_ticks": stand.aim.flight_ticks},
                QueryStatus.FEASIBLE, ticks, self._first_hit_loss(prepared, threats, ticks, hurt, path),
            )
        # Give a newly submitted route its first result. An exploration or
        # a proven prefix that ends outside strike range leaves melee undecided.
        unresolved_can_yield = (self.reach.status in (ReachStatus.UNREACHABLE, ReachStatus.BLOCKED,
                                                     ReachStatus.WAITING_INFO, ReachStatus.EXPLORING)
                                or self.reach.report.route_id is not None or self._crossbow_after_fire)
        crossbow = (None if crossbow_choice is None else
                    self._crossbow_estimate(observation, own, crossbow_choice, walk_speed, prepared, threats))
        return (target, melee, bow, unresolved_can_yield), crossbow

    def _prepare_approach_comparison(self, samples, own, tick, *, at_cover=False) -> bool:
        if self._approach_probe is not None or not own.is_on_ground:
            return False
        hostiles = tuple(item for item in samples if item[2] is not None and (item[4] or item[5]))
        if len(hostiles) != 1:
            return False
        fact, sample, species, _, _, attack = hostiles[0]
        if not attack or species.ranged_attack is None:
            return False
        x, y, z = sample.position
        origin = (own.position.x, own.position.y, own.position.z)
        dx, dz = x - origin[0], z - origin[2]
        distance = math.hypot(dx, dz)
        if not (.5 if at_cover else 3.5) < distance <= 16 or abs(y - origin[1]) > .5:
            return False
        eye = (x, y + 1.74, z)
        rate = species.attack_damage_points / species.damage_interval_ticks
        world = self.reach._current_world()
        # A nearby shadow must be visible in the map before asking for two searches.
        if all(arrow_exposure(world, eye, (origin[0] + dx * along - dz * side / distance,
                    origin[1], origin[2] + dz * along + dx * side / distance), 1.8, rate)
                for along, side in ((0., 0.), (.5, 0.), (.5, -2.), (.5, 2.))):
            return False
        destination = self.stand.attack_approach(
            Body(own.position, own.yaw_degrees, True), Vec3V0(*sample.position), sample.size[1],
            surface=self.reach.goal_surface, sight=self.reach.sight_clear,
        )
        if destination is None:
            return False
        sy = math.floor(origin[1])
        coverage = (math.floor(min(x, origin[0])) - 4, math.floor(max(x, origin[0])) + 4,
                    sy, sy, math.floor(min(z, origin[2])) - 4, math.floor(max(z, origin[2])) + 4)
        recipe = ThreatCostRecipe(f"{self._task_id}-approach", tick, self._threat_snapshot,
                                  coverage, movement_tick=tick, ranged_exposure=(eye, rate))
        if self.reach.compare_approach_routes(destination.goal, recipe):
            self._approach_probe = destination, fact.identity, origin, tick, rate
            return True
        return False

    def _take_approach_comparison(self, own, tick, identities):
        if self._approach_probe is None:
            return None
        result = self.reach.take_approach_comparison()
        if result is None:
            return None
        destination, identity, origin, sampled_tick, rate = self._approach_probe
        self._approach_probe = None
        position = (own.position.x, own.position.y, own.position.z)
        if (result.direct_approach is None or result.exposed_approach is None
                or identity not in identities or not own.is_on_ground
                or tick - sampled_tick > DECISION_INTERVAL_TICKS or math.dist(position, origin) > 1.25):
            return None
        defense = self._timed_defense
        guard_ticks = (max(0, defense.end_tick - tick)
                       if defense is not None and defense.block and self._has_active_hand_use() else 0)
        direct = ApproachEstimate.for_route(result.direct_approach, rate, guard_ticks)
        cover = ApproachEstimate.for_route(result.exposed_approach, rate, guard_ticks)
        return destination, result.path, direct, cover

    def _concealed_stand(self, own, sample, *, shared):
        x, y, z = sample.position
        if abs(y - own.position.y) > .5 or math.hypot(x - own.position.x, z - own.position.z) > 16.:
            return None
        return self.stand.concealed_approach(
            Body(own.position, own.yaw_degrees, own.is_on_ground), (x, y + 1.74, z),
            sample.velocity, self.reach._current_world(), walk_speed=.215, shared=shared,
        )

    def _early_cover(self, samples, own):
        hostiles = [row for row in samples if row[2] is not None and (row[3] or row[4] or row[5])]
        if len(hostiles) != 1 or not own.is_on_ground:
            return None
        fact, sample, species, _, aggro, attack = hostiles[0]
        if not attack or not aggro or sample.source != "server_aggro" or species.ranged_attack is None:
            return None
        stand = self._concealed_stand(own, sample, shared=True)
        return None if stand is None else (fact.identity, *stand)

    def _concealed_route_prefix(self, path, sample, own):
        world = self.reach._current_world()
        x, y, z = sample.position
        eye = (x, y + 1.74, z)
        for i, (a, b) in enumerate(zip(path, path[1:])):
            exposed = any(arrow_exposure(world, eye,
                tuple(p + (q-p)*fraction for p, q in zip(a.position, b.position)), 1.8, 1.)
                for fraction in (0., .5, 1.))
            if exposed:
                if not i:
                    break
                point = Vec3V0(*a.position)
                goal = standoff_region(point, own.position, half_extent_blocks=.18, height=StandoffHeight.AT_STAND)
                stop = Destination(goal, point, "cover_approach", "concealed_approach", urgent=True)
                return stop, path[:i+1], path[i:]
        return None

    def _advance_cover(self, observation, now_ns, own, tick, destination, samples):
        selector = self.strategy
        cover = selector.cover
        workable = (own.is_on_ground and self._fact is not None
                    and self._fact.source is TargetPositionSource.VISION
                    and (cover is None or self._current_identity == cover.identity)
                    and self._can_start_current_strike(observation)
                    and self._has_visible_aim_point(observation))
        replaced = destination is None or destination.kind != "cover_approach"
        arrived = not replaced and self.reach.satisfied
        if cover is None:
            return selector.cover_outcome(tick, workable_swing=workable, arrived=arrived,
                blocked=replaced or self.reach.status in WAITING_STATUSES)
        if cover.attack_started_tick is not None:
            return selector.cover_outcome(tick, workable_swing=workable, arrived=arrived, blocked=replaced)
        sample = next((row[1] for row in samples if row[0].identity == cover.identity and row[5]), None)
        if sample is None or replaced:
            return "cover_route_unavailable"
        if workable:
            return "cover_approach_complete"
        if not arrived:
            return selector.cover_outcome(tick, workable_swing=False, arrived=False, blocked=False)
        if cover.shared:
            stand = self._concealed_stand(own, sample, shared=False)
            cover.shared = False
            if stand is not None and stand[0].goal != destination.goal:
                self.reach.set_destination(stand[0], now_ns)
                self._strategy_notice(observation, own, event="cover_waypoint", executed=selector.execution_ref,
                                      waypoint=stand[0].goal.region.as_tuple())
                return None
        if cover.attack is None:
            if self._approach_probe is not None:
                comparison = self._take_approach_comparison(own, tick, frozenset((cover.identity,)))
                if self._approach_probe is not None:
                    return selector.cover_outcome(tick, workable_swing=False, arrived=False, blocked=False)
                if comparison is not None:
                    cover.attack, path, _, _ = comparison
                    cover.remaining_route = path
                    concealed = self._concealed_route_prefix(path, sample, own)
                    if concealed is not None:
                        stop, prefix, cover.remaining_route = concealed
                        if self.reach.follow_approach(stop, prefix, now_ns):
                            self._strategy_notice(observation, own, event="cover_waypoint",
                                                  executed=selector.execution_ref,
                                                  waypoint=stop.goal.region.as_tuple())
                            return None
            elif not cover.route_requested:
                cover.route_requested = True
                if self._prepare_approach_comparison(samples, own, tick, at_cover=True):
                    return None
        cover.attack_started_tick = tick
        if cover.remaining_route:
            self.reach.follow_approach(cover.attack, cover.remaining_route, now_ns)
        else:
            body = Body(own.position, own.yaw_degrees, own.is_on_ground)
            point = Vec3V0(*sample.position)
            attack = self.stand.attack_approach(body, point, sample.size[1],
                surface=self.reach.goal_surface, sight=self.reach.sight_clear)
            if attack is None:
                # Reach can discover an approach when the far side of the wall is still unknown.
                goal = standoff_region(point, own.position, half_extent_blocks=1.5, height=StandoffHeight.AT_STAND)
                attack = Destination(goal, point, "cover_approach", "aggro_attack_approach", urgent=True)
            self.reach.set_destination(attack, now_ns)
        return None

    def _retreat_exposure(self, candidate, loss_sources, samples, body) -> tuple[bool, str]:
        if candidate is None or not loss_sources:
            return False, "no_improvement"
        if any(source.melee for source in loss_sources):
            return True, "melee"

        archers = {fact.identity: (sample, species) for fact, sample, species, *_ in samples
                   if species is not None and species.ranged_attack is not None}
        if any(source.identity not in archers and source.entity_type != ARROW_ENTITY_TYPE
               for source in loss_sources):
            # The existing explosive retreat and timed defense are unchanged.
            return True, "non_ranged_loss"

        if any(source.entity_type == ARROW_ENTITY_TYPE for source in loss_sources):
            # The live arrow observation has no owner. Require improvement
            # against all observed shooters instead of assigning it to one.
            shooters = tuple(archers.values())
        else:
            shooters = tuple(archers[source.identity] for source in loss_sources)
        if not shooters:
            return False, "no_improvement"

        region = candidate.goal.region
        stand = ((region.min_x + region.max_x) / 2, (region.min_y + region.max_y) / 2,
                 (region.min_z + region.max_z) / 2)
        reasons = set()
        world = self.reach._current_world()
        for sample, species in shooters:
            follow_distance = species.aggro_range_blocks
            if follow_distance is not None and math.dist(sample.position, stand) > follow_distance:
                reasons.add("beyond_follow_distance")
                continue
            x, y, z = sample.position
            eye = (x, y + .875 * sample.size[1], z)
            if arrow_exposure(world, eye, stand, body.size[1], 1.0):
                return False, "no_improvement"
            reasons.add("ranged_blocked")
        if len(reasons) == 2:
            return True, "ranged_blocked_and_beyond_follow_distance"
        return True, reasons.pop()

    def _choose_encounter_strategy(self, observation, now_ns) -> bool:
        selector = self.strategy
        own = observation.self_state.value
        snapshot = self._threat_snapshot
        if selector is None or own is None or own.health_points <= 0 or snapshot is None:
            return False
        bow_choice = None if selector.resident else self._bow_choice(observation)
        crossbow_choice = None if selector.resident else self._crossbow_choice(observation)
        encounter = self._auth.encounter
        tick = self._movement_tick_of(observation)
        fired = self._crossbow_after_fire and not selector.decided_at(tick)
        check_opening = (selector.retreating and not selector.resident
                         and own.movement_tick_id is not None and not selector.decided_at(tick))
        samples = tuple(self._strategy_samples())
        identities = frozenset(fact.identity for fact, _, species, _, aggro, attack in samples
                               if species is not None and (aggro or attack or selector.resident))
        destination = self.reach.destination
        active_goal = self.reach.active_goal
        route = active_goal is not None and self.reach.status not in WAITING_STATUSES
        comparison = None
        concealed = None
        cover_result = None
        if not (selector.resident or selector.retreating or selector.shooting or selector.decided_at(tick)):
            if selector.covering:
                cover_result = self._advance_cover(observation, now_ns, own, tick, destination, samples)
                if cover_result is not None:
                    self._finish_strategy(observation, cover_result)
                    if destination is not None and destination.kind == "cover_approach":
                        self.reach.set_destination(replace(destination, kind="point", reason="engage"), now_ns)
            else:
                comparison = self._take_approach_comparison(own, tick, identities)
                if comparison is None and not selector.cover_attempted:
                    concealed = self._early_cover(samples, own)
        pending = selector.triggers(tick, identities, own.health_points <= encounter.reserve_health,
                                    route, immediate=None, finished=cover_result is not None,
                                    approach_ready=comparison is not None or concealed is not None)
        ammo_exhausted = (selector.bowing and bow_choice is not None
                          and not hand.can_fire_bow(observation.inventory.value, game_mode=own.game_mode)
                          and not selector.decided_at(tick))
        maybe_reflex = any(
            (species is None or (species.explosion is not None and (
                fact.ignition_fuse_ticks is not None or sample.creeper_swell_direction == 1))
             or (aggro or attack) and own.health_points < encounter.reserve_health + species.attack_damage_points)
            for fact, sample, species, _, aggro, attack in samples
        )
        if not (pending or comparison or selector.resident or selector.retreating or maybe_reflex or ammo_exhausted
                or fired):
            selector.triggers(tick, identities, own.health_points <= encounter.reserve_health,
                              route, immediate=False)
            return False
        prepared = self._prepare_contact_evaluation(observation, now_ns)
        contacts = self._stopping_contacts(prepared, own)
        aggro = usable_server_aggro(observation, now_ns)
        aggro_fresh = aggro.status is FieldStatusV0.VALID
        immediate_danger = any(
            contacts.get(contact.identity) is not None
            for contact in (() if prepared is None else prepared.ranged) if contact.flight
        ) or any(
            blast.fuse_ticks is not None and contacts.get(blast.identity) is not None
            for blast in (() if prepared is None else prepared.explosions)
        )
        scoped_contacts = {fact.identity for fact, _, _, _, _, _ in samples}
        danger = immediate_danger or any(
            identity in scoped_contacts and contact is not None and contact <= EVADE_START_TICKS
            for identity, contact in contacts.items()
        )
        threat_aggro = any(item[4] for item in samples)
        valid = aggro_fresh and not any(
            state != "valid" or "truncated" in coverage for _, state, coverage in snapshot.source_status
        )
        finished = selector.retreating and selector.calm(
            observation.sequence_id, valid and own.is_on_ground
            and (not danger if selector.resident else not threat_aggro) and not immediate_danger,
        ) and own.is_on_ground
        body = Body(own.position, own.yaw_degrees, own.is_on_ground)
        retreat_goal = destination if destination is not None and destination.reason == "encounter_retreat" else None
        region = None if retreat_goal is None else retreat_goal.goal.region
        prefix_short = retreat_goal is None or self.reach.satisfied or math.hypot(
            own.position.x - (region.min_x + region.max_x) / 2,
            own.position.z - (region.min_z + region.max_z) / 2,
        ) <= 2.0
        blocking = self._timed_defense
        weapon = self._held_weapon(observation)
        inventory = observation.inventory.value
        shield = None if inventory is None else hand.offhand_blocking_profile(inventory)
        origin = (own.position.x, own.position.y, own.position.z)
        threats = []
        opening_threats = []
        opening_focus = None
        closing_ticks = math.inf
        stationary_contacts = (evaluate_earliest_attacks_by_identity(
            prepared, trajectory=((0, origin), (REACTION_HORIZON_TICKS, origin)),
        ) if check_opening and prepared is not None else {})
        escape_threats = []
        explosions = {} if prepared is None else {blast.identity: blast for blast in prepared.explosions}
        for fact, sample, species, record, has_aggro, attack in samples:
            contact = contacts.get(fact.identity)
            distance = math.dist(origin, sample.position)
            shielded = (blocking is not None and blocking.block
                        and fact.identity in (blocking.identity, blocking.flight_identity))
            blast_escape = False
            damage = (combat_tactics.species_profile_for("minecraft:skeleton").attack_damage_points
                      if species is None else species.attack_damage_points)
            if species is not None and species.explosion is not None:
                radius = species.explosion.radius(bool(sample.creeper_charged))
                blast = explosions.get(fact.identity)
                damage = (0.0 if blast is None or blast.fuse_ticks is None else
                          combat_tactics.explosion_damage(distance, radius))
                tactics = None if record is None else record.last_tactics
                blast_escape = (own.is_on_ground and self.reach.destination is not None
                                and self.reach.destination.kind == "stand_retreat"
                                and tactics is not None and tactics.reason == "escape_blast")
            hp = None if species is None else species.max_health_points
            if record is not None:
                hp = (record.last_health if record.last_health is not None else
                      max(0.0, hp - record.confirmed_hits * weapon.attack_damage) if hp is not None else None)
            threat = ThreatEstimate(
                fact.identity, sample.entity_type, sample.position, distance, contact, hp,
                has_aggro, attack, damage, None if species is None else species.damage_interval_ticks,
                species is not None and species.engagement == "melee",
                blast_escape or (shielded and contact is not None and tick + contact <= blocking.end_tick),
            )
            threats.append(threat)
            if check_opening:
                stationary = stationary_contacts.get(fact.identity)
                opening_threat = replace(
                    threat, contact_ticks=stationary,
                    guarded=shielded and stationary is not None and tick + stationary <= blocking.end_tick,
                )
                opening_threats.append(opening_threat)
                if fact.identity == self._current_identity and attack and species is not None:
                    opening_focus = opening_threat
                    gap = max(0., distance - MAX_COARSE_ATTACK_DISTANCE_BLOCKS)
                    if not gap:
                        closing_ticks = 0.
                    elif has_aggro and species.movement_speed_blocks_per_tick:
                        closing_ticks = gap / species.movement_speed_blocks_per_tick
            if species is not None and (has_aggro or contact is not None):
                escape_threats.append(EscapeThreat(Vec3V0(*sample.position),
                                                   species.aggro_range_blocks or 16.0, sample.size[1]))
        if not escape_threats and immediate_danger:
            escape_threats.extend(EscapeThreat(Vec3V0(*t.position), 16., 0.)
                                  for t in threats if t.contact_ticks is not None)
        # Keep the horizon at the next input the body can actually use.
        response_ticks = 2 if own.is_on_ground else 5
        loss, loss_sources = short_horizon_loss_with_sources(
            tuple(threats), response_ticks, own.hurt_animation_ticks or 0,
        )
        reserve_at_risk = loss[0] > 0 and own.health_points - loss[0] < encounter.reserve_health
        immediate = not selector.retreating and (selector.resident and danger or reserve_at_risk)
        triggers = selector.triggers(
            tick, identities, own.health_points <= encounter.reserve_health, route,
            immediate=immediate, finished=finished or cover_result is not None,
            route_ending=selector.retreating and route and prefix_short and own.is_on_ground,
            approach_ready=comparison is not None or concealed is not None,
        )
        if ammo_exhausted:
            triggers += ("bow_out_of_ammo",)
        if fired:
            triggers += ("crossbow_fired",)
        if selector.retreating and prepared is not None and (
                prepared.ranged or prepared.explosions or blocking is not None):
            blast = next(
                ((possible.identity, Vec3V0(*possible.position), contacts[possible.identity], possible.radius)
                 for possible in prepared.explosions if possible.fuse_ticks is not None
                 and contacts.get(possible.identity) is not None), None,
            )
            self._timed_defense = self._timed_defense_for(
                observation, prepared, contacts, blast, in_melee_range=False,
            )
        if not triggers and not check_opening:
            return False
        if (comparison is None and concealed is None and not selector.cover_attempted
                and not (selector.resident or selector.retreating or selector.shooting)):
            self._prepare_approach_comparison(samples, own, tick)
        opening = opening_weapon = None
        if not selector.resident and not selector.retreating and (
                "fight_started" in triggers or "new_threat" in triggers):
            best_weapon = weapon
            if inventory is not None:
                choice = hand.choose_weapon(inventory, self._weapon_profiles)
                if choice is not None:
                    best_weapon = self._weapon_profiles.profile_for(choice.item_id)
            interval = math.ceil(max(20.0 / best_weapon.attack_speed, 10.0))
            opening_weapon = {"item_id": best_weapon.item_id, "damage": best_weapon.attack_damage,
                              "interval_ticks": interval}
            opening = opening_loss(tuple(threats), best_weapon.attack_damage, interval, shield=shield is not None)
        retreat_route = route and retreat_goal is not None and active_goal == retreat_goal.goal
        reserve_crossed = "reserve_crossed" in triggers
        starts_retreat = not selector.retreating and (
            immediate or (opening is not None and opening > 0
                          and own.health_points - opening < encounter.reserve_health)
        )
        needs_retreat_stand = starts_retreat or (
            triggers and selector.retreating and (not retreat_route or prefix_short or reserve_crossed)
        )
        stand = None
        if body.on_ground and not finished and escape_threats and needs_retreat_stand:
            geometry = KnownWorldThreatGeometry(self.reach._current_world())

            def escape_sight(a, b, height):
                return segment_sight_clear(
                    geometry, Vec3V0(a.x, a.y + 1.62, a.z), Vec3V0(b.x, b.y + .9 * height, b.z),
                )

            stand = self.stand.escape(
                body, retreat_goal, tuple(escape_threats),
                sight=escape_sight, surface_status=self.reach.goal_surface_status,
                flat_reachable=lambda a, b: geometry.flat_path(((a.x, a.y, a.z), (b.x, b.y, b.z))),
                unreachable=self.reach.unreachable_keys,
            )
        candidate = None if stand is None else stand.destination
        status = (QueryStatus.FEASIBLE if candidate is not None
                  else QueryStatus.BLOCKED if stand is not None and stand.reason == "no_retreat_stand"
                  else QueryStatus.NEEDS_INFORMATION)
        if retreat_route and stand is None:
            candidate, status = retreat_goal, QueryStatus.FEASIBLE
        improves_exposure, exposure_reason = self._retreat_exposure(
            candidate, loss_sources, samples, None if prepared is None else prepared.body,
        )
        params = {}
        eta = None
        if candidate is not None:
            goal = candidate.goal.region
            params["destination"] = goal.as_tuple()
            eta = math.ceil(math.hypot((goal.min_x + goal.max_x) / 2 - own.position.x,
                                       (goal.min_z + goal.max_z) / 2 - own.position.z) / .286)
        if stand is not None and stand.observe_point is not None:
            point = stand.observe_point
            params["observe_point"] = (point.x, point.y, point.z)
        if not triggers and check_opening:
            triggers = ("retreat_opening",)
        trapped = status is QueryStatus.BLOCKED and (threat_aggro or immediate_danger)
        retreat_opening = (estimate_retreat_opening(
            tuple(opening_threats), focus=opening_focus,
            health=own.health_points, hurt_ticks=own.hurt_animation_ticks or 0,
            closing_ticks=closing_ticks, weapon_ready_ticks=combat_tactics.estimate_strike_ticks(
                weapon=weapon, attack_cooldown=1. if own.attack_cooldown is None else own.attack_cooldown,
                target_hurt_ticks=0,
            ), contact_horizon_ticks=REACTION_HORIZON_TICKS,
        ) if check_opening else None)
        decision = None
        if triggers:
            engage_ready = bool(self._current_identity or any(t.attack_allowed for t in threats))
            engage_ticks = None
            target = self._current_record()
            if target is not None and target.fact is not None:
                relative = target.fact.relative_position
                travel_ticks = max(0., math.hypot(relative.x, relative.z)
                                   - MAX_COARSE_ATTACK_DISTANCE_BLOCKS) / .286
                strike_ticks = combat_tactics.estimate_strike_ticks(
                    weapon=weapon, attack_cooldown=(
                        1. if own.attack_cooldown is None else own.attack_cooldown),
                    target_hurt_ticks=0,
                )
                engage_ticks = math.ceil(max(travel_ticks, strike_ticks))
            weapons = crossbow_estimate = None
            if bow_choice is not None or crossbow_choice is not None:
                weapons, crossbow_estimate = self._engage_weapons(
                    observation, own, bow_choice, crossbow_choice, prepared, tuple(threats),
                )
            before = selector.execution_ref
            previous_since = selector.active_since
            decision = selector.decide(
                tick=tick, health=own.health_points, reserve=encounter.reserve_health,
                identities=identities, route=route, triggers=triggers,
                engage_ready=engage_ready, engage_ticks=engage_ticks,
                retreat_status=status, retreat_params=params, retreat_ticks=eta,
                improves_exposure=improves_exposure, loss=loss, opening=opening,
                danger=danger, finished=finished,
                approach=(None if comparison is None else (
                    {"destination": comparison[0].goal.region.as_tuple()}, comparison[2], comparison[3])),
                concealed_approach=(None if concealed is None else (
                    {"destination": concealed[1].goal.region.as_tuple(), "target": concealed[0]}, concealed[3])),
                weapons=weapons, crossbow_estimate=crossbow_estimate,
                retreat_opening=retreat_opening, trapped=trapped,
            )
            if fired:
                self._crossbow_after_fire = False
            if before is not None and before != selector.execution_ref and previous_since is not None:
                decision["previous_execution"] = {
                    "executed": before, "outcome": (
                        "option_infeasible" if selector.active is None else str(selector.active.kind) + "_committed"),
                    "elapsed_ticks": tick - previous_since[0],
                    "actual_hp_loss": max(0., previous_since[1] - own.health_points),
                }
        # Submit a destination through Reach before logging its execution
        # revision. The navigation input receipt belongs to the next frame.
        update = None
        if concealed is not None and selector.covering and selector.active_since[0] == tick:
            identity, stand, shared, _ = concealed
            selector.cover = CoverExecution(identity, shared=shared)
            self.gaze.stop_scan()
            self.reach.set_destination(stand, now_ns)
            update = "cover_approach"
        elif comparison is not None and selector.covering and selector.active_since[0] == tick:
            if self.reach.follow_approach(comparison[0], comparison[1], now_ns):
                update = "cover_approach"
            else:
                self._finish_strategy(observation, "cover_route_unavailable")
                decision["executed"] = selector.execution_ref
        if (selector.retreating and stand is not None and candidate is not None and not finished
                and (not retreat_route or candidate.goal != active_goal)):
            update = self.reach.set_destination(candidate, now_ns)
        elif retreat_goal is not None and not finished and decision is not None and (
                decision["reason"].startswith("reengage_")):
            update = self.reach.set_destination(self.reach.hold_destination(own.position, "reengage"), now_ns)
        if decision is not None:
            self._strategy_notice(
                observation, own, event="decision", **decision,
                state={"health": own.health_points, "on_ground": own.is_on_ground,
                       "hurt_ticks": own.hurt_animation_ticks, "main_hand": weapon.item_id,
                       "shield": shield is not None, "shield_active": self._has_active_hand_use(),
                       "threats": [asdict(t) for t in threats], "aggro_fresh": aggro_fresh,
                       "route": route, "stopping_danger": immediate_danger,
                       "calm_frames": selector.calm_frames, "resident": selector.resident,
                       "engage_ready": engage_ready,
                       "finished": finished, "threat_identities": sorted(identities)},
                estimate={"opening_hp_loss": opening, "response_ticks": response_ticks,
                          "opening_weapon": opening_weapon,
                          "short_horizon_hp_loss": loss, "danger": danger,
                          "improves_exposure": improves_exposure,
                          "improves_exposure_reason": exposure_reason,
                          "unguarded_loss_sources": [source.identity for source in loss_sources]},
                execution={"reach_update": update, "reach_revision": self.reach.revision,
                           "reflex_requested": immediate,
                           **({"shared_cover": concealed[2]} if update == "cover_approach"
                              and concealed is not None else {})},
            )
        if finished:
            self._finish_strategy(observation, "disengaged")
            if selector.resident:
                self._encounter_outcome = "disengaged"
                self._hold(own.position, "evade_idle", now_ns)
                self._reason = "idle"
            else:
                self._begin_terminal(MovingMeleePhase.COMPLETE, "disengaged")
        elif selector.retreating:
            if selector.resident:
                self._encounter_outcome = None
            if self.strike_driver is not None:
                if not self.strike_driver.report.terminal:
                    self.strike_driver.interrupt_for_external_motion(BehaviorProfileV0(), "encounter_retreat")
                self._completed_attack_submissions += self.strike_driver.report.attack_submissions
                self.strike_driver = None
                self._strike_identity = None
            self._clear_search()
            if candidate is None and stand is not None and stand.observe_point is not None and status is QueryStatus.NEEDS_INFORMATION:
                self.gaze.want_point(stand.observe_point)
            elif trapped and not selector.resident:
                self._begin_terminal(MovingMeleePhase.NEEDS_TASK_DECISION, "trapped")
                return False
            self._phase, self._reason = MovingMeleePhase.PURSUING, "retreating"
        elif selector.resident:
            self._reason = "idle"
            if stand is not None and stand.observe_point is not None:
                self.gaze.want_point(stand.observe_point)
        elif (decision is not None and decision["reason"] == "observe_first"
              and (immediate or opening is not None and own.health_points - opening < encounter.reserve_health)
              and stand is not None and stand.observe_point is not None):
            self._hold(own.position, "retreat_observe_first", now_ns)
            self.gaze.want_point(stand.observe_point)
            return True
        return False


    def _encounter_sample(
        self, record: _TargetRecord, observation: ObservationSnapshotV3,
    ) -> ThreatSourceSample | None:
        return self._current_vision_sample(record, observation) or self._valid_sample_for(
            record.identity, "server_aggro", record.track_id,
        )

    def _encounter_candidates(
        self, observation: ObservationSnapshotV3, now_ns: int,
    ) -> tuple[combat_tactics.TargetChoiceCandidate, ...]:
        if self._auth is None or self._auth.is_single_identity:
            return ()
        own = observation.self_state.value
        if own is None:
            return ()
        candidates: list[combat_tactics.TargetChoiceCandidate] = []
        contact_by_id = None
        walk = self._profiles.ground
        walk_speed = walk.maximum_speed_blocks_per_second * walk.tick_seconds
        weapon = self._held_weapon(observation)
        attack_cooldown = 1.0 if own.attack_cooldown is None else own.attack_cooldown
        for identity, record in self._identities.items():
            if record.dead or record.lost or record.track_id is None:
                continue
            sample = self._current_vision_sample(record, observation)
            if sample is None:
                if identity == self._current_identity:
                    # Preserve a previously selected focus through sight loss.
                    candidates.append(combat_tactics.TargetChoiceCandidate(
                        identity, record.track_id, math.inf, math.inf, False, record.confirmed_hits,
                        combat_tactics.species_profile_for(record.entity_type),
                    ))
                continue
            if not self._auth.allows_position(sample.position):
                continue
            if contact_by_id is None:
                contact_by_id = self._compute_contact_estimates(
                    self._prepare_contact_evaluation(observation, now_ns),
                )
            x, _, z = sample.position
            dist = math.hypot(x - own.position.x, z - own.position.z)
            contact = contact_by_id.get(identity)
            hittable = (
                record.fact is not None and record.fact.source is TargetPositionSource.VISION
                and dist <= MAX_COARSE_ATTACK_DISTANCE_BLOCKS
                and self._has_visible_aim_point_for(observation, record)
            )
            earliest_strike = math.inf
            if contact is not None and (hittable or dist > MAX_COARSE_ATTACK_DISTANCE_BLOCKS):
                walk_ticks = max(0.0, dist - MAX_COARSE_ATTACK_DISTANCE_BLOCKS) / walk_speed
                ready_ticks = combat_tactics.estimate_strike_ticks(
                    weapon=weapon, attack_cooldown=attack_cooldown,
                    target_hurt_ticks=sample.hurt_animation_ticks or 0,
                )
                earliest_strike = math.ceil(walk_ticks + ready_ticks)
            candidates.append(combat_tactics.TargetChoiceCandidate(
                identity=identity,
                track_id=record.track_id,
                contact_ticks=math.inf if contact is None else float(contact),
                distance_blocks=dist,
                hittable_now=hittable,
                confirmed_hits=record.confirmed_hits,
                species=combat_tactics.species_profile_for(record.entity_type),
                earliest_strike_ticks=earliest_strike,
            ))
        return tuple(candidates)

    def _switch_encounter_target(
        self,
        new_identity: str,
        reason: str,
        observation: ObservationSnapshotV3,
        now_ns: int,
    ) -> None:
        new_record = self._identities[new_identity]
        previous = self._current_record()
        prev_track_id = (
            self._last_target_track_id if previous is None else previous.track_id or previous.identity
        )
        if reason == "initial":
            prev_track_id = None
        self._target_revision += 1
        selected_id = new_record.track_id or new_record.identity
        if prev_track_id != selected_id or reason == "initial":
            self._target_switches.append((
                self._movement_tick_of(observation),
                prev_track_id,
                selected_id,
                reason,
            ))
        self._current_identity = new_identity
        self._last_target_track_id = selected_id
        self._pending_switch_reason = "initial"
        self._initial_scan_sweep = None
        self._distance_sample = None
        self._clear_search()
        self._bind_encounter_track(new_record, observation, now_ns)

    def _bind_encounter_track(self, record: _TargetRecord, observation: ObservationSnapshotV3,
                              now_ns: int) -> None:
        track_id = record.track_id
        if track_id is None:
            # The server identity can own the gaze before vision supplies an attack reference.
            if self.strike_driver is not None and not self.strike_driver.report.terminal:
                assert not self.strike_driver.report.attack_submitted
                self._completed_attack_submissions += self.strike_driver.report.attack_submissions
                self.strike_driver._drop_combat_source()
                self.strike_driver = None
                self._strike_identity = None
            self._target = None
        else:
            self._target = CombatTargetV1(
                self._task_id or "melee-encounter",
                self._goal_id or "melee-encounter-goal",
                self._target_revision,
                self._episode_id or observation.episode_id,
                track_id,
            )
            if self.strike_driver is not None and not self.strike_driver.report.terminal:
                assert not self.strike_driver.report.attack_submitted
                self.strike_driver.replace_target(self._target, now_ns)
                self._strike_identity = record.identity
        self._sync_navigation_track_id(track_id)

    def _evaluate_targets(
        self, observation: ObservationSnapshotV3, now_ns: int,
    ) -> None:
        if self._auth is None or self._auth.is_single_identity:
            return
        if self.strike_driver is not None and (
                self.strike_driver.report.terminal or self.strike_driver.report.attack_submitted
                or self._strike_identity != self._current_identity):
            return
        if self._current_identity is not None and self._target_choice_sequence == observation.sequence_id:
            return
        candidates = self._encounter_candidates(observation, now_ns)
        focus = next((c for c in candidates if c.identity == self._current_identity), None)
        if focus is not None and focus.species is not None and focus.species.explosion is not None:
            # Fuse urgency decides where to escape. A finish on another explosive
            # mob uses the strike boundary without rebinding the encounter focus.
            candidates = tuple(c for c in candidates if c is focus
                               or c.species is None or c.species.explosion is None)
        own = observation.self_state.value
        choice = combat_tactics.choose_target(
            candidates=candidates,
            current_identity=self._current_identity,
            weapon=self._held_weapon(observation),
            no_current_reason=self._pending_switch_reason,
        )
        if choice.switched and choice.identity is not None:
            self._switch_encounter_target(choice.identity, choice.reason, observation, now_ns)
            self._target_choice_sequence = observation.sequence_id
        elif self._current_identity is not None and self._target is None:
            record = self._current_record()
            if record.track_id is not None:
                self._bind_encounter_track(record, observation, now_ns)
            elif choice.identity is None:
                self._mark_identity_lost(record)
                self._current_identity = None
        elif self._current_identity is None:
            # No visible candidate right now; if an alive seen target has a last-seen
            # location, switch to it so lost-target search can locate it.
            unseen = [
                r for r in self._identities.values()
                if r.seen_in_range and not r.dead and not r.lost
                and r.track_id is not None and r.track.estimate.last_seen_position is not None
            ]
            if unseen:
                chosen = min(
                    unseen,
                    key=lambda r: (
                        0.0 if own is None else math.hypot(
                            r.track.estimate.last_seen_position.x - own.position.x,
                            r.track.estimate.last_seen_position.z - own.position.z,
                        ),
                        r.track_id,
                    ),
                )
                self._switch_encounter_target(
                    chosen.identity, self._pending_switch_reason, observation, now_ns,
                )

    def _explosive_aim_ticks(self, record, observation, own, bbox):
        fact = record.fact
        if (fact is None or fact.source is not TargetPositionSource.VISION
                or own.eye_height_blocks is None or bbox is None):
            return None
        rel = fact.relative_position
        if math.hypot(max(0.0, abs(rel.x) - bbox.x / 2),
                      max(0.0, abs(rel.z) - bbox.z / 2)) > MAX_COARSE_ATTACK_DISTANCE_BLOCKS:
            return None
        angles = combat_aim_angles(
            rel, bbox, own.eye_height_blocks, own_position=own.position,
            sight_clear=self.reach.point_sight_clear,
        )
        if angles is None:
            return None
        ray = observation.targeting.value
        ticks = (0 if ray is not None and ray.entity_ref == record.track_id
                 else _aim_turn_ticks(angles, own.yaw_degrees, own.pitch_degrees))
        return ticks + (observation.field_profile != "interaction_v1")

    @staticmethod
    def _swelling_ticks(
        record: _TargetRecord | None, species: SpeciesProfile,
        observation: ObservationSnapshotV3, fact: ThreatFact | None = None,
    ) -> int | None:
        blast = species.explosion
        assert blast is not None
        if record is None:
            # ThreatFacts also contains bystanders outside the attack authorization.
            if fact is None:
                return None
            if fact.ignition_fuse_ticks is not None:
                return fact.ignition_fuse_ticks
            vision = next((sample for sample in fact.sources if sample.source == "vision"), None)
            if vision is None or vision.creeper_swell_direction != 1:
                return None
            tick = observation.self_state.value.movement_tick_id
            observed = fact.swelling_seen_tick
            age = 0 if tick is None or observed is None else max(0, tick - observed)
            progress = vision.creeper_swell_progress
        else:
            if record.sound_explosion_signal is not None:
                return record.sound_explosion_signal.fuse_ticks_remaining
            visual = record.last_explosion_signal
            if visual is None or visual.direction != 1:
                return None
            tick = observation.world_time_ticks.value
            observed = record.last_explosion_world_tick
            age = 0 if tick is None or observed is None else max(0, tick - observed)
            progress = visual.progress
        if age > blast.fuse_ticks:
            return None
        return blast.remaining_ticks(progress, age)

    def _timed_defense_for(self, observation, prepared, contacts, blast, *, in_melee_range):
        own = observation.self_state.value
        tick = own.movement_tick_id
        if tick is None:
            return None
        previous = self._timed_defense
        contact_observed = self._shield_contact_observed(observation)
        if previous is not None and previous.block and contact_observed:
            return None
        if previous is not None and not previous.block and not in_melee_range:
            previous = None
        ranged = () if prepared is None else prepared.ranged
        draw = None if previous is None else next(
            (threat for threat in ranged if threat.identity == previous.identity
             and threat.release_ticks is not None), None)
        if (previous is not None and not previous.block and draw is not None
                and (hit := contacts.get(draw.identity)) is not None):
            return replace(previous, source=Vec3V0(*draw.origin), release_tick=tick + draw.release_ticks,
                           end_tick=tick + hit + 1)
        if previous is not None and tick > previous.end_tick:
            previous = None
        if previous is not None and previous.explosive:
            return previous if blast is not None and blast[0] == previous.identity else None
        equipment = None if observation.inventory.status is not FieldStatusV0.VALID else (
            hand.offhand_blocking_profile(observation.inventory.value))
        if blast is not None and equipment is not None:
            identity, source, fuse, radius = blast
            distance = math.dist((own.position.x, own.position.y, own.position.z),
                                 (source.x, source.y, source.z))
            defense = combat_tactics.respond_to_blast(
                identity, source, tick=tick, blast_in=fuse, distance=distance,
                radius=radius, escape_speed=.286, equipment=equipment,
            )
            if defense is not None:
                return defense
        if previous is not None:
            for contact in ranged:
                if contact.flight and (previous.block or tick >= previous.release_tick):
                    if contact.identity == previous.flight_identity or (
                        previous.flight_identity is None and self._flight_from(previous.source, contact)
                    ):
                        hit = contacts.get(contact.identity)
                        if hit is None:
                            p = prepared.body.position
                            dx, dz = previous.source.x - p[0], previous.source.z - p[2]
                            length = math.hypot(dx, dz)
                            scale = min(.286 * 5 / length, 1.) if length else 0.
                            ahead = (p[0] + dx * scale, p[1], p[2] + dz * scale)
                            hit = contact.contact_ticks(((0, p, 5, ahead),), prepared.body.size, prepared.geometry)
                        if hit is None:
                            return replace(previous, flight_identity=contact.identity) if previous.block else None
                        grace = combat_tactics.RANGED_ARRIVAL_GRACE_TICKS if previous.block else 0
                        return replace(previous, flight_identity=contact.identity, end_tick=tick + hit + grace)
            # Resolve any observed flight before interpreting a late draw as a held shot.
            if previous.flight_identity is not None or (
                previous.block and draw is not None
                and tick > previous.release_tick + combat_tactics.RANGED_DRAW_OBSERVATION_LAG_TICKS + 1
            ):
                return None
            return previous
        if prepared is None:
            return None
        draws = [
            (threat.release_ticks, threat.identity, threat, contacts[threat.identity])
            for threat in prepared.ranged
            if threat.release_ticks is not None and contacts.get(threat.identity) is not None
        ]
        if not draws:
            return None
        release, identity, threat, contact = min(draws)
        model = combat_tactics.species_profile_for(threat.sample.entity_type).ranged_attack
        defense = combat_tactics.respond_to_draw(
            identity, Vec3V0(*threat.origin), tick=tick, release_in=release, contact_in=contact,
            profile=model, equipment=equipment, side=self._dodge_side,
        )
        if defense is not None and not defense.block and not in_melee_range:
            return None
        return defense

    def _shield_contact_observed(self, observation) -> bool:
        newest = max((event.event_sequence_id for event in observation.self_block_events),
                     default=self._last_block_event)
        changed = newest > self._last_block_event
        self._last_block_event = newest
        defense = self._timed_defense
        world_tick = observation.world_time_ticks.value
        return changed or (
            defense is not None and defense.block and not defense.explosive and world_tick is not None
            and any(event.target_is_self and event.damage_type == "minecraft:arrow"
                    and 0 <= world_tick - event.world_tick <= 1
                    for event in observation.damage_events)
        )

    @staticmethod
    def _flight_from(source, contact) -> bool:
        dx, dz = contact.origin[0] - source.x, contact.origin[2] - source.z
        vx, _, vz = contact.sample.velocity
        return (dx * vx + dz * vz >= -.25
                and abs(dx * vz - dz * vx) <= 1.5 * math.hypot(vx, vz))

    def _update_distance(self, observation: ObservationSnapshotV3) -> None:
        own = observation.self_state.value
        if (self.reach is None or self.recovery_driver is not None
                or (self.strategy is not None and self.strategy.shooting)
                or self._pending_terminal is not None or own is None
                or self._self_damaged_on_observation(observation)
                or (self.reach.continuous_recovery_active and not own.is_on_ground)):
            return
        active_identity = self._current_identity
        record = None if active_identity is None else self._identities.get(active_identity)
        if record is None:
            return
        fact = record.fact
        aggro = self._encounter_aggro_facing(observation) if fact is None else None
        if fact is None and aggro is None:
            return
        revision_key = self._current_revision()
        sample_key = observation.episode_id, observation.sequence_id, revision_key, active_identity
        if sample_key == self._distance_sample or self._footwork_sequence == observation.sequence_id:
            return
        track = record.track
        now = self._clock()
        world = self.reach.navigation.session.ingest(observation).world
        if aggro is None:
            sample, entity_type, bbox, hurt_ticks = self._record_sample_details(record, observation, own)
            position = sample.position
            height = sample.height_blocks
            estimate = track.observe(sample, world, now)
        else:
            position = Vec3V0(*aggro.position)
            bbox = Vec3V0(*aggro.size)
            height = bbox.y
            entity_type = aggro.entity_type
            hurt_ticks = 0
            estimate = replace(
                track.estimate, position=position, source=aggro.source, visible=False,
                ground_y=None, ground_status=GroundStatus.UNKNOWN_SUPPORT, still=True,
                velocity_blocks_per_tick=(0.0, 0.0), height_blocks=height,
            )
        species = combat_tactics.species_profile_for(entity_type)
        ranged_target = species is not None and species.ranged_attack is not None
        shield_pursuit = (
            ranged_target and observation.inventory.status is FieldStatusV0.VALID
            and hand.offhand_blocking_profile(observation.inventory.value) is not None
        )
        if shield_pursuit:
            self.stand.set_spec(RANGED_COMBAT_DISTANCE_SPEC)
        elif self.stand.spec is RANGED_COMBAT_DISTANCE_SPEC:
            self.stand.set_spec(COMBAT_DISTANCE_SPEC)
        target_half_width = (
            combat_tactics.DEFAULT_TARGET_HALF_WIDTH_BLOCKS
            if bbox is None else max(bbox.x, bbox.z) / 2.0
        )
        weapon = self._held_weapon(observation)
        attack_cooldown = 1.0 if own.attack_cooldown is None else own.attack_cooldown
        current_tick = own.movement_tick_id
        ticks_since_hit = (
            None if current_tick is None or record.last_hit_tick is None
            else current_tick - record.last_hit_tick
        )
        directly_visible = fact is not None and fact.source is TargetPositionSource.VISION

        def aim_sight(stand: Vec3V0, target: Vec3V0, target_height: float) -> bool:
            size = bbox if bbox is not None else Vec3V0(
                2.0 * target_half_width, target_height, 2.0 * target_half_width,
            )
            return has_visible_aim_point(
                stand, target, size, self.reach.point_sight_clear,
            )

        sight_clear = directly_visible and aim_sight(own.position, position, height)
        explosive = species is not None and species.explosion is not None
        aim_ticks = None
        if explosive and self.reach.navigation._observation_request.field_profile != "interaction_v1":
            self._sync_navigation_track_id(record.track_id)
        if explosive and sight_clear:
            aim_ticks = self._explosive_aim_ticks(record, observation, own, bbox)
        is_melee_species = species is not None and species.engagement == "melee"
        flat_clear = (
            is_melee_species
            and estimate.ground_status is GroundStatus.STANDING
            and abs(position.y - own.position.y) <= combat_tactics.FLAT_GROUND_MAX_DY_BLOCKS
            and _flat_direct_path_clear(world, own.position, position)
        )
        strike_pending = bool(
            self.strike_driver is not None
            and self.strike_driver.report.attack_submitted
            and not self.strike_driver.report.terminal
            and active_identity == (self._strike_identity or self._current_identity)
        )
        other_positions = {}
        explosive_others = {}
        ranged_present = ranged_target
        for other_id, other_rec in self._identities.items():
            if other_id == active_identity or other_rec.dead or other_rec.lost:
                continue
            if not self._auth.includes_threat(other_rec.entity_type):
                continue
            other_sample = self._encounter_sample(other_rec, observation)
            if (other_sample is not None
                    and (self._auth is None or self._auth.allows_position(other_sample.position))):
                other_positions[other_id] = other_sample.position
        if self._threat_snapshot is not None:
            for entry in self._threat_snapshot.entries:
                if entry.identity == active_identity or not entry.sources:
                    continue
                if not self._auth.includes_threat(entry.sources[0].entity_type):
                    continue
                other_profile = combat_tactics.species_profile_for(entry.sources[0].entity_type)
                ranged_present |= (entry.sources[0].entity_type == ARROW_ENTITY_TYPE
                                   or (other_profile is not None and other_profile.ranged_attack is not None))
                other_rec = self._identities.get(entry.identity)
                if other_rec is not None and other_rec.dead:
                    continue
                if other_profile is None:
                    continue
                if entry.identity not in other_positions:
                    aggro = next((s for s in entry.sources
                                  if s.source == "server_aggro" and s.validity == "valid"), None)
                    if aggro is not None:
                        other_positions[entry.identity] = aggro.position
                if other_profile.explosion is None:
                    continue
                other_sample = next((s for s in entry.sources if s.validity == "valid"), None)
                if other_sample is not None:
                    other_positions.setdefault(entry.identity, other_sample.position)
                    explosive_others[entry.identity] = other_profile, entry
        prepared = None
        contact_by_id = {}
        if other_positions or ranged_present or (self._threat_snapshot is not None and self._threat_snapshot.ranged_cues):
            prepared = self._prepare_contact_evaluation(observation, now)
            contact_by_id = self._compute_contact_estimates(prepared)
        previous_intent = None if record.last_tactics is None else record.last_tactics.intent
        explosion_signal = record.sound_explosion_signal or record.last_explosion_signal
        if explosive_others and explosive and explosion_signal is not None and explosion_signal.direction == 1:
            fuse_left = self._swelling_ticks(record, species, observation)
            explosion_signal = (None if fuse_left is None else
                                replace(explosion_signal, fuse_ticks_remaining=fuse_left))
        tactics = combat_tactics.decide_tactics(
            estimate=estimate,
            own_position=own.position,
            # D173's pursuit used the ordinary stand for archers without a shield response.
            species=None if ranged_target and not shield_pursuit else species,
            weapon=weapon,
            attack_cooldown=attack_cooldown,
            target_hurt_ticks=hurt_ticks,
            own_velocity=(own.velocity.x, own.velocity.z),
            ticks_since_last_hit=ticks_since_hit,
            hit_caused_airborne=record.target_airborne_since_hit,
            target_half_width_blocks=target_half_width,
            sight_clear=sight_clear,
            enable_retreat=True,
            flat_direct_path_clear=flat_clear,
            strike_pending_confirmation=strike_pending,
            previous_intent=previous_intent,
            other_danger_ticks=tuple(
                tick for identity in explosive_others
                if (tick := contact_by_id.get(identity)) is not None
            ),
            explosion_signal=explosion_signal,
            visible_aim_ticks=aim_ticks,
            confirmed_hits=record.confirmed_hits,
            health_points=None if not explosive or fact is None else fact.health_points,
        )
        retreat_estimate = estimate
        avoid_zones = ()
        blast = None
        if explosive and tactics.reason == "escape_blast":
            blast = (active_identity, position, int(tactics.t_danger),
                     species.explosion.radius(explosion_signal.charged if explosion_signal else False))
        if explosive_others:
            threats = {
                identity: (Vec3V0(*other_positions[identity]), other_profile,
                           self._identities.get(identity), entry)
                for identity, (other_profile, entry) in explosive_others.items()
            }
            if explosive:
                threats[active_identity] = position, species, record, None
            previous = record.last_tactics
            incumbent = (active_identity if previous is None else
                         previous.blast_threat_identity or active_identity)
            swelling = [
                (ticks, identity != incumbent, identity != active_identity, identity)
                for identity, (_, profile, other, entry) in threats.items()
                if (ticks := self._swelling_ticks(other, profile, observation, entry)) is not None
            ]
            if swelling:
                fuse, _, _, urgent_id = min(swelling)
                anchor, urgent_species, urgent, _ = threats[urgent_id]
                if urgent is not record:
                    vision = None if urgent is None else self._current_vision_sample(urgent, observation)
                    aim = (None if vision is None else self._explosive_aim_ticks(
                        urgent, observation, own, Vec3V0(*vision.size),
                    ))
                    strike_ticks = combat_tactics.estimate_strike_ticks(
                        weapon=weapon, attack_cooldown=attack_cooldown,
                        target_hurt_ticks=0 if vision is None else vision.hurt_animation_ticks or 0,
                    )
                    tactics = combat_tactics.swelling_response(
                        replace(tactics, t_strike=strike_ticks), urgent_species, weapon, fuse, aim,
                        0 if urgent is None else urgent.confirmed_hits,
                        None if urgent is None or urgent.fact is None else urgent.fact.health_points,
                    )
                    retreat_estimate = replace(estimate, position=anchor)
                tactics = replace(tactics, blast_threat_identity=urgent_id)
                if tactics.reason == "escape_blast":
                    signal = None if urgent is None else urgent.last_explosion_signal
                    blast = (urgent_id, anchor, fuse,
                             urgent_species.explosion.radius(signal.charged if signal else False))
                swelling_ids = {identity for _, _, _, identity in swelling}
                walk = self.reach.navigation.session.profiles.ground
                walk_speed = walk.maximum_speed_blocks_per_second * walk.tick_seconds
                avoid_zones = tuple(
                    (other_position, profile.explosion.ignition_distance,
                     0.0 if identity in swelling_ids else profile.movement_speed_blocks_per_tick / walk_speed)
                    for identity, (other_position, profile, _, _) in threats.items() if identity != urgent_id
                )
        if (ranged_present or self._timed_defense is not None
                or (blast is not None and observation.inventory.value is not None
                    and not observation.inventory.value.offhand.empty)):
            in_melee_range = math.hypot(position.x - own.position.x, position.z - own.position.z) <= (
                MAX_COARSE_ATTACK_DISTANCE_BLOCKS
            )
            previous_defense = self._timed_defense
            self._timed_defense = self._timed_defense_for(
                observation, prepared, contact_by_id, blast, in_melee_range=in_melee_range,
            )
            if (self.strategy is not None and self._timed_defense is not None
                    and (previous_defense is None or previous_defense.identity != self._timed_defense.identity
                         or previous_defense.block != self._timed_defense.block)):
                self._strategy_notice(
                    observation, own, event="reflex", executed=self.strategy.execution_ref,
                    action="raise_shield" if self._timed_defense.block else "sidestep",
                    defense=asdict(self._timed_defense),
                )
        defense = self._timed_defense
        if defense is not None and defense.explosive:
            tactics = replace(tactics, intent=INTENT_HOLD, attack_allowed=False, reason="block_blast")
        record.last_tactics = tactics
        if tactics.target_airborne and record.last_hit_tick is not None:
            record.target_airborne_since_hit = True
        body = Body(own.position, own.yaw_degrees, own.is_on_ground)
        active_sample = (
            self._encounter_sample(record, observation)
            if prepared is not None and body.on_ground else None
        )
        if tactics.intent == INTENT_HOLD:
            decision = StandDecision(StandStatus.HOLD_POSITION, None, tactics.reason)
        elif tactics.intent == INTENT_RETREAT:
            if avoid_zones:
                self.stand.clear_footwork()
            decision = self.stand.select_retreat(
                retreat_estimate, track, body,
                self.reach.destination, satisfied=self.reach.satisfied,
                surface_status=self.reach.goal_surface_status,
                sight=aim_sight,
                band=tactics.band,
                unreachable=self.reach.unreachable_keys,
                anchor_offset=tactics.retreat_anchor_offset,
                goal_surface=self.reach.goal_surface,
                keep_current=active_sample is None,
                escape_distance=tactics.escape_distance,
                flat_reachable=lambda start, end: _flat_direct_path_clear(
                    world, start, end, known_only=True,
                ),
                escape_avoid_zones=avoid_zones,
            )
        else:
            decision = self.stand.decide(
                estimate, track, body,
                self.reach.destination, satisfied=self.reach.satisfied,
                direct=self.reach.mode == "direct",
                surface_status=self.reach.goal_surface_status,
                sight=aim_sight,
                unreachable=self.reach.unreachable_keys,
                allow_moving_extrapolation=tactics.use_motion_extrapolation,
                goal_surface=self.reach.goal_surface,
                keep_motion_when_airborne=tactics.pursue_fleeing,
            )
        dodging = defense is not None and not defense.block
        other_footwork = other_positions and active_sample is not None and (defense is None or dodging)
        if tactics.escape_distance is None and (dodging or other_footwork):
            identities = tuple(other_positions)
            all_identities = (active_identity, *identities)
            cell_cache = {}
            contact_cells: dict[tuple[int, int, int], dict[Vec3V0, tuple[float, ...]]] = {}
            own_contacts = tuple(math.inf if (tick := contact_by_id.get(identity)) is None else tick
                                 for identity in all_identities)
            covered = None
            if prepared is not None:
                draws = {shot.identity: shot for shot in prepared.ranged
                         if shot.release_ticks is not None and shot.identity in all_identities}
                if draws:
                    covered = ranged_cover_at_stands(
                        prepared, self._threat_snapshot, self._observed_dead_track_ids(observation),
                    )
                    own_contacts = tuple(
                        math.inf if tick != math.inf and identity in draws
                        and covered(draws[identity], prepared.body.position, tick) else tick
                        for identity, tick in zip(all_identities, own_contacts)
                    )

            def contact_at(point: Vec3V0) -> tuple[float, ...]:
                if point == body.position:
                    return own_contacts
                cell = (math.floor(point.x), math.floor(point.y), math.floor(point.z))
                samples = contact_cells.setdefault(cell, {})
                if point not in samples:
                    samples[point] = ((math.inf,) * len(all_identities) if prepared is None else
                                      stationary_contact_ticks(prepared, (point.x, point.y, point.z), all_identities,
                                                               covered=covered))
                return samples[point]

            def margins_at(point: Vec3V0) -> tuple[float, float]:
                contacts = contact_at(point)
                other = min(contacts[1:], default=math.inf)
                return min(contacts[0], other), other

            def flat_reachable(start, end):
                return _flat_direct_path_clear(world, start, end, known_only=True, cell_cache=cell_cache)

            if dodging:
                step = self.stand.ranged_sidestep(
                    body, defense.source, defense.side,
                    current=self.reach.destination if not self.reach.satisfied else None,
                    contacts=margins_at, surface_status=self.reach.goal_surface_status,
                    flat_reachable=flat_reachable, unreachable=self.reach.unreachable_keys,
                    cover_reach=max(0., (defense.release_tick - current_tick - 2) * .22),
                    open_distance=defense.open_distance,
                )
                if step is not None:
                    if step.status is StandStatus.NEW:
                        self._dodge_side = -self._dodge_side
                    decision = step
                    record.last_tactics = replace(tactics, attack_allowed=False, reason="evade_ranged_shot")
                else:
                    self._timed_defense = None
                    dodging = False
            if not dodging and other_footwork:
                cooldown_ticks = 20.0 / max(weapon.attack_speed, 1.0e-6)
                self._footwork_sequence = observation.sequence_id
                decision = self.stand.score_threat_stands(
                    decision, body, current=self.reach.destination,
                    threat_positions=(active_sample.position, *other_positions.values()),
                    threat_contacts=contact_at,
                    contacts=margins_at,
                    swing_ready=self._footwork_swing_preview(
                        observation, all_identities, contact_at, cooldown_ticks,
                    ),
                    first_swing=self.report.attack_submissions == 0,
                    strike_ticks=tactics.t_strike,
                    cooldown_ticks=cooldown_ticks,
                    walk=self.reach.navigation.session.profiles.ground,
                    velocity=(own.velocity.x, own.velocity.z),
                    surface_status=self.reach.goal_surface_status,
                    flat_reachable=flat_reachable,
                    unreachable=self.reach.unreachable_keys,
                )
        elif not other_positions:
            self.stand.clear_footwork()
        if decision.status is StandStatus.UNAVAILABLE and self._out_of_ranged_ammo(observation):
            self._begin_terminal(MovingMeleePhase.NEEDS_TASK_DECISION, "target_unreachable_no_ammo")
            return
        covering = self.strategy is not None and self.strategy.covering
        if decision.destination is not None and (not covering or tactics.intent == INTENT_RETREAT
                                                or decision.destination.kind == "ranged_sidestep"):
            self.reach.set_destination(decision.destination, now)
        elif not covering and (tactics.intent == INTENT_HOLD or self.reach.status not in WAITING_STATUSES):
            self._hold(own.position, decision.reason, now)
        self._distance_started = True
        self._distance_sample = sample_key
        if fact is None:
            return
        inside = self._within_attack_distance(fact)
        if self._was_in_attack_distance is True and not inside:
            self._left_attack_distance = True
        elif self._was_in_attack_distance is False and inside and self._left_attack_distance:
            self._reapproaches += 1
            self._left_attack_distance = False
        self._was_in_attack_distance = inside

    def _runtime_ready(self, result: RuntimeStepResultV1 | None = None) -> bool:
        if self.runtime.state is RuntimeStateV1.READY:
            return True
        if self.reach is not None:
            self.reach._handle_recovery_control_unavailable()
        failure = None if result is None else result.report.failure
        disposition = self.runtime.last_failure_disposition
        code = (failure.code.value if failure is not None else
                disposition.reason_code if disposition is not None else self.runtime.state.value)
        self._pending_terminal = None
        observation = self.runtime.observation
        own = None if observation is None else observation.self_state.value
        if self.strategy is not None and own is not None and own.health_points <= 0:
            self._phase, self._reason = MovingMeleePhase.FAILED, "died"
            self._encounter_outcome = "died"
            self._finish_strategy(observation, "died")
            return False
        self._phase, self._reason = MovingMeleePhase.FAILED, "runtime_failure/" + code
        return False

    def _clear_search(self) -> None:
        self._search_started_ns = None
        self._search_sweep = None
        if self.gaze is not None:
            self.gaze.stop_scan()

    def _begin_terminal(self, phase: MovingMeleePhase, reason: str) -> None:
        if self.strategy is not None:
            outcome = reason
            if phase is MovingMeleePhase.COMPLETE and reason != "disengaged":
                outcome = "won"
            if outcome in {"won", "disengaged", "trapped", "died"}:
                self._encounter_outcome = outcome
            self._finish_strategy(self.runtime.observation, outcome)
        self._pending_terminal = phase, reason
        self._timed_defense = None
        self._strike_interrupted_for_continuous_recovery = False
        self._clear_search()
        self._hand_switch.release()
        if self.gaze is not None:
            self.gaze.release(self.runtime)
        if self.strike_driver is not None:
            if not self.strike_driver.report.terminal:
                self.strike_driver.interrupt_for_external_motion(BehaviorProfileV0(), reason)
            self._completed_attack_submissions += self.strike_driver.report.attack_submissions
            self.strike_driver = None
        self._phase, self._reason = MovingMeleePhase.CANCELLING, reason
        self.reach.end(reason)
        self._finish_terminal()

    def _finish_terminal(self) -> None:
        if (self._pending_terminal is not None
                and self._bow_draw is None
                and self._crossbow_load_target is None
                and self._crossbow_shot is None
                and not (self._shot_evidence is not None and self._shot_evidence.pending
                         and self.runtime.state is RuntimeStateV1.READY)
                and not self._has_active_hand_use()
                and self.reach.recovery_driver is None
                and (self.reach.status is ReachStatus.ENDED or self.reach.try_finish_end())):
            self._hand_switch.release()
            if self.gaze is not None:
                self.gaze.release(self.runtime)
            self._phase, self._reason = self._pending_terminal
            self._pending_terminal = None

    def _current_revision(self) -> int:
        return self._target_revision if self._target is None else self._target.revision

    def _has_active_hand_use(self) -> bool:
        if not self._hand_switch.owns_use or self.runtime.state is not RuntimeStateV1.READY:
            return False
        own = self.runtime.observation.self_state.value
        return own is not None and own.is_using_item and own.active_hand == "off_hand"

    def _tick_terminal(self, profile, owner_deadline_ns):
        deadline = self._clock() + TERMINAL_RELEASE_LEASE_NS
        observation = self.runtime.observation
        self._observe_shots(observation)
        if self._bow_draw is not None:
            return self._abort_bow(profile, deadline, self._reason)
        if self._crossbow_load_target is not None:
            return self._abort_crossbow_load(profile, deadline, "crossbow_cancelled")
        if self._has_active_hand_use():
            contributor = self._hand_switch.arm(hand.release_use())
            try:
                result = self.runtime.control_frame(
                    self.reach.task(deadline), profile, deadline,
                    proposals=contributor.prepare(False, deadline),
                )
            except BaseException:
                contributor.discard()
                raise
            contributor.adopt(result)
            if self._runtime_ready(result):
                self._finish_terminal()
            return result
        if self.recovery_driver is not None:
            result = self.reach.cancel_external_recovery(profile, self._reason, deadline)
            if not self._runtime_ready(result):
                return result
        else:
            self.reach.end(self._reason)
            self.gaze.clear_requests()
            result = (None if (self.reach.status is ReachStatus.ENDED or self.reach.try_finish_end())
                      else self.frame.step(profile, deadline, target_revision=self._current_revision()))
            if not self._runtime_ready(result):
                return result
        if self._crossbow_shot is not None or self._shot_evidence is not None and self._shot_evidence.pending:
            if result is None:
                result = self._refresh_between_actions(profile, deadline)
            self._observe_shots(self.runtime.observation)
        self.navigation_session = self.reach.navigation.session
        self._finish_terminal()
        return result

    def _on_external_motion_event(self, event: ExternalMotionEventV1) -> None:
        self._observe(update_distance=event.is_on_ground)

    def _before_handoff(self, profile: BehaviorProfileV0) -> Callable[[], tuple[str, ...]]:
        def handoff() -> tuple[str, ...]:
            retired = list(self.gaze.release(self.runtime))
            retired.extend(self._hand_switch.release())
            if self.strike_driver is not None:
                if self.strike_driver.control_source_id is not None:
                    retired.append(self.strike_driver.control_source_id)
                if not self.strike_driver.report.terminal:
                    event = self.reach.last_external_motion_event
                    reason = "external_motion" if event is None else event.source.value
                    self.strike_driver.interrupt_for_external_motion(profile, reason)
            return tuple(retired)
        return handoff

    def _handle_external_motion_outcome(
        self, outcome: ExternalMotionOutcome, profile: BehaviorProfileV0,
    ) -> bool:
        if outcome is ExternalMotionOutcome.NONE:
            return False
        event = self.reach.last_external_motion_event
        if outcome is ExternalMotionOutcome.RECOVERY_STARTED:
            self._strike_interrupted_for_continuous_recovery = False
            self._phase = MovingMeleePhase.RECOVERING_EXTERNAL_MOTION
            self._reason = (
                "damage_knockback_captured"
                if event is not None and event.source is ExternalMotionSource.DAMAGE_KNOCKBACK
                else "external_motion_captured/" + (
                    "external_motion" if event is None else event.source.value
                )
            )
            return True
        if outcome is ExternalMotionOutcome.CONTINUED:
            if (self.reach.continuous_recovery_active
                    and event is not None and not event.is_on_ground
                    and self.strike_driver is not None
                    and not self.strike_driver.report.terminal):
                self.gaze.release(self.runtime)
                self.strike_driver.interrupt_for_external_motion(profile, event.source.value)
                self._strike_interrupted_for_continuous_recovery = True
            self._phase = MovingMeleePhase.PURSUING
            self._reason = self.reach._reentry_reason or "navigation_reanchored"
            return True
        return outcome is ExternalMotionOutcome.DURING_RECOVERY

    def _desired_weapon_slot(self, observation: ObservationSnapshotV3) -> int | None:
        inventory = observation.inventory
        if inventory.status is not FieldStatusV0.VALID or inventory.value is None:
            return None
        slot = hand.melee_slot(inventory.value, self._weapon_profiles)
        return None if slot == inventory.value.selected_hotbar_slot else slot

    def _out_of_ranged_ammo(self, observation) -> bool:
        return (self._shot_evidence is not None
                and observation.inventory.status is FieldStatusV0.VALID
                and observation.self_state.value is not None
                and hand.arrow_count(observation.inventory.value) == 0
                and observation.self_state.value.game_mode != "creative"
                and not any(hand.crossbow_loaded(stack) for stack in observation.inventory.value.main[:9]))

    def _observe_shots(self, observation) -> None:
        self._confirm_crossbow_fire(observation)
        evidence = self._shot_evidence
        if evidence is None or observation.episode_id != self._episode_id:
            return
        for attempt in evidence.observe(observation):
            own = observation.self_state.value
            if own is not None:
                self._strategy_notice(observation, own, event="shot", attempt=asdict(attempt))

    @staticmethod
    def _main_hand_in_use(observation) -> bool:
        state = hand.use_state(observation)
        return state is not None and state.is_using_item and state.active_hand == "main_hand"

    def _step_hand_override(self, profile, owner_deadline_ns, operation):
        """Slot change takes priority over recovery, shield, and terminal release."""
        deadline = min(owner_deadline_ns, self._clock() + TERMINAL_RELEASE_LEASE_NS)
        contributor = self._hand_switch.arm(operation)
        try:
            result = self.runtime.control_frame(
                self.reach.task(deadline), profile, deadline,
                proposals=contributor.prepare(False, deadline),
            )
        except BaseException:
            contributor.discard()
            raise
        contributor.adopt(result)
        return result

    def _abort_bow(self, profile, owner_deadline_ns, reason):
        observation = self.runtime.observation
        result = self._step_hand_override(profile, owner_deadline_ns, hand.abort_draw(self._bow_abort_slot))
        if self._hand_switch.applied_request is not None:
            self._shot_evidence.record_abort(self._bow_draw[0], reason, observation)
            self._bow_draw = None
            self._bow_aim_observation = None
            self._observe_shots(self.runtime.observation)
        if self._pending_terminal is None:
            self._phase, self._reason = MovingMeleePhase.PURSUING, "bow_aborting"
        return result

    def _ranged_contact_imminent(self, observation, own) -> bool:
        prepared = self._prepare_contact_evaluation(observation, self._clock())
        contacts = self._stopping_contacts(prepared, own)
        return any(
            (contact := contacts.get(fact.identity)) is not None and contact <= 3
            for fact, _, species, _, _, _ in self._strategy_samples()
            if species is not None and species.engagement == "melee"
        )

    def _tick_bow(self, profile, owner_deadline_ns, observation):
        own = observation.self_state.value
        inventory = observation.inventory.value
        drawing = self._bow_draw is not None
        choice = self._bow_choice(observation)
        bow = None if choice is None else ranged_profile_for(choice.item_id)
        context = None if bow is None else self._ranged_target(observation, own, bow)
        if context is None or not hand.can_fire_bow(inventory, game_mode=own.game_mode):
            if drawing:
                return self._abort_bow(profile, owner_deadline_ns,
                                       "target_lost" if context is None else "no_ammo")
            self._finish_strategy(observation, "target_lost" if context is None else "no_ammo")
            return self._step_frame(profile, owner_deadline_ns)
        request, world, entities, identity = context
        if drawing and identity != self._bow_draw[1]:
            return self._abort_bow(profile, owner_deadline_ns, "target_changed")
        # Aim for the next frame, then check the observed camera direction and
        # current boxes before committing the release on that frame.
        aim = solve_aim(replace(request, sample_age_ticks=request.sample_age_ticks + 1),
                        world, entities, target_identity=identity)
        imminent = self._ranged_contact_imminent(observation, own)
        if imminent:
            self._finish_strategy(observation, "melee_contact")
            self.strategy.fall_back_to_melee()
            if drawing:
                return self._abort_bow(profile, owner_deadline_ns, "melee_contact")
            return self._step_frame(profile, owner_deadline_ns)
        if aim.block is not AimBlock.CLEAR:
            if drawing:
                return self._abort_bow(profile, owner_deadline_ns, aim.block.value)
            stand = self._bow_stand
            if stand is None or stand.destination is None:
                self._finish_strategy(observation, "no_clear_stand")
                return self._step_frame(profile, owner_deadline_ns)
            self.reach.set_destination(stand.destination, self._clock())
            self.gaze.want_target(self.track.estimate.position, self.track.estimate.height_blocks)
            self._phase, self._reason = MovingMeleePhase.PURSUING, "bow_approaching_stand"
            return self._step_frame(profile, owner_deadline_ns, allow_weapon_switch=False)
        if not self.strategy.bowing and drawing:
            return self._abort_bow(profile, owner_deadline_ns, "no_clear_stand")
        self._hold(own.position, "bow_stand", self._clock())
        self._timed_defense = None
        self.gaze.stop_scan()
        self.gaze.want_aim_angles(aim.yaw_degrees, aim.pitch_degrees)
        self._phase, self._reason = MovingMeleePhase.PURSUING, "bow_aiming"
        if (not own.is_on_ground or not self.reach.satisfied
                or math.hypot(own.velocity.x, own.velocity.z) > .025):
            if drawing:
                return self._abort_bow(profile, owner_deadline_ns, "left_stand")
            return self._step_frame(profile, owner_deadline_ns, allow_weapon_switch=False)
        release = None
        if (drawing and hand.full_draw_ready(observation)
                and self._bow_aim_observation == observation.sequence_id):
            actual = solve_aim(request, world, entities, target_identity=identity,
                               launch_angles=(own.yaw_degrees, own.pitch_degrees))
            if actual.block is AimBlock.ENTITY:
                return self._abort_bow(profile, owner_deadline_ns, actual.block.value)
            if actual.block is AimBlock.CLEAR:
                release = actual
        renew = hand.begin_draw(choice, inventory)
        operation = renew if release is None else hand.release_shot()
        self._reason = "bow_drawing" if release is None else "bow_releasing"
        if release is not None:
            # The release uses the already observed aim with no fresh look delta.
            self.gaze.want_aim_angles(own.yaw_degrees, own.pitch_degrees)
        result = self._step_frame(profile, owner_deadline_ns, allow_weapon_switch=False,
                                  hand_operation=operation, if_look_rejected=renew if release is not None else None)
        request_sequence = self._hand_switch.applied_request
        if request_sequence is None:
            return result
        after = self.runtime.observation
        if release is not None and result.decision.action.operation == operation:
            self._shot_evidence.record_release(self._bow_draw[0], release, request_sequence, observation)
            self._bow_draw = None
            self._bow_aim_observation = None
        elif self._main_hand_in_use(after):
            if not drawing:
                if self._shot_evidence is None:
                    self._shot_evidence = ShotEvidence(observation.episode_id)
                shot_id = f"{self._task_id}/shot/{request_sequence}"
                self._shot_evidence.begin_draw(shot_id, identity, choice.item_id, observation)
                self._bow_draw = shot_id, identity
                self._bow_abort_slot = hand.bow_abort_slot(inventory, self._weapon_profiles)
            if (self.gaze.last_kind is GazeKind.AIM
                    and any(group == "look" for group, _ in result.decision.selected_intents)):
                self._bow_aim_observation = after.sequence_id
        self._observe_shots(after)
        return result

    def _confirm_crossbow_fire(self, observation):
        shot = self._crossbow_shot
        if (shot is None or observation.episode_id != shot.before.episode_id
                or observation.sequence_id <= shot.before.sequence_id
                or observation.inventory.status is not FieldStatusV0.VALID
                or hand.crossbow_loaded(observation.inventory.value.main[shot.slot])):
            return
        if self._shot_evidence is None:
            self._shot_evidence = ShotEvidence(observation.episode_id)
        self._shot_evidence.record_fire_loaded(
            f"{self._task_id}/shot/{shot.request}", shot.target, shot.aim, shot.request, shot.before,
        )
        self._crossbow_shot = None
        self._crossbow_after_fire = True
        self._crossbow_needs_reload = True
        self.strategy.reconsider_weapon()

    def _abort_crossbow_load(self, profile, owner_deadline_ns, reason):
        observation = self.runtime.observation
        inventory = observation.inventory.value
        self._reason = reason
        if self._crossbow_load_released or inventory is None or not self._main_hand_in_use(observation):
            self._crossbow_load_target = None
            self._crossbow_load_released = False
            return self._step_frame(profile, owner_deadline_ns, allow_weapon_switch=False)
        slot = hand.bow_abort_slot(inventory, self._weapon_profiles)
        result = self._step_hand_override(profile, owner_deadline_ns, hand.abort_load(slot))
        if self._crossbow_hand_applied(result):
            self._crossbow_load_target = None
        return result

    def _crossbow_hand_applied(self, result):
        return (self._hand_switch.applied_request is not None and result is not None
                and result.backend_result is not None
                and result.backend_result.receipt.status not in ("operation_rejected", "rejected", "timed_out"))

    def _tick_crossbow(self, profile, owner_deadline_ns, observation):
        own = observation.self_state.value
        inventory = observation.inventory.value
        choice = self._crossbow_choice(observation)
        weapon = None if choice is None else ranged_profile_for(choice.item_id)
        context = None if weapon is None else self._ranged_target(observation, own, weapon)
        loading = self._crossbow_load_target
        record = self._current_record()
        if record is not None and record.dead:
            failure = "target_dead"
        elif context is None or (loading is not None and loading != context[3]):
            failure = "target_lost"
        elif self._ranged_contact_imminent(observation, own):
            failure = "melee_contact"
        else:
            failure = None
        if failure is not None:
            self._finish_strategy(observation, failure)
            if failure == "melee_contact":
                self.strategy.fall_back_to_melee()
            self._crossbow_aim_observation = self._crossbow_blocked_since = None
            if loading is not None:
                return self._abort_crossbow_load(profile, owner_deadline_ns, "crossbow_aborting")
            return self._step_frame(profile, owner_deadline_ns, allow_weapon_switch=False)

        request, world, entities, identity = context
        loaded = hand.crossbow_loaded(inventory.main[choice.slot])
        if loaded:
            self._crossbow_load_target = loading = None
            self._crossbow_load_released = False
            self._crossbow_needs_reload = False
        aim = solve_aim(replace(request, sample_age_ticks=request.sample_age_ticks + 1),
                        world, entities, target_identity=identity)
        now = self._clock()
        self._timed_defense = None
        self.gaze.stop_scan()
        self._phase, self._reason = MovingMeleePhase.PURSUING, "crossbow_aiming"
        if aim.block is AimBlock.CLEAR:
            self._crossbow_blocked_since = None
            self._hold(own.position, "bow_stand", now)
            self.gaze.want_aim_angles(aim.yaw_degrees, aim.pitch_degrees)
        else:
            self._crossbow_aim_observation = None
            tick = self._movement_tick_of(observation)
            if self._crossbow_blocked_since is None:
                self._crossbow_blocked_since = tick
            if loaded and aim.block is AimBlock.ENTITY and tick - self._crossbow_blocked_since <= CROSSBOW_BLOCKED_TICKS:
                self._hold(own.position, "bow_stand", now)
                self.gaze.want_target(self.track.estimate.position, self.track.estimate.height_blocks)
                self._reason = "crossbow_holding_fire"
                return self._step_frame(profile, owner_deadline_ns, allow_weapon_switch=False)
            walk = self.reach.navigation.session.profiles.ground
            stand = self._ranged_stand(own, weapon, context, walk.maximum_speed_blocks_per_second * walk.tick_seconds)
            if stand is not None and stand.destination is not None:
                self.reach.set_destination(stand.destination, now)
                self._reason = "crossbow_approaching_stand"
            elif loading is None:
                self._finish_strategy(observation, "no_clear_stand")
            self.gaze.want_target(self.track.estimate.position, self.track.estimate.height_blocks)
            if loaded or (stand is None and loading is None):
                return self._step_frame(profile, owner_deadline_ns, allow_weapon_switch=False)

        operation = fire_aim = None
        release_load = False
        if self._has_active_hand_use():
            return self._step_frame(profile, owner_deadline_ns, allow_weapon_switch=False)
        if not loaded:
            if self._crossbow_needs_reload and self._shot_evidence.pending:
                self._reason = "crossbow_awaiting_evidence"
            elif self._crossbow_load_released:
                self._reason = "crossbow_awaiting_charge"
            elif loading is None and own.game_mode != "creative" and not hand.arrow_count(inventory):
                self._finish_strategy(observation, "no_ammo")
            else:
                release_load = hand.load_ready(observation)
                operation = hand.finish_load() if release_load else hand.begin_load(choice, inventory)
                self._reason = "crossbow_finishing_load" if release_load else "crossbow_loading"
        elif not hand.holding(inventory, choice):
            operation = hand.select_slot(choice.slot)
        elif (own.is_on_ground and self.reach.satisfied and math.hypot(own.velocity.x, own.velocity.z) <= .025
                and self._crossbow_aim_observation == observation.sequence_id):
            actual = solve_aim(request, world, entities, target_identity=identity,
                               launch_angles=(own.yaw_degrees, own.pitch_degrees))
            if actual.block is AimBlock.CLEAR:
                fire_aim = actual
                operation = hand.fire_loaded()
                self.gaze.want_aim_angles(own.yaw_degrees, own.pitch_degrees)
                self._reason = "crossbow_firing"

        result = self._step_frame(profile, owner_deadline_ns, allow_weapon_switch=False,
                                  hand_operation=operation, require_look=fire_aim is not None)
        after = self.runtime.observation
        if (result is not None and result.decision is not None and result.observation is not None
                and self.gaze.last_kind is GazeKind.AIM
                and any(group == "look" for group, _ in result.decision.selected_intents)):
            self._crossbow_aim_observation = after.sequence_id
        if operation is not None and self._crossbow_hand_applied(result):
            if fire_aim is not None:
                self._crossbow_shot = _CrossbowShot(choice.slot, identity, fire_aim,
                                                    self._hand_switch.applied_request, observation)
                self._crossbow_aim_observation = None
                self._observe_shots(after)
            elif release_load:
                self._crossbow_load_released = True
            elif not loaded and hand.holding(inventory, choice):
                self._crossbow_load_target = identity
        return result

    def _step_frame(self, profile: BehaviorProfileV0,
                    owner_deadline_ns: int, *,
                    allow_weapon_switch: bool = True, hand_operation=None,
                    if_look_rejected=None, require_look=False) -> RuntimeStepResultV1 | None:
        events_before = self.reach.external_motion_events
        had_recovery = self.recovery_driver is not None
        contributor = None
        defense = self._timed_defense
        if hand_operation is not None:
            contributor = self._hand_switch.arm(hand_operation, if_look_rejected=if_look_rejected,
                                                require_look=require_look)
        elif defense is not None and defense.block:
            self.gaze.want_block_facing(defense.source)
            contributor = self._hand_switch.arm(hand.hold_use("off_hand"))
        elif self._has_active_hand_use():
            contributor = self._hand_switch.arm(hand.release_use())
        elif (allow_weapon_switch
                and self.recovery_driver is None
                and not self.reach.continuous_recovery_active
                and not self.reach.interaction_active
                and self.strike_driver is None
                and self._pending_terminal is None):
            slot = self._desired_weapon_slot(self.runtime.observation)
            if slot is not None:
                contributor = self._hand_switch.arm(hand.select_slot(slot))
        result = self.frame.step(
            profile, owner_deadline_ns,
            contributor=contributor,
            target_revision=self._current_revision(),
            before_handoff=self._before_handoff(profile),
            on_event=self._on_external_motion_event,
            after_recovery_step=self._observe_external_recovery_step,
            defer_motion_check=hand_operation is not None,
        )
        if not self._runtime_ready(result):
            return result
        self.navigation_session = self.reach.navigation.session
        if result is None:
            return None
        if not had_recovery and self.recovery_driver is not None:
            self._handle_external_motion_outcome(ExternalMotionOutcome.RECOVERY_STARTED, profile)
            return result
        if self.reach.external_motion_events > events_before:
            self._handle_external_motion_outcome(ExternalMotionOutcome.CONTINUED, profile)
            return result
        self._observe(update_distance=False)
        self._observe_continuous_strike()
        if not self.report.terminal and (
                self.strategy is None or not (self.strategy.retreating or self.strategy.resident)):
            if self.strategy is None or not self.strategy.shooting:
                self._evaluate_targets(self.runtime.observation, self._clock())
            if self._fact is not None:
                self._update_distance(self.runtime.observation)
        return result

    def _after_refresh(self, result: RuntimeStepResultV1 | None,
                       profile: BehaviorProfileV0) -> RuntimeStepResultV1 | None:
        if not self._runtime_ready(result):
            return result
        self.navigation_session = self.reach.navigation.session
        if result is not None:
            outcome = self.reach.observe_external_motion(
                task_deadline_ns=self._deadline_ns,
                target_revision=self._current_revision(),
                before_handoff=self._before_handoff(profile),
                on_event=self._on_external_motion_event,
            )
            if self._handle_external_motion_outcome(outcome, profile):
                return result
            self._observe(update_distance=False)
            self._observe_continuous_strike()
            if not self.report.terminal:
                self._evaluate_targets(self.runtime.observation, self._clock())
                if self._fact is not None:
                    self._update_distance(self.runtime.observation)
        return result

    @staticmethod
    def _within_attack_distance(fact: TargetPositionFactV1) -> bool:
        return math.hypot(fact.relative_position.x, fact.relative_position.z) \
            <= MAX_COARSE_ATTACK_DISTANCE_BLOCKS

    def _strike_allowed(self, identity: str | None) -> bool:
        record = self._current_record()
        tactics = None if record is None else record.last_tactics
        if tactics is None:
            return True
        if tactics.blast_threat_identity is not None:
            return tactics.attack_allowed and identity == tactics.blast_threat_identity
        if identity == self._current_identity:
            return tactics.attack_allowed
        strike_record = self._identities.get(identity)
        return strike_record is None or strike_record.last_explosion_signal is None

    def _release_target_gaze(self) -> bool:
        if self._timed_defense is not None and not self._timed_defense.block:
            return True  # Face along the sidestep to sprint through it.
        record = self._current_record()
        return record is not None and record.last_tactics is not None and record.last_tactics.release_gaze

    def _can_start_current_strike(self, observation: ObservationSnapshotV3) -> bool:
        if not self._strike_allowed(self._current_identity):
            return False
        if self._within_attack_distance(self._fact):
            return True
        record = self._current_record()
        if record is None or record.last_explosion_signal is None:
            return False
        vision = self._current_vision_sample(record, observation)
        if vision is None:
            return False
        rel = self._fact.relative_position
        sx, _, sz = vision.size
        return math.hypot(max(0.0, abs(rel.x) - sx / 2),
                          max(0.0, abs(rel.z) - sz / 2)) <= MAX_COARSE_ATTACK_DISTANCE_BLOCKS

    def _detect_external_motion(self, observation: ObservationSnapshotV3) -> ExternalMotionDetection:
        return self.reach.detect_external_motion(
            observation, target_revision=self._current_revision(),
        )

    def _record_melee_decision(
        self,
        decision,
        input_phase: MovingMeleePhase,
        target_dead: bool,
        strike_outcome: MeleeStrikeOutcome | None,
    ) -> None:
        assert self._target is not None
        self.runtime.record_task_event("moving_melee_decision", {
            "schema_version": "mc2p.moving-melee-decision-event.v1",
            "episode_id": self._target.episode_id,
            "task_id": self._target.task_id,
            "goal_id": self._target.goal_id,
            "target_revision": self._target.revision,
            "track_id": self._target.track_id,
            "observation_sequence_id": self.runtime.observation.sequence_id,
            "input_phase": input_phase.value,
            "position_source": None if self._fact is None else self._fact.source.value,
            "within_attack_distance": (
                False if self._fact is None else self._within_attack_distance(self._fact)
            ),
            "target_dead": target_dead,
            "strike_outcome": None if strike_outcome is None else strike_outcome.value,
            "decision": decision,
        })

    def _has_visible_aim_point_for(
        self, observation: ObservationSnapshotV3, record: _TargetRecord,
    ) -> bool:
        if self.reach is None:
            return True
        own = observation.self_state.value
        if own is None or own.eye_height_blocks is None:
            return True
        vision = self._current_vision_sample(record, observation)
        rel = None if vision is None else self._vision_relative(vision, own)
        if vision is None or rel is None:
            return True
        return (
            select_visible_aim_point(
                own.position,
                rel[0],
                Vec3V0(*vision.size),
                own.eye_height_blocks,
                self.reach.point_sight_clear,
            )
            is not None
        )

    def _has_visible_aim_point(self, observation: ObservationSnapshotV3) -> bool:
        record = self._current_record()
        return True if record is None else self._has_visible_aim_point_for(observation, record)

    def _footwork_swing_preview(
        self,
        observation: ObservationSnapshotV3,
        identities: tuple[str, ...],
        contacts: Callable[[Vec3V0], tuple[float, ...]],
        cooldown_ticks: float,
    ) -> Callable[[Vec3V0, int, bool], bool]:
        """Forecast swing readiness at a body position using this frame's vision."""
        own = observation.self_state.value
        eye_height = own.eye_height_blocks
        cooldown = cooldown_ticks * (1.0 - max(0.0, min(1.0, own.attack_cooldown or 0.0)))
        targeted = observation.targeting.value if observation.targeting.status is FieldStatusV0.VALID else None
        views = []
        for index, identity in enumerate(identities):
            record = self._identities.get(identity)
            if record is None or (index > 0 and record.last_explosion_signal is not None):
                views.append(None)
                continue
            vision = self._current_vision_sample(record, observation)
            if vision is None or not self._auth.allows_position(vision.position):
                views.append(None)
                continue
            views.append((vision.position, Vec3V0(*vision.size), vision.hurt_animation_ticks,
                          targeted is not None and targeted.entity_ref == record.track_id))

        by_point: dict[tuple[Vec3V0, int], float] = {}

        def ready_at(point: Vec3V0, i: int) -> float:
            key = point, i
            if key in by_point:
                return by_point[key]
            view = views[i]
            ready = math.inf
            if view is not None:
                (x, y, z), size, hurt, under_crosshair = view
                dx, dy, dz = x - point.x, y - point.y, z - point.z
                vertical_gap = max(0.0, dy - eye_height, eye_height - dy - size.y)
                if dx * dx + dz * dz + vertical_gap**2 <= MAX_COARSE_ATTACK_DISTANCE_BLOCKS**2:
                    if point == own.position and under_crosshair:
                        ready = max(cooldown, hurt or 0)
                    else:
                        angles = combat_aim_angles(
                            Vec3V0(dx, dy, dz), size, eye_height,
                            own_position=point, sight_clear=self.reach.point_sight_clear,
                        )
                        if angles is not None:
                            ready = max(cooldown, hurt or 0,
                                        _aim_turn_ticks(angles, own.yaw_degrees, own.pitch_degrees))
            by_point[key] = ready
            return ready

        def swing_ready(point: Vec3V0, tick: int, focus_only: bool) -> bool:
            if eye_height is None or tick < cooldown:
                return False
            focus_ready = ready_at(point, 0)
            if focus_ready <= tick:
                return True
            if focus_only:
                return False
            return any(
                view is not None and view[2] is not None and ready_at(point, i) <= tick
                and (contact := contacts(point)[i]) < math.inf and contact <= focus_ready + cooldown_ticks
                for i, view in enumerate(views[1:], 1)
            )

        return swing_ready

    def _opportunistic_target(self, observation: ObservationSnapshotV3) -> _TargetRecord | None:
        own = observation.self_state.value
        if (self._auth.is_single_identity or self._target is None or len(self._identities) < 2
                or own is None or not own.is_on_ground or own.eye_height_blocks is None):
            return None
        focus = self._current_record()
        tactics = focus.last_tactics
        if tactics is not None:
            if (tactics.reason == "finish_before_blast" and tactics.blast_threat_identity is not None
                    and tactics.blast_threat_identity != focus.identity):
                return self._identities.get(tactics.blast_threat_identity)
            if tactics.reason in ("escape_blast", "finish_before_blast"):
                return None
        if own.attack_cooldown is None or own.attack_cooldown < 1.0:
            return None

        def ready(record: _TargetRecord, *, opportunity: bool) -> float:
            if record.dead or record.lost or record.fact is None or not self._within_attack_distance(record.fact):
                return math.inf
            if opportunity and record.last_explosion_signal is not None:
                return math.inf
            sample = self._current_vision_sample(record, observation)
            if sample is None or not self._auth.allows_position(sample.position):
                return math.inf
            hurt_ticks = sample.hurt_animation_ticks
            if opportunity and hurt_ticks != 0:
                return math.inf
            angles = combat_aim_angles(
                record.fact.relative_position, Vec3V0(*sample.size), own.eye_height_blocks,
                own_position=own.position, sight_clear=self.reach.point_sight_clear,
            )
            if angles is None:
                return math.inf
            target = observation.targeting.value
            if (observation.targeting.status is FieldStatusV0.VALID and target is not None
                    and target.entity_ref == record.track_id):
                return float(hurt_ticks or 0)
            turn = _aim_turn_ticks(angles, own.yaw_degrees, own.pitch_degrees)
            return max(turn, hurt_ticks or 0)

        best = None
        soonest = ready(focus, opportunity=False)
        focus_ready = soonest
        contacts = None
        for record in self._identities.values():
            if record is focus:
                continue
            ticks = ready(record, opportunity=True)
            if ticks < soonest:
                if contacts is None:
                    cooldown_ticks = 20.0 / max(self._held_weapon(observation).attack_speed, 1.0e-6)
                    pressing_before = focus_ready + cooldown_ticks
                    contacts = self._compute_contact_estimates(
                        self._prepare_contact_evaluation(observation, self._clock()),
                    )
                contact = contacts.get(record.identity)
                if contact is not None and contact <= pressing_before:
                    best, soonest = record, ticks
        return best

    def _start_strike(self, opportunity: _TargetRecord | None = None) -> None:
        assert self._target is not None
        own = self.runtime.observation.self_state.value
        if (own is None or not own.is_on_ground
                or self.reach.continuous_recovery_active):
            return
        self._attack_attempt_sequence += 1
        self._strike_identity = self._current_identity if opportunity is None else opportunity.identity
        target = self._target if opportunity is None else replace(self._target, track_id=opportunity.track_id)
        record = self._current_record() if opportunity is None else opportunity
        species = combat_tactics.species_profile_for(None if record is None else record.entity_type)
        self.strike_driver = MeleeStrikeDriver(
            self.runtime, clock_ns=self._clock, task_deadline_ns=self._deadline_ns,
            attempt_sequence=self._attack_attempt_sequence,
            point_sight_clear=self.reach.point_sight_clear,
            use_surface_reach=species is not None and species.explosion is not None,
        )
        self.strike_driver.start(target, self._clock())
        self._phase = MovingMeleePhase.STRIKING
        self._reason = self.strike_driver.report.reason

    def _refresh_between_actions(self, profile: BehaviorProfileV0,
                                 owner_deadline_ns: int) -> RuntimeStepResultV1:
        """Obtain one current target fact after a child action released control."""
        now = self._clock()
        deadline = min(owner_deadline_ns, now + 500_000_000)
        task_id = self._task_id if self._target is None else self._target.task_id
        goal_id = self._goal_id if self._target is None else self._target.goal_id
        track_id = None if self._target is None else self._target.track_id
        task = TaskIntentV0(
            task_id or "melee-encounter", "moving_melee_refresh",
            json.dumps({"goal_id": goal_id or "melee-encounter-goal",
                        "target_revision": self._current_revision(),
                        "track_id": track_id},
                       sort_keys=True, separators=(",", ":")),
            (SuccessCriterionV0(
                "target_fact_refreshed", ComparisonOperatorV0.GREATER_THAN, 0, "frames",
            ),), 100, deadline, True, 0.5,
        )
        return self.runtime.control_frame(
            task, profile, deadline,
            proposals=(ControlFrameProposalV1(
                observation_request=ObservationRequestV3(
                    "navigation_v1", entity_track_id=track_id,
                ),
            ),),
        )

    def _recently_saw_tracked_target(self) -> bool:
        """Remember sighting age only; tracked geometry grants no target fact."""
        assert self._target is not None and self._engagement is not None
        observation = self.runtime.observation
        tracked = observation.tracked_entity.value
        sighting = self._last_direct_sighting
        return bool(
            self._engagement.active
            and observation.episode_id == self._target.episode_id
            and tracked is not None and tracked.track_id == self._target.track_id
            and tracked.is_loaded and not tracked.is_dead and tracked.pose != "dying"
            and sighting is not None
            and sighting[1] <= observation.sequence_id
            and 0 <= self._clock() - sighting[0] < MemoryLimits().entity_retention_ns
        )

    def _last_seen_ground(self) -> Vec3V0:
        estimate = self.track.estimate
        position = estimate.last_seen_position
        y = position.y if estimate.last_seen_ground_y is None else estimate.last_seen_ground_y
        return Vec3V0(position.x, y, position.z)

    def _point_reached(self, own, point: Vec3V0) -> bool:
        submitted = self.reach.submitted
        if (submitted is not None and submitted.kind == "point"
                and self.reach.status is ReachStatus.ARRIVED):
            return True
        return (own.is_on_ground and math.hypot(own.velocity.x, own.velocity.z) <= .02
                and abs(own.position.y - point.y) <= .6
                and math.hypot(own.position.x - point.x, own.position.z - point.z) <= 1.2)

    def _handle_target_lost(self, single_reason: str = "target_lost") -> None:
        assert self._auth is not None
        self._clear_search()
        if self._auth.is_single_identity:
            self._begin_terminal(MovingMeleePhase.FAILED, single_reason)
            return
        record = self._current_record()
        if record is not None:
            self._mark_identity_lost(record)
        self._current_identity = None
        self._target = None
        self._pending_switch_reason = "target_lost"
        self._sync_navigation_track_id(None)
        completion = self._check_encounter_completion()
        if completion is not None:
            self._begin_terminal(*completion)
            return
        self._evaluate_targets(self.runtime.observation, self._clock())
        self._phase, self._reason = MovingMeleePhase.PURSUING, "target_lost"

    def _handle_target_dead(self, record: _TargetRecord | None) -> None:
        assert self._auth is not None
        self._clear_search()
        if record is not None:
            self._mark_identity_dead(record)
        if self._auth.is_single_identity:
            self._phase = MovingMeleePhase.COMPLETE
            self._reason = (TARGET_SELF_DESTRUCTED if record is not None
                            and record.dead_reason == TARGET_SELF_DESTRUCTED else "target_dead")
            return
        if record is not None and self._current_identity == record.identity:
            self._current_identity = None
            self._target = None
            self._sync_navigation_track_id(None)
        self._pending_switch_reason = "target_dead"
        completion = self._check_encounter_completion()
        if completion is not None:
            self._phase, self._reason = completion
            return
        self._evaluate_targets(self.runtime.observation, self._clock())
        self._phase, self._reason = MovingMeleePhase.PURSUING, "target_dead"

    def _search_last_seen(self, profile: BehaviorProfileV0,
                          owner_deadline_ns: int) -> RuntimeStepResultV1 | None:
        assert self._auth is not None
        estimate = self.track.estimate
        if (estimate.last_seen_position is None
                or (self._auth.is_single_identity
                    and (self._engagement is None or not self._engagement.active))):
            self._handle_target_lost("target_unavailable")
            return None
        now = self._clock()
        if self._search_started_ns is None:
            self._search_started_ns = now
            self._search_sweep = None
        if now - self._search_started_ns >= LOST_TARGET_SEARCH_NS:
            self._handle_target_lost("target_lost")
            return None
        own = self.runtime.observation.self_state.value
        if own is None:
            self._handle_target_lost("target_lost")
            return None
        last_seen_ground = self._last_seen_ground()
        if self._search_sweep is None:
            self.reach.set_destination(
                self.reach.point_destination(last_seen_ground, own.position, "melee_search_last_seen"),
                now,
            )
            if self.reach.status in WAITING_STATUSES:
                self._handle_target_lost("target_lost")
                return None
            if self._point_reached(own, last_seen_ground):
                self._hold(own.position, "melee_search_arrived", now)
                self._search_sweep = sweep_plan(own.yaw_degrees, pitch=0., step=45., turns=8, max_ticks=45)
                self.gaze.want_scan(self._search_sweep)
            else:
                self.gaze.want_target(estimate.last_seen_position, estimate.height_blocks)
        else:
            if self._search_sweep.done or self.reach.status in WAITING_STATUSES:
                self._handle_target_lost("target_lost")
                return None
            self._hold(own.position, "melee_search_arrived", now)
            self.gaze.want_scan(self._search_sweep)
        self._phase, self._reason = MovingMeleePhase.PURSUING, "searching_last_seen"
        return self._step_frame(profile, owner_deadline_ns)

    def _reacquire_vision(self, profile: BehaviorProfileV0,
                          owner_deadline_ns: int) -> RuntimeStepResultV1 | None:
        assert self._target is not None and self._auth is not None
        if self._fact is None and not self._recently_saw_tracked_target():
            return self._search_last_seen(profile, owner_deadline_ns)
        if self._reacquire_attempts >= MAX_REACQUIRE_LOOKS:
            if not self._auth.is_single_identity:
                return self._search_last_seen(profile, owner_deadline_ns)
            self._begin_terminal(MovingMeleePhase.FAILED, "reacquire_vision_exhausted")
            return None
        observation = self.runtime.observation
        own = observation.self_state.value
        tracked = observation.tracked_entity.value
        if (own is None or own.eye_height_blocks is None or tracked is None
                or tracked.track_id != self._target.track_id):
            if not self._auth.is_single_identity:
                return self._search_last_seen(profile, owner_deadline_ns)
            self._begin_terminal(MovingMeleePhase.FAILED, "reacquire_geometry_unavailable")
            return None
        # Without engagement, tracked geometry can guide this look only. A
        # later direct visual sample must restore the fact before any attack.
        relative = (tracked.relative_position if self._fact is None
                    else self._fact.relative_position)
        target_position = Vec3V0(
            own.position.x + relative.x,
            own.position.y + relative.y,
            own.position.z + relative.z,
        )
        height = (tracked.bounding_box_size.y
                  if tracked.bounding_box_size is not None
                  else _DEFAULT_TARGET_HEIGHT_BLOCKS)
        self.gaze.want_target(target_position, height)
        yields_before = self.gaze.yields
        events_before = self.reach.external_motion_events
        result = self._step_frame(profile, min(owner_deadline_ns, self._deadline_ns))
        if (not self._runtime_ready(result) or self.recovery_driver is not None
                or self.reach.external_motion_events > events_before):
            return result
        record = self._current_record()
        if result is not None:
            if (not self.reach.interaction_active
                    and self.gaze.last_kind is GazeKind.TARGET
                    and self.gaze.yields == yields_before
                    and self.reach.sight_clear(own.position, target_position, height)):
                if record is not None:
                    record.reacquire_attempts += 1
            else:
                self._reacquire_yield_frames += 1
        if self._fact is not None and self._fact.source is TargetPositionSource.VISION:
            if record is not None:
                record.reacquire_attempts = 0
            self._phase, self._reason = MovingMeleePhase.STRIKE_READY, "target_reacquired"
        else:
            self._phase, self._reason = MovingMeleePhase.PURSUING, "turning_to_engagement_target"
        return result

    def _encounter_aggro_facing(self, observation: ObservationSnapshotV3) -> ThreatSourceSample | None:
        record = self._current_record()
        if self._auth.is_single_identity and (record is None or record.last_explosion_signal is None):
            return None
        if record is None or self._current_vision_sample(record, observation) is not None:
            return None
        aggro = self._valid_sample_for(record.identity, "server_aggro", record.track_id)
        return aggro if aggro is not None and self._auth.allows_position(aggro.position) else None

    def _init_session(
        self,
        *,
        auth: _EncounterAuth,
        task_id: str,
        goal_id: str,
        episode_id: str,
        target: CombatTargetV1 | None,
        now_ns: int,
    ) -> None:
        self._started = True
        self._auth = auth
        self._task_id = task_id
        self._goal_id = goal_id
        self._episode_id = episode_id
        self._target_revision = 0 if target is None else target.revision
        self._target = target
        self._deadline_ns = now_ns + TASK_LIMIT_NS
        self._initial_fact_deadline_ns = now_ns + INITIAL_TARGET_FACT_WAIT_NS
        self._initial_fact_pending = target is not None
        self._threat_facts = ThreatFacts()
        self._threat_snapshot = None
        self._timed_defense = None
        self._dodge_side = 1
        self._last_block_event = 0
        self._identities = {}
        self._current_identity = None
        self._strike_identity = None
        self._pending_switch_reason = "initial"
        self._last_target_track_id = None if target is None else target.track_id
        self._target_switches = []
        self._target_choice_sequence = None
        self._footwork_sequence = None
        self._killed_track_ids = []
        self._killed_reasons = {}
        self._lost_track_ids = []
        self._initial_scan_sweep = None
        self._initial_scan_done = False
        self.reach = Reach(
            self._new_navigation_driver(),
            task_id=task_id,
            goal_id=goal_id,
            profiles=self._profiles,
            search_worker=self._search_worker,
            clock_ns=self._clock,
            revision_distance_blocks=.5,
            max_revision_interval_ns=250_000_000,
            terrain_change_policy=self._terrain_change_policy,
            threat_facts=self._threat_facts,
        )
        self.gaze = GazeArbiter("moving-melee-gaze")
        self.frame = EntityFrame(self.reach, self.gaze)
        self.stand = StandPolicy(COMBAT_DISTANCE_SPEC)
        if target is not None:
            identity = "visual:" + target.track_id
            self._current_identity = identity
            self._identities[identity] = _TargetRecord(
                identity=identity,
                track_id=target.track_id,
                entity_type=None,
                track=TargetTrack(still_displacement_blocks=1.0),
                combat_target=target,
                engagement=EngagementStateV1.for_target(target),
                seen_in_range=True,
            )

    def _enter_ready_or_pursue(self, observation: ObservationSnapshotV3) -> None:
        assert self._fact is not None
        own = observation.self_state.value
        if (self._fact.source is TargetPositionSource.VISION
                and self._can_start_current_strike(observation)
                and own is not None and own.is_on_ground
                and self._has_visible_aim_point(observation)
                and self._desired_weapon_slot(observation) is None):
            self._start_strike()
        else:
            self._phase, self._reason = MovingMeleePhase.PURSUING, "distance_task_started"

    def start(self, target: CombatTargetV1, now_ns: int) -> None:
        if type(target) is not CombatTargetV1:
            raise ContractViolation("moving melee start requires CombatTargetV1")
        require_nonnegative_int(now_ns, "moving melee start time")
        if self._started or self._target is not None:
            raise ContractViolation("moving melee driver already started")
        observation = self.runtime.observation
        if (type(observation) is not ObservationSnapshotV3
                or observation.episode_id != target.episode_id
                or now_ns < observation.received_at_monotonic_ns):
            raise ContractViolation("moving melee target/session mismatch")
        self._init_session(
            auth=_EncounterAuth(track_id=target.track_id),
            task_id=target.task_id,
            goal_id=target.goal_id,
            episode_id=target.episode_id,
            target=target,
            now_ns=now_ns,
        )
        self._detect_external_motion(observation)
        self._observe()
        rec = self._current_record()
        tracked = observation.tracked_entity.value
        if rec is not None and rec.dead:
            self._begin_terminal(MovingMeleePhase.COMPLETE, "target_dead")
        elif self._fact is not None:
            self._enter_ready_or_pursue(observation)
        elif (tracked is not None and tracked.track_id == target.track_id
              and tracked.is_loaded
              and self._engagement is not None and self._engagement.active):
            self._phase, self._reason = MovingMeleePhase.ACQUIRE_VISIBLE_TARGET, "waiting_initial_target_fact"
        else:
            self._begin_terminal(MovingMeleePhase.FAILED, "target_unavailable")

    def start_encounter(
        self,
        encounter: MeleeEncounterV1,
        now_ns: int,
        *,
        task_id: str = "melee-encounter",
        goal_id: str = "melee-encounter-goal",
    ) -> None:
        if type(encounter) is not MeleeEncounterV1:
            raise ContractViolation("moving melee encounter start requires MeleeEncounterV1")
        require_nonnegative_int(now_ns, "moving melee encounter start time")
        if self._started or self._target is not None:
            raise ContractViolation("moving melee driver already started")
        observation = self.runtime.observation
        if (type(observation) is not ObservationSnapshotV3
                or now_ns < observation.received_at_monotonic_ns):
            raise ContractViolation("moving melee encounter/session mismatch")
        self._init_session(
            auth=_EncounterAuth(encounter=encounter),
            task_id=task_id,
            goal_id=goal_id,
            episode_id=observation.episode_id,
            target=None,
            now_ns=now_ns,
        )
        self.strategy = StrategySelector(resident=not encounter.entity_types)
        self._detect_external_motion(observation)
        self._observe(update_distance=False)
        self._evaluate_targets(observation, now_ns)
        observing = self._choose_encounter_strategy(observation, now_ns)
        if self.strategy.resident and not self.strategy.retreating:
            own = observation.self_state.value
            if own is not None:
                self._hold(own.position, "evade_idle", now_ns)
        if observing or self.strategy.retreating or self.strategy.resident:
            return
        if self.strategy.bowing:
            self._phase, self._reason = MovingMeleePhase.PURSUING, "bow_aiming"
            return
        if self.strategy.crossbowing:
            self._phase, self._reason = MovingMeleePhase.PURSUING, "crossbow_aiming"
            return
        if self._target is not None and self._fact is not None:
            self._update_distance(observation)
            self._enter_ready_or_pursue(observation)
        else:
            self._phase, self._reason = MovingMeleePhase.ACQUIRE_VISIBLE_TARGET, "scanning_encounter"

    def start_evade(self, now_ns: int) -> None:
        own = self.runtime.observation.self_state.value
        if own is None:
            raise ContractViolation("evade requires an observed player position")
        task_id, goal_id = self._evade_task or ("evade", "evade-goal")
        self.start_encounter(
            MeleeEncounterV1(frozenset(), (own.position.x, own.position.y, own.position.z), 1.0),
            now_ns, task_id=task_id, goal_id=goal_id,
        )

    def _activate_revised_target(self, target: CombatTargetV1) -> None:
        assert self._auth is not None
        same_track = self._target is not None and self._target.track_id == target.track_id
        self._target = target
        self._target_revision = target.revision
        self._last_target_track_id = target.track_id
        self._distance_sample = None
        self._last_strike_snapshot = None
        self._clear_search()
        self._sync_navigation_track_id(target.track_id)
        if self._auth.is_single_identity:
            self._auth = _EncounterAuth(track_id=target.track_id)
        if same_track and self._auth.is_single_identity:
            rec = self._current_record()
            if rec is not None:
                rec.combat_target = target
                rec.engagement = EngagementStateV1.for_target(target)
                rec.fact = None
                rec.last_direct_sighting = None
                rec.last_hit_tick = None
                rec.target_airborne_since_hit = False
                rec.last_tactics = None
                rec.track = TargetTrack(still_displacement_blocks=1.0)
        else:
            # Switching to a different track_id (or encounter revision): keep each
            # identity's own hit count, engagement memory, hurt/hit tick and TargetTrack.
            existing = self._record_by_track_id(target.track_id)
            if existing is None:
                fact = self._threat_fact_for(None, target.track_id)
                identity = ("visual:" + target.track_id) if fact is None else fact.identity
                existing = self._ensure_record(
                    identity, track_id=target.track_id, entity_type=None, seen_in_range=True,
                )
            if self._auth.is_single_identity or existing.combat_target is None or existing.combat_target.track_id != target.track_id:
                existing.combat_target = target
                existing.engagement = EngagementStateV1.for_target(target)
            self._current_identity = existing.identity
        self._observe()

    def replace_target(self, target: CombatTargetV1, now_ns: int) -> None:
        if type(target) is not CombatTargetV1:
            raise ContractViolation("moving melee replacement requires CombatTargetV1")
        require_nonnegative_int(now_ns, "moving melee replacement time")
        if self._target is None or self.report.terminal:
            raise ContractViolation("moving melee driver is not replaceable")
        if (target.task_id != self._target.task_id
                or target.goal_id != self._target.goal_id
                or target.episode_id != self._target.episode_id
                or target.revision <= self._target.revision):
            raise ContractViolation("moving melee replacement identity/revision mismatch")
        if now_ns < self.runtime.observation.received_at_monotonic_ns:
            raise ContractViolation("moving melee replacement time regressed")
        if self.recovery_driver is not None:
            # The body recovery is target-independent and must keep ownership.
            # Rebind only the combat facts used after recovery completes.
            self._activate_revised_target(target)
            self._phase = MovingMeleePhase.RECOVERING_EXTERNAL_MOTION
            self._reason = "target_revised_during_external_recovery"
            return
        if self.strike_driver is not None:
            submitted = self.strike_driver.report.attack_submitted
            self.strike_driver.replace_target(target, now_ns)
            if submitted:
                self._pending_target = target
                self._reason = "target_revised_after_submit"
                return
            self._strike_identity = None
        self._activate_revised_target(target)
        if self.strike_driver is not None:
            self._strike_identity = self._current_identity
        self._phase, self._reason = (
            (MovingMeleePhase.PURSUING, "target_revised")
            if self._distance_started
            else (MovingMeleePhase.STRIKING, "target_revised")
        )

    def _adopt_strike_report(self) -> None:
        assert self.strike_driver is not None and self._target is not None
        report = self.strike_driver.report
        self._last_strike_snapshot = _strike_snapshot(self.strike_driver)
        self._reason = report.reason
        if report.outcome is MeleeStrikeOutcome.IN_PROGRESS:
            self._phase = MovingMeleePhase.STRIKING
            return

        attempt = self.strike_driver.attempt_report
        attempt_outcome = attempt.outcome if attempt.terminal else None
        strike_identity = self._strike_identity or self._current_identity
        strike_record = (
            None if strike_identity is None else self._identities.get(strike_identity)
        )
        retry_outcome = None
        if attempt.terminal:
            self._attack_retry, retry_outcome = advance_attack_retry(
                self._attack_retry, attempt,
                gate_limit=MAX_UNCONFIRMED_STRIKES,
                input_limit=MAX_UNCONFIRMED_STRIKES,
                confirmation_limit=MAX_UNCONFIRMED_STRIKES,
            )
            if retry_outcome is not None:
                self._attack_task_outcome = retry_outcome
        self._completed_attack_submissions += report.attack_submissions
        self.strike_driver = None
        self._strike_identity = None
        if strike_identity != self._current_identity:
            self._target_choice_sequence = self.runtime.observation.sequence_id
        strike_track_id = self._target.track_id if strike_record is None else strike_record.track_id
        if report.outcome is MeleeStrikeOutcome.NEEDS_APPROACH:
            self._observe(update_distance=False)
            if retry_outcome is not None:
                tracked = self.runtime.observation.tracked_entity.value
                if ((strike_record is not None and strike_record.dead)
                        or (tracked is not None and tracked.track_id == strike_track_id
                            and tracked.is_dead)):
                    self._handle_target_dead(strike_record)
                elif self._has_fresh_live_threat_in_range():
                    self._phase, self._reason = MovingMeleePhase.PURSUING, report.reason
                else:
                    self._phase = MovingMeleePhase.NEEDS_TASK_DECISION
                    self._reason = {
                        AttackTaskOutcome.GATE_RETRY_EXHAUSTED:
                            "attack_operation_rejected",
                        AttackTaskOutcome.INPUT_RETRY_EXHAUSTED:
                            "attack_input_failure",
                        AttackTaskOutcome.CONFIRMATION_RETRY_EXHAUSTED:
                            "hit_confirmation_uncertain",
                        AttackTaskOutcome.NO_PROGRESS_RETRY_EXHAUSTED:
                            "attack_progress_exhausted",
                    }[retry_outcome]
            else:
                self._phase = MovingMeleePhase.PURSUING
                self._reason = (
                    report.reason
                    if report.reason == "aim_line_of_sight_blocked"
                    else "target_left_attack_distance"
                )
            return
        if report.outcome is MeleeStrikeOutcome.TARGET_DEAD:
            self._handle_target_dead(strike_record)
        elif report.outcome is MeleeStrikeOutcome.HIT_CONFIRMED:
            self._confirmed_hits += 1
            per_target_hits = self._confirmed_hits
            if strike_record is not None:
                strike_record.confirmed_hits += 1
                per_target_hits = strike_record.confirmed_hits
            hit_limit = MAX_CONFIRMED_STRIKES
            if strike_record is not None and strike_record.last_explosion_signal is not None:
                species = combat_tactics.species_profile_for(strike_record.entity_type)
                damage = self._held_weapon(self.runtime.observation).attack_damage
                hit_limit = max(hit_limit, math.ceil(species.max_health_points / damage))
            if per_target_hits > hit_limit:
                self._phase, self._reason = MovingMeleePhase.FAILED, "strike_limit_exhausted"
                return
            own = self.runtime.observation.self_state.value
            hit_tick = None if own is None else own.movement_tick_id
            if strike_record is not None:
                strike_record.last_hit_tick = hit_tick
                strike_record.target_airborne_since_hit = False
            self._observe(
                EngagementEventKind.CONFIRMED_HIT,
                update_distance=False,
                target_identity=strike_identity,
            )
            decision = decide_moving_melee(
                MovingMeleePhase.STRIKING,
                position_source=None if self._fact is None else self._fact.source,
                within_attack_distance=(False if self._fact is None
                                        else self._within_attack_distance(self._fact)),
                target_dead=False,
                strike_outcome=MeleeStrikeOutcome.HIT_CONFIRMED,
            )
            self._record_melee_decision(
                decision, MovingMeleePhase.STRIKING, False,
                MeleeStrikeOutcome.HIT_CONFIRMED,
            )
            self._phase, self._reason = decision.phase, decision.reason
        elif (report.outcome is MeleeStrikeOutcome.RETRY_AFTER_TARGET_REVISION
              and self._pending_target is not None):
            target = self._pending_target
            self._pending_target = None
            self._activate_revised_target(target)
            self._phase, self._reason = MovingMeleePhase.RECOVERING_CADENCE, "target_revised"
        elif attempt_outcome in {
            AttackAttemptOutcome.DEFERRED_BY_ARBITRATION,
            AttackAttemptOutcome.GATE_REJECTED,
            AttackAttemptOutcome.INPUT_FAILED,
            AttackAttemptOutcome.CONFIRMATION_TIMEOUT,
        }:
            self._observe(update_distance=False)
            tracked = self.runtime.observation.tracked_entity.value
            if ((strike_record is not None and strike_record.dead)
                    or (tracked is not None and tracked.track_id == strike_track_id
                        and tracked.is_dead)):
                self._handle_target_dead(strike_record)
            elif retry_outcome is not None and self._has_fresh_live_threat_in_range():
                self._phase, self._reason = MovingMeleePhase.PURSUING, report.reason
            elif retry_outcome is not None:
                self._phase = MovingMeleePhase.NEEDS_TASK_DECISION
                self._reason = {
                    AttackTaskOutcome.GATE_RETRY_EXHAUSTED:
                        "attack_operation_rejected",
                    AttackTaskOutcome.INPUT_RETRY_EXHAUSTED:
                        "attack_input_failure",
                    AttackTaskOutcome.CONFIRMATION_RETRY_EXHAUSTED:
                        "hit_confirmation_uncertain",
                    AttackTaskOutcome.NO_PROGRESS_RETRY_EXHAUSTED:
                        "attack_progress_exhausted",
                }[retry_outcome]
            elif (attempt_outcome is AttackAttemptOutcome.INPUT_FAILED
                  and self.runtime.state is not RuntimeStateV1.READY):
                self._phase, self._reason = MovingMeleePhase.FAILED, "runtime_failure"
            else:
                self._phase = MovingMeleePhase.RECOVERING_CADENCE
                self._reason = {
                    AttackAttemptOutcome.DEFERRED_BY_ARBITRATION:
                        "attack_deferred_by_arbitration",
                    AttackAttemptOutcome.GATE_REJECTED:
                        "attack_operation_rejected_retryable",
                    AttackAttemptOutcome.INPUT_FAILED:
                        "attack_input_failure_retryable",
                    AttackAttemptOutcome.CONFIRMATION_TIMEOUT:
                        "hit_unconfirmed_retryable",
                }[attempt_outcome]
        elif report.outcome is MeleeStrikeOutcome.FAILED:
            look_preempted = (
                report.reason == "arbitration_selected_other_or_filtered"
                and not report.attack_submitted
                and report.attack_submissions == 0
                and attempt_outcome is None
            )
            observation_gap = report.reason in {
                "target_or_observation_unavailable", "hit_observation_unavailable",
            }
            retryable = look_preempted or observation_gap
            encounter = self._auth is not None and not self._auth.is_single_identity
            if not retryable and not encounter:
                self._phase, self._reason = MovingMeleePhase.FAILED, report.reason
                return
            self._observe(update_distance=False)
            if strike_record is not None and strike_record.dead:
                self._handle_target_dead(strike_record)
            elif (self._has_fresh_live_threat_in_range()
                  or (retryable and (encounter or (self._engagement is not None and self._engagement.active)))):
                self._phase = MovingMeleePhase.PURSUING
                self._reason = (
                    "strike_look_preempted" if look_preempted
                    else "target_observation_gap" if observation_gap
                    else report.reason
                )
            else:
                self._phase = MovingMeleePhase.FAILED
                self._reason = (
                    report.reason if not retryable or self._engagement is None
                    else (self._engagement.revocation_reason or report.reason)
                )
        elif report.outcome is MeleeStrikeOutcome.CANCELLED:
            self._phase, self._reason = MovingMeleePhase.CANCELLED, report.reason
        else:
            self._phase, self._reason = MovingMeleePhase.FAILED, report.reason

    def _tick_strike(self, profile, owner_deadline_ns):
        assert self.strike_driver is not None
        prepared = None

        def supplier(look):
            nonlocal prepared
            self.gaze.clear_requests()
            strike_look = look if look is not None and look.intent.look is not None else None
            if strike_look is not None:
                self.gaze.want_aim(strike_look)
            elif (self._fact is not None
                  and not self._release_target_gaze()
                  and self._fact.source is TargetPositionSource.VISION
                  and self.track.estimate.position is not None):
                self.gaze.want_target(
                    self.track.estimate.position, self.track.estimate.height_blocks,
                )
            if self._strike_identity == self._current_identity:
                prepared = self.reach.prepare(profile, owner_deadline_ns, self.gaze)
            else:
                # The strike and navigation proposals share one tracked-entity observation.
                navigation = self.reach.navigation
                previous_request = navigation._observation_request
                strike_record = self._identities[self._strike_identity]
                self._sync_navigation_track_id(strike_record.track_id)
                try:
                    prepared = self.reach.prepare(profile, owner_deadline_ns, self.gaze)
                finally:
                    navigation._observation_request = previous_request
            if strike_look is not None and (
                    not prepared.look_accepted
                    or prepared.gaze is None
                    or prepared.gaze.kind is not GazeKind.AIM):
                return MeleeStrikeYield(prepared.proposals)
            return prepared.proposals

        previous_yields = self.strike_driver.strike_yield_frames
        try:
            strike_tick = self.strike_driver.tick
            timing = self._frame_timing
            if timing is None:
                result = strike_tick(
                    profile, owner_deadline_ns, additional_proposal_supplier=supplier)
            else:
                result = timing.measure(
                    "strike_ms", strike_tick, profile, owner_deadline_ns,
                    additional_proposal_supplier=supplier)
        except BaseException:
            if prepared is not None and prepared.proposals:
                self.reach.discard()
            raise
        self._strike_yield_frames += self.strike_driver.strike_yield_frames - previous_yields
        if not self._runtime_ready(result):
            return result
        if prepared is not None and prepared.proposals:
            if result is None:
                observation = self.runtime.observation
                self.reach.discard()
                self._discarded_observation = observation.episode_id, observation.sequence_id
            else:
                self.reach.adopt(result)
        self.navigation_session = self.reach.navigation.session
        if result is not None:
            outcome = self.reach.observe_external_motion(
                task_deadline_ns=self._deadline_ns,
                target_revision=self._current_revision(),
                before_handoff=self._before_handoff(profile),
                on_event=self._on_external_motion_event,
            )
            if self._handle_external_motion_outcome(outcome, profile):
                return result
            self._observe(update_distance=False)
        self._adopt_strike_report()
        if self.report.terminal:
            self._begin_terminal(self._phase, self._reason)
        else:
            self._evaluate_targets(self.runtime.observation, self._clock())
            completion = self._check_encounter_completion()
            if completion is not None and self.strike_driver is None:
                self._begin_terminal(*completion)
                return result
            if result is not None and self._fact is not None:
                self._update_distance(self.runtime.observation)
            elif result is None and self.strike_driver is None and self._release_target_gaze():
                return self._step_frame(profile, owner_deadline_ns)
        return result

    def _observe_continuous_strike(self) -> None:
        if not self._strike_interrupted_for_continuous_recovery:
            return
        strike = self.strike_driver
        if strike.report.attack_submitted and not strike.report.terminal:
            strike.observe_after_external_motion(self.runtime.observation)
        if strike.report.terminal or strike.report.outcome is MeleeStrikeOutcome.NEEDS_APPROACH:
            self._strike_interrupted_for_continuous_recovery = False
            self._adopt_strike_report()
            if self.report.terminal:
                self._begin_terminal(self._phase, self._reason)

    def _resume_after_external_recovery(self) -> None:
        self.navigation_session = self.reach.navigation.session
        self._distance_sample = None
        if self.strike_driver is not None:
            report = self.strike_driver.report
            if report.terminal or self.strike_driver.attempt_report.terminal:
                self._adopt_strike_report()
                if self._phase in {
                    MovingMeleePhase.COMPLETE,
                    MovingMeleePhase.FAILED,
                    MovingMeleePhase.NEEDS_TASK_DECISION,
                }:
                    return
            elif report.outcome is MeleeStrikeOutcome.NEEDS_APPROACH:
                self._completed_attack_submissions += report.attack_submissions
                self.strike_driver = None
                self._strike_identity = None
            else:
                self._phase, self._reason = MovingMeleePhase.STRIKING, report.reason
                return
        self._observe()
        self._evaluate_targets(self.runtime.observation, self._clock())
        completion = self._check_encounter_completion()
        if completion is not None:
            self._phase, self._reason = completion
            return
        if self._target is None or (self._fact is None and self._has_fresh_live_threat_in_range()):
            self._phase, self._reason = MovingMeleePhase.PURSUING, "recovering_encounter"
            return
        assert self._target is not None and self._engagement is not None
        rec = self._current_record()
        if rec is not None and rec.dead:
            self._handle_target_dead(rec)
            return
        decision = decide_moving_melee(
            MovingMeleePhase.RECOVERING_EXTERNAL_MOTION,
            position_source=None if self._fact is None else self._fact.source,
            within_attack_distance=(False if self._fact is None
                                    else self._within_attack_distance(self._fact)),
            target_dead=False,
        )
        self._record_melee_decision(
            decision, MovingMeleePhase.RECOVERING_EXTERNAL_MOTION, False, None,
        )
        if (decision.phase is MovingMeleePhase.STRIKE_READY
                and self._has_visible_aim_point(self.runtime.observation)
                and self._desired_weapon_slot(self.runtime.observation) is None):
            self._start_strike()
        else:
            self._phase, self._reason = decision.phase, decision.reason

    def _observe_external_recovery_step(self) -> None:
        if (self.strike_driver is not None
                and self.strike_driver.report.attack_submitted
                and not self.strike_driver.report.terminal):
            self.strike_driver.observe_after_external_motion(self.runtime.observation)
        self._observe()

    def _tick_external_recovery(
        self, profile: BehaviorProfileV0, owner_deadline_ns: int,
    ) -> RuntimeStepResultV1 | None:
        self._hand_switch.release()
        self.gaze.release(self.runtime)
        recovery = self.reach.tick_external_recovery(
            profile, owner_deadline_ns, after_step=self._observe_external_recovery_step,
        )
        self.navigation_session = self.reach.navigation.session
        if recovery.state == "runtime_not_ready":
            self._runtime_ready(recovery.result)
            return recovery.result
        if recovery.state == "cancelled":
            self._phase, self._reason = MovingMeleePhase.FAILED, f"external_motion/{recovery.reason}"
        elif recovery.state == "task_limit":
            self._phase = MovingMeleePhase.NEEDS_TASK_DECISION
            self._reason = f"external_motion/{recovery.reason}"
        elif recovery.state == "continuation_failed":
            self._begin_terminal(MovingMeleePhase.FAILED, recovery.reason)
        elif recovery.state == "completed":
            self._resume_after_external_recovery()
        else:
            self._phase = MovingMeleePhase.RECOVERING_EXTERNAL_MOTION
            self._reason = recovery.reason or "external_motion_recovery"
        if self.report.terminal:
            self._begin_terminal(self._phase, self._reason)
        return recovery.result

    def _step_encounter_scan(
        self, profile: BehaviorProfileV0, owner_deadline_ns: int,
    ) -> RuntimeStepResultV1 | None:
        own = self.runtime.observation.self_state.value
        if own is None:
            self._begin_terminal(MovingMeleePhase.FAILED, "observation_unavailable")
            return None
        now = self._clock()
        if self._initial_scan_sweep is None:
            self._initial_scan_sweep = sweep_plan(
                own.yaw_degrees, pitch=0., step=90., turns=4, max_ticks=16,
            )
        if self._initial_scan_sweep.done:
            self._initial_scan_done = True
            completion = self._check_encounter_completion()
            if completion is not None:
                self._begin_terminal(*completion)
                return None
            self._initial_scan_sweep = sweep_plan(
                own.yaw_degrees, pitch=0., step=90., turns=4, max_ticks=16,
            )
        self._hold(own.position, "encounter_scan", now)
        self.gaze.want_scan(self._initial_scan_sweep)
        self._phase, self._reason = (
            MovingMeleePhase.ACQUIRE_VISIBLE_TARGET, "scanning_encounter",
        )
        return self._step_frame(profile, owner_deadline_ns)

    def tick(self, profile: BehaviorProfileV0,
             owner_deadline_ns: int) -> RuntimeStepResultV1 | None:
        if type(profile) is not BehaviorProfileV0:
            raise ContractViolation("moving melee tick requires BehaviorProfileV0")
        if not self._started or self._auth is None:
            raise ContractViolation("moving melee driver has not started")
        if self.report.terminal:
            raise ContractViolation("moving melee driver is terminal")
        require_nonnegative_int(owner_deadline_ns, "moving melee owner deadline")
        if self.strategy is not None and self.strategy.resident:
            self._deadline_ns = max(self._deadline_ns, self._clock() + TASK_LIMIT_NS)
        if not self._runtime_ready():
            return None
        if (self._pending_terminal is None and not (self.strategy and self.strategy.resident)
                and self._deadline_ns - self._clock() < PURSUIT_DEADLINE_RESERVE_NS):
            self._begin_terminal(MovingMeleePhase.NEEDS_TASK_DECISION, "pursuit_deadline_exhausted")
        if self._pending_terminal is not None:
            return self._tick_terminal(profile, owner_deadline_ns)
        if self.report.terminal:
            return None
        observation = self.runtime.observation
        expected_episode = self._episode_id if self._target is None else self._target.episode_id
        if observation.episode_id != expected_episode:
            if self.recovery_driver is not None:
                self.runtime.fail_closed("world_session_changed_during_external_recovery")
                self.reach.recovery_driver = None
                self._phase, self._reason = MovingMeleePhase.FAILED, "world_session_changed"
            else:
                self._begin_terminal(MovingMeleePhase.FAILED, "world_session_changed")
            return None
        self.navigation_session = self.reach.navigation.session
        terrain_confirmations = self.reach.confirmed_placements + self.reach.confirmed_minings
        if terrain_confirmations != self._seen_terrain_confirmations:
            self._seen_terrain_confirmations = terrain_confirmations
            rec = self._current_record()
            if rec is not None:
                rec.reacquire_attempts = 0
        self.gaze.clear_requests()
        self._observe_shots(observation)
        if self._bow_draw is not None:
            own = observation.self_state.value
            if (own is None or not own.is_on_ground or self._self_damaged_on_observation(observation)
                    or own.hurt_animation_ticks == 10):
                return self._abort_bow(profile, owner_deadline_ns, "external_motion")
        if self._timed_defense is not None and self._timed_defense.block and self._shield_contact_observed(observation):
            self._timed_defense = None
            return self._step_frame(profile, owner_deadline_ns, allow_weapon_switch=False)
        current = self._current_record()
        if current is not None and current.last_explosion_signal is not None:
            self._observe_explosion(current, observation)
            if current.dead_reason == TARGET_SELF_DESTRUCTED:
                self._handle_target_dead(current)
                if self.report.terminal:
                    self._begin_terminal(self._phase, self._reason)
                    return None
        outcome = self.reach.observe_external_motion(
            task_deadline_ns=self._deadline_ns,
            target_revision=self._current_revision(),
            before_handoff=self._before_handoff(profile),
            on_event=self._on_external_motion_event,
        )
        self._handle_external_motion_outcome(outcome, profile)
        if self.recovery_driver is not None:
            return self._tick_external_recovery(profile, owner_deadline_ns)
        sample = observation.episode_id, observation.sequence_id
        if self._discarded_observation == sample:
            result = self._refresh_between_actions(profile, owner_deadline_ns)
            self._discarded_observation = None
            return self._after_refresh(result, profile)
        self._discarded_observation = None
        self._observe(update_distance=False)
        if (self.strategy is not None and self.strategy.bowing and self._shot_evidence is not None
                and self._shot_evidence.pending and self._bow_draw is None):
            self._reason = "bow_awaiting_evidence"
            return self._step_frame(profile, owner_deadline_ns, allow_weapon_switch=False)
        if self._crossbow_shot is not None:
            self._reason = "crossbow_awaiting_discharge"
            return self._step_frame(profile, owner_deadline_ns, allow_weapon_switch=False)
        if self._crossbow_load_target is not None or (
                self.strategy is not None and self.strategy.crossbowing and not self._crossbow_after_fire):
            return self._tick_crossbow(profile, owner_deadline_ns, observation)
        observing = self._choose_encounter_strategy(observation, self._clock())
        if self._pending_terminal is not None:
            return self._tick_terminal(profile, owner_deadline_ns)
        if self.report.terminal:
            return None
        if self._bow_draw is not None:
            if observing or self.strategy.retreating:
                return self._abort_bow(profile, owner_deadline_ns, "retreat_committed")
            return self._tick_bow(profile, owner_deadline_ns, observation)
        if observing or self.strategy is not None and (self.strategy.retreating or self.strategy.resident):
            return self._step_frame(profile, owner_deadline_ns, allow_weapon_switch=False)
        current_rec = self._current_record()
        if current_rec is not None and current_rec.dead and (
            self._auth.is_single_identity or self.strike_driver is None
        ):
            self._handle_target_dead(current_rec)
            if self.report.terminal:
                self._begin_terminal(self._phase, self._reason)
                return None
        elif self.strategy is None or not self.strategy.shooting:
            self._evaluate_targets(observation, self._clock())
        completion = self._check_encounter_completion()
        if completion is not None and self.strike_driver is None:
            self._begin_terminal(*completion)
            return None
        if self._initial_fact_pending:
            tracked = observation.tracked_entity.value
            if (self._clock() < self._initial_fact_deadline_ns
                    and self._engagement is not None and self._engagement.active
                    and self._target is not None
                    and tracked is not None and tracked.track_id == self._target.track_id
                    and tracked.is_loaded):
                result = self._refresh_between_actions(profile, owner_deadline_ns)
                return self._after_refresh(result, profile)
            self._begin_terminal(MovingMeleePhase.FAILED, "target_unavailable")
            return None
        if (self._auth.is_single_identity
                and self._engagement is not None and not self._engagement.active):
            reason = self._engagement.revocation_reason or "target_unavailable"
            self._begin_terminal(MovingMeleePhase.FAILED, reason)
            return None
        if self.strategy is not None and self.strategy.bowing and self.strike_driver is None:
            return self._tick_bow(profile, owner_deadline_ns, observation)
        if (self.strategy is not None and self.strategy.crossbowing and self.strike_driver is None
                and not self._crossbow_after_fire):
            return self._tick_crossbow(profile, owner_deadline_ns, observation)
        if self._fact is not None:
            self._update_distance(observation)
            if self._pending_terminal is not None or self.report.terminal:
                return None
        if (self._timed_defense is not None and self._timed_defense.block
                or self._has_active_hand_use()):
            if self.strike_driver is None or not self.strike_driver.report.attack_submitted:
                return self._step_frame(profile, owner_deadline_ns, allow_weapon_switch=False)
        if (self.reach.continuous_recovery_active
                or self._strike_interrupted_for_continuous_recovery
                or self.reach.interaction_active):
            return self._step_frame(profile, owner_deadline_ns, allow_weapon_switch=False)
        if self.strike_driver is not None:
            if (not self.strike_driver.report.attack_submitted
                    and not self._strike_allowed(self._strike_identity)):
                self.strike_driver._drop_combat_source()
                self.strike_driver = None
                self._strike_identity = None
        if self.strike_driver is not None:
            if self.strike_driver.report.terminal:
                self._adopt_strike_report()
                if self.report.terminal:
                    self._begin_terminal(self._phase, self._reason)
                    return None
                self._evaluate_targets(observation, self._clock())
                completion = self._check_encounter_completion()
                if completion is not None:
                    self._begin_terminal(*completion)
                    return None
                if self._fact is not None:
                    self._update_distance(observation)
            else:
                if (not self.strike_driver.report.attack_submitted
                        and self._strike_identity == self._current_identity
                        and (opportunity := self._opportunistic_target(observation)) is not None):
                    self._completed_attack_submissions += self.strike_driver.report.attack_submissions
                    self.strike_driver._drop_combat_source()
                    self._start_strike(opportunity)
                return self._tick_strike(profile, owner_deadline_ns)
        opportunity = self._opportunistic_target(observation)
        if opportunity is not None and self._desired_weapon_slot(observation) is None:
            self._start_strike(opportunity)
            return self._tick_strike(profile, owner_deadline_ns)
        if self.strategy is not None and self.strategy.covering:
            self._phase, self._reason = MovingMeleePhase.PURSUING, "cover_approach"
            return self._step_frame(profile, owner_deadline_ns)
        aggro = self._encounter_aggro_facing(observation)
        if aggro is not None:
            self._unreachable_since_ns = None
            if self._fact is None:
                self._update_distance(observation)
            if not self._release_target_gaze():
                self.gaze.want_target(Vec3V0(*aggro.position), aggro.size[1])
            self._phase, self._reason = MovingMeleePhase.PURSUING, "turning_to_engagement_target"
            return self._step_frame(profile, owner_deadline_ns)
        if self._target is None:
            return self._step_encounter_scan(profile, owner_deadline_ns)
        if self._fact is None:
            self._unreachable_since_ns = None
            if self._engagement is not None and self._engagement.awaiting_continuity_reanchor:
                self._phase, self._reason = MovingMeleePhase.PURSUING, "target_observation_gap"
                return self._step_frame(profile, owner_deadline_ns)
            if self._engagement is not None and self._recently_saw_tracked_target():
                return self._reacquire_vision(profile, owner_deadline_ns)
            return self._search_last_seen(profile, owner_deadline_ns)
        reach_status = self.reach.status
        if reach_status in (ReachStatus.UNREACHABLE, ReachStatus.BLOCKED):
            now = self._clock()
            if self._unreachable_since_ns is None:
                self._unreachable_since_ns = now
            elif now - self._unreachable_since_ns >= UNREACHABLE_WAIT_NS:
                self._navigation_reason = self.reach.wait_reason
                reason = "reach_" + reach_status.value
                if self._out_of_ranged_ammo(observation):
                    reason = "target_unreachable_no_ammo"
                self._begin_terminal(MovingMeleePhase.NEEDS_TASK_DECISION,
                                     reason)
                return (None if self._pending_terminal is None
                        else self._tick_terminal(profile, owner_deadline_ns))
        else:
            self._unreachable_since_ns = None
        own = observation.self_state.value
        if (self._fact.source is TargetPositionSource.VISION
                and self._can_start_current_strike(observation)
                and own is not None and own.is_on_ground):
            if not self._has_visible_aim_point(observation):
                self._phase, self._reason = MovingMeleePhase.PURSUING, "aim_line_of_sight_blocked"
                estimate = self.track.estimate
                if estimate.position is not None:
                    self.gaze.want_target(estimate.position, estimate.height_blocks)
                return self._step_frame(profile, owner_deadline_ns)
            if self._desired_weapon_slot(observation) is None:
                self._start_strike()
                return self._tick_strike(profile, owner_deadline_ns)
            self._phase, self._reason = MovingMeleePhase.PURSUING, "selecting_weapon"
            estimate = self.track.estimate
            if estimate.position is not None:
                self.gaze.want_target(estimate.position, estimate.height_blocks)
            return self._step_frame(profile, owner_deadline_ns)
        if (self._fact.source is TargetPositionSource.ENGAGEMENT
                and self._within_attack_distance(self._fact)):
            return self._reacquire_vision(profile, owner_deadline_ns)
        self._phase, self._reason = MovingMeleePhase.PURSUING, "outside_stable_attack_distance"
        estimate = self.track.estimate
        if estimate.position is not None and not self._release_target_gaze():
            self.gaze.want_target(estimate.position, estimate.height_blocks)
        return self._step_frame(profile, owner_deadline_ns)

    def close_resources_only(self) -> None:
        if self.reach is not None:
            self.reach.close_resources_only()

    def cancel(self, profile: BehaviorProfileV0,
               reason: str) -> RuntimeStepResultV1 | None:
        if type(profile) is not BehaviorProfileV0 or type(reason) is not str or not reason.strip():
            raise ContractViolation("moving melee cancel requires profile and reason")
        if not self._started or self._auth is None or self.report.terminal:
            raise ContractViolation("moving melee driver cannot be cancelled")
        if not self._runtime_ready():
            return None
        result = None
        if self.strike_driver is not None and not self.strike_driver.report.terminal:
            result = self.strike_driver.cancel(profile, reason)
            if not self._runtime_ready(result):
                return result
        self._observe(EngagementEventKind.CANCELLED)
        self._begin_terminal(MovingMeleePhase.CANCELLED, "task_cancelled")
        if result is not None:
            return result
        if self._pending_terminal is None:
            return None
        return self._tick_terminal(profile, self._clock() + TERMINAL_RELEASE_LEASE_NS)
