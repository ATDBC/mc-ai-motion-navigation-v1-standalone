"""Select and construct entity interaction skills without advancing them."""
from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from enum import StrEnum
from pathlib import Path

from mc2p.contracts.common import ContractViolation, parse_json_object, require_identifier
from mc2p.motion_nav.navigation_session import NavigationSessionPort
from mc2p.motion_nav.terrain_change_planner import ENTITY_TERRAIN_CHANGE_MODES
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.evasion_driver import EvasionDriver
from mc2p.skills.known_world_follow_driver import (
    FOLLOW_STAND_DISTANCE_BLOCKS, FOLLOW_ARRIVAL_HALF_EXTENT_BLOCKS,
    FOLLOW_RESUME_DISTANCE_BLOCKS, FOLLOW_RETREAT_DISTANCE_BLOCKS,
    FOLLOW_TARGET_STILL_DISPLACEMENT_BLOCKS, FOLLOW_FALLBACK_ARRIVAL_HALF_EXTENT_BLOCKS,
    FOLLOW_MAX_REVISION_INTERVAL_NS, FOLLOW_STANDOFF_SOURCE,
    FOLLOW_REVISION_DISTANCE_BLOCKS, KnownWorldFollowDriver,
)
from mc2p.skills.moving_melee_driver import MovingMeleeDriver
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver

_CONFIG = Path(__file__).resolve().parents[2] / "config/interaction/policies-v1.json"


class InteractionTask(StrEnum):
    FOLLOW = "follow"
    ATTACK = "attack"
    AVOID = "avoid"


@dataclass(frozen=True, slots=True)
class InteractionRequest:
    task: InteractionTask
    target_track_id: str | None
    target_entity_type: str | None
    task_id: str
    goal_id: str
    preset: str | None = None
    overrides: Mapping[str, object] = field(default_factory=dict)

    def __post_init__(self):
        try:
            object.__setattr__(self, "task", InteractionTask(self.task))
        except (ValueError, TypeError) as error:
            raise ContractViolation("unknown interaction task") from error
        for name in ("task_id", "goal_id", "target_track_id", "target_entity_type", "preset"):
            value = getattr(self, name)
            if value is not None or name in {"task_id", "goal_id"}:
                require_identifier(value, name)
        if not isinstance(self.overrides, Mapping):
            raise ContractViolation("interaction overrides must be an object")


@dataclass(frozen=True, slots=True)
class InteractionDependencies:
    runtime: PlayerRuntimeV1 | None = None
    navigation_session: NavigationSessionPort | None = None
    navigation: RuntimeNavigationDriver | None = None
    profiles: object | None = None
    clock_ns: Callable[[], int] | None = None
    search_worker: object | None = None


class TargetUse(StrEnum):
    REQUIRED = "required"  # acts on one named target
    OPTIONAL = "optional"
    NONE = "none"  # acts on its whole surroundings, e.g. evade


@dataclass(frozen=True, slots=True)
class StrategyParameter:
    value_type: type
    default: object
    allowed_values: tuple[object, ...] | None = None


@dataclass(frozen=True, slots=True)
class StrategyDescriptor:
    target: TargetUse
    parameters: Mapping[str, StrategyParameter]
    build: Callable[[InteractionDependencies, InteractionRequest, Mapping[str, object]], object]


@dataclass(frozen=True, slots=True)
class InteractionSelection:
    strategy: str
    params: Mapping[str, object]
    skill: object


@dataclass(frozen=True, slots=True)
class CapabilityUnavailable:
    task: InteractionTask
    strategy: str | None
    reason: str


def _require_dependencies(deps, *names):
    for name in names:
        if getattr(deps, name) is None:
            raise ContractViolation(f"interaction requires dependency: {name}")


def _build_melee(deps, request, params):
    _require_dependencies(deps, "runtime", "navigation_session")
    kwargs = {} if deps.clock_ns is None else {"clock_ns": deps.clock_ns}
    return MovingMeleeDriver(
        deps.runtime, deps.navigation_session, profiles=deps.profiles,
        search_worker=deps.search_worker, **params, **kwargs,
    )


def _build_follow(deps, request, params):
    _require_dependencies(deps, "navigation")
    if request.target_entity_type is None:
        raise ContractViolation("follow requires target_entity_type")
    return KnownWorldFollowDriver(
        deps.navigation, task_id=request.task_id, goal_id=request.goal_id,
        target_track_id=request.target_track_id,
        target_entity_type=request.target_entity_type, profiles=deps.profiles,
        search_worker=deps.search_worker, **params,
    )


def _build_evade(deps, request, params):
    _require_dependencies(deps, "navigation", "profiles")
    return EvasionDriver(deps.navigation, task_id=request.task_id,
                         goal_id=request.goal_id, profiles=deps.profiles, **params)


PRODUCTION_REGISTRY = {
    "melee": StrategyDescriptor(TargetUse.REQUIRED, {
        "terrain_change": StrategyParameter(str, "off", ENTITY_TERRAIN_CHANGE_MODES),
    }, _build_melee),
    "follow": StrategyDescriptor(TargetUse.REQUIRED, {
        "standoff_source": StrategyParameter(str, FOLLOW_STANDOFF_SOURCE),
        "track_moving_target": StrategyParameter(bool, True),
        "target_gaze_enabled": StrategyParameter(bool, True),
        "lost_target_search_enabled": StrategyParameter(bool, True),
        "terrain_change": StrategyParameter(str, "place", ENTITY_TERRAIN_CHANGE_MODES),
        "target_display_name": StrategyParameter(str, None),
        "stand_distance_blocks": StrategyParameter(float, FOLLOW_STAND_DISTANCE_BLOCKS),
        "arrival_half_extent_blocks": StrategyParameter(float, FOLLOW_ARRIVAL_HALF_EXTENT_BLOCKS),
        "resume_distance_blocks": StrategyParameter(float, FOLLOW_RESUME_DISTANCE_BLOCKS),
        "retreat_distance_blocks": StrategyParameter(float, FOLLOW_RETREAT_DISTANCE_BLOCKS),
        "target_still_displacement_blocks": StrategyParameter(float, FOLLOW_TARGET_STILL_DISPLACEMENT_BLOCKS),
        "fallback_arrival_half_extent_blocks": StrategyParameter(float, FOLLOW_FALLBACK_ARRIVAL_HALF_EXTENT_BLOCKS),
        "revision_distance_blocks": StrategyParameter(float, FOLLOW_REVISION_DISTANCE_BLOCKS),
        "max_revision_interval_ns": StrategyParameter(int, FOLLOW_MAX_REVISION_INTERVAL_NS),
    }, _build_follow),
    "evade": StrategyDescriptor(TargetUse.NONE, {
        "use_mob_paths": StrategyParameter(bool, False),
    }, _build_evade),
}


def _validate_params(params, descriptor):
    if not isinstance(params, Mapping):
        raise ContractViolation("interaction params must be an object")
    for name, value in params.items():
        if name not in descriptor.parameters:
            raise ContractViolation(f"undeclared interaction parameter: {name}")
        param = descriptor.parameters[name]
        if value is None and param.default is None:
            continue
        expected = param.value_type
        accepted = (int, float) if expected is float else (expected,)
        if type(value) not in accepted:
            raise ContractViolation(f"invalid interaction parameter type: {name}")
        if param.allowed_values is not None and value not in param.allowed_values:
            raise ContractViolation(f"invalid interaction parameter value: {name}")


def load_policies(config_path=_CONFIG, *, registry=None):
    """Validate every policy, including rules outside the requested task."""
    registry = PRODUCTION_REGISTRY if registry is None else registry
    data = parse_json_object(Path(config_path).read_text(encoding="utf-8"),
                             "interaction policies")
    if (set(data) != {"schema_version", "categories", "rules"}
            or data["schema_version"] != "mc2p.interaction-policies.v1"):
        raise ContractViolation("invalid interaction policy schema or fields")
    categories, rules = data["categories"], data["rules"]
    if not isinstance(categories, dict) or not isinstance(rules, list):
        raise ContractViolation("interaction categories/rules must be an object/list")
    for name, members in categories.items():
        require_identifier(name, "interaction category")
        if not isinstance(members, list):
            raise ContractViolation("interaction category must contain an entity type list")
        for member in members:
            require_identifier(member, "category entity type")
    seen = set()
    for rule in rules:
        required = {"task", "match", "strategy", "params"}
        if (not isinstance(rule, dict) or not required <= rule.keys()
                or rule.keys() - required - {"preset"}):
            raise ContractViolation("invalid interaction rule fields")
        if rule["task"] not in tuple(InteractionTask):
            raise ContractViolation("unknown interaction policy task")
        require_identifier(rule["strategy"], "interaction strategy")
        if "preset" in rule:
            require_identifier(rule["preset"], "interaction preset")
        match = rule["match"]
        if (not isinstance(match, dict) or len(match) != 1
                or next(iter(match)) not in {"type", "category", "default"}):
            raise ContractViolation("interaction match must select type, category or default")
        kind, value = next(iter(match.items()))
        if kind == "default":
            if value is not True:
                raise ContractViolation("interaction default match must be true")
        else:
            require_identifier(value, "interaction match")
            if kind == "category" and value not in categories:
                raise ContractViolation(f"unknown interaction category: {value}")
        identity = (rule["task"], rule.get("preset"), kind, value)
        if identity in seen:
            raise ContractViolation("duplicate interaction rule")
        seen.add(identity)
        if not isinstance(rule["params"], dict):
            raise ContractViolation("interaction rule params must be an object")
        descriptor = registry.get(rule["strategy"])
        if descriptor is not None:
            _validate_params(rule["params"], descriptor)
    return data


def select_interaction(request: InteractionRequest, deps: InteractionDependencies,
                       *, config_path=_CONFIG, registry=None
                       ) -> InteractionSelection | CapabilityUnavailable:
    registry = PRODUCTION_REGISTRY if registry is None else registry
    data = load_policies(config_path, registry=registry)
    candidates = [rule for rule in data["rules"]
                  if rule["task"] == request.task and rule.get("preset") == request.preset]
    rule = None
    for kind in ("type", "category", "default"):
        for candidate in candidates:
            match = candidate["match"]
            if kind not in match:
                continue
            value = match[kind]
            if (kind == "default" or kind == "type" and value == request.target_entity_type
                    or kind == "category"
                    and request.target_entity_type in data["categories"][value]):
                rule = candidate
                break
        if rule is not None:
            break
    if rule is None:
        if (candidates and request.target_track_id is None and request.target_entity_type is None
                and all(item["strategy"] in registry and registry[item["strategy"]].target is TargetUse.REQUIRED
                        for item in candidates)):
            return CapabilityUnavailable(request.task, None, "target_required")
        reason = "preset_not_found" if request.preset is not None else "no_policy"
        return CapabilityUnavailable(request.task, None, reason)
    strategy = rule["strategy"]
    descriptor = registry.get(strategy)
    if descriptor is None:
        return CapabilityUnavailable(request.task, strategy, "strategy_not_implemented")
    _validate_params(request.overrides, descriptor)
    params = {name: item.default for name, item in descriptor.parameters.items()}
    params.update(rule["params"])
    params.update(request.overrides)
    if (descriptor.target is TargetUse.REQUIRED
            and request.target_track_id is None
            and not params.get("target_display_name")):
        return CapabilityUnavailable(request.task, strategy, "target_required")
    if descriptor.target is TargetUse.NONE and (request.target_track_id is not None
                                           or request.target_entity_type is not None):
        return CapabilityUnavailable(request.task, strategy, "target_not_supported")
    return InteractionSelection(strategy, params, descriptor.build(deps, request, params))
