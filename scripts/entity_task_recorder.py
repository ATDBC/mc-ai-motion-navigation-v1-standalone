"""Compact per-frame evidence for entity tasks (D170 step 0).

One JSON line per new robot observation.  The record is evidence for replay
and metrics only; nothing here feeds back into a policy.
"""
from __future__ import annotations

import json
import math
import time
from pathlib import Path

from mc2p.contracts.observation_v3 import ObservationSnapshotV3

STRATEGY_LOG_FILENAME = "strategy-decisions.jsonl"


def _round(value, digits=4):
    return None if value is None else round(float(value), digits)


def _vec(value, digits=4):
    if value is None:
        return None
    return [_round(value.x, digits), _round(value.y, digits), _round(value.z, digits)]


def _region(goal):
    if goal is None:
        return None
    region = goal.region
    return [_round(v, 3) for v in (region.min_x, region.min_y, region.min_z,
                                   region.max_x, region.max_y, region.max_z)]


def _target_view(observation: ObservationSnapshotV3, name: str) -> dict:
    """Return what the robot legally sees of the named player this frame."""
    own = observation.self_state.value
    perception = observation.perception.value
    if own is None or perception is None:
        return {"src": "unavailable"}
    for entity in perception.visible_entities:
        if entity.entity_type == "minecraft:player" and entity.display_name == name:
            rel = entity.relative_position
            return {"src": "direct", "pos": _vec(_add(own.position, rel)),
                    "ground": entity.is_on_ground}
    for plate in perception.visible_player_nameplates:
        if plate.display_name == name:
            return {"src": "nameplate", "pos": _vec(_add(own.position, plate.relative_position))}
    return {"src": "none"}


def _add(origin, relative):
    class _V:
        pass
    value = _V()
    value.x, value.y, value.z = origin.x + relative.x, origin.y + relative.y, origin.z + relative.z
    return value


def _follow_task_fields(task) -> dict:
    driver = task.driver
    diagnostics = getattr(driver, "diagnostics", None)
    if callable(diagnostics):
        return diagnostics()
    from mc2p.skills.reach import WAITING_STATUSES
    reach = getattr(driver, "reach", None)
    navigation = driver.navigation
    report = navigation.session.report
    state = driver.state.value
    result = getattr(task, "follow_result", None)
    return {
        "state": state,
        "status": None if result is None else result.status.value,
        "search_phase": driver.search_phase,
        "blocked": reach is not None and reach.status in WAITING_STATUSES,
        "blocked_reason": driver.blocked_reason,
        "revision": driver.revision,
        "mode": None if reach is None else reach.mode,
        "nav_state": report.state.value,
        "nav_reason": report.reason,
        "goal": _region(navigation.goal),
        "target_source": driver.last_target_source,
    }


def _melee_task_fields(task) -> dict:
    driver = task.driver
    diagnostics = getattr(driver, "diagnostics", None)
    if callable(diagnostics):
        return diagnostics()
    report = driver.report
    reach = getattr(driver, "reach", None)
    navigation = None if reach is None else reach.navigation
    nav_report = None if navigation is None else navigation.session.report
    return {
        "state": report.state,
        "status": report.reason,
        "blocked": False,
        "revision": report.target_revision,
        "mode": None if reach is None else reach.mode,
        "nav_state": None if nav_report is None else nav_report.state.value,
        "nav_reason": None if nav_report is None else nav_report.reason,
        "goal": None if navigation is None else _region(navigation.goal),
        "hits": report.confirmed_hits,
        "weapon_switches": getattr(report, "weapon_switches", None),
    }


class EntityTaskRecorder:
    """Append one compact record per new robot observation."""

    def __init__(self, path: Path, *, leader_name: str, truth_path: Path | None = None,
                 record_applied_movement: bool = False) -> None:
        self.path = Path(path)
        self._file = self.path.open("x", encoding="utf-8", newline="\n")
        self.strategy_path = self.path.with_name(STRATEGY_LOG_FILENAME)
        self._strategy_file = None
        self._strategy_pending: list[dict] = []
        self._leader_name = leader_name
        self._truth_reader = None if truth_path is None else FixtureTruthReader(truth_path)
        self._record_applied_movement = record_applied_movement
        self._last_sequence = None
        self._last_switch_driver = None
        self._last_switch_count = 0
        self.records = 0

    def event(self, event_kind: str, /, **values) -> None:
        self._write({"event": event_kind, "t": time.perf_counter_ns(), **values})

    def sample(self, runtime, task, *, leader_truth=None, truth=None) -> None:
        self._flush_strategy()
        observation = runtime.observation
        if type(observation) is not ObservationSnapshotV3:
            return
        key = observation.episode_id, observation.sequence_id
        if key == self._last_sequence:
            return
        self._last_sequence = key
        own = observation.self_state.value
        world_time = getattr(observation, "world_time_ticks", None)
        world_tick = (
            world_time.value
            if world_time is not None and getattr(world_time.status, "value", None) == "valid"
            else None
        )
        record = {
            "t": time.perf_counter_ns(),
            "episode_id": observation.episode_id,
            "seq": observation.sequence_id,
            "tick": None if own is None else own.movement_tick_id,
            "world_tick": world_tick,
        }
        if own is not None:
            record.update(
                robot=_vec(own.position), vel=_vec(own.velocity, 5),
                yaw=_round(own.yaw_degrees, 2), pitch=_round(own.pitch_degrees, 2),
                ground=own.is_on_ground, health=_round(own.health_points, 2),
                sprinting=getattr(own, "is_sprinting", None),
            )
            record.update(_item_use_fields(own))
        if self._record_applied_movement:
            tick = record["tick"]
            sample = None if tick is None else runtime.input_ledger.sample(tick)
            record["applied_movement"] = None if sample is None else {
                "tick": tick, "forward": sample.forward, "strafe": sample.strafe,
            }
        record["leader_obs"] = _target_view(observation, self._leader_name)
        record["vis"] = _visible_entities(observation)
        heard_sounds = getattr(observation, "heard_sounds", ())
        dropped = getattr(observation, "heard_sounds_dropped", 0)
        if heard_sounds:
            record["heard_sounds"] = [
                {
                    "subtitle_key": sound.subtitle_key,
                    "direction": sound.direction,
                    "loudness": sound.loudness,
                    "heard_movement_tick": sound.heard_movement_tick,
                    "listener_yaw": sound.listener_yaw,
                    "count": sound.count,
                }
                for sound in heard_sounds
            ]
        if heard_sounds or dropped:
            record["heard_sounds_dropped"] = dropped
        record["inv_blocks"] = _placeable_blocks(observation)
        inventory = observation.inventory
        if inventory.status.value == "valid" and inventory.value is not None:
            record["held"] = [inventory.value.selected_hotbar_slot, inventory.value.main_hand.item_id]
        aggro_summary = _server_aggro_summary(observation)
        if aggro_summary is not None:
            record["server_aggro"] = aggro_summary
        if leader_truth is not None:
            record["leader_truth"] = leader_truth
        if truth is None and self._truth_reader is not None:
            try:
                truth = self._truth_reader.lookup(world_tick)
            except Exception:  # noqa: BLE001 - evidence must not break the run
                truth = None
        if truth is not None:
            record["truth"] = truth
        try:
            record["sources"] = runtime.ordered_source_stats.get("active_sources")
        except Exception:  # noqa: BLE001 - evidence must not break the run
            record["sources"] = None
        if task is not None:
            record["task_kind"] = task.kind
            try:
                fields = (_follow_task_fields(task) if task.kind == "follow"
                          else _melee_task_fields(task))
            except Exception as error:  # noqa: BLE001
                fields = {"recorder_error": f"{type(error).__name__}: {error}"}
            reach = getattr(getattr(task, "driver", None), "reach", None)
            if reach is not None:
                fields["wait_reason"] = reach.wait_reason
                # D173 pursuit evidence: why the current destination exists and what changed this tick.
                destination = getattr(reach, "destination", None)
                fields["dest_reason"] = None if destination is None else destination.reason
                tick = None if own is None else own.movement_tick_id
                log = getattr(reach, "destination_log", ())
                fields["dest_changes"] = [[e.get("kind"), e.get("reason")] for e in list(log)[-6:]
                                          if tick is not None and e.get("tick") == tick]
                # Evidence only: the exploration search view behind an exploring Reach.
                work = getattr(reach, "_terrain_work", None)
                if work is not None and work.active:
                    transaction = getattr(work.active_driver, "transaction", None)
                    report = getattr(transaction, "report", None)
                    requirement = getattr(transaction, "requirement", None)
                    fields["terrain"] = dict(
                        mode=work.mode,
                        target=getattr(requirement, "target", None),
                        work_position=getattr(requirement, "work_position", None),
                        state=None if report is None else str(getattr(report.state, "value", report.state)),
                        reason=None if report is None else report.reason)
                view = getattr(getattr(reach, "_decisions", None), "_view", None)
                if view is not None:
                    fields["search"] = dict(status=view.status, reasons=list(view.reasons),
                                            questions=len(view.questions), route=bool(view.route))
            driver = getattr(task, "driver", None)
            if task.kind == "melee" and driver is not None:
                # D174 encounter evidence: active target, switches added this frame, killed set.
                fields["current_target"] = getattr(driver, "current_target_track_id", None)
                if driver is not self._last_switch_driver:
                    self._last_switch_driver = driver
                    self._last_switch_count = 0
                switches = tuple(getattr(driver, "target_switches", ()) or ())
                if len(switches) < self._last_switch_count:
                    self._last_switch_count = 0
                fields["target_switches"] = [list(item) for item in switches[self._last_switch_count:]]
                self._last_switch_count = len(switches)
                killed = getattr(driver, "killed_track_ids", ()) or ()
                fields["killed"] = sorted(killed) if isinstance(killed, (set, frozenset)) else list(killed)
            tactics = getattr(driver, "_last_tactics", None)
            if tactics is not None:
                # D173 evidence: the combat tactics decision behind this frame.
                fields["tactics"] = dict(
                    intent=tactics.intent, reason=tactics.reason, motion=tactics.motion_kind,
                    lo=_round(tactics.band.lo, 3), hi=_round(tactics.band.hi, 3),
                    t_danger=None if tactics.t_danger == math.inf else _round(tactics.t_danger, 2),
                    t_strike=_round(tactics.t_strike, 2))
            fact = getattr(driver, "_fact", None)
            if fact is not None:
                fields["target_rel"] = _vec(fact.relative_position)
            if own is not None:
                fields["cooldown"] = _round(own.attack_cooldown, 3)
            strike = _strike_fields(driver, observation)
            if strike is not None:
                fields["strike"] = strike
            target = getattr(driver, "_target", None)
            if target is not None:
                # D173 evidence: is the melee target in this frame's vision and tracked-entity fields.
                try:
                    perception = observation.perception
                    visible = [e for e in (perception.value.visible_entities if perception.value is not None else ())
                               if e.track_id == target.track_id]
                    tracked = observation.tracked_entity
                    fields["target_seen"] = dict(
                        visible=bool(visible),
                        visible_types=sorted({e.entity_type for e in (perception.value.visible_entities
                                                                       if perception.value is not None else ())}),
                        tracked_status=str(getattr(tracked.status, "value", tracked.status)),
                        tracked_reason=tracked.reason_code,
                        tracked_id=None if tracked.value is None else tracked.value.track_id,
                        target_id=target.track_id,
                        engagement=getattr(getattr(driver, "_engagement", None), "revocation_reason", None))
                except Exception as error:  # noqa: BLE001 - evidence must not break the run
                    fields["target_seen"] = {"error": f"{type(error).__name__}: {error}"}
            record["task"] = fields
        self._write(record)

    def _write(self, record: dict) -> None:
        self._file.write(json.dumps(record, separators=(",", ":"), default=_default) + "\n")
        self.records += 1
        if self.records % 50 == 0:
            self._file.flush()

    def strategy_record(self, record: dict) -> None:
        self._strategy_pending.append(record)

    def _flush_strategy(self) -> None:
        if not self._strategy_pending:
            return
        if self._strategy_file is None:
            self._strategy_file = self.strategy_path.open("x", encoding="utf-8", newline="\n")
        for row in self._strategy_pending:
            self._strategy_file.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
        self._strategy_pending.clear()
        self._strategy_file.flush()

    def close(self) -> None:
        if not self._file.closed:
            self._flush_strategy()
            if self._strategy_file is not None:
                self._strategy_file.close()
            self._file.close()


def _strike_fields(driver, observation: ObservationSnapshotV3) -> dict | None:
    """Compact strike-driver and crosshair facts for melee frames (T374 Part C)."""
    if driver is None or (not hasattr(driver, "strike_driver")
                          and not hasattr(driver, "_last_strike_snapshot")):
        return None
    strike_driver = getattr(driver, "strike_driver", None)
    snapshot = getattr(driver, "_last_strike_snapshot", None)
    state = reason = request_seq = receipt_reason = None
    if strike_driver is not None:
        report = getattr(strike_driver, "report", None)
        if report is not None:
            state = report.state
            reason = report.reason
            if isinstance(reason, str) and reason.startswith("client_rejected/"):
                receipt_reason = reason.removeprefix("client_rejected/")
        try:
            attempt = strike_driver.attempt_report
            request_seq = attempt.action_request_sequence_id
        except Exception:  # noqa: BLE001 - evidence must not break the run
            request_seq = None
    elif isinstance(snapshot, dict):
        state = snapshot.get("state")
        reason = snapshot.get("reason")
        request_seq = snapshot.get("request_seq")
        receipt_reason = snapshot.get("receipt_reason")
    targeting_group = getattr(observation, "targeting", None)
    targeting = (
        targeting_group.value
        if targeting_group is not None
        and getattr(targeting_group.status, "value", None) == "valid"
        else None
    )
    return {
        "state": state,
        "reason": reason,
        "request_seq": request_seq,
        "receipt_reason": receipt_reason,
        "target_kind": None if targeting is None else targeting.hit_kind,
        "target_entity": None if targeting is None else targeting.entity_ref,
        "hit_distance": None if targeting is None else _round(targeting.distance_blocks, 4),
    }


def _placeable_blocks(observation):
    """Placeable blocks in the observed inventory (D172 evidence); None if unknown."""
    inventory = observation.inventory
    if inventory.status.value != "valid" or inventory.value is None:
        return None
    from mc2p.motion_nav.world_interaction import PlacementMaterialPolicy, spendable_placement_blocks
    return spendable_placement_blocks(inventory.value, PlacementMaterialPolicy())


def _default(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if hasattr(value, "value"):
        return value.value
    return str(value)


def leader_truth(runtime) -> dict | None:
    """Ground-truth pose of a scripted leader from its own formal client."""
    observation = runtime.observation
    if type(observation) is not ObservationSnapshotV3:
        return None
    own = observation.self_state.value
    if own is None:
        return None
    return {"pos": _vec(own.position), "ground": own.is_on_ground,
            "tick": own.movement_tick_id, "seen": _visible_entities(observation)}


def _item_use_fields(own) -> dict:
    fields = {}
    using_item = getattr(own, "is_using_item", None)
    if using_item is not None:
        fields["is_using_item"] = using_item
    active_hand = getattr(own, "active_hand", None)
    if active_hand is not None or (using_item is False and hasattr(own, "active_hand")):
        fields["active_hand"] = active_hand
    remaining = getattr(own, "item_use_ticks_remaining", None)
    if remaining is not None:
        fields["item_use_ticks_remaining"] = remaining
    return fields


def _visible_entities(observation) -> list | None:
    """Visible entity prefix plus optional item-use and creeper evidence."""
    perception = observation.perception
    if perception.value is None:
        return [str(getattr(perception.status, "value", perception.status))]
    entries = []
    for entity in perception.value.visible_entities:
        kind = entity.entity_type.removeprefix("minecraft:")
        entry = [kind, entity.track_id, _vec(entity.relative_position), bool(entity.is_on_ground)]
        using_item = getattr(entity, "using_item", None)
        creeper_details = {}
        if kind == "creeper":
            creeper_details = {
                "creeper_swell_direction": getattr(entity, "creeper_swell_direction", None),
                "creeper_swell_progress": getattr(entity, "creeper_swell_progress", None),
                "creeper_charged": getattr(entity, "creeper_charged", None),
            }
        if (using_item is True or (kind == "skeleton" and using_item is not None)
                or any(value is not None for value in creeper_details.values())):
            entry.append({
                "using_item": using_item,
                "active_hand": getattr(entity, "active_hand", None),
                **creeper_details,
            })
        entries.append(entry)
    return entries


def _server_aggro_summary(observation: ObservationSnapshotV3) -> dict | None:
    """Compact evidence of formal server_aggro status on this observation."""
    aggro = getattr(observation, "server_aggro", None)
    if aggro is None:
        return None
    status = getattr(aggro.status, "value", str(aggro.status))
    if status == "valid" and aggro.value is not None:
        return {
            "status": "valid",
            "server_tick": aggro.value.server_tick,
            "count": len(aggro.value.entities),
            "uuids": [entity.key.entity_uuid for entity in aggro.value.entities],
        }
    reason = getattr(aggro.reason_code, "value", aggro.reason_code)
    if reason is None or reason == "observation_revision_without_server_aggro":
        return None
    return {"status": status, "reason": reason}


def _pos_list(value, digits=4) -> list[float] | None:
    if isinstance(value, (list, tuple)) and len(value) >= 3:
        return [_round(value[0], digits), _round(value[1], digits), _round(value[2], digits)]
    return None


def format_fixture_truth_row(row: dict) -> dict | None:
    """Project one server-side fixture truth JSONL record into frame evidence."""
    if not isinstance(row, dict):
        return None
    robot_raw = row.get("robot")
    robot_pos = (_pos_list(robot_raw.get("pos")) if isinstance(robot_raw, dict)
                 else _pos_list(robot_raw))
    zombies_raw = row.get("zombies")
    if robot_pos is None or not isinstance(zombies_raw, list):
        return None
    zombies: list[dict] = []
    for item in zombies_raw:
        if not isinstance(item, dict):
            continue
        pos = _pos_list(item.get("pos"))
        if pos is None:
            continue
        entry = {
            "uuid": item.get("uuid"),
            "pos": pos,
            "alive": bool(item.get("alive", True)),
            "baby": bool(item.get("baby", False)),
            "health": _round(item.get("health"), 2),
        }
        if "target_uuid" in item:
            entry["target_uuid"] = item.get("target_uuid")
        zombies.append(entry)
    result = {
        "world_tick": row.get("world_tick"),
        "robot": robot_pos,
        "zombies": zombies,
    }
    for key in ("creepers", "skeletons", "arrows", "robot_impacts", "robot_damage",
                "robot_swings", "explosions", "robot_on_ground"):
        if key in row:
            result[key] = row[key]
    if "robot_on_ground" in row and isinstance(robot_raw, dict):
        result["robot_alive"] = robot_raw.get("alive")
    if isinstance(robot_raw, dict) and "shield_raised" in robot_raw:
        result["robot_shield_raised"] = robot_raw["shield_raised"]
    return result


class FixtureTruthReader:
    """Incrementally read fixture-only server truth JSONL aligned by world_tick.

    Strictly evidence-only (TEST_ORACLE); never consumed by formal observation or actor policies.
    """

    def __init__(self, path: Path) -> None:
        self.path = Path(path)
        self._offset = 0
        self._pending = b""
        self._by_world_tick: dict[int, dict] = {}

    def _poll(self) -> None:
        if not self.path.is_file():
            return
        with self.path.open("rb") as stream:
            stream.seek(self._offset)
            chunk = stream.read()
            self._offset += len(chunk)
        if not chunk:
            return
        data = self._pending + chunk
        lines = data.split(b"\n")
        self._pending = lines.pop()
        for raw in lines:
            if not raw:
                continue
            row = json.loads(raw.decode("utf-8"))
            world_tick = row.get("world_tick")
            if isinstance(world_tick, int):
                self._by_world_tick[world_tick] = row

    def lookup(self, world_tick: int | None, *, max_tick_delta: int = 1) -> dict | None:
        """Return formatted truth aligned to world_tick (exact match preferred, else +/-max_tick_delta)."""
        if world_tick is None:
            return None
        self._poll()
        row = self._by_world_tick.get(world_tick)
        if row is None and max_tick_delta > 0:
            for delta in range(1, max_tick_delta + 1):
                row = self._by_world_tick.get(world_tick - delta)
                if row is not None:
                    break
                row = self._by_world_tick.get(world_tick + delta)
                if row is not None:
                    break
        if row is None:
            return None
        return format_fixture_truth_row(row)
