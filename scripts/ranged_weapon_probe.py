"""Independent Fabric probe for vanilla ranged item use and its formal observations."""
import json
from pathlib import Path
import math
from statistics import median
import time

from mc2p.contracts.action_v1 import ActionSnapshotV1, LookV1, MovementV1
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.motion_nav import hand
from mc2p.runtime.trace import trace_projection
from scripts.control_probe_core import append_jsonl


_PLAYER = "MC2PProbe"
_START = (0.5, 100.0, 0.5)
_TARGET = (0.5, 100.0, 10.5)
_BOW = "minecraft:bow"
_CROSSBOW = hand.CROSSBOW_ITEM
_ARROW = "minecraft:arrow"
_FLIGHT_FRAMES = 16
_MIN_TRUTH_TICKS = 8
_CASES = (
    ("bow_full_draw", _BOW, 3),
    ("bow_full_draw_abort", _BOW, 3),
    ("bow_two_tick_release", _BOW, 3),
    ("bow_cancel", _BOW, 3),
    ("bow_expiry", _BOW, 3),
    ("crossbow_load_and_fire", _CROSSBOW, 3),
    ("crossbow_no_loose_arrows", _CROSSBOW, 1),
    ("crossbow_abort_mid_load", _CROSSBOW, 3),
    ("crossbow_loaded_slot_round_trip", _CROSSBOW, 3),
    ("bow_walk_and_sprint", _BOW, 3),
)


def _aim(own, frame: int) -> LookV1:
    # A fixed fixture pose with a small alternating correction exercises nonzero
    # look during renewal. Aim already applies on the tick before bow release.
    yaw = math.degrees(math.atan2(own.position.x - _TARGET[0], _TARGET[2] - own.position.z))
    yaw += .25 if frame % 2 == 0 else -.25
    return LookV1((yaw - own.yaw_degrees + 180) % 360 - 180, -.5 - own.pitch_degrees)


def _shot_evidence(rows, *, target, prior_arrow_ids, prior_event_sequence, start_world_tick):
    arrow_ids = {
        entity["track_id"] for row in rows for entity in row["visible_entities"]
        if entity["entity_type"] == _ARROW
    } - prior_arrow_ids
    hit_events = {
        event["event_sequence_id"]: event for row in rows for event in row["damage_events"]
        if event["event_sequence_id"] > prior_event_sequence
        and start_world_tick <= event["world_tick"] <= row["world_tick"]
        and event["target_entity_ref"] == target
        and event["damage_type"] == _ARROW and event["source_is_self"]
    }
    return dict(visible_arrow_ids=sorted(arrow_ids), hit_events=list(hit_events.values()))


def _fixture_rows(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    # The fixture may still be appending the last record.
    complete, _, _ = path.read_text(encoding="utf-8").rpartition("\n")
    return [json.loads(line) for line in complete.splitlines()]


def _fixture_launches(path: Path | None, start_tick: int | None) -> tuple[bool, list[str]]:
    if path is None or start_tick is None:
        return False, []
    ticks, launches = set(), set()
    for row in _fixture_rows(path):
        if row["world_tick"] < start_tick:
            continue
        ticks.add(row["world_tick"])
        launches.update(arrow["uuid"] for arrow in row["arrows"]
                        if arrow["spawn_tick"] >= start_tick and arrow["owner_uuid"] == row["robot"]["uuid"])
    covered = set(range(start_tick, start_tick + _MIN_TRUTH_TICKS + 1)) <= ticks
    return covered, sorted(launches)


def run_ranged_weapon_probe(backend, initial, directory: Path, write_commands, deadline: int,
                            *, truth_path: Path | None = None):
    observation = initial
    stages, rows, checks = {}, [], []
    walk = MovementV1(forward=1)
    write_commands((
        "difficulty normal", "time set midnight", "gamerule doDaylightCycle false",
        "gamerule doMobSpawning false", "gamerule naturalRegeneration false",
        "fill -5 99 -3 5 99 14 minecraft:stone replace",
        "fill -5 100 -3 5 103 14 minecraft:air replace",
        f"gamemode survival {_PLAYER}",
    ))

    def step(phase, operation=None, *, movement=MovementV1(), look=LookV1(), cancel=None):
        nonlocal observation, event_sequence
        limit = min(deadline, time.perf_counter_ns() + 2_000_000_000)
        identity = dict(request_sequence_id=observation.sequence_id + 1,
                        observation_sequence_id=observation.sequence_id,
                        deadline_monotonic_ns=limit)
        action = (hand.cancel_use(cancel, **identity) if cancel is not None else
                  ActionSnapshotV1(observation.episode_id, **identity, movement=movement,
                                   look=look, operation=operation, valid_for_ticks=1))
        result = backend.step(action, limit, observation_request=ObservationRequestV3(
            "interaction_v1", entity_track_id=track,
        ))
        observation = result.observation
        own = observation.self_state.value
        inventory = observation.inventory.value
        if own is None or inventory is None or observation.perception.value is None:
            raise RuntimeError(f"{case}:{phase} missing self, inventory, or perception")
        if observation.damage_events:
            event_sequence = max(event_sequence, observation.damage_events[-1].event_sequence_id)
        row = dict(
            case=case, phase=phase, sequence=observation.sequence_id,
            world_tick=observation.world_time_ticks.value, action=trace_projection(action),
            receipt=trace_projection(result.receipt), self_state=trace_projection(own),
            inventory=trace_projection(inventory), arrow_count=hand.arrow_count(inventory),
            charged_projectile_count=inventory.main_hand.charged_projectile_count,
            visible_entities=trace_projection(observation.perception.value.visible_entities),
            tracked_entity=trace_projection(observation.tracked_entity.value),
            damage_events=trace_projection(observation.damage_events),
            damage_events_dropped=observation.damage_events_dropped,
        )
        rows.append(row)
        append_jsonl(directory / "ranged-weapon-frames.jsonl", row)
        return action, row

    def check(name, passed, **details):
        record = dict(name=f"{case}:{name}", passed=bool(passed), **details)
        checks.append(record)
        append_jsonl(directory / "ranged-weapon-checks.jsonl", record)

    def draw(frames, *, moving=False, try_sprint=False):
        drawn = []
        for frame in range(frames):
            movement = (MovementV1(forward=1, sprint=try_sprint and frame >= frames - 6)
                        if moving else MovementV1())
            begin = hand.begin_draw if item == _BOW else hand.begin_load
            operation = begin(weapon_choice, observation.inventory.value)
            action, row = step("draw", operation, movement=movement,
                               look=_aim(observation.self_state.value, frame))
            drawn.append(row)
        countdown = [row["self_state"]["item_use_ticks_remaining"] for row in drawn]
        duration = 72_000 if item == _BOW else 28
        check("continuous_one_tick_use", countdown[0] == duration - 1 and all(
            row["receipt"]["status"] == "pending_confirmation"
            and row["receipt"]["reason"] == "item_use_held"
            and row["self_state"]["is_using_item"]
            and row["self_state"]["active_hand"] == "main_hand"
            for row in drawn
        ) and all(
            a - b == 1 and right["self_state"]["movement_tick_id"] == left["self_state"]["movement_tick_id"] + 1
            for a, b, left, right in zip(countdown, countdown[1:], drawn, drawn[1:])
        ), countdown=countdown)
        return action, drawn

    for index, (case, item, arrows) in enumerate(_CASES):
        first_row, first_check = len(rows), len(checks)
        track, event_sequence = None, 0
        tag = f"mc2p-ranged-weapon-{index}"
        write_commands((
            "kill @e[tag=mc2p-ranged-weapon]", f"kill @e[type={_ARROW}]",
            f"clear {_PLAYER}", f"tp {_PLAYER} 0.5 100 0.5 0 -0.5",
            f"item replace entity {_PLAYER} weapon.mainhand with {item}",
            f"give {_PLAYER} {_ARROW} {arrows}",
            f'summon minecraft:zombie 0.5 100 10.5 {{NoAI:1b,IsBaby:0b,Silent:1b,'
            f'PersistenceRequired:1b,'
            f'Tags:["mc2p-ranged-weapon"],CustomName:\'{{"text":"{tag}"}}\'}}',
            # 1.21 ignores the pre-1.20.5 Attributes NBT; set attributes by command (as entity_live_demo).
            "execute as @e[tag=mc2p-ranged-weapon] run attribute @s minecraft:generic.max_health base set 100",
            "execute as @e[tag=mc2p-ranged-weapon] run attribute @s minecraft:generic.knockback_resistance base set 1",
            "execute as @e[tag=mc2p-ranged-weapon] run data merge entity @s {Health:100f}",
        ))
        for _ in range(40):
            _, ready = step("setup")
            own = observation.self_state.value
            inventory = observation.inventory.value
            target = next((entity for entity in observation.perception.value.visible_entities
                           if entity.entity_type == "minecraft:zombie"), None)  # mob names are not observed; one zombie per case
            if (target is not None and inventory.main_hand.item_id == item
                    and not hand.crossbow_loaded(inventory.main_hand) and ready["arrow_count"] == arrows
                    and own.is_on_ground and not own.is_using_item and not own.is_sprinting
                    and math.dist((own.position.x, own.position.y, own.position.z), _START) < .02
                    and not any(entity["entity_type"] == _ARROW for entity in ready["visible_entities"])):
                track = target.track_id
                _, bound = step("bind_target")
                if bound["tracked_entity"] is not None and bound["tracked_entity"]["health_points"] >= 80:
                    break
                track = None
        else:
            check("fixture_ready", False)
            stages[case] = dict(first_frame=first_row, frame_count=len(rows) - first_row, checks=checks[first_check:])
            continue
        check("fixture_ready", True, target=track, initial_health=bound["tracked_entity"]["health_points"])
        weapon_choice = hand.HandChoice(observation.inventory.value.selected_hotbar_slot, item)

        if case == "bow_walk_and_sprint":
            walking = [step("walk_control", movement=walk)[1] for _ in range(16)]
            for _ in range(8):
                step("settle")
            _, drawn = draw(22, moving=True, try_sprint=True)

            def speed(row):
                velocity = row["self_state"]["velocity"]
                return math.hypot(velocity["x"], velocity["z"])

            normal_speed = median(map(speed, walking[-8:]))
            drawn_speed = median(map(speed, drawn[-14:-6]))
            ratio = drawn_speed / normal_speed if normal_speed else None
            check("walk_speed_while_drawing", ratio is not None and .17 <= ratio <= .23,
                  walk_speed=normal_speed, draw_speed=drawn_speed, ratio=ratio)
            check("no_new_sprint", all(
                any(sample["request_sequence_id"] == row["action"]["request_sequence_id"]
                    and sample["forward"] == 1 and sample["sprint"]
                    for sample in row["receipt"]["input_applications"])
                and row["self_state"]["is_using_item"] and not row["self_state"]["is_sprinting"]
                for row in drawn[-6:]
            ))
            step("release", hand.release_shot())
        else:
            count = (13 if case == "crossbow_abort_mid_load" else 26) if item == _CROSSBOW else {
                "bow_full_draw": 22, "bow_full_draw_abort": 22,
                "bow_two_tick_release": 2, "bow_cancel": 5, "bow_expiry": 5,
            }[case]
            owner, drawn = draw(count, moving=case == "bow_full_draw")
            full_bow_case = case in {"bow_full_draw", "bow_full_draw_abort"}
            truth_start = None
            if full_bow_case:
                check("full_draw_ready", hand.full_draw_ready(observation))
                if truth_path is not None:
                    truth_rows = _fixture_rows(truth_path)
                    if truth_rows:
                        truth_start = truth_rows[-1]["world_tick"]
            if item == _CROSSBOW:
                fallback = (weapon_choice.slot + 1) % 9
                if case == "crossbow_abort_mid_load":
                    check("mid_load", 0. < hand.load_progress(observation) < 1.)
                    _, switched = step("abort_load", hand.abort_load(fallback))
                    check("slot_changed", switched["inventory"]["selected_hotbar_slot"] == fallback)
                    _, resumed = step("reselect_crossbow", hand.select_slot(weapon_choice.slot))
                    for _ in range(_FLIGHT_FRAMES - 1):
                        _, resumed = step("observe_abort")
                    check("unloaded_and_ammo_unchanged", resumed["charged_projectile_count"] == 0
                          and resumed["arrow_count"] == arrows and not resumed["self_state"]["is_using_item"],
                          charged_projectile_count=resumed["charged_projectile_count"], arrow_count=resumed["arrow_count"])
                    stages[case] = dict(first_frame=first_row, frame_count=len(rows) - first_row,
                                        checks=checks[first_check:])
                    continue
                check("load_ready", hand.load_ready(observation))
                _, loaded = step("finish_loading", hand.finish_load())
                for _ in range(12):
                    if loaded["charged_projectile_count"]:
                        break
                    _, loaded = step("observe_loading")
                # The loose-arrow count syncs from the server after the charged component.
                for _ in range(12):
                    if loaded["arrow_count"] == arrows - 1:
                        break
                    _, loaded = step("observe_loading")
                check("crossbow_loaded", loaded["charged_projectile_count"] == 1)
                check("loading_consumes_one_loose_arrow", loaded["arrow_count"] == arrows - 1)
                if case == "crossbow_loaded_slot_round_trip":
                    _, switched = step("switch_away_loaded", hand.select_slot(fallback))
                    _, returned = step("reselect_loaded", hand.select_slot(weapon_choice.slot))
                    check("charge_survives_slot_switch",
                          switched["inventory"]["selected_hotbar_slot"] == fallback
                          and switched["inventory"]["main"][weapon_choice.slot]["charged_projectile_count"] == 1
                          and returned["inventory"]["selected_hotbar_slot"] == weapon_choice.slot
                          and returned["charged_projectile_count"] == 1
                          and returned["arrow_count"] == arrows - 1)

            before = rows[-1]
            prior_events = event_sequence
            prior_arrows = {entity["track_id"] for entity in before["visible_entities"]
                            if entity["entity_type"] == _ARROW}
            if item == _CROSSBOW:
                _, fired = step("fire", hand.fire_loaded())
            elif case == "bow_cancel":
                _, fired = step("cancel", cancel=owner)
                check("cancel_receipt", fired["receipt"]["status"] == "cancelled")
            elif case == "bow_expiry":
                _, fired = step("stop_renewing")
            elif case == "bow_full_draw_abort":
                fallback = (weapon_choice.slot + 1) % 9
                _, fired = step("abort_draw", hand.abort_draw(fallback))
            else:
                _, fired = step("release", hand.release_shot())

            outcome = [fired, *(step("flight")[1] for _ in range(_FLIGHT_FRAMES - 1))]
            evidence = _shot_evidence(
                outcome, target=track, prior_arrow_ids=prior_arrows,
                prior_event_sequence=prior_events, start_world_tick=before["world_tick"],
            )
            final = outcome[-1]
            consumed = before["arrow_count"] - final["arrow_count"]
            check("use_ended", not final["self_state"]["is_using_item"])
            if full_bow_case:
                covered, launches = _fixture_launches(truth_path, truth_start)
                expected = 0 if case == "bow_full_draw_abort" else 1
                check("owned_arrow_launches", covered and len(launches) == expected,
                      truth_start_tick=truth_start, truth_covered=covered, owned_arrow_ids=launches)
            if case == "bow_full_draw_abort":
                check("slot_changed", final["inventory"]["selected_hotbar_slot"] == fallback,
                      fallback_slot=fallback, observed_slot=final["inventory"]["selected_hotbar_slot"])
                check("ammo_unchanged", consumed == 0, arrows_consumed=consumed)
            elif case == "bow_two_tick_release":
                check("no_shot", consumed == 0 and not any(evidence.values()),
                      arrows_consumed=consumed, **evidence)
            elif case in {"bow_cancel", "bow_expiry"}:
                check("bow_fired_on_stop", consumed == 1, fired=consumed == 1,
                      arrows_consumed=consumed, **evidence)
            else:
                if item == _BOW:
                    check("one_arrow_consumed", consumed == 1, arrows_consumed=consumed)
                    check("arrow_visible", bool(evidence["visible_arrow_ids"]), **evidence)
                else:
                    check("instant_use_receipt", fired["receipt"]["reason"] == "item_used_instant"
                          and fired["receipt"]["status"] in {"executed", "confirmed_local"},
                          status=fired["receipt"]["status"], reason=fired["receipt"]["reason"])
                    check("crossbow_unloaded_no_lease", final["charged_projectile_count"] == 0
                          and not any(row["self_state"]["is_using_item"] for row in outcome))
                    check("no_loose_ammo_used_to_fire", consumed == 0 and
                          (case != "crossbow_no_loose_arrows" or before["arrow_count"] == 0),
                          loose_arrows_before=before["arrow_count"])
                    def latency(predicate):
                        return next((row["world_tick"] - before["world_tick"] for row in outcome if predicate(row)),
                                    None)

                    arrow_ids = set(evidence["visible_arrow_ids"])
                    arrow_delay = latency(lambda row: any(e["track_id"] in arrow_ids for e in row["visible_entities"]))
                    unload_delay = latency(lambda row: row["charged_projectile_count"] == 0)
                    ammo_delay = latency(lambda row: row["arrow_count"] != before["arrow_count"])
                    check("fire_latency", arrow_delay is not None and unload_delay is not None and ammo_delay is None,
                          request_sequence_id=fired["action"]["request_sequence_id"],
                          pre_request_world_tick=before["world_tick"], arrow_visible_ticks=arrow_delay,
                          charged_component_empty_ticks=unload_delay, loose_ammo_change_ticks=ammo_delay)
                check("target_hit_with_self_sourced_arrow_damage", bool(evidence["hit_events"]), **evidence)
            if case == "bow_full_draw":
                previous_yaw = bound["self_state"]["yaw_degrees"]
                yaw_applied = []
                for row in drawn:
                    yaw = row["self_state"]["yaw_degrees"]
                    delta = (yaw - previous_yaw + 180) % 360 - 180
                    yaw_applied.append(math.isclose(
                        delta, row["action"]["look"]["yaw_delta_degrees"], abs_tol=.01))
                    previous_yaw = yaw
                check("moving_and_aiming_during_every_renewal", all(yaw_applied) and all(
                    row["action"]["movement"]["forward"] == 1
                    and any(sample["request_sequence_id"] == row["action"]["request_sequence_id"]
                            and sample["forward"] == 1 for sample in row["receipt"]["input_applications"])
                    and row["action"]["look"]["yaw_delta_degrees"] != 0
                    for row in drawn
                ))

        stages[case] = dict(first_frame=first_row, frame_count=len(rows) - first_row, checks=checks[first_check:])

    return stages, rows, checks, observation
