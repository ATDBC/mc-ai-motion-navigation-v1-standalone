"""D146 reproducible, stationary-input demo. No navigation consumes estimates.

Known map seeding goes through TEST_ORACLE, as in the existing simulation. Mob
truth is used only for the evidence rows and comparisons, never as entity input
to evaluate_threats. The assessor receives the ordinary filtered observation.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, replace
import json
import math
from pathlib import Path

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter, TEST_ORACLE
from mc2p.motion_nav.world_model import CellKnowledge
from mc2p.skills.threat_assessment import KnownGeometry, evaluate_threats
from tests.sim.backend import Scene
from tests.sim.hostile_mobs import HostileMobBackend, NOMINAL, ROBUST, ZombieSpawn


def _scene(wall: bool) -> Scene:
    solids = {(x, 63, z): "minecraft:stone"
              for x in range(-4, 5) for z in range(-8, 11)}
    if wall:
        solids.update({(x, y, 3): "minecraft:stone"
                       for x in range(-4, 5) for y in range(64, 68)})
    return Scene(solids, ((-4, 4), (63, 69), (-8, 10)))


def _test_known_map(game: HostileMobBackend) -> KnownGeometry:
    adapter = NavigationObservationAdapter()
    adapter.ingest(game.observation())
    frame = adapter.seed_test_oracle_memory(
        TEST_ORACLE,
        {p: game.scene.geometry(b) for p, b in game.scene.solids.items()},
        game.scene.air_cells(),
    )
    cells = (*game.scene.solids, *game.scene.air_cells())
    return KnownGeometry(
        frozenset(p for p in cells if frame.world.cell(p).knowledge is CellKnowledge.AIR),
        frozenset(p for p in cells if frame.world.cell(p).knowledge is CellKnowledge.BLOCK),
    )


def run_demo_case(name: str, *, ticks: int = 60) -> tuple[dict, list[dict]]:
    if name not in ("nominal", "robust", "contact", "wall"):
        raise ValueError("unknown demo case")
    parameters = ROBUST if name == "robust" else NOMINAL
    if name == "contact":
        # Isolate body-contact timing from the earlier melee hit and its shove.
        parameters = replace(parameters, damage_points=0., player_knockback=0.)
    game = HostileMobBackend([100_000_000], _scene(name == "wall"),
                            (.5, 64., .5),
                            mobs=(ZombieSpawn("demo-zombie", (.5, 64., 5.5)),),
                            parameters=parameters)
    geometry = _test_known_map(game)
    route = ((.5, 64., .5), (.5, 64., 7.5))
    rows, errors, contact_predictions = [], [], []
    previous = None
    try:
        for _ in range(ticks + 1):
            observation = game.observation()
            assessment = evaluate_threats(observation, now_ns=game.clock[0], geometry=geometry, route=route,
                                          prediction_ticks=(1, 5, 10))
            truth = game.test_truth[0]
            if previous is not None and not truth.touching_player:
                prediction, previous_health = previous
                if prediction is not None and previous_health == 20.:
                    errors.append(math.dist(prediction, truth.position))
            threat = assessment.threats[0] if assessment.threats else None
            if threat is not None and threat.contact_ticks is not None and not truth.touching_player:
                contact_predictions.append(game.movement_tick + threat.contact_ticks)
            prediction = None
            if threat is not None and not truth.touching_player:
                first = threat.predictions[0]
                # At spawn, observed velocity is zero before the first AI tick.
                if first.reachability == "clear" and any(abs(v) > 1e-9 for v in truth.velocity):
                    prediction = first.position
            previous = (prediction, game.health)
            rows.append({
                "case": name, "movement_tick": game.movement_tick,
                "input": asdict(MovementV1()), "player_position": game.state.position,
                "health": game.health, "damage": game.damage_taken,
                "visible_ids": [e.track_id for e in observation.perception.value.visible_entities],
                "assessment": {
                    "threats": [asdict(t) for t in assessment.threats],
                    "cost_at_player": asdict(assessment.cost_snapshot.cost_at(game.state.position)),
                    "aggro_available": assessment.aggro_available,
                },
                "test_truth": asdict(truth),
            })
            if len(rows) <= ticks:
                game.advance(MovementV1())
                game.clock[0] += 50_000_000
        first_contact = next((row["movement_tick"] for row in rows
                              if row["test_truth"]["touching_player"]), None)
        horizon_errors = {str(t): [] for t in (1, 5, 10)}
        for index, row in enumerate(rows):
            threats = row["assessment"]["threats"]
            if not threats or not any(abs(v) > 1e-9 for v in threats[0]["velocity"]):
                continue
            for prediction in threats[0]["predictions"]:
                after = prediction["after_ticks"]
                if index + after >= len(rows) or prediction["reachability"] != "clear":
                    continue
                future = rows[index + after]
                if (row["health"] != 20. or future["health"] != 20.
                        or row["test_truth"]["touching_player"]
                        or future["test_truth"]["touching_player"]):
                    continue
                horizon_errors[str(after)].append(
                    math.dist(prediction["position"], future["test_truth"]["position"]))
        summary = {
            "case": name, "ticks_recorded": len(rows), "damage": game.damage_taken,
            "first_contact_tick": first_contact,
            "first_attack_tick": next((e["movement_tick"] for e in game.events
                                       if e["kind"] == "zombie_hit"), None),
            "first_hit_tick": next((e["movement_tick"] for e in game.events
                                    if e["kind"] == "zombie_hit" and e["damage"] > 0), None),
            "prediction_comparisons": len(errors),
            "max_one_tick_position_error_blocks": max(errors, default=None),
            "prediction_errors_by_horizon": {
                key: {"comparisons": len(values), "max_error_blocks": max(values, default=None)}
                for key, values in horizon_errors.items()},
            "contact_tick_predictions": sorted(set(contact_predictions)),
            "parameters": asdict(parameters), "events": game.events,
            "evidence_boundary": "Simplified simulation; known map seeded via TEST_ORACLE. "
                                 "Entity input is filtered visual observation only. "
                                 "Contact case disables damage and player knockback.",
        }
        return summary, rows
    finally:
        game.close()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    args.output.mkdir(parents=True, exist_ok=True)
    summaries = []
    for name in ("nominal", "robust", "contact", "wall"):
        summary, rows = run_demo_case(name)
        with (args.output / f"{name}.jsonl").open("w", encoding="utf-8", newline="\n") as stream:
            for row in rows:
                stream.write(json.dumps(row, ensure_ascii=False) + "\n")
        summaries.append(summary)
    (args.output / "summary.json").write_text(
        json.dumps(summaries, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps([{k: v for k, v in s.items() if k not in ("events", "parameters")}
                      for s in summaries], ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
