"""Build and drive the six isolated D165 material-physics lanes."""
from __future__ import annotations

import math
from pathlib import Path
import time

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, LookV1, MovementV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.task import ComparisonOperatorV0, SuccessCriterionV0, TaskIntentV0
from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter
from mc2p.runtime.segmented_trace import iter_segmented_jsonl
from scripts.control_probe_core import write_json_atomic, write_jsonl_atomic

SOURCE = "d165-material-physics"
NAMES = ("ordinary", "slime", "packed_ice", "blue_ice", "soul_sand_honey",
         "stone_to_blue_ice")
SLAB = "minecraft:smooth_stone_slab[type=bottom,waterlogged=false]"
STONE = "minecraft:stone"
WALK = MovementV1(forward=1)
SPRINT = MovementV1(forward=1, sprint=True)
DIAGONAL = MovementV1(forward=1, strafe=-1)
NEUTRAL = MovementV1()


def fixture(origin):
    """Return the ordered block writes and starting poses for one fixture."""
    origin_x, feet_y, origin_z = origin
    fills, lanes = [], []
    min_x, max_x = origin_x - 3, origin_x + 11 * (len(NAMES) - 1) + 10
    min_z, max_z = origin_z - 4, origin_z + 28

    def fill(material, x1, y1, z1, x2, y2, z2):
        fills.append((material, (x1, y1, z1), (x2, y2, z2)))

    fill("minecraft:air", min_x, feet_y - 3, min_z, max_x, feet_y + 4, max_z)
    # The edge has air below it. A lower platform catches an out-of-lane run.
    fill(STONE, min_x, feet_y - 2, min_z, max_x, feet_y - 2, max_z)
    for index, name in enumerate(NAMES):
        x = origin_x + 11 * index
        edge = name in {"blue_ice", "stone_to_blue_ice"}
        start_x = x + (.06 if name == "blue_ice" else .11 if edge else 4.5)
        start_y = feet_y if name == "ordinary" else feet_y + .5
        lanes.append(dict(name=name, start=(start_x, start_y, origin_z + .5),
                          yaw=0., edge_x=x if edge else None))
        base = {"slime": "minecraft:slime_block",
                "blue_ice": "minecraft:blue_ice"}.get(name, STONE)
        fill(base, x, feet_y - 1, min_z, x + 7, feet_y - 1, max_z)
        if name == "ordinary":
            fill(SLAB, x, feet_y, origin_z + 3, x + 7, feet_y, origin_z + 7)
            continue
        bands = {
            "packed_ice": ((4, 28, "packed_ice"),),
            "soul_sand_honey": ((4, 6, "soul_sand"), (10, 12, "honey_block")),
            "stone_to_blue_ice": ((4, 28, "blue_ice"),),
        }.get(name, ())
        for first, last, material in bands:
            fill("minecraft:" + material, x, feet_y - 1, origin_z + first,
                 x + 7, feet_y - 1, origin_z + last)
        fill(SLAB, x, feet_y, min_z, x + 7, feet_y, max_z)
    return fills, lanes


def _write_fixture(directory: Path, command_writer, fills) -> None:
    commands, declarations = [], []
    for material, (x1, y1, z1), (x2, y2, z2) in fills:
        blocks = [(x, y, z) for x in range(x1, x2 + 1)
                  for y in range(y1, y2 + 1) for z in range(z1, z2 + 1)]
        if not 0 < len(blocks) <= 32768:
            raise ValueError("D165 fixture fill exceeds vanilla command bounds")
        declarations.append(dict(material=material, positions=blocks))
        commands.append(f"fill {x1} {y1} {z1} {x2} {y2} {z2} {material} replace")
    write_jsonl_atomic(directory / "d165-material-fixture-commands.jsonl", declarations)
    command_writer(commands)


def run(runtime, episode, directory, deadline_ns, *, command_writer, record_diagnostic):
    """Drive the fixture through normal one-tick Runtime intents."""
    task = TaskIntentV0(
        SOURCE, "material_physics_calibration", "{}",
        (SuccessCriterionV0("trajectories_recorded", ComparisonOperatorV0.EQUAL, 6, "count"),),
        3000, deadline_ns, True, 0.0,
    )
    behavior = BehaviorProfileV0()
    adapter = NavigationObservationAdapter()
    frame = adapter.ingest(runtime.observation)
    diagnostics, windows = [], []
    counter = 0

    def step(movement=NEUTRAL, look=None):
        nonlocal counter, frame
        runtime.cancel_source(SOURCE)
        counter += 1
        now = time.perf_counter_ns()
        runtime.submit_intent(ActionIntentV1(
            f"{SOURCE}-{counter}", SOURCE, episode, runtime.observation.sequence_id,
            ActionPriorityV0.TASK, now, min(deadline_ns, now + 750_000_000),
            movement=movement, look=look, valid_for_ticks=1,
        ))
        result = runtime.step(task, behavior, min(deadline_ns, now + 5_000_000_000))
        if result.observation is None or result.backend_result is None:
            raise RuntimeError(f"D165 Fabric step failed: {result.report}")
        if result.decision is None or result.decision.action.movement != movement:
            raise RuntimeError("D165 movement was not selected by the formal arbiter")
        frame = adapter.ingest(result.observation)
        record_diagnostic(diagnostics)
        return result.decision.action.request_sequence_id

    record_diagnostic(diagnostics)
    x, y, z = frame.body.position
    origin = (math.floor(x) - 30, math.floor(y + 1.e-6) + 4, math.floor(z) - 9)
    fills, lanes = fixture(origin)
    _write_fixture(directory, command_writer, fills)

    for lane in lanes:
        name, (x, y, z), yaw = lane["name"], lane["start"], lane["yaw"]
        command_writer([f"tp MC2PProbe {x:.6f} {y:.6f} {z:.6f} {yaw:.6f} 25"])
        for _ in range(24):
            step()
            body = frame.body
            yaw_error = (math.degrees(body.yaw_radians) - yaw + 180.) % 360. - 180.
            if (math.dist(body.position, lane["start"]) <= .025
                    and body.is_on_ground and abs(yaw_error) <= .01
                    and math.hypot(body.velocity_blocks_per_second[0],
                                   body.velocity_blocks_per_second[2]) <= .001):
                break
        else:
            raise RuntimeError(f"D165 {name} start teleport did not settle")

        first_request = step(WALK)

        def drive_to(target, movement):
            for _ in range(180):
                if frame.body.position[2] >= origin[2] + target:
                    return
                step(movement)
            raise TimeoutError(f"D165 {name} did not reach z={origin[2] + target}")

        if name == "ordinary":
            drive_to(1.5, WALK)
            drive_to(9.5, SPRINT)
            step(WALK, LookV1(90., 0.))
            for _ in range(3):
                step(WALK)
        elif name == "packed_ice":
            drive_to(4.5, WALK)
            step(WALK, LookV1(90., 0.))
            for _ in range(3):
                step(WALK)
        elif name == "blue_ice":
            drive_to(2.8, WALK)
            step(DIAGONAL)
        elif name == "stone_to_blue_ice":
            # Turn once on stone and carry that lateral velocity over the seam.
            drive_to(3.36, WALK)
            step(DIAGONAL)
            drive_to(4.5, WALK)
        else:
            drive_to({"slime": 2.5, "soul_sand_honey": 14.5}[name], WALK)

        release_request = step()
        for _ in range(75):
            last_request = step()
            body = frame.body
            if (body.is_on_ground
                    and max(abs(body.velocity_blocks_per_second[0]),
                            abs(body.velocity_blocks_per_second[2])) <= 1.e-8):
                break
        else:
            raise TimeoutError(f"D165 {name} did not coast to rest")
        if abs(frame.body.position[1] - y) > .001:
            raise RuntimeError(f"D165 {name} left its lane: {frame.body.position!r}")
        windows.append({**lane, "first_request_sequence_id": first_request,
                        "release_request_sequence_id": release_request,
                        "last_request_sequence_id": last_request})

    return {"episode_id": episode, "trajectories": windows}, diagnostics, []


def seal(directory: Path, stages: dict) -> None:
    """Join each Runtime request window to the sealed client movement ticks."""
    rows = list(iter_segmented_jsonl(directory / "physics-tick-events"))
    requests = {}
    for row in rows:
        if row["episode_id"] == stages["episode_id"]:
            requests.setdefault(row["request_sequence_id"], []).append(row)
    for lane in stages["trajectories"]:
        name = lane["name"]
        boundaries = (
            ("first", "leased"), ("release", "neutral"), ("last", "neutral"),
        )
        for boundary, state in boundaries:
            request = lane[f"{boundary}_request_sequence_id"]
            ticks = [row["movement_tick_id"] for row in requests.get(request, ())
                     if row["input_state"] == state]
            if len(ticks) != 1:
                raise ValueError(f"D165 {name} {boundary} request {request} has samples {ticks}")
            lane[f"{boundary}_movement_tick_id"] = ticks[0]
    write_json_atomic(directory / "d165-material-trajectories.json", stages)
