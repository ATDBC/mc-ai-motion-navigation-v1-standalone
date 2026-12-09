"""Calculator-driven game backend for the formal navigation simulation.

The formal chain is used unchanged:
    PlayerRuntimeV1 -> RuntimeNavigationDriver -> NavigationSession
    -> planner / admission / executors / motion coordinator.
Only the game is replaced: every control frame advances one movement tick with
the repository's 1.21 motion calculator (physics_1_21.step) on a fully known
"truth" world, and the observation returned to the Runtime is built from that
state with the V3 payload fixtures.

Sensor model (deliberately simple, documented limits):
  * blocks: every solid truth block within BLOCK_RADIUS of the body is reported
    each frame (surface_depth source);
  * requested air cells: out_of_range beyond 16 blocks; outside_view when no
    sample point is inside the 120 x 120 degree view; occluded when every
    in-view sample point is hidden by a truth block; otherwise visible_air with
    the nearest-point distance and lower_region_visible = any visible sample in
    the bottom quarter of the cell.  Occlusion is tested by stepping along the
    eye-to-point segment every 0.05 blocks against truth collision boxes.
  * no entities, no fluids, no partial-transparency rules.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field, replace
import json
import math
from typing import Callable

from mc2p.contracts.action_receipt import (
    behavior_receipt_from_mapping,
)
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.action_v1 import ActionSnapshotV1, MovementV1
from mc2p.contracts.reset import ResetResultV0
from mc2p.motion_nav.online_motion import ProjectionStatus, project_movement_command
from mc2p.motion_nav.physics_1_21 import step as physics_step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView, build_physics_state
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET, PhysicsState, TickInput
from mc2p.motion_nav.runtime_adapter import BodyState, NavigationFrame
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, ObservationStamp, WorldKnowledge, WorldSessionId,
)
from mc2p.runtime.backend_v1 import BackendStepResultV1
from tests.follow_v3_fixtures import follow_snapshot, observed_block
from tests.test_action_receipt import receipt_value
from tests.sim.event_impulses import EventImpulse

BLOCK_RADIUS = 6
MAX_DISTANCE = 16.0
HALF_FOV_RADIANS = math.radians(60.0)
SLAB_ID = "minecraft:smooth_stone_slab"
ISOLATED_OAK_FENCE = "minecraft:oak_fence[east=false,north=false,south=false,waterlogged=false,west=false]"
# The test sensor uses the centered vanilla flower outline before model offset.
EMPTY_COLLISION_OUTLINES = {
    "minecraft:short_grass": Aabb(2/16, 0, 2/16, 14/16, 13/16, 14/16),
    "minecraft:tall_grass": Aabb(0, 0, 0, 1, 1, 1),
    "minecraft:poppy": Aabb(5/16, 0, 5/16, 11/16, 10/16, 11/16),
    "minecraft:wither_rose": Aabb(5/16, 0, 5/16, 11/16, 10/16, 11/16),
    "minecraft:torch": Aabb(6/16, 0, 6/16, 10/16, 10/16, 10/16),
    "minecraft:snow": Aabb(0, 0, 0, 1, 1/8, 1),
}


def _block_state(block_id: str) -> tuple[str, dict[str, str]]:
    if "[" not in block_id:
        return block_id, {}
    material, raw = block_id.split("[", 1)
    if not raw.endswith("]"):
        raise ValueError(f"invalid simulated block state: {block_id}")
    values = {}
    for item in raw[:-1].split(","):
        key, value = item.split("=", 1)
        values[key] = value
    return material, values


@dataclass(frozen=True, slots=True)
class Scene:
    """Blocks of a small test world; everything else in `volume` is air."""

    solids: dict[tuple[int, int, int], str]
    volume: tuple[tuple[int, int], tuple[int, int], tuple[int, int]]   # (x0,x1),(y0,y1),(z0,z1) inclusive

    def with_floor(self) -> "Scene":
        """Close the bottom of the volume so that any fall ends on a block."""
        (x0, x1), (y0, _), (z0, z1) = self.volume
        floor = {(x, y, z): "minecraft:stone" for x in range(x0 - 1, x1 + 2)
                 for y in range(y0 - 2, y0 + 1) for z in range(z0 - 1, z1 + 2)}
        return Scene({**floor, **self.solids}, self.volume)

    def geometry(self, block_id: str) -> BlockGeometry:
        material, state = _block_state(block_id)
        if material == SLAB_ID:
            height = 1.0 if state.get("type") == "double" else .5
            return BlockGeometry(
                material, "boxes", (Aabb(0, 0, 0, 1, height, 1),),
            )
        if material == "minecraft:dirt_path":
            return BlockGeometry(
                material, "boxes", (Aabb(0, 0, 0, 1, 15 / 16, 1),),
            )
        if material == "minecraft:white_carpet":
            return BlockGeometry(
                material, "boxes", (Aabb(0, 0, 0, 1, 1 / 16, 1),),
            )
        if material == "minecraft:snow":
            layers = int(state.get("layers", "1"))
            if layers == 1:
                return BlockGeometry.empty(material)
            if not 2 <= layers <= 8:
                raise ValueError(f"invalid simulated snow layers: {block_id}")
            return BlockGeometry(
                material, "boxes", (
                    Aabb(0, 0, 0, 1, (layers - 1) / 8, 1),
                ),
            )
        if block_id == ISOLATED_OAK_FENCE:
            return BlockGeometry(material, "boxes", (Aabb(.375, 0., .375, .625, 1.5, .625),))
        if material == "minecraft:oak_stairs":
            if state.get("half", "bottom") != "bottom" or state.get(
                    "shape", "straight") != "straight":
                raise ValueError(f"unsupported simulated stair state: {block_id}")
            facing = state.get("facing", "south")
            upper = {
                "north": Aabb(0, .5, 0, 1, 1, .5),
                "south": Aabb(0, .5, .5, 1, 1, 1),
                "west": Aabb(0, .5, 0, .5, 1, 1),
                "east": Aabb(.5, .5, 0, 1, 1, 1),
            }.get(facing)
            if upper is None:
                raise ValueError(f"invalid simulated stair facing: {block_id}")
            boxes = tuple(sorted(
                (Aabb(0, 0, 0, 1, .5, 1), upper),
                key=Aabb.as_tuple,
            ))
            return BlockGeometry(material, "boxes", boxes)
        if material in EMPTY_COLLISION_OUTLINES:
            return BlockGeometry.empty(material)
        return BlockGeometry.full_cube(material)

    def air_cells(self) -> tuple[tuple[int, int, int], ...]:
        (x0, x1), (y0, y1), (z0, z1) = self.volume
        return tuple(
            (x, y, z) for x in range(x0, x1 + 1) for y in range(y0, y1 + 1)
            for z in range(z0, z1 + 1) if (x, y, z) not in self.solids
        )


@dataclass(slots=True)
class Perturbations:
    """Things the game does that the controller did not ask for."""

    late_ticks: frozenset[int] = frozenset()                  # movement ticks that apply the previous input
    impulses: dict[int, tuple[float, float, float]] = field(default_factory=dict)   # tick -> added velocity (b/tick)
    world_edits: dict[int, dict[tuple[int, int, int], str | None]] = field(default_factory=dict)
    omitted_receipt_ticks: frozenset[int] = frozenset()
    rejected_ticks: frozenset[int] = frozenset()              # reject at admission, retain old input
    event_impulses: EventImpulse | None = None
    # Tick -> normalized horizontal direction x/z and vanilla knockback strength.
    knockbacks: dict[int, tuple[float, float, float]] = field(default_factory=dict)
    report_hurt_animation: bool = False


@dataclass(slots=True)
class HungerManager:
    """Vanilla 1.21 food ticking for the normal-difficulty survival fixtures."""

    food_level: int = 20
    saturation: float = 5.0
    exhaustion: float = 0.0
    timer: int = 0
    natural_regeneration: bool = True

    def add_exhaustion(self, amount: float) -> None:
        self.exhaustion = min(40.0, self.exhaustion + amount)

    def tick(self, health: float) -> float:
        if self.exhaustion > 4.0:
            self.exhaustion -= 4.0
            if self.saturation > 0.0:
                self.saturation = max(0.0, self.saturation - 1.0)
            else:
                self.food_level = max(0, self.food_level - 1)
        if self.natural_regeneration and 0.0 < health < 20.0 and self.food_level >= 18:
            fast = self.food_level == 20 and self.saturation > 0.0
            self.timer += 1
            if self.timer >= (10 if fast else 80):
                fuel = min(self.saturation, 6.0) if fast else 6.0
                self.add_exhaustion(fuel)
                self.timer = 0
                return min(20.0, health + fuel / 6.0)
        elif self.food_level == 0:
            self.timer += 1
            if self.timer >= 80:
                self.timer = 0
                if health > 1.0:
                    return max(0.0, health - 1.0)
        else:
            self.timer = 0
        return health


class CalculatorBackend:
    action_schema_version = "mc2p.action-snapshot.v1"
    observation_schema_version = "mc2p.client_observation.v3"

    def __init__(self, clock: list[int], scene: Scene, start: tuple[float, float, float],
                 yaw_degrees: float = 0.0, *, perturbations: Perturbations | None = None,
                 episode: str = "episode-sim", action_timing_v2: bool = False,
                 action_timing_v3: bool = False, natural_regeneration: bool = False) -> None:
        if action_timing_v2 and action_timing_v3:
            raise ValueError("calculator client timing schema is ambiguous")
        self.clock = clock
        from tests.sim.client_timing import ClientTimingSampler
        self._client_timing = ClientTimingSampler(episode) if (action_timing_v2 or action_timing_v3) else None
        self.negotiated_action_schema = (
            "mc2p.client_action.v3" if action_timing_v3 else
            "mc2p.client_action.v2" if action_timing_v2 else
            "mc2p.client_action.v1"
        )
        self._timing_event_cursor = 0
        self._timing_rejections: dict[int, str] = {}
        self.response_timing = []
        self.scene = scene
        self.episode = episode
        self.perturbations = perturbations or Perturbations()
        self._external_perturbation_guard: Callable[[], bool] | None = None
        self._external_impulse_guard: Callable[[], bool] | None = None
        self.sequence = 0
        self.movement_tick = 1
        self.health = 20.0
        self.hunger = HungerManager() if natural_regeneration else None
        self.damage_taken = 0.0
        self.hurt_animation_ticks = 0
        self.actions: list[ActionSnapshotV1] = []
        self.applied: list[MovementV1] = []
        self.sampled_inputs: list[TickInput] = []
        self.applied_commands: list[tuple[int, int | None, MovementV1]] = []
        self.submitted_commands: list[tuple[int, MovementV1, int, int]] = []
        self._pending_actions: list[tuple[int, ActionSnapshotV1]] = []
        self._active_action: ActionSnapshotV1 | None = None
        self._active_samples_left = 0
        self.sample_states: list[str] = []
        self.command_events: list[dict] = []
        self._sample_records: list[dict] = []
        self._receipt_sample_cursor = 0
        self._omitted_sample_ticks: set[int] = set()
        self.dispatched_perturbations: list[tuple[str, int]] = []
        self._recorded_perturbation_dispatches: set[tuple[str, int]] = set()
        self.applied_perturbations: list[tuple[str, int]] = []
        self._recorded_perturbations: set[tuple[str, int]] = set()
        self._truth_session = WorldSessionId("sim-truth")
        self._build_truth()
        self.state = self._initial_state(start, yaw_degrees)

    # ----- truth world -------------------------------------------------------
    def _build_truth(self) -> None:
        self.truth = WorldKnowledge(self._truth_session)
        stamp = ObservationStamp(self._truth_session, self.sequence, self.sequence, "sim", self.sequence)
        self.truth.observe_blocks(stamp, {p: self.scene.geometry(b) for p, b in self.scene.solids.items()})
        self.truth.confirm_air(stamp, self.scene.air_cells())
        self.world = PhysicsWorldView(self.truth.view(), JAVA_1_21_RULESET)
        self._collision_solids = dict(self.scene.solids)

    def _initial_state(self, position, yaw_degrees) -> PhysicsState:
        x, y, z = position
        stamp = ObservationStamp(self._truth_session, 1, 1, "sim", 0)
        body = BodyState(self._truth_session, 1, stamp, position, (0.0, -1.568, 0.0),
                         math.radians(yaw_degrees), 0.0, "standing",
                         Aabb(x - .3, y, z - .3, x + .3, y + 1.8, z + .3), True, False, True)
        frame = NavigationFrame(self._truth_session, body, self.truth.view(), "fabric")
        return build_physics_state(frame, JAVA_1_21_RULESET, dict(
            jumping_cooldown_ticks=0, movement_speed_attribute=0.1, step_height_blocks=0.6,
            gravity_attribute=0.08, jump_strength_attribute=0.42)).require_state()

    def solid_at(self, cell) -> str | None:
        return self.scene.solids.get(cell)

    def set_external_perturbation_guard(
        self, guard: Callable[[], bool],
    ) -> None:
        if not callable(guard):
            raise TypeError("external perturbation guard must be callable")
        self._external_perturbation_guard = guard

    def set_external_impulse_guard(
        self, guard: Callable[[], bool],
    ) -> None:
        """Limit shove injection to a scope that includes its real recovery owner."""
        if not callable(guard):
            raise TypeError("external impulse guard must be callable")
        self._external_impulse_guard = guard

    def _external_perturbations_enabled(self) -> bool:
        return (
            self._external_perturbation_guard is None
            or bool(self._external_perturbation_guard())
        )

    def _external_impulses_enabled(self) -> bool:
        return (
            self._external_perturbations_enabled()
            and (
                self._external_impulse_guard is None
                or bool(self._external_impulse_guard())
            )
        )

    # ----- observation -------------------------------------------------------
    def _eye(self) -> tuple[float, float, float]:
        x, y, z = self.state.position
        return x, y + (1.27 if self.state.pose == "crouching" else 1.62), z

    def _nearby_blocks(self):
        bx, by, bz = (math.floor(v) for v in self.state.position)
        blocks = []
        for (x, y, z), block_id in self.scene.solids.items():
            if max(abs(x - bx), abs(y - by), abs(z - bz)) <= BLOCK_RADIUS:
                geometry = self.scene.geometry(block_id)
                blocks.append(observed_block(
                    (x, y, z), geometry.material_key,
                    kind=geometry.collision_kind,
                    boxes=tuple(box.as_tuple() for box in geometry.boxes),
                ))
        return blocks

    def _blocked(self, point) -> bool:
        x, y, z = point
        cell = (math.floor(x), math.floor(y), math.floor(z))
        block_id = self.scene.solids.get(cell)
        if block_id is None:
            return False
        return any(
            box.min_x <= x <= box.max_x
            and box.min_y <= y <= box.max_y
            and box.min_z <= z <= box.max_z
            for box in self.scene.geometry(block_id).world_boxes(cell)
        )

    def _visible(self, eye, point, target) -> bool:
        dx, dy, dz = (point[i] - eye[i] for i in range(3))
        length = math.sqrt(dx * dx + dy * dy + dz * dz)
        steps = max(1, int(length / .05))
        for i in range(1, steps):
            t = i / steps
            sample = (eye[0] + dx * t, eye[1] + dy * t, eye[2] + dz * t)
            if tuple(math.floor(v) for v in sample) == target:
                continue
            if self._blocked(sample):
                return False
        return True

    def _in_view(self, eye, point) -> bool:
        yaw, pitch = self.state.yaw_radians, self.state.pitch_radians
        forward = (-math.sin(yaw) * math.cos(pitch), -math.sin(pitch), math.cos(yaw) * math.cos(pitch))
        right = (-math.cos(yaw), 0.0, -math.sin(yaw))
        up = (right[1] * forward[2] - right[2] * forward[1],
              right[2] * forward[0] - right[0] * forward[2],
              right[0] * forward[1] - right[1] * forward[0])
        d = tuple(point[i] - eye[i] for i in range(3))
        f = sum(d[i] * forward[i] for i in range(3))
        if f <= 0:
            return False
        r = sum(d[i] * right[i] for i in range(3))
        u = sum(d[i] * up[i] for i in range(3))
        return abs(math.atan2(r, f)) <= HALF_FOV_RADIANS and abs(math.atan2(u, f)) <= HALF_FOV_RADIANS

    def air_query(self, cell) -> dict | None:
        if cell in self.scene.solids:
            return None                          # reported as a block instead
        eye = self._eye()
        nearest = [max(cell[i] - eye[i], eye[i] - cell[i] - 1, 0.0) for i in range(3)]
        distance = math.sqrt(sum(v * v for v in nearest))
        if distance > MAX_DISTANCE:
            return {"position": list(cell), "status": "out_of_range",
                    "observer_distance_blocks": None, "lower_region_visible": None}
        grid = (.1, .3, .5, .7, .9)
        points = [(cell[0] + a, cell[1] + h, cell[2] + b)
                  for a in grid for b in grid for h in (.05, .2, .5, .95)]
        in_view = [p for p in points if self._in_view(eye, p)]
        if not in_view:
            return {"position": list(cell), "status": "outside_view",
                    "observer_distance_blocks": None, "lower_region_visible": None}
        visible = False
        lower_visible = False
        for point in in_view:
            lower = point[1] - cell[1] <= .25
            if visible and not lower:
                continue
            if self._visible(eye, point, cell):
                visible = True
                if lower:
                    lower_visible = True
                    break
        if not visible:
            return {"position": list(cell), "status": "occluded",
                    "observer_distance_blocks": None, "lower_region_visible": None}
        return {"position": list(cell), "status": "visible_air",
                "observer_distance_blocks": distance,
                "lower_region_visible": lower_visible}

    def _observe_blocks_and_air(self, air_positions):
        blocks = self._nearby_blocks()
        air_results = []
        for cell in sorted(set(tuple(p) for p in air_positions)):
            if cell in self.scene.solids:
                block_id = self.scene.solids[cell]
                if not any(b.position == cell for b in blocks):
                    geometry = self.scene.geometry(block_id)
                    blocks.append(observed_block(
                        cell, geometry.material_key,
                        kind=geometry.collision_kind,
                        boxes=tuple(box.as_tuple() for box in geometry.boxes),
                    ))
                continue
            result = self.air_query(cell)
            air_results.append(result)
            if result["status"] == "visible_air":
                # The V3 contract pairs every visual-air success with a resolved air cell.
                blocks.append(observed_block(cell, "minecraft:air", kind="empty", sources=("air_query",)))
        return blocks, air_results

    def observation(self, *, request_sequence_id=None, air_positions=()):
        s = self.state
        blocks, air_results = self._observe_blocks_and_air(air_positions)
        snapshot = follow_snapshot(
            sequence=self.sequence, received=self.clock[0], position=s.position,
            blocks=tuple(blocks), episode=self.episode,
            full_view_air=getattr(self, "full_view_air", False),
            visible_air_cells=getattr(self, "visible_air_cells", None),
            yaw=math.degrees(s.yaw_radians), pitch=math.degrees(s.pitch_radians),
            self_changes={
                "movement_tick_id": self.movement_tick,
                "is_on_ground": s.on_ground,
                "velocity": dict(zip("xyz", s.velocity_blocks_per_tick)),
                "pose": s.pose,
                "is_sneaking": s.sneaking,
                "is_sprinting": s.sprinting,
                "eye_height_blocks": 1.27 if s.pose == "crouching" else 1.62,
                "fall_distance_blocks": s.fall_distance_blocks,
                "horizontal_collision": s.horizontal_collision,
                "vertical_collision": s.vertical_collision,
                "health_points": self.health,
                **({"hurt_animation_ticks": self.hurt_animation_ticks}
                   if self.perturbations.report_hurt_animation else {}),
            },
        )
        if air_results:
            perception = replace(snapshot.perception.value, air_query_results=tuple(
                _air_result(value) for value in air_results))
            snapshot = replace(snapshot, perception=replace(snapshot.perception, value=perception))
        return replace(snapshot, request_sequence_id=request_sequence_id)

    # ----- Runtime backend protocol -----------------------------------------
    def reset(self, request):
        if self._client_timing is not None:
            self._client_timing.reset(request.episode_id)
            self._timing_event_cursor = 0
            self._timing_rejections.clear()
            self.episode = request.episode_id
            self._pending_actions.clear()
        return ResetResultV0(request.request_id, request.episode_id, True,
                             replace(self.observation(), episode_id=request.episode_id))

    def apply_damage(self, damage: float) -> None:
        """Apply fixture damage and the optional client hurt animation."""
        self.health -= damage
        self.damage_taken += damage
        if self.perturbations.report_hurt_animation:
            self.hurt_animation_ticks = 10

    def advance(self, movement: MovementV1, look_yaw: float = 0.0, look_pitch: float = 0.0) -> None:
        """One game tick with the given (already arbitrated) input."""
        if self.scene.solids != self._collision_solids:
            raise RuntimeError(
                "sensor geometry differs from the collision world; "
                "inject changes through Perturbations.world_edits"
            )
        tick = self.movement_tick + 1
        if self.perturbations.report_hurt_animation:
            self.hurt_animation_ticks = max(0, self.hurt_animation_ticks - 1)
        perturbations_enabled = self._external_perturbations_enabled()
        world_edits = (
            self.perturbations.world_edits.get(tick, {})
            if perturbations_enabled else {}
        )
        if world_edits:
            self._record_perturbation_dispatch(
                "remove_landing_support", tick,
            )
        world_changed = False
        for cell, block_id in world_edits.items():
            if block_id is None:
                if cell in self.scene.solids:
                    self.scene.solids.pop(cell)
                    world_changed = True
            else:
                if self.scene.solids.get(cell) != block_id:
                    self.scene.solids[cell] = block_id
                    world_changed = True
        if world_changed:
            self._record_perturbation("remove_landing_support", tick)
        if world_changed:
            self._build_truth()
            self.state = replace(self.state, session=self._truth_session)
        state = replace(
            self.state,
            yaw_radians=math.atan2(math.sin(self.state.yaw_radians + math.radians(look_yaw)),
                                   math.cos(self.state.yaw_radians + math.radians(look_yaw))),
            pitch_radians=max(-math.pi / 2, min(math.pi / 2,
                              self.state.pitch_radians + math.radians(look_pitch))),
        )
        if (tick in self.perturbations.knockbacks and self._external_impulses_enabled()):
            self._record_perturbation_dispatch("knockback", tick)
            direction_x, direction_z, strength = self.perturbations.knockbacks[tick]
            vx, vy, vz = state.velocity_blocks_per_tick
            velocity = (
                vx / 2 + direction_x * strength,
                min(.4, vy / 2 + .4) if state.on_ground else vy,
                vz / 2 + direction_z * strength,
            )
            # EntityVelocityUpdateS2CPacket encodes the complete server velocity.
            state = replace(state, velocity_blocks_per_tick=tuple(
                math.trunc(max(-3.9, min(3.9, component)) * 8000) / 8000
                for component in velocity))
            self._record_perturbation("knockback", tick)
        projected = project_movement_command(state, movement)
        if projected.status is not ProjectionStatus.READY or projected.tick_input is None:
            projected = project_movement_command(state, MovementV1())
        sampled = projected.tick_input
        assert sampled is not None
        was_on_ground = state.on_ground
        falling_from = state.fall_distance_blocks
        result = physics_step(state, sampled, self.world, JAVA_1_21_RULESET)
        if result.next_state is None:
            raise RuntimeError(f"calculator stopped: {result.status} {getattr(result, 'reasons', ())}")
        next_state = result.next_state
        if self.perturbations.event_impulses is not None:
            impulse = self.perturbations.event_impulses.observe(
                tick, state, next_state, enabled=self._external_impulses_enabled(),
            )
            if impulse is not None:
                impulse_kind = "external_push" if impulse[2] >= 0.0 else "external_push_backward"
                self._record_perturbation_dispatch(impulse_kind, tick)
                next_state = replace(next_state, velocity_blocks_per_tick=tuple(
                    velocity + added for velocity, added in zip(next_state.velocity_blocks_per_tick, impulse)
                ))
                self._record_perturbation(impulse_kind, tick)
        if self._external_impulses_enabled() and tick in self.perturbations.impulses:
            impulse_kind = (
                "external_push"
                if self.perturbations.impulses[tick][2] >= 0.0
                else "external_push_backward"
            )
            self._record_perturbation_dispatch(impulse_kind, tick)
            vx, vy, vz = next_state.velocity_blocks_per_tick
            ix, iy, iz = self.perturbations.impulses[tick]
            next_state = replace(next_state, velocity_blocks_per_tick=(vx + ix, vy + iy, vz + iz))
            self._record_perturbation(impulse_kind, tick)
        if next_state.on_ground and not was_on_ground:
            damage = max(0.0, math.ceil(max(falling_from, next_state.fall_distance_blocks) - 3.0))
            self.health -= damage
            self.damage_taken += damage
        if self.hunger is not None:
            if "takeoff" in result.events:
                self.hunger.add_exhaustion(.2 if next_state.sprinting else .05)
            if next_state.on_ground and next_state.sprinting:
                dx = next_state.position[0] - state.position[0]
                dz = next_state.position[2] - state.position[2]
                self.hunger.add_exhaustion(.001 * math.floor(100 * math.hypot(dx, dz) + .5))
            self.health = self.hunger.tick(self.health)
        self.state = next_state
        self.movement_tick = tick
        self.applied.append(movement)
        self.sampled_inputs.append(sampled)

    def step(self, action, deadline, *, observation_request=None):
        if type(action) is not ActionSnapshotV1:
            raise AssertionError("wrong action type")
        if (self._client_timing is None
                and (action.first_effect_window is not None or action.safe_default is not None)):
            from mc2p.backends.client_behavior_payload import ActionCapabilityUnsupported
            raise ActionCapabilityUnsupported("calculator action timing v2 was not negotiated")
        self.actions.append(action)
        self.sequence += 1
        self.clock[0] += 50_000_000
        applied_request, receipt_request, sample_state = self._sample_command(action)
        response_start_tick = self.movement_tick
        hold_deadline = min(deadline, action.deadline_monotonic_ns, self.clock[0] + 30_000_000_000)
        # Like the deployment loop, keep physics advancing without manufacturing
        # intermediate synchronous observations while a response is held.
        while self._client_timing is not None and (
                not self._client_timing.response_ready
                or any(item[1].request_sequence_id == action.request_sequence_id
                       for item in self._pending_actions)):
            if (self.clock[0] + 50_000_000 >= hold_deadline
                    and self._client_timing.default_parent is None):
                raise TimeoutError("calculator client response hold exceeded deadline")
            self.clock[0] += 50_000_000
            applied_request, receipt_request, sample_state = self._sample_command(None)
        if self._client_timing is not None:
            self.response_timing.append({"request_sequence_id": action.request_sequence_id,
                "waited_ticks": self.movement_tick - response_start_tick,
                "waited_ns": (self.movement_tick - response_start_tick) * 50_000_000})
        result = self._step_response(action, observation_request, sample_state)
        return result

    def _step_response(
        self,
        action: ActionSnapshotV1,
        observation_request,
        sample_state: str,
        *,
        status: str | None = None,
        reason: str | None = None,
    ) -> BackendStepResultV1:
        """Build the one formal response after client-side sampling settles."""
        observation = replace(
            self.observation(request_sequence_id=action.request_sequence_id,
                             air_positions=() if observation_request is None
                             else observation_request.air_positions),
            episode_id=action.episode_id,
        )
        leased = sample_state in {"neutral", "leased"}
        configured_omissions = (
            self.perturbations.omitted_receipt_ticks
            if self._external_perturbations_enabled() else frozenset()
        )
        self._omitted_sample_ticks.update(
            sample["movement_tick_id"]
            for sample in self._sample_records[self._receipt_sample_cursor:]
            if sample["movement_tick_id"] in configured_omissions
        )
        if self.movement_tick in configured_omissions:
            self._record_perturbation_dispatch(
                "omit_receipt", self.movement_tick,
            )
            self._record_perturbation("omit_receipt", self.movement_tick)
        samples = [sample for sample in
                   self._sample_records[self._receipt_sample_cursor:]
                   if sample["movement_tick_id"] not in
                   self._omitted_sample_ticks]
        self._receipt_sample_cursor = len(self._sample_records)
        if self._client_timing is not None and len(samples) > 64:
            self._omitted_sample_ticks.update(item["movement_tick_id"] for item in samples[:-64])
            samples = samples[-64:]
        receipt_value_mapping = {
            **receipt_value(
                episode_id=action.episode_id, generation_id=self.sequence,
                request_sequence_id=action.request_sequence_id,
                world_tick=observation.world_time_ticks.value,
                input_samples=self.movement_tick, leased_input_samples=1 if leased else 0,
            ),
            "schema_version": "mc2p.client_action_receipt.v3",
            "dropped_input_samples": len(self._omitted_sample_ticks),
            "oldest_retained_input_tick": (
                samples[0]["movement_tick_id"] if samples else
                self.movement_tick
            ),
            "input_applications": samples,
        }
        if status is not None:
            receipt_value_mapping["status"] = status
        if reason is not None:
            receipt_value_mapping["reason"] = reason
        if self._client_timing is not None:
            from dataclasses import asdict
            events = self._client_timing.events[self._timing_event_cursor:]
            receipt_value_mapping.update(schema_version=(
                "mc2p.client_action_receipt.v5" if self.negotiated_action_schema == "mc2p.client_action.v3"
                else "mc2p.client_action_receipt.v4"),
                timing_events=[asdict(event) for event in events])
            if status is None:
                rejection = self._timing_rejections.pop(action.request_sequence_id, None)
                if rejection is not None:
                    receipt_value_mapping.update(status="rejected", reason=rejection)
                elif any(event.request_sequence_id == action.request_sequence_id
                        and event.status.value == "window_missed" for event in events):
                    # Schedule expiry does not call the executor's rejection
                    # observer. Its pending status survives; WINDOW_MISSED is
                    # the ledger's real termination fact for this request.
                    receipt_value_mapping.update(status="pending_confirmation", reason="window_pending")
            self._timing_event_cursor = len(self._client_timing.events)
        receipt = behavior_receipt_from_mapping(receipt_value_mapping)
        return BackendStepResultV1(observation, 0, False, False, receipt)


    def free_tick(self) -> None:
        """Advance client physics with any accepted in-flight lease after release."""
        self.clock[0] += 50_000_000
        self._sample_command(None)

    def stall_python(self, ticks: int) -> None:
        """Stop driver calls while the client keeps sampling and simulating."""
        if type(ticks) is not int or ticks < 0:
            raise ValueError("Python stall ticks must be a nonnegative integer")
        for _ in range(ticks):
            self.free_tick()

    def stall_client(self, milliseconds: int) -> None:
        """Advance wall time without consuming any movement sample."""
        if type(milliseconds) is not int or milliseconds < 0:
            raise ValueError("client stall milliseconds must be a nonnegative integer")
        self.clock[0] += milliseconds * 1_000_000

    def stop_external_perturbations(self) -> None:
        """Stop future test disturbances without discarding accepted commands.

        The task may already be terminal while an accepted input lease still has
        to settle.  Clearing only the injector keeps that real client behaviour
        while preventing the test harness from manufacturing post-task events.
        """
        self.perturbations = Perturbations()

    def _record_perturbation(self, kind: str, tick: int) -> None:
        key = (kind, tick)
        if key not in self._recorded_perturbations:
            self._recorded_perturbations.add(key)
            self.applied_perturbations.append(key)

    def _record_perturbation_dispatch(self, kind: str, tick: int) -> None:
        key = (kind, tick)
        if key not in self._recorded_perturbation_dispatches:
            self._recorded_perturbation_dispatches.add(key)
            self.dispatched_perturbations.append(key)

    def _sample_command(
        self, action: ActionSnapshotV1 | None,
    ) -> tuple[int | None, int | None, str]:
        if self._client_timing is not None:
            return self._sample_timed_command(action)
        tick = self.movement_tick + 1
        if action is not None:
            delayed = (
                self._external_perturbations_enabled()
                and tick in self.perturbations.late_ticks
            )
            arrival_tick = tick + int(delayed)
            if delayed:
                self._record_perturbation_dispatch("late_input", tick)
                self._record_perturbation("late_input", tick)
            self.submitted_commands.append((action.request_sequence_id, action.movement,
                                            arrival_tick, action.deadline_monotonic_ns))
            self._pending_actions.append((arrival_tick, action))
        ready = [item for item in self._pending_actions if item[0] <= tick]
        if ready:
            arrival, selected = max(ready, key=lambda item: item[1].request_sequence_id)
            self._pending_actions = [item for item in self._pending_actions
                                     if item[0] > tick]
            self._active_action = selected
            self._active_samples_left = selected.valid_for_ticks
        active = self._active_action
        if active is None:
            sample_state = "no_accepted_command"
            movement = MovementV1()
            applied_request = None
        elif self.clock[0] >= active.deadline_monotonic_ns:
            sample_state = "expired"
            movement = MovementV1()
            applied_request = active.request_sequence_id
        elif self._active_samples_left == 0:
            sample_state = "lease_exhausted"
            movement = MovementV1()
            applied_request = active.request_sequence_id
        else:
            movement = active.movement
            applied_request = active.request_sequence_id
            sample_state = "neutral" if movement == MovementV1() else "leased"
            self._active_samples_left -= 1
        # The accepted command's look delta executes once; only its movement
        # may be sampled on later ticks of the same lease.
        active_look = active if ready and sample_state in {"neutral", "leased"} else None
        look_yaw = 0.0 if active_look is None else active_look.look.yaw_delta_degrees
        look_pitch = 0.0 if active_look is None else active_look.look.pitch_delta_degrees
        self.apply_sampled_operation(active_look, look_yaw, look_pitch)
        self.advance(movement, look_yaw, look_pitch)
        self.applied_commands.append((tick, applied_request if sample_state in {"neutral", "leased"} else None, movement))
        self.sample_states.append(sample_state)
        movement_owner = (applied_request if sample_state in {"neutral", "leased"}
                          else None)
        sampled = self.sampled_inputs[-1]
        self._sample_records.append({
            "schema_version": "mc2p.input-application.v1",
            "movement_tick_id": self.movement_tick,
            "episode_id": None if applied_request is None else active.episode_id,
            "request_sequence_id": applied_request,
            "sampled_at_jvm_ns": self.movement_tick,
            "state": "disallowed" if sample_state == "no_accepted_command" else sample_state,
            "forward": sampled.forward, "strafe": sampled.strafe,
            "jump": sampled.jump, "sneak": sampled.sneak,
            "sprint": sampled.sprint,
        })
        self.command_events.append({
            "tick": tick,
            "ready": tuple(item[1].request_sequence_id for item in ready),
            "accepted": None if not ready else selected.request_sequence_id,
            "superseded": tuple(item[1].request_sequence_id for item in ready
                                if item[1] is not selected),
            "sample_state": sample_state,
            "applied_request": movement_owner,
            "receipt_request": applied_request,
        })
        return movement_owner, applied_request, sample_state

    @property
    def timing_admissions(self):
        return 0 if self._client_timing is None else self._client_timing.admissions

    def apply_sampled_operation(self, action, look_yaw, look_pitch):
        """Entity fixtures dispatch accepted one-shot effects before movement."""

    def _sample_timed_command(self, action):
        tick = self.movement_tick + 1
        if action is not None:
            delayed = self._external_perturbations_enabled() and tick in self.perturbations.late_ticks
            arrival_tick = tick + int(delayed)
            if delayed:
                self._record_perturbation_dispatch("late_input", tick)
                self._record_perturbation("late_input", tick)
            self.submitted_commands.append((action.request_sequence_id, action.movement,
                                            arrival_tick, action.deadline_monotonic_ns))
            self._pending_actions.append((arrival_tick, action))
        ready = [item for item in self._pending_actions if item[0] <= tick]
        self._pending_actions = [item for item in self._pending_actions if item[0] > tick]
        for _, request in sorted(ready, key=lambda item: item[1].request_sequence_id):
            try:
                if (self._external_perturbations_enabled()
                        and tick in self.perturbations.rejected_ticks):
                    self._client_timing.reject_admission(request, tick, self.clock[0], self.sequence - 1)
                    self._timing_rejections[request.request_sequence_id] = "injected_admission_rejection"
                    self._record_perturbation("reject_input", tick)
                else:
                    self._client_timing.admit(request, tick, self.clock[0], self.sequence - 1)
            except ContractViolation as error:
                self._client_timing.report_rejection(request, tick)
                self._timing_rejections[request.request_sequence_id] = str(error)
        selected = self._client_timing.sample(tick, self.clock[0])
        self.apply_sampled_operation(
            selected.owner if selected.state in {"neutral", "leased"} else None,
            selected.look.yaw_delta_degrees, selected.look.pitch_delta_degrees)
        self.advance(selected.movement, selected.look.yaw_delta_degrees, selected.look.pitch_delta_degrees)
        sequence = None if selected.owner is None else selected.owner.request_sequence_id
        active = selected.state in {"neutral", "leased", "default_active"}
        self.applied_commands.append((tick, sequence if active else None, selected.movement))
        self.sample_states.append(selected.state)
        sampled = self.sampled_inputs[-1]
        self._sample_records.append({
            "schema_version": "mc2p.input-application.v1", "movement_tick_id": self.movement_tick,
            "episode_id": None if selected.owner is None else selected.owner.episode_id,
            "request_sequence_id": sequence, "sampled_at_jvm_ns": self.movement_tick,
            "state": selected.state, "forward": sampled.forward, "strafe": sampled.strafe,
            "jump": sampled.jump, "sneak": sampled.sneak, "sprint": sampled.sprint})
        self.command_events.append({"tick": tick,
            "ready": tuple(item[1].request_sequence_id for item in ready),
            "accepted": ready[-1][1].request_sequence_id if ready else None,
            "superseded": (), "sample_state": selected.state,
            "applied_request": sequence if active else None, "receipt_request": sequence})
        return sequence if active else None, sequence, selected.state

    def close(self):
        if self._client_timing is not None:
            self._client_timing.clear()


def _air_result(value):
    from mc2p.contracts.observation_v3 import AirQueryResultV3
    return AirQueryResultV3(tuple(value["position"]), value["status"],
                            value["observer_distance_blocks"], value["lower_region_visible"])
