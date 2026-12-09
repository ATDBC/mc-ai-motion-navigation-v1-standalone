"""One gaze owner per entity task (D170 §3.4).

Every party states what it wants to look at for this frame; the arbiter emits
at most one look through a single ordered source.  Navigation's own required
look still wins inside ``prepare_proposals`` (conditioned look); the arbiter
only orders the non-navigation requests:

  info > aim > block facing > urgent sound > target > scan > presence sound > idle.
  Follow can also yield its leader look to a presence sound.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from enum import IntEnum
import math
from typing import Literal

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, LookV1
from mc2p.contracts.intent_source import IntentSourceV1, OrderedIntentV1, ordered_intent_id
from mc2p.contracts.observation import Vec3V0
from mc2p.runtime.player_runtime_v1 import RuntimeStateV1
from mc2p.skills.follow_tracking import project_playground_view
from mc2p.skills.follow_types import MOVEMENT_FRESHNESS_NS
from mc2p.skills.gaze_controller import GazeController
from mc2p.skills.target_gaze import target_gaze_angles
from mc2p.skills.threat_facts import UnresolvedSoundCue

FAST_STEP_DEGREES = 36.0
IDLE_LEVEL_DEGREES = 15.0
SCAN_REACHED_DEGREES = 8.0
_SOUND_LOOK_TICKS = 10
_SOUND_LOOK_COOLDOWN_TICKS = 60
_SOUND_IN_VIEW_FRAMES = 2


class GazeKind(IntEnum):
    """Source labels. Priority is explicit in choose()."""
    INFO = 0
    AIM = 1
    TARGET = 2
    SCAN = 3
    IDLE = 4
    SOUND_URGENT = 5
    SOUND_PRESENCE = 6
    BLOCK_FACING = 7


@dataclass(frozen=True, slots=True)
class GazeChoice:
    kind: GazeKind | None
    envelope: OrderedIntentV1 | None
    priority: Literal["required", "preferred"] = "preferred"
    owned: bool = True
    sound_cue: UnresolvedSoundCue | None = None


@dataclass(slots=True)
class _SoundLook:
    cue: UnresolvedSoundCue
    started_tick: int
    last_sequence: int
    in_view_frames: int = 0


class ScanPlan:
    """Absolute (yaw, pitch) waypoints, advanced by the observed camera."""

    def __init__(self, points: tuple[tuple[float, float], ...], *, max_ticks: int = 60) -> None:
        self.points = points
        self.index = 0
        self.ticks = 0
        self.max_ticks = max_ticks

    @property
    def done(self) -> bool:
        return self.index >= len(self.points) or self.ticks >= self.max_ticks

    def current(self, yaw: float, pitch: float) -> tuple[float, float] | None:
        while not self.done:
            target_yaw, target_pitch = self.points[self.index]
            if (abs((target_yaw - yaw + 180.) % 360. - 180.) <= SCAN_REACHED_DEGREES
                    and abs(target_pitch - pitch) <= SCAN_REACHED_DEGREES):
                self.index += 1
                continue
            return target_yaw, target_pitch
        return None


def sweep_plan(yaw: float, *, pitch: float = 0., step: float = 45., turns: int = 8,
               max_ticks: int = 60) -> ScanPlan:
    return ScanPlan(tuple(((yaw + step * (i + 1)) % 360., pitch) for i in range(turns)),
                    max_ticks=max_ticks)


class GazeArbiter:
    def __init__(self, label: str = "entity-gaze") -> None:
        self._label = label
        self._source: IntentSourceV1 | None = None
        self._sequence = 0
        self._smooth = GazeController()
        self._target: tuple[Vec3V0, float] | None = None
        self._point: Vec3V0 | None = None
        self._aim: OrderedIntentV1 | None = None
        self._aim_angles: tuple[float, float] | None = None
        self._block_facing: Vec3V0 | None = None
        self._scan: ScanPlan | None = None
        self._idle_yaw: float | None = None
        self._idle = False
        self._sound_look: _SoundLook | None = None
        self._sound_cooldowns: dict[tuple[str, str], int] = {}
        self.last_kind: GazeKind | None = None
        self.yields = 0
        self.kind_counts: dict[str, int] = {}

    # ---- requests (reset by ``clear_requests`` after each frame) ----
    def want_target(self, feet: Vec3V0, height_blocks: float = 1.8) -> None:
        self._target = feet, height_blocks

    def want_point(self, point: Vec3V0) -> None:
        """Look at an eye-level world point with the smooth controller."""
        self._point = point

    def want_aim(self, envelope: OrderedIntentV1) -> None:
        self._aim = envelope

    def want_aim_angles(self, yaw: float, pitch: float) -> None:
        self._aim_angles = yaw, pitch

    def want_block_facing(self, point: Vec3V0) -> None:
        self._block_facing = point

    def want_scan(self, plan: ScanPlan) -> None:
        self._scan = plan

    def stop_scan(self) -> None:
        self._scan = None

    @property
    def scanning(self) -> bool:
        return self._scan is not None and not self._scan.done

    def want_idle(self, yaw: float | None = None) -> None:
        self._idle = True
        self._idle_yaw = yaw

    def clear_requests(self) -> None:
        self._target = self._point = self._aim = None
        self._aim_angles = None
        self._block_facing = None
        self._idle = False
        self._idle_yaw = None

    # ---- choice ----
    def choose(self, runtime, deadline_ns: int, now_ns: int, *,
               info_aim: tuple[float, float, float] | None = None,
               sound_cues: tuple[UnresolvedSoundCue, ...] = (),
               yield_target_to_sound: bool = False) -> GazeChoice:
        if runtime.state is not RuntimeStateV1.READY:
            return GazeChoice(None, None)
        observation = runtime.observation
        own = observation.self_state.value
        if own is None or own.eye_height_blocks is None:
            return GazeChoice(None, None)
        urgent_sound = presence_sound = None
        if sound_cues or self._sound_look is not None:
            self._advance_sound_look(observation, own, sound_cues)
            if own.movement_tick_id is not None:
                urgent_sound, presence_sound = self._available_sounds(sound_cues, own.movement_tick_id)
        if info_aim is not None:
            return self._emit(runtime, GazeKind.INFO, self._fast(own, info_aim), deadline_ns, now_ns)
        if self._aim is not None:
            self._count(GazeKind.AIM)
            self.last_kind = GazeKind.AIM
            self._smooth.clear("aim_owned_by_strike")
            return GazeChoice(GazeKind.AIM, self._aim, "required", owned=False)
        if self._aim_angles is not None:
            yaw, pitch = self._aim_angles
            return replace(self._emit(runtime, GazeKind.AIM,
                _clip(yaw - own.yaw_degrees, pitch - own.pitch_degrees), deadline_ns, now_ns),
                priority="required")
        if self._block_facing is not None:
            dx = self._block_facing.x - own.position.x
            dz = self._block_facing.z - own.position.z
            yaw = math.degrees(math.atan2(-dx, dz))
            return self._emit(runtime, GazeKind.BLOCK_FACING, _clip(yaw - own.yaw_degrees, 0.),
                              deadline_ns, now_ns)
        if urgent_sound is not None:
            return self._emit_sound(runtime, own, urgent_sound, deadline_ns, now_ns)
        view = project_playground_view(observation, now_ns, observation.controller_clock_id)
        fresh = view.base.available and now_ns - view.base.request_start_ns <= MOVEMENT_FRESHNESS_NS
        if self._target is not None and fresh:
            if presence_sound is not None and yield_target_to_sound:
                return self._emit_sound(runtime, own, presence_sound, deadline_ns, now_ns)
            feet, height = self._target
            yaw, pitch = target_gaze_angles(own.position, own.eye_height_blocks, feet,
                                            target_height_blocks=height)
            look = self._smooth.command(view, yaw, pitch, now_ns)
            return self._emit(runtime, GazeKind.TARGET, look, deadline_ns, now_ns)
        if self._point is not None and fresh:
            dx, dz = self._point.x - own.position.x, self._point.z - own.position.z
            dy = self._point.y - own.position.y - own.eye_height_blocks
            yaw = math.degrees(math.atan2(-dx, dz))
            pitch = -math.degrees(math.atan2(dy, max(math.hypot(dx, dz), 1e-3)))
            look = self._smooth.command(view, yaw, max(-35., min(35., pitch)), now_ns)
            return self._emit(runtime, GazeKind.TARGET, look, deadline_ns, now_ns)
        if self._scan is not None:
            self._scan.ticks += 1
            point = self._scan.current(own.yaw_degrees, own.pitch_degrees)
            if point is not None:
                look = _clip(point[0] - own.yaw_degrees, point[1] - own.pitch_degrees)
                return self._emit(runtime, GazeKind.SCAN, look, deadline_ns, now_ns)
            self._scan = None
        if presence_sound is not None and self._idle and self._target is None and self._point is None:
            return self._emit_sound(runtime, own, presence_sound, deadline_ns, now_ns)
        if self._idle:
            yaw_error = 0. if self._idle_yaw is None else self._idle_yaw - own.yaw_degrees
            if abs(own.pitch_degrees) > IDLE_LEVEL_DEGREES or abs(_wrap(yaw_error)) > 20.:
                look = _clip(yaw_error, -own.pitch_degrees)
                return self._emit(runtime, GazeKind.IDLE, look, deadline_ns, now_ns)
        self.last_kind = None
        self._smooth.clear("no_gaze_request")
        return GazeChoice(None, None)

    def _advance_sound_look(self, observation, own, cues) -> None:
        look = self._sound_look
        if look is None:
            return
        tick = own.movement_tick_id
        if look.cue not in cues or tick is None or tick - look.started_tick >= _SOUND_LOOK_TICKS:
            self._sound_look = None
            return
        if look.last_sequence == observation.sequence_id:
            return
        look.last_sequence = observation.sequence_id
        perception = observation.perception.value
        yaw_error = _wrap(_sound_yaw(look.cue) - own.yaw_degrees)
        in_view = (perception is not None
                   and abs(yaw_error) <= perception.horizontal_fov_degrees / 2
                   and abs(own.pitch_degrees) <= perception.vertical_fov_degrees / 2)
        look.in_view_frames = look.in_view_frames + 1 if in_view else 0
        if look.in_view_frames >= _SOUND_IN_VIEW_FRAMES:
            self._sound_look = None

    def _available_sounds(self, cues, tick):
        urgent = presence = None
        look = self._sound_look
        for cue in cues:
            if cue.direction == "front" and cue.meaning != "ranged_shot":
                continue
            if look is not None and look.cue == cue:
                if cue.urgent:
                    urgent = cue
                else:
                    presence = cue
                continue
            if tick < self._sound_cooldowns.get((cue.meaning, cue.direction), 0):
                continue
            if cue.urgent and urgent is None:
                urgent = cue
            elif not cue.urgent and presence is None:
                presence = cue
        return urgent, presence

    def _emit_sound(self, runtime, own, cue, deadline_ns, now_ns) -> GazeChoice:
        kind = GazeKind.SOUND_URGENT if cue.urgent else GazeKind.SOUND_PRESENCE
        look = _clip(_sound_yaw(cue) - own.yaw_degrees, -own.pitch_degrees)
        return replace(self._emit(runtime, kind, look, deadline_ns, now_ns), sound_cue=cue)

    def accept_sound(self, choice: GazeChoice, observation) -> None:
        cue = choice.sound_cue
        if cue is None or (self._sound_look is not None and self._sound_look.cue == cue):
            return
        own = observation.self_state.value
        tick = own.movement_tick_id
        self._sound_cooldowns[cue.meaning, cue.direction] = tick + _SOUND_LOOK_COOLDOWN_TICKS
        self._sound_look = _SoundLook(cue, tick, observation.sequence_id)

    def _fast(self, own, aim) -> LookV1:
        dx, dy, dz = (aim[0] - own.position.x, aim[1] - own.position.y - own.eye_height_blocks,
                      aim[2] - own.position.z)
        yaw = math.degrees(math.atan2(-dx, dz))
        pitch = -math.degrees(math.atan2(dy, math.hypot(dx, dz)))
        return _clip(yaw - own.yaw_degrees, pitch - own.pitch_degrees)

    def _emit(self, runtime, kind: GazeKind, look: LookV1, deadline_ns: int, now_ns: int) -> GazeChoice:
        if kind is not GazeKind.TARGET:
            self._smooth.clear("fast_gaze")
        if self._source is None or not runtime.has_ordered_source(self._source):
            self._source = runtime.register_ordered_source(self._label)
        self._sequence += 1
        observation = runtime.observation
        source = self._source
        envelope = OrderedIntentV1(source, self._sequence, ActionIntentV1(
            ordered_intent_id(source, self._sequence), source.source_id,
            observation.episode_id, observation.sequence_id, ActionPriorityV0.TASK,
            now_ns, deadline_ns, look=look, valid_for_ticks=1,
        ))
        self.last_kind = kind
        self._count(kind)
        return GazeChoice(kind, envelope)

    def _count(self, kind: GazeKind) -> None:
        self.kind_counts[kind.name.lower()] = self.kind_counts.get(kind.name.lower(), 0) + 1

    def rejected(self) -> None:
        """Navigation kept the camera this frame."""
        self.yields += 1
        self._smooth.clear("look_yielded")

    @property
    def source(self) -> IntentSourceV1 | None:
        return self._source

    def release(self, runtime) -> tuple[str, ...]:
        source = self._source
        self._source = None
        self._smooth.clear("released")
        self._scan = None
        self._sound_look = None
        self.clear_requests()
        if source is None:
            return ()
        if runtime.state is RuntimeStateV1.READY and runtime.has_ordered_source(source):
            runtime.cancel_source(source.source_id)
            runtime.unregister_ordered_source(source)
        return (source.source_id,)


def _sound_yaw(cue: UnresolvedSoundCue) -> float:
    # At yaw zero the listener faces +Z and its right is -X.
    return cue.listener_yaw + {"front": 0., "right": 90., "left": -90.}[cue.direction]


def _wrap(value: float) -> float:
    return (value + 180.) % 360. - 180.


def _clip(yaw_delta: float, pitch_delta: float) -> LookV1:
    clip = lambda value: max(-FAST_STEP_DEGREES, min(FAST_STEP_DEGREES, value))
    return LookV1(clip(_wrap(yaw_delta)), clip(pitch_delta))
