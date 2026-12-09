"""Opt-in simulation sensor backed by the Fabric surface-depth native core.

Visual sampling uses fixture outline boxes for plants with empty collision.
This adapter mirrors SurfaceSensor.sample and ClientBlockObservationV3.collect;
it does not supply exploration or current-target observations.
"""
from __future__ import annotations

import math
import time
from collections import deque
from itertools import product

import numpy as np

from scripts.surface_depth_probe.native import Cache
from mc2p.contracts.observation_v3 import VisibleAirCellsV3
from tests.follow_v3_fixtures import observed_block
from mc2p.motion_nav.world_model import BlockGeometry
from tests.sim.backend import CalculatorBackend, EMPTY_COLLISION_OUTLINES


# SurfaceVisibilityRules.java: all currently simulated partial solid shapes
# (slabs, stairs, paths, carpets and snow) occlude. Full shape alone does not
# imply opacity: glass, ice and plants use the same exceptions as Java.
_SEE_THROUGH = frozenset("""
glass glass_pane tinted_glass cobweb short_grass tall_grass fern large_fern
dead_bush dandelion poppy vine glow_lichen seagrass tall_seagrass kelp kelp_plant
sugar_cane ice frosted_ice wheat carrots potatoes beetroots nether_wart cocoa
""".split())
_PLANT_SUFFIXES = ("_sapling", "_tulip", "_mushroom", "_roots", "_fungus",
                   "_flower", "_bush")
_FACES = ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))
_NEIGHBORS_26 = tuple(offset for offset in product((-1, 0, 1), repeat=3)
                      if offset != (0, 0, 0))
DEFAULT_AUTOMATIC_AIR_BUDGET = 1152


def _opaque(material):
    name = material.removeprefix("minecraft:")
    if name in ("water", "bubble_column"):
        return False
    return not (name in _SEE_THROUGH or name.endswith(("_stained_glass", "_stained_glass_pane"))
                or (not name.startswith("potted_") and name.endswith(_PLANT_SUFFIXES)))


def _intersects(a, b):
    # net.minecraft.util.math.Box.intersects uses strict inequalities.
    return all(a[i] < b[i + 3] and a[i + 3] > b[i] for i in range(3))


class NativeVisionBackend(CalculatorBackend):
    """One native Cache per backend; default simulation never instantiates it."""

    def __init__(self, *args, full_view_air=None, loaded_chunks=None,
                 automatic_air_budget=None, **kwargs):
        if full_view_air is None:
            from mc2p.contracts import observation_v3
            full_view_air = observation_v3.SIM_FULL_VIEW_AIR
        self.full_view_air = full_view_air
        self.automatic_air_budget = (DEFAULT_AUTOMATIC_AIR_BUDGET
                                     if automatic_air_budget is None else automatic_air_budget)
        if type(self.automatic_air_budget) is not int or self.automatic_air_budget < -1:
            raise ValueError('invalid automatic-air budget')
        self._reported_visual_air = set()
        self._reported_air = set()
        self.loaded_chunks = None if loaded_chunks is None else set(loaded_chunks)
        self._reported_visual_air_session = None
        self.full_view_air_stats = {}
        self.visible_air_cells = None
        self._vision_revision = 0
        self._last_visibility_key = None
        self._last_air_statuses = {}
        self._last_surface_visible = None
        self._has_automatic_frame = False
        self._last_view_angles = None
        self.deferred_air_positions = ()
        super().__init__(*args, **kwargs)

    def reset(self, request):
        if self.full_view_air:
            self._reported_visual_air.clear()
            self._reported_air.clear()
            self._last_visibility_key = None
            self._last_air_statuses.clear()
            self._has_automatic_frame = False
            self._last_view_angles = None
        return super().reset(request)

    def _cell_is_loaded(self, cell):
        return self.loaded_chunks is None or (cell[0]//16, cell[2]//16) in self.loaded_chunks

    def set_loaded_chunks(self, chunks):
        """Fixture-only loaded chunk coordinates; None means all chunks loaded."""
        chunks = None if chunks is None else set(chunks)
        if chunks == self.loaded_chunks:
            return
        self.loaded_chunks = chunks
        self._reported_air = {cell for cell in self._reported_air if self._cell_is_loaded(cell)}
        self._reported_visual_air = {cell for cell in self._reported_visual_air if self._cell_is_loaded(cell)}
        self._build_vision_geometry()

    def _prune_reported_air(self, body_position):
        protected = {}
        def keep(cell):
            section = tuple(value//16 for value in cell)
            if section not in protected:
                squared = 0.
                for part, center in zip(section, body_position):
                    minimum, maximum = part*16, (part+1)*16
                    delta = minimum-center if center < minimum else center-maximum if center > maximum else 0.
                    squared += delta*delta
                protected[section] = squared <= 32**2
            return protected[section]
        self._reported_air = {cell for cell in self._reported_air if keep(cell)}
        self._reported_visual_air.intersection_update(self._reported_air)

    def notify_block_changed(self, position: tuple[int, int, int]) -> None:
        position = tuple(int(v) for v in position)
        self._reported_air.discard(position)
        self._reported_visual_air.discard(position)
        self._last_air_statuses.pop(position, None)
        self._last_visibility_key = None
        self._build_vision_geometry()

    @staticmethod
    def _yaw_offset(cell, eye, yaw):
        dx, dz = cell[0]+.5-eye[0], cell[2]+.5-eye[2]
        if dx == 0. and dz == 0.:
            return 0.
        offset = math.degrees(math.atan2(-dx, dz))-yaw
        return offset-360.*math.floor((offset+180.)/360.)

    @staticmethod
    def _automatic_priority(cell, eye, yaw):
        angle = math.floor(abs(NativeVisionBackend._yaw_offset(cell, eye, yaw)))
        distance = sum(max(cell[i]-eye[i], eye[i]-cell[i]-1, 0.)**2 for i in range(3))
        return angle, distance, *cell

    @staticmethod
    def _turn_phase(previous, yaw, pitch):
        if previous is None:
            return 'first'
        angle = max(abs((yaw-previous[0]+180.)%360.-180.), abs(pitch-previous[1]))
        return 'steady' if angle <= 1. else 'normal_turn' if angle <= 36.0001 else 'sharp_turn'

    @staticmethod
    def _air_candidates(eye, yaw_degrees, pitch_degrees):
        # Include every cell intersecting the 16-block ball. Only the native
        # effective-exposure test decides visibility, range and occlusion.
        positions = np.indices((35, 35, 35), dtype=np.int32).reshape(3, -1).T
        positions += np.floor(eye).astype(np.int32) - 17
        relative = positions.astype(np.float64) - eye
        nearest = np.maximum(np.maximum(relative, -relative - 1), 0)
        keep = np.sum(nearest * nearest, axis=1) <= 256
        yaw, pitch = math.radians(yaw_degrees), math.radians(pitch_degrees)
        forward = np.asarray((-math.sin(yaw) * math.cos(pitch), -math.sin(pitch),
                              math.cos(yaw) * math.cos(pitch)))
        right = np.asarray((math.cos(yaw), 0., math.sin(yaw)))
        up = np.asarray((-math.sin(yaw) * math.sin(pitch), math.cos(pitch),
                         math.cos(yaw) * math.sin(pitch)))
        centers = relative + .5
        planes = (forward, *(math.sqrt(3)*forward+side for side in (right, -right, up, -up)))
        for normal in planes:
            keep &= centers @ normal + .5 * np.sum(np.abs(normal)) >= -1e-12
        return [tuple(int(value) for value in row) for row in positions[keep]]

    def _a1_reachable(self, candidates, eye):
        domain = set(candidates)
        blocked = {cell for cell, geometry in self._vision_geometry.items()
                   if cell in domain and _opaque(geometry.material_key) and
                   (geometry.collision_kind == "full_cube" or
                    tuple(box.as_tuple() for box in geometry.boxes) == ((0, 0, 0, 1, 1, 1),))}
        seed = tuple(math.floor(value) for value in eye)
        reachable = {seed}
        pending = deque((seed,))
        while pending:
            x, y, z = pending.popleft()
            for dx, dy, dz in _NEIGHBORS_26:
                cell = (x+dx, y+dy, z+dz)
                if cell in domain and cell not in blocked and cell not in reachable:
                    reachable.add(cell)
                    pending.append(cell)
        return reachable

    def _build_truth(self):
        super()._build_truth()
        self._build_vision_geometry()

    def _build_vision_geometry(self):
        if not hasattr(self, "_vision_cache"):
            self._vision_cache = Cache()
        try:
            self._vision_geometry = {
                cell: self.scene.geometry(block) for cell, block in self.scene.solids.items()
                if self._cell_is_loaded(cell)
            }
            records = []
            for cell, geometry in self._vision_geometry.items():
                if geometry.collision_kind != "empty":
                    records.append((cell, geometry, _opaque(geometry.material_key)))
                elif (outline := EMPTY_COLLISION_OUTLINES.get(geometry.material_key)) is not None:
                    shape = BlockGeometry(geometry.material_key, "boxes", (outline,))
                    # Visible plant outlines do not turn into solid collision or opaque cubes.
                    records.append((cell, shape, geometry.material_key == "minecraft:snow"))
            self.culled_blocks = 0
            if len(records) > 25000 or sum(len(g.world_boxes(cell)) for cell, g, _ in records) > 100000:
                full = {cell for cell, g, opaque in records if opaque and
                        (g.collision_kind == "full_cube" or
                         tuple(box.as_tuple() for box in g.boxes) == ((0, 0, 0, 1, 1, 1),))}
                selected = [(cell, g, opaque) for cell, g, opaque in records
                            if not (cell in full and all(
                                tuple(cell[i] + offset[i] for i in range(3)) in full
                                for offset in _FACES))]
                self.culled_blocks = len(records) - len(selected)
                records = selected
            self._vision_cells = tuple(cell for cell, _, _ in records)
            self._vision_positions = np.asarray(self._vision_cells, dtype=np.float64).reshape(-1, 3)
            data = dict(boxes=[], owners=[], centers=[], opaque=[])
            for index, (cell, geometry, opaque) in enumerate(records):
                data["centers"].append(tuple(v + .5 for v in cell))
                data["opaque"].append(int(opaque))
                for box in geometry.world_boxes(cell):
                    data["boxes"].append(box.as_tuple())
                    data["owners"].append(index)
            self._vision_cache.update(data)
            self._vision_revision += 1
        except BaseException:
            self._vision_cache.close()
            raise

    def _contacts(self, body):
        expanded = tuple(body[i] + (-.05 if i < 3 else .05) for i in range(6))
        contacts = set()
        for x in range(math.floor(expanded[0]), math.floor(expanded[3]) + 1):
            for y in range(math.floor(expanded[1]), math.floor(expanded[4]) + 1):
                for z in range(math.floor(expanded[2]), math.floor(expanded[5]) + 1):
                    cell = (x, y, z)
                    if not self._cell_is_loaded(cell):
                        continue
                    occupied = _intersects((x, y, z, x + 1, y + 1, z + 1), body)
                    geometry = self._vision_geometry.get(cell)
                    collision = geometry is not None and any(
                        _intersects(box.as_tuple(), expanded) for box in geometry.world_boxes(cell))
                    # Scene models fluids as full cells, so their contact shape is
                    # also covered by the cell intersection above. No fluid-height
                    # states are represented by Scene.
                    if occupied or collision:
                        contacts.add(cell)
        if len(contacts) > 512:
            raise ValueError("contact budget exceeded")
        return contacts

    def sense(self, position, eye_height, yaw_degrees, pitch_degrees,
              requested_cells=(), body_box=None):
        """Replay an explicit observed pose without advancing simulation physics.

        body_box is the recorded world-space six-coordinate bounding box when
        available. Standard standing/crouching dimensions are the fallback.
        """
        x, y, z = position
        eye = (x, y + eye_height, z)
        if body_box is None:
            height = 1.5 if eye_height < 1.5 else 1.8
            body_box = (x - .3, y, z - .3, x + .3, y + height, z + .3)
        elif hasattr(body_box, "as_tuple"):
            body_box = body_box.as_tuple()
        requested = sorted(set(tuple(p) for p in requested_cells))
        unavailable = [cell for cell in requested if not self._cell_is_loaded(cell)]
        requested = [cell for cell in requested if self._cell_is_loaded(cell)]
        nearest = np.maximum(np.maximum(self._vision_positions - eye,
                                       np.asarray(eye) - self._vision_positions - 1), 0)
        query = np.sum(nearest * nearest, axis=1) <= 256
        positions = requested
        candidate_count = 0
        cache_hit_count = 0
        a1_python_ns = a1_domain_count = a1_reachable_count = a1_removed_count = 0
        if self.full_view_air:
            if self._reported_visual_air_session != self.episode:
                self._reported_visual_air.clear()
                self._reported_air.clear()
                self._last_visibility_key = None
                self._last_air_statuses.clear()
                self._has_automatic_frame = False
                self._last_view_angles = None
                self._reported_visual_air_session = self.episode
            self._prune_reported_air(position)
            a1_start = time.perf_counter_ns()
            domain = self._air_candidates(eye, yaw_degrees, pitch_degrees)
            reachable = self._a1_reachable(domain, eye)
            a1_domain_count = len(domain)
            candidates = [cell for cell in domain if self._cell_is_loaded(cell)]
            candidate_count = len(candidates)
            candidates = [cell for cell in candidates if cell in reachable]
            a1_reachable_count = len(candidates)
            a1_removed_count = candidate_count-a1_reachable_count
            a1_python_ns = time.perf_counter_ns()-a1_start
            requested_set = set(requested)
            automatic = [cell for cell in candidates if cell not in requested_set]
            cache_hit_count = sum(cell in self._reported_air for cell in automatic)
            automatic = sorted((cell for cell in automatic if cell not in self._reported_air),
                               key=lambda cell: self._automatic_priority(cell, eye, yaw_degrees))
            positions = requested + automatic
        else:
            automatic = []
        first_automatic_frame = not self._has_automatic_frame and bool(automatic)
        frame_budget = -1 if first_automatic_frame else self.automatic_air_budget
        frame_phase = ('first' if first_automatic_frame else
                       self._turn_phase(self._last_view_angles, yaw_degrees, pitch_degrees))
        if not candidate_count:
            frame_phase = 'unloaded' if self.full_view_air else 'disabled'
        else:
            self._last_view_angles = (yaw_degrees, pitch_degrees)
        visibility_key = (eye, yaw_degrees, pitch_degrees, tuple(body_box), self._vision_revision)
        reused = visibility_key == self._last_visibility_key
        if not reused:
            self._last_air_statuses = {}
        remaining = [cell for cell in automatic if cell not in self._last_air_statuses]
        submitted = requested + remaining
        native_air_ns = native_total_ns = native_ns = native_calls = 0
        air_stats = np.zeros(8, dtype=np.int64)
        if submitted or (not reused and len(self._vision_cells)):
            native_start = time.perf_counter_ns()
            visible, air, times, _ = self._vision_cache.frame_pose_air(
                [*eye, -yaw_degrees, pitch_degrees], submitted, query=query,
                explicit_count=len(requested), automatic_budget=frame_budget)
            native_ns = time.perf_counter_ns()-native_start
            native_air_ns = round(float(times[2])*1_000_000)
            native_total_ns = round(float(np.sum(times))*1_000_000)
            native_calls = 1
            air_stats = self._vision_cache.last_air_stats
            for cell, code in zip(submitted, air):
                if code != 5:
                    self._last_air_statuses[cell] = int(code)
            self._last_surface_visible = visible
            if first_automatic_frame:
                self._has_automatic_frame = True
        elif not reused:
            self._last_surface_visible = np.zeros(len(self._vision_cells), dtype=np.uint8)
        self._last_visibility_key = visibility_key
        visible = self._last_surface_visible
        self.deferred_air_positions = tuple(cell for cell in automatic if cell not in self._last_air_statuses)
        sources = {self._vision_cells[i]: {"surface_depth"}
                   for i, value in enumerate(visible) if value}
        for cell in self._contacts(body_box):
            sources.setdefault(cell, set()).add("body_contact")
        if self.full_view_air:
            self._reported_air.difference_update(sources)
            self._reported_visual_air.difference_update(sources)
        air_results = [dict(position=list(cell), status='unavailable',
                            observer_distance_blocks=None, lower_region_visible=None) for cell in unavailable]
        delta_air_count = 0
        visible_air = set()
        automatic_air = []
        reported_air = set()
        for index, cell in enumerate(positions):
            if cell in sources:
                continue
            code = self._last_air_statuses.get(cell)
            if code is None:
                continue
            status = {0: "occluded", 1: "visible_air", 2: "outside_view",
                      3: "out_of_range", 4: "visible_air"}[int(code)]
            distance = None
            lower = None
            if status == "visible_air":
                visible_air.add(cell)
                if self.full_view_air and index >= len(requested):
                    if cell in self._reported_visual_air:
                        continue
                    delta_air_count += 1
                    automatic_air.append(cell)
                    reported_air.add(cell)
                    continue
                delta = [max(cell[i] - eye[i], eye[i] - cell[i] - 1, 0.) for i in range(3)]
                distance = math.sqrt(sum(v * v for v in delta))
                lower = bool(code == 4)
                sources[cell] = {"air_query"}
                reported_air.add(cell)
            elif index >= len(requested):
                continue
            air_results.append(dict(position=list(cell), status=status,
                                    observer_distance_blocks=distance,
                                    lower_region_visible=lower))
        if self.full_view_air:
            self._reported_air.update(reported_air)
            self._reported_visual_air = visible_air
            air_results.sort(key=lambda result: result["position"])
            origin = tuple(math.floor(value) for value in position)
            self.visible_air_cells = VisibleAirCellsV3(origin, tuple(sorted(
                tuple(cell[axis] - origin[axis] for axis in range(3)) for cell in automatic_air)))
        else:
            self.visible_air_cells = None
        self.full_view_air_stats = dict(candidate_count=candidate_count,
            a1_input_count=candidate_count, a1_reachable_count=a1_reachable_count,
            a1_removed_count=a1_removed_count, a1_domain_count=a1_domain_count,
            a1_python_ns=a1_python_ns,
            submitted_candidate_count=len(submitted),
            delta_air_count=delta_air_count, native_ns=native_ns,
            native_air_ns=native_air_ns, native_calls=native_calls,
            native_total_ns=native_total_ns,
            cache_hit_count=cache_hit_count, reported_air_cache_count=len(self._reported_air),
            visibility_reused=reused, frame_phase=frame_phase,
            completion_pending=bool(self.deferred_air_positions),
            air_limit_hit=bool(air_stats[2]), air_deferred_count=int(air_stats[2]),
            air_preoccluded_count=int(air_stats[0]), air_exact_count=int(air_stats[1]),
            air_real_surface_excluded_count=int(air_stats[3]),
            air_precheck_build_ns=int(air_stats[4]), air_precheck_query_ns=int(air_stats[5]),
            air_exact_auto_ns=int(air_stats[6]), air_explicit_ns=int(air_stats[7]),
            air_first_frame_unlimited=first_automatic_frame, air_automatic_budget=frame_budget)
        blocks = []
        for cell, source in sorted(sources.items()):
            geometry = self._vision_geometry.get(cell) if source != {"air_query"} else None
            if geometry is None:
                blocks.append(observed_block(cell, "minecraft:air", kind="empty",
                                             sources=tuple(sorted(source))))
            else:
                blocks.append(observed_block(
                    cell, geometry.material_key, kind=geometry.collision_kind,
                    boxes=tuple(box.as_tuple() for box in geometry.boxes),
                    sources=tuple(sorted(source))))
        return blocks, air_results

    def _observe_blocks_and_air(self, air_positions):
        state = self.state
        return self.sense(state.position, self._eye()[1] - state.position[1],
                          math.degrees(state.yaw_radians), math.degrees(state.pitch_radians),
                          air_positions, state.body_box)

    def close(self):
        try:
            cache = getattr(self, "_vision_cache", None)
            if cache is not None:
                cache.close()
        finally:
            super().close()

    def __del__(self):
        cache = getattr(self, "_vision_cache", None)
        if cache is not None:
            cache.close()
