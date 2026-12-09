"""Process-wide CPython GC policy driven by the actor host."""
from __future__ import annotations

import gc
import time


class GcFreezePolicy:
    """Freeze survivors before control and after each observed gen2 collection."""

    def __init__(self, *, enabled: bool = True, clock_ns=time.perf_counter_ns) -> None:
        self.enabled = enabled
        self._clock_ns = clock_ns
        self._last_gen2: int | None = None
        self._owns_freeze = False
        self._gen2_collections = 0
        self._freeze_calls = 0
        self._begin_collect_ns = 0
        self._total_freeze_ns = 0
        self._max_freeze_ns = 0

    def __enter__(self) -> GcFreezePolicy:
        return self

    def __exit__(self, *_exc) -> None:
        self.finish_control()
        self.unfreeze()

    def begin_control(self) -> None:
        if self.enabled:
            if not self._owns_freeze and gc.get_freeze_count():
                raise RuntimeError("GC freeze policy requires ownership of the permanent generation")
            started = self._clock_ns()
            gc.collect()
            self._begin_collect_ns += self._clock_ns() - started
            self._freeze()
        self._last_gen2 = gc.get_stats()[2]["collections"]

    def after_control_frame(self) -> bool:
        previous = self._last_gen2
        if previous is None:
            return False
        current = gc.get_stats()[2]["collections"]
        self._last_gen2 = current
        if current <= previous:
            return False
        self._gen2_collections += current - previous
        if self.enabled:
            self._freeze()
        return True

    def _freeze(self) -> None:
        started = self._clock_ns()
        gc.freeze()
        self._owns_freeze = True
        elapsed = self._clock_ns() - started
        self._freeze_calls += 1
        self._total_freeze_ns += elapsed
        self._max_freeze_ns = max(self._max_freeze_ns, elapsed)

    def finish_control(self) -> None:
        self._last_gen2 = None

    def unfreeze(self) -> None:
        if self._owns_freeze:
            gc.unfreeze()
            self._owns_freeze = False

    def snapshot_stats(self) -> dict:
        return {
            "enabled": self.enabled,
            "gen2_collections_during_control": self._gen2_collections,
            "freeze_calls": self._freeze_calls,
            "begin_collect_ms": self._begin_collect_ns / 1_000_000,
            "total_freeze_ms": self._total_freeze_ns / 1_000_000,
            "max_freeze_ms": self._max_freeze_ns / 1_000_000,
            "frozen_count": gc.get_freeze_count(),
        }
