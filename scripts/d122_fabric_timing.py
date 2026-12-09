"""Seed the Runtime test oracle map for ordinary known-map Fabric probes."""
from __future__ import annotations

from pathlib import Path
from typing import Mapping

from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter, TEST_ORACLE

ROOT = Path(__file__).resolve().parents[1]


def seed_runtime_known_fixture_map(runtime, known: Mapping):
    """Install fixture truth in Runtime's existing test-only WorldKnowledge owner."""
    adapter = runtime.navigation_observation_adapter
    if type(adapter) is not NavigationObservationAdapter:
        raise ValueError("D126 Runtime has no formal navigation world owner")
    frame = adapter.seed_test_oracle_memory(
        TEST_ORACLE, dict(known["blocks"]), tuple(known["air"]),
    )
    return frame, {
        "source": "test_oracle_fixture_map",
        "world_session": frame.session.value,
        "geometry_revision": frame.world.geometry_revision,
        "block_count": len(known["blocks"]),
        "air_count": len(known["air"]),
        "rows_sha256": known["rows_sha256"],
        "facts_sha256": known["facts_sha256"],
    }
