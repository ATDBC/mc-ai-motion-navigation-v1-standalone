"""Restricted actor views shared by current navigation and combat code."""
from __future__ import annotations

from dataclasses import dataclass

from mc2p.skills.follow_types import FollowView


@dataclass(frozen=True, slots=True)
class PlaygroundView:
    """Lawful current-state view; the name is retained for API compatibility."""

    base: FollowView
    pose: str | None
    food_points: int | None
    game_mode: str | None
    status_effect_ids: tuple[str, ...]
