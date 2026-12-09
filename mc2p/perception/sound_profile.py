"""Meanings and nominal source levels for the D176 sound channel."""
from dataclasses import dataclass
import json
from pathlib import Path
from types import MappingProxyType


@dataclass(frozen=True, slots=True)
class SoundProfile:
    subtitle_key: str
    meaning: str
    species: str | None
    nominal_volume: float
    attenuation_radius: float
    source_events: tuple[str, ...]
    source_trigger: str


_PATH = Path(__file__).resolve().parents[2] / "config/perception/sounds-v1.json"
SOUND_PROFILES = MappingProxyType({
    key: SoundProfile(
        key, entry["meaning"], entry.get("species"), entry["nominal_volume"],
        entry["attenuation_radius"], tuple(entry["source"]["events"]), entry["source"]["trigger"],
    )
    for key, entry in json.loads(_PATH.read_text(encoding="utf-8"))["sounds"].items()
})
