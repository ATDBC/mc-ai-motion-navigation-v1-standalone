"""Canonical immutable motion bytes and digests."""
from __future__ import annotations

from dataclasses import fields, is_dataclass
from enum import Enum
import hashlib
import json

from mc2p.contracts.motion_activation import validate_frozen_value


def _canonical(value):
    if isinstance(value, Enum):
        return value.value
    if is_dataclass(value):
        return {field.name: _canonical(getattr(value, field.name)) for field in fields(value)}
    if type(value) is bytes:
        return {"bytes_hex": value.hex()}
    if type(value) is tuple:
        return [_canonical(item) for item in value]
    if type(value) is frozenset:
        return sorted((_canonical(item) for item in value), key=lambda item: json.dumps(item, sort_keys=True))
    return value


def canonical_motion_bytes(value) -> bytes:
    """Canonical immutable motion values, calculated only in the background."""
    validate_frozen_value(value)
    return json.dumps(_canonical(value), sort_keys=True, separators=(",", ":"),
                      allow_nan=False, ensure_ascii=True).encode("utf-8")


def canonical_motion_digest(value) -> str:
    return hashlib.sha256(canonical_motion_bytes(value)).hexdigest()
