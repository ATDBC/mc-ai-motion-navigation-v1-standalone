"""Immutable, spawn-picklable profiles indexed by capability name."""
from collections.abc import Iterator, Mapping
from dataclasses import dataclass

from mc2p.contracts.common import ContractViolation


@dataclass(frozen=True, slots=True, init=False)
class ActionProfiles(Mapping):
    entries: tuple[tuple[str, object | None], ...]

    def __init__(self, profiles=()):
        entries = tuple(profiles.items() if isinstance(profiles, Mapping) else profiles)
        if (any(type(pair) is not tuple or len(pair) != 2
                or type(pair[0]) is not str or not pair[0] for pair in entries)
                or len({pair[0] for pair in entries}) != len(entries)):
            raise ContractViolation('action profiles require unique capability names')
        object.__setattr__(self, 'entries', entries)
        profile_ids = [getattr(profile, 'profile_id', None) for profile in self.all_profiles()]
        declared_ids = [value for value in profile_ids if value is not None]
        if len(declared_ids) != len(set(declared_ids)):
            raise ContractViolation('action profiles require globally unique profile ids')

    def __getitem__(self, kind_name):
        for name, profile in self.entries:
            if name == kind_name:
                return profile
        raise KeyError(kind_name)

    def __iter__(self):
        return (name for name, _ in self.entries)

    def __len__(self):
        return len(self.entries)

    def profiles_for(self, kind_name: str) -> tuple[object, ...]:
        """Return every variant for one capability; missing capabilities are empty.

        Storage and the Mapping interface retain their original shapes for old
        serialized work. Production consumers use these three explicit methods.
        """
        for name, value in self.entries:
            if name == kind_name:
                if value is None:
                    return ()
                return (tuple(profile for profile in value if profile is not None)
                        if type(value) is tuple else (value,))
        return ()

    def all_profiles(self) -> Iterator[object]:
        """Enumerate individual profiles in registration order, omitting None."""
        for _, value in self.entries:
            if value is not None:
                yield from (profile for profile in (
                    value if type(value) is tuple else (value,)) if profile is not None)

    def profile_by_id(self, profile_id: str) -> object | None:
        """Resolve one globally unique id; never choose an arbitrary variant."""
        for profile in self.all_profiles():
            if getattr(profile, 'profile_id', None) == profile_id:
                return profile
        return None
