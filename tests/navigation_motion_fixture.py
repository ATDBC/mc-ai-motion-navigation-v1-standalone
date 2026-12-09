"""Lawful observation fixtures shared by current perception tests."""
from mc2p.skills.navigation_memory import NavigationMemory
from tests.follow_v3_fixtures import follow_snapshot, observed_block

NOW = 100_000_000


def floor_snapshot(sequence=0, now=NOW, *, yaw=0, pitch=30, floors=True, **kwargs):
    position = kwargs.pop('position', (.5, 64, .5))
    blocks = [observed_block((x,63,z)) for x in range(-2,3) for z in range(-3,9)] if floors else []
    return follow_snapshot(sequence=sequence, received=now, position=position, yaw=yaw, pitch=pitch,
                           blocks=blocks, **kwargs)


def history(memory, obs, now=None):
    return memory.observe(obs, now_ns=obs.received_at_monotonic_ns if now is None else now,
                          controller_clock_id='controller-test', scope_id='scope')
