"""Single lawful target binding and finite search budget, independent of game/backend access."""
from dataclasses import replace
from mc2p.contracts.observation_v3 import ObservationSnapshotV3
from mc2p.skills.navigation_views import PlaygroundView
from mc2p.skills.local_perception import project_follow_view


def project_playground_view(observation: ObservationSnapshotV3, now_ns: int, clock_id: str) -> PlaygroundView:
    base = project_follow_view(observation,now_ns,clock_id)
    if not base.available: return PlaygroundView(base,None,None,None,())
    own = observation.self_state.value
    unsupported = (own.pose not in {'standing','crouching'} or own.is_swimming or own.is_submerged_in_water
        or own.is_climbing or own.is_fall_flying or own.is_flying or own.is_burning
        or own.game_mode in {'creative','spectator'})
    base = replace(base,own=replace(base.own,unsupported_motion=unsupported))
    return PlaygroundView(base,own.pose,own.food_points,own.game_mode,tuple(e.effect_id for e in own.status_effects))
