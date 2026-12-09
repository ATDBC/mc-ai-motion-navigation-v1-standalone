"""Known-world exploration fixtures independent of a search implementation."""
from mc2p.motion_nav.ground_navigation import WalkReachGoal
from mc2p.motion_nav.runtime_adapter import BodyState
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, ObservationStamp, WorldKnowledge, WorldSessionId

STONE = BlockGeometry.full_cube('minecraft:grass_block')


class Fixture:
    def __init__(self, columns):
        self.session = WorldSessionId('walk-reach')
        self.world = WorldKnowledge(self.session)
        self.sequence = 0
        self.columns(columns)

    def stamp(self):
        self.sequence += 1
        return ObservationStamp(self.session, self.sequence, self.sequence,
                                'clock', self.sequence * 50_000_000)

    def columns(self, columns):
        columns = tuple(columns)
        stamp = self.stamp()
        self.world.confirm_air(stamp, tuple((x, y, z) for x, z in columns
                                           for y in range(-2, 5)))
        self.world.observe_blocks(stamp, {(x, y, z): STONE for x, z in columns
                                          for y in (-1, 0)})

    def air(self, *positions):
        self.world.confirm_air(self.stamp(), positions)

    def blocks(self, blocks):
        self.world.observe_blocks(self.stamp(), blocks)

    def unknown(self, *positions):
        self.world.invalidate(self.stamp(), positions)

    def body(self, x=.5, y=1., z=.5, **kwargs):
        return BodyState(
            self.session, self.sequence, self.stamp(), (x, y, z), (0., 0., 0.),
            0., 0., 'standing', Aabb(x-.3, y, z-.3, x+.3, y+1.8, z+.3),
            True, False, True, **kwargs,
        )


def goal(x=7.5, y=1., z=.5):
    return WalkReachGoal((x, y, z), Aabb(x-.1, y-.1, z-.1, x+.1, y+.1, z+.1))


