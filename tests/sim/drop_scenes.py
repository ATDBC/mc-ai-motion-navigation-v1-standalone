"""T307's straight drop and wall-foot exploration fixtures."""
DROP_SCENE_NAMES = ('a1', 'a2', 'a3', 'c')


def drop_scenario(name):
    from tests.sim.backend import Scene
    from tests.sim.runner import Scenario

    if name not in DROP_SCENE_NAMES:
        raise ValueError(f'unknown drop scene: {name}')
    lower_y = 62 if name == 'c' else 64 - int(name[-1])
    goal_z = 4.5 if name == 'c' else 9.5
    solids = {
        (x, y, z): 'minecraft:stone'
        for z in range(-3, int(goal_z) + 5)
        for x in range(-2, 3)
        for y in range(55, 64 if z < 4 else lower_y)
    }
    scene = Scene(solids, ((-5, 5), (54, 71), (-6, int(goal_z) + 8)))
    return Scenario(name, scene, (.5, 64., .5), (.5, lower_y, goal_z),
                    yaw_degrees=0., preload_map=False, max_ticks=240)
