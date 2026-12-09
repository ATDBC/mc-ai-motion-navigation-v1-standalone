"""D165 material swaps and vegetation on the ordinary exploration path."""

MATERIAL_SWAPS = {
    "t323-yard-sand": ("yard-64", "minecraft:sand"),
    "t323-scatter-gravel": ("scatter-5-s1", "minecraft:gravel"),
    "t323-dead-end-cobblestone": ("dead-end", "minecraft:cobblestone"),
}
VEGETATION = "t323-vegetation"
VEGETATION_BARE = "t323-vegetation-bare"
MATERIAL_SCENE_NAMES = (*MATERIAL_SWAPS, VEGETATION, VEGETATION_BARE)


def material_swap(scene, replacement):
    from tests.sim.backend import Scene

    return Scene({position: replacement for position in scene.solids}, scene.volume)


def vegetation_scene(*, covered):
    from tests.sim.backend import Scene

    floor = {(x, 63, z): "minecraft:grass_block"
             for x in range(-4, 5) for z in range(35)}
    if covered:
        plants = ("minecraft:short_grass", "minecraft:poppy", "minecraft:torch",
                  "minecraft:tall_grass[half=lower]")
        for row, z in enumerate((8, 13, 18, 23, 28)):
            for x in range(-4, 5):
                plant = plants[(x + row) % len(plants)]
                floor[x, 64, z] = plant
                if plant == "minecraft:tall_grass[half=lower]":
                    floor[x, 65, z] = "minecraft:tall_grass[half=upper]"
    return Scene(floor, ((-4, 4), (63, 68), (0, 34))), (.5, 64., 2.5), (.5, 64., 32.5)


T326_SCENE_NAMES = (
    "t287-half-step", "t326-turn-stone", "t326-turn-ice",
    "t326-pit-safe", "t326-pit-danger",
)


def hidden_material_scene(name):
    """Build the same terrain and starting pose for the gauge and Fabric."""
    from tests.sim.backend import SLAB_ID, Scene

    if name == "t287-half-step":
        from tests.sim.t287_scenes import load_scene

        scene, start, goal, yaw, *_ = load_scene(name)
        return scene, start, goal, yaw

    if name not in T326_SCENE_NAMES:
        raise ValueError(f"Unknown T326 fixture: {name}")

    # An L-shaped runway guarantees a turn. The paired turn scenarios have
    # seven blocks of cross-track room. The three-block pit exit requires a
    # tighter turn, and its straight entry shares both the edge and ice.
    pit = name in {"t326-pit-safe", "t326-pit-danger"}
    half_width = 2 if pit else 3
    turn_start, turn_end = (13, 15) if pit else (14, 20)
    approach = {(x, z) for x in range(-half_width, half_width + 1)
                for z in range(turn_end + 1)}
    exit_lane = {(x, z) for x in range(-6 if pit else -half_width, 15 if pit else 29)
                 for z in range(turn_start, turn_end + 1)}
    ramp_start = 3
    slab_end = 9 if pit else 24
    substrate = "minecraft:stone" if name == "t326-turn-stone" else "minecraft:blue_ice"
    stone = "minecraft:stone"
    slab = f"{SLAB_ID}[type=bottom]"
    solids = {}
    for x, z in approach | exit_lane:
        covered = z >= ramp_start and x < slab_end and (not pit or x >= -half_width)
        solids[x, 63, z] = substrate if covered else stone
        if covered:
            solids[x, 64, z] = slab
    # The paired turns compare coasting on the known deck while its substrate is hidden.
    # The separate half-step scenario exercises the approach from bare stone.
    start, yaw = ((.5, 64., 1.5) if pit else (.5, 64.5, 6.5)), 0.
    if name == "t326-pit-safe":
        start, yaw = (-5.5, 64., 14.5), -90.
    # D161 can synthesize a full-block endpoint while the goal is beyond sight.
    goal = (12.5 if pit else 26.5, 64., (turn_start + turn_end + 1) / 2)
    return Scene(solids, ((-6, 30), (53, 70), (-3, 25))), start, goal, yaw


T327_SCENE_NAMES = (
    "t327-snow-bare", "t327-snow-one", "t327-snow-transitions", "t327-carpet-fence",
)


def thin_snow_scene(name):
    """Build the shared bare control, snow lanes, and known-fence regression."""
    from tests.sim.backend import ISOLATED_OAK_FENCE, Scene

    if name not in T327_SCENE_NAMES:
        raise ValueError(f"Unknown T327 fixture: {name}")

    width, length = range(-5, 6), range(-2, 39)
    solids = {(x, 63, z): "minecraft:dirt" for x in width for z in length}
    snow_bands = {
        "t327-snow-one": ((-2, 38, 1),),
        "t327-snow-transitions": ((5, 12, 2), (13, 20, 4), (21, 28, 5)),
    }
    for first, last, layers in snow_bands.get(name, ()):
        for x in width:
            for z in range(first, last + 1):
                solids[x, 64, z] = f"minecraft:snow[layers={layers}]"

    if name == "t327-carpet-fence":
        # Keep cardinal neighbors below fence height so Fabric places a lone post.
        for x in range(-1, 2):
            for z in range(5, 8):
                del solids[x, 63, z]
                solids[x, 62, z] = "minecraft:dirt"
        solids[0, 63, 6] = ISOLATED_OAK_FENCE
        solids[0, 64, 6] = "minecraft:white_carpet"

    return Scene(solids, ((-5, 5), (57, 69), (-2, 38))), (.5, 64., 1.5), (.5, 64., 36.5), 0.
