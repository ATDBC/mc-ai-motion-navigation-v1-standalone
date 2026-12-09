"""T190c added fixtures. Truth is used only by the test fixture and solvability check."""
import math, random
from collections import deque
from tests.sim.backend import Scene
NEW_NAMES=['scatter-5-s1','scatter-5-s2','scatter-5-s3','scatter-15-s1','long-wall','u-trap']
def build(name):
    walls=set(); start=(1.5,64.,1.5); goal=(62.5,64.,62.5)
    if name.startswith('scatter'):
        _,percent,seed=name.split('-'); rng=random.Random(int(seed[1:]))
        cells=[(x,z) for x in range(64) for z in range(64) if (x,z) not in {(1,1),(62,62)}]
        walls=set(rng.sample(cells,round(4096*int(percent)/100)))
        # Redraw, rather than carving a privileged straight path.
        while not connected(walls,start,goal): walls=set(rng.sample(cells,round(4096*int(percent)/100)))
    elif name=='long-wall':
        start=(1.5,64.,1.5); goal=(62.5,64.,62.5)
        walls={(32,z) for z in range(6,66)} # closes the simulator floor halo too; only the remote north opening remains
    elif name=='u-trap':
        start=(31.5,64.,25.5); goal=(31.5,64.,43.5)
        walls={(x,38) for x in range(20,44)}|{(x,z) for x in (20,43) for z in range(12,39)}
    else: raise KeyError(name)
    solids={(x,63,z):'minecraft:stone' for x in range(64) for z in range(64)}
    solids.update({(x,y,z):'minecraft:stone' for x,z in walls for y in range(64,67)})
    return Scene(solids,((0,63),(63,70),(0,63))),start,goal,0.
def connected(walls,start,goal):
    a=(math.floor(start[0]),math.floor(start[2]));b=(math.floor(goal[0]),math.floor(goal[2]));seen={a};q=deque([a])
    while q:
        x,z=q.popleft()
        if (x,z)==b:return True
        for p in ((x+1,z),(x-1,z),(x,z+1),(x,z-1)):
            if 0<=p[0]<64 and 0<=p[1]<64 and p not in walls and p not in seen:seen.add(p);q.append(p)
    return False