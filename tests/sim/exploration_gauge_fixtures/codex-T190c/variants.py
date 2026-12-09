"""One-factor variants, installed only within a measurement worker."""
import inspect, math, textwrap, time
from collections import deque
from contextlib import ExitStack, contextmanager
from dataclasses import replace
from unittest.mock import patch
import mc2p.motion_nav.walk_reach as wr
import mc2p.skills.exploration_driver as ed
from mc2p.motion_nav.world_model import CellKnowledge

ACTIVE=None
class Variant:
    def __init__(self,label):
        self.parts=set(label.split('+')); self.recompute=[]; self.advance_calls=0; self.total_extra=0;self.r_outside=0;self.l_frames=0;self.b_switches=0;self.p_choices=0
    def heuristic(self,reach,node,goal):
        x,_,z=node.position;gx,_,gz=goal.position
        if 'R' in self.parts:
            key=(math.floor(x),math.floor(z))
            if key not in reach._r_dist:
                self.r_outside+=1
                return math.inf
            return reach._r_dist[key]
        if 'M' in self.parts:return abs(x-gx)+abs(z-gz)
        return math.hypot(x-gx,z-gz)
    def candidate_score(self,reach,node,goal,questions):
        h=self.heuristic(reach,node,goal)
        if 'O' not in self.parts:return h
        count=0
        for direction in wr._DIRECTIONS:
            conn=reach._connections.get((node.node_id,direction))
            if conn is not None and any(reach._expander.world.cell(p).knowledge is CellKnowledge.UNKNOWN for p in conn.questions):count+=1
        x,y,z=node.position; gx,_,gz=goal.position; d=math.hypot(gx-x,gz-z)
        blocked=False
        # Exact grid boundary traversal; endpoint at min(8,d). Only observed blocks count.
        if d:
            ux,uz=(gx-x)/d,(gz-z)/d;t=0.;cx,cz=math.floor(x),math.floor(z)
            while t<=min(8.,d)+1e-10:
                for cy in (math.floor(y),math.floor(y)+1):
                    if reach._expander.world.cell((cx,cy,cz)).knowledge is CellKnowledge.BLOCK:blocked=True;break
                if blocked:break
                tx=((cx+1-x)/ux if ux>0 else (cx-x)/ux if ux<0 else math.inf)
                tz=((cz+1-z)/uz if uz>0 else (cz-z)/uz if uz<0 else math.inf)
                t=min(tx,tz)
                if tx<=tz:cx+=1 if ux>0 else -1
                if tz<=tx:cz+=1 if uz>0 else -1
        return h+6*blocked-1.5*min(4,count)
    def reverse(self,reach,world,body,goal):
        if getattr(reach,'_r_version',None)==world.geometry_revision:return
        before=time.perf_counter_ns()
        if not hasattr(reach,'_r_bounds'):
            x,z=map(math.floor,(body.position[0],body.position[2]));gx,gz=map(math.floor,(goal.position[0],goal.position[2]))
            reach._r_bounds=(min(x,gx)-32,max(x,gx)+32,min(z,gz)-32,max(z,gz)+32)
            reach._r_blocked=set(); changes=None
        else:changes=world.changes_since(reach._r_version)
        x0,x1,z0,z1=reach._r_bounds;y=math.floor(body.position[1])
        columns=((x,z) for x in range(x0,x1+1) for z in range(z0,z1+1)) if changes is None else sorted({(p[0],p[2]) for p in changes if y-1<=p[1]<=y+1 and x0<=p[0]<=x1 and z0<=p[2]<=z1})
        for x,z in columns:
            blocked=any(world.cell((x,cy,z)).knowledge is CellKnowledge.BLOCK for cy in (y,y+1)) or world.cell((x,y-1,z)).knowledge is CellKnowledge.AIR
            if blocked:reach._r_blocked.add((x,z))
            else:reach._r_blocked.discard((x,z))
        origin=(math.floor(goal.position[0]),math.floor(goal.position[2]));dist={};q=deque()
        if origin not in reach._r_blocked:dist[origin]=0;q.append(origin)
        blocked=reach._r_blocked
        while q:
            x,z=q.popleft();d=dist[(x,z)]+1
            for p in ((x+1,z),(x-1,z),(x,z+1),(x,z-1)):
                if x0<=p[0]<=x1 and z0<=p[1]<=z1 and p not in blocked and p not in dist:dist[p]=d;q.append(p)
        reach._r_dist=dist;reach._r_version=world.geometry_revision
        elapsed=time.perf_counter_ns()-before;self.recompute.append(elapsed);self.total_extra+=elapsed
    def better(self,driver,frame,view):
        if not ({'B2','B5'} & self.parts):return False
        a,b=driver._current,view.best
        if a not in view.nodes or b not in view.nodes or a==b or not view.best_final:return False
        if driver.navigation.session.planning_in_progress:return False
        threshold=2 if 'B2' in self.parts else 5
        score=lambda n:view.distances[n]+self.candidate_score(driver._reach,view.nodes[n],driver._reach._goal,view.questions.get(n,()))
        yes=score(a)-score(b)>=threshold
        if yes:self.b_switches+=1
        return yes
    def early(self,driver,view):
        if 'P' in self.parts and not view.best_final and view.best is not None:self.p_choices+=1;return True
        return False
    def look(self,driver,cells,original):
        aim=original(driver,cells)
        if not cells or aim is None:return aim
        control=driver.navigation.session._supervisor.incumbent_route
        controller=None if control is None else control.executor._controller
        geometry=getattr(controller,'_geometry',None)
        if geometry is None:return aim
        own=driver.navigation.runtime.observation.self_state.value
        # The current route tangent supplies walking direction, including turns in the route.
        i=controller._segment_index;a,b=geometry.points[i:i+2]
        dx,dz=b.x-a.x,b.z-a.z
        if math.hypot(dx,dz)<1e-8:return aim
        walk=math.atan2(-dx,dz);target=math.atan2(-(aim[0]-own.position.x),aim[2]-own.position.z)
        diff=(target-walk+math.pi)%(2*math.pi)-math.pi
        yaw=walk+math.copysign(max(0.,abs(diff)-math.pi/4),diff)
        distance=math.hypot(aim[0]-own.position.x,aim[2]-own.position.z)
        self.l_frames+=1
        return (own.position.x-math.sin(yaw)*distance,aim[1],own.position.z+math.cos(yaw)*distance)

@contextmanager
def install(label):
    global ACTIVE
    v=ACTIVE=Variant(label)
    original_advance=wr.WalkReach.advance
    with ExitStack() as stack:
        if 'H2' in v.parts or 'H5' in v.parts:stack.enter_context(patch.object(ed,'_HOLD_DISTANCE_BLOCKS',2. if 'H2' in v.parts else 5.))
        if {'M','R','O'} & v.parts:
            # Transform the function in memory; no production file or copied source is written.
            source=textwrap.dedent(inspect.getsource(original_advance))
            source=source.replace('g + self._heuristic(node, search.goal)','g + _variant.candidate_score(self, node, search.goal, questions)')
            # O's maximum reward is 6; the open-heap lower bound must include it.
            if 'O' in v.parts:source=source.replace('f > search.best_key[0]','f - 6.0 > search.best_key[0]')
            namespace=dict(vars(wr),_variant=v);exec(compile(source,'<T190c-score>','exec'),namespace);scored=namespace['advance']
            stack.enter_context(patch.object(wr.WalkReach,'_heuristic',lambda self,node,goal:v.heuristic(self,node,goal)))
        else:scored=original_advance
        def advance(reach,world,body,goal,excluded,budget_ns):
            v.advance_calls+=1
            before=time.perf_counter_ns()
            if 'R' in v.parts:v.reverse(reach,world,body,goal)
            extra=time.perf_counter_ns()-before
            # R and the existing reach query share the caller's time budget.
            budget=None if budget_ns is None else max(0,budget_ns-extra) if 'R' in v.parts else budget_ns
            return scored(reach,world,body,goal,excluded,budget)
        stack.enter_context(patch.object(wr.WalkReach,'advance',advance))
        if 'M' in v.parts:
            source=textwrap.dedent(inspect.getsource(ed.ExplorationDriver._request_air))
            source=source.replace('math.hypot(\n            position[0] - self._goal_position[0], position[2] - self._goal_position[2])','(abs(position[0] - self._goal_position[0]) + abs(position[2] - self._goal_position[2]))')
            namespace=dict(vars(ed));exec(compile(source,'<T190c-air-distance>','exec'),namespace)
            stack.enter_context(patch.object(ed.ExplorationDriver,'_request_air',namespace['_request_air']))
        if {'B2','B5','P'} & v.parts:
            source=textwrap.dedent(inspect.getsource(ed.ExplorationDriver.tick))
            source=source.replace('elif (self._current in view.nodes','elif (not _variant.better(self, frame, view) and self._current in view.nodes')
            source=source.replace('elif view.best_final and view.best is not None:','elif (view.best_final or _variant.early(self, view)) and view.best is not None:')
            namespace=dict(vars(ed),_variant=v);exec(compile(source,'<T190c-selection>','exec'),namespace)
            stack.enter_context(patch.object(ed.ExplorationDriver,'tick',namespace['tick']))
        if 'L' in v.parts:
            look=ed.ExplorationDriver._look_target
            stack.enter_context(patch.object(ed.ExplorationDriver,'_look_target',lambda self,cells:v.look(self,cells,look)))
        yield v