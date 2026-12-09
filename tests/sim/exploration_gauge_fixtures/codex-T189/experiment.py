"""T187c passage-first strict-air experiment. No actor access to scene truth."""
from __future__ import annotations
import os
import argparse, concurrent.futures, json, math, sys, time, traceback
from collections import Counter, deque
from dataclasses import replace
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from tests.sim import runner
from tests.sim.runner import Scenario, LatencyMotionWorker, _goal
from tests.sim.backend import Scene, CalculatorBackend
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.maze_scenes import maze_scene
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.world_model import CellKnowledge
from reach_query import query as prototype_query
from metrics_c import enrich
from candidate_probe_c import capture_candidates
from physics_fixture_c import complete_truth_halo
from mc2p.motion_nav.world_model import Aabb
from control_bridge import install_session_wrapper, tick as bridge_tick, planner_factory, step_planner
OUT=Path(__file__).resolve().parent/'measurements'
OUT.mkdir(exist_ok=True)
STONE='minecraft:stone'
NAMES=['corridor-40','corner','open-30','wall-detour','corner-back','maze_01','maze_02']

def geometry(name):
    if name.startswith('maze_'):
        old,start,goal=maze_scene(name);shift=64-start[1]
        scene=Scene({(x,int(y+shift),z):STONE for x,y,z in old.solids},(old.volume[0],(63,int(old.volume[1][1]+shift)),old.volume[2]))
        return scene,(start[0],64.,start[2]),(goal[0],64.,goal[2]),0.
    if name in ('open-30','wall-detour'):
        solids={(x,63,z):STONE for x in range(-20,21) for z in range(-5,41)}
        if name=='wall-detour':
            solids.update({(x,y,12):STONE for x in range(-8,9) for y in range(64,67)})
        return Scene(solids,((-20,20),(63,70),(-5,40))),(.5,64.,.5),(.5,64.,30.5 if name=='open-30' else 24.5),0.
    if name=='corridor-40':
        inside={(x,z) for x in (0,1) for z in range(40)}
        goal=(.5,64.,38.5)
    else:
        inside={(x,z) for x in (0,1) for z in range(20)}|{(x,z) for x in range(22) for z in (18,19)}
        goal=(20.5,64.,18.5)
    walls={(x+dx,z+dz) for x,z in inside for dx,dz in ((1,0),(-1,0),(0,1),(0,-1))} - inside
    # Include corner wall cells as well: the closed boundary of the union.
    walls |= {(x+dx,z+dz) for x,z in inside for dx in (-1,0,1) for dz in (-1,0,1)}-inside
    solids={(x,y,z):STONE for x,z in walls for y in range(64,67)}
    xs=[p[0] for p in inside|walls];zs=[p[1] for p in inside|walls]
    return Scene(solids,((min(xs),max(xs)),(63,70),(min(zs),max(zs)))),(.5,64.,1.5),goal,180. if name=='corner-back' else 0.

def horizontal(a,b):return math.hypot(a[0]-b[0],a[2]-b[2])
def in_goal(position,goal):
    reg=_goal(goal).region
    return all(lo<=v<=hi for lo,v,hi in zip(reg.as_tuple()[:3],position,reg.as_tuple()[3:]))
def observation_goal(position):
    """The whole cell is sufficient for an observation destination."""
    x,y,z=position
    return replace(_goal(position),region=Aabb(x-.5,y-.08,z-.5,x+.5,y+.08,z+.5))
def in_observation_goal(position,target):
    region=observation_goal(target).region.as_tuple()
    return all(lo<=v<=hi for lo,v,hi in zip(region[:3],position,region[3:]))
def stats(values):
    if not values:return dict(p50=None,p95=None,p99=None,max=None)
    import numpy as np
    return dict(p50=float(np.percentile(values,50)),p95=float(np.percentile(values,95)),p99=float(np.percentile(values,99)),max=max(values))
def node_key(n):return str(n)
def known(view,p):return view.cell(tuple(p)).knowledge is not CellKnowledge.UNKNOWN

class HitDict(dict):
    def __init__(self,*args,**kwargs):super().__init__(*args,**kwargs);self.hits=0
    def get(self,key,default=None):
        if key in self:self.hits+=1
        return super().get(key,default)
    def __getitem__(self,key):
        value=super().__getitem__(key);self.hits+=1;return value

def cache_size(reach):
    """Retained graph estimate, deduplicating shared objects; world/profiles excluded."""
    import dataclasses
    seen=set()
    def size(obj):
        if id(obj) in seen:return 0
        seen.add(id(obj));total=sys.getsizeof(obj)
        if isinstance(obj,dict):return total+sum(size(k)+size(v) for k,v in obj.items())
        if isinstance(obj,(tuple,list,set,frozenset)):return total+sum(map(size,obj))
        if dataclasses.is_dataclass(obj):return total+sum(size(getattr(obj,f.name)) for f in dataclasses.fields(obj))
        return total
    expander=getattr(reach,'_expander',None)
    values=[v for k,v in vars(reach).items() if k in ('_connections','_dependents')]
    if expander is not None:
        values.extend(getattr(expander,name,{}) for name in ('columns','column_status','column_dependencies','_column_missing','_column_dependents','edge_cache','nodes'))
    return size(values)
class ExperimentStop(Exception):pass

class Prototype:
    def __init__(self,task,goal):
        self.task=task; self.goal=goal;self.result=None;self.reason=None
        self.current=None;self.current_position=None;self.submitted=None;self.submitted_position=None
        self.last_submit=-100;self.revision=1;self.submissions=[];self.postponed=0
        self.cache=None;self.pending=deque();self.last_version=None;self.queries=[]
        self.excluded={};self.watch={};self.frames=[];self.pre={};self.backend=None
        self.last_observation={};self.history_status={};self.cumulative_sent=Counter()
        self.end_frame=None;self.latest_attempt_revision=1
        self.reach=None;self.reach_view=None;self.advance_records=[];self.connection_ns=[];self.pending_changes=[];self.best_final_ticks=[];self.change_version=None;self.search_version=None
    def observation(self,backend,snapshot,positions):
        results=[dict(position=list(r.position),status=r.status) for r in snapshot.perception.value.air_query_results]
        for r in results:self.history_status[tuple(r['position'])]=dict(r,tick=backend.movement_tick,sequence=backend.sequence)
        observed=[]
        for block in snapshot.perception.value.blocks:
            status='visible_air' if block.collision.kind=='empty' else 'observed_solid'
            if block.position in positions or block.position in self.history_status:
                self.history_status[block.position]=dict(status=status,tick=backend.movement_tick,sequence=backend.sequence)
                observed.append(dict(position=block.position,status=status))
        self.cumulative_sent.update(tuple(p) for p in positions)
        self.last_observation=dict(tick=backend.movement_tick,sequence=backend.sequence,sent=list(positions),answers=results,observed_requested=observed)
    def unknowns(self,view,n):
        if self.cache is None:return ()
        return tuple(p for p in self.cache['frontier'].get(n,()) if not known(view,p))
    def score(self,n):
        return self.cache['distances'][n]+horizontal(self.cache['nodes'][n].position,self.goal)
    def reach_query(self,ctx):
        if self.task['reach']=='prototype':return prototype_query(ctx)
        from mc2p.motion_nav.walk_reach import WalkReach, WalkReachGoal
        from mc2p.motion_nav.movement_transition import MovementMode
        frame=ctx.session._frame
        if self.reach is None:
            profiles=ctx.session.profiles
            mode=None if profiles.ground_modes is None else profiles.ground_modes.require(MovementMode.WALK)
            self.reach=WalkReach(profiles.ground,profiles.action_profiles,mode,ctx.session._task_damage_budget)
            original=self.reach._compute_connection
            def timed(*args,**kwargs):
                begin=time.perf_counter_ns()
                try:return original(*args,**kwargs)
                finally:self.connection_ns.append(time.perf_counter_ns()-begin)
            self.reach._compute_connection=timed
            self.reach._connections=HitDict(self.reach._connections)
            original_start=self.reach._start_search
            def record_start(world,*args,**kwargs):
                value=original_start(world,*args,**kwargs)
                self.search_version=world.geometry_revision
                return value
            self.reach._start_search=record_start
        version=frame.world.geometry_revision
        if version!=self.change_version:
            self.pending_changes.append((ctx.tick,version));self.change_version=version
        before_hits=self.reach._connections.hits
        budget=None if self.task['reach']=='walk' else int(self.task['budget_ms']*1_000_000)
        result=self.reach.advance(frame.world,frame.body,WalkReachGoal(self.goal,_goal(self.goal).region),frozenset(self.excluded) if budget is not None else frozenset(),budget)
        self.reach_view=result
        cache_hits=self.reach._connections.hits-before_hits
        record=dict(tick=ctx.tick,world_version=version,elapsed_ns=result.elapsed_ns,connections_computed=result.connections_computed,cache_hits=cache_hits,search_version=self.search_version,best_final=result.best_final,complete=result.complete,best=node_key(result.best) if result.best is not None else None,goal_node=node_key(result.goal_node) if result.goal_node is not None else None)
        self.advance_records.append(record)
        if result.best_final:
            self.best_final_ticks.extend(dict(change_tick=t,version=v,response_tick=ctx.tick,ticks=ctx.tick-t) for t,v in self.pending_changes if self.search_version is not None and v<=self.search_version)
            self.pending_changes=[(t,v) for t,v in self.pending_changes if self.search_version is None or v>self.search_version]
        return dict(nodes=result.nodes,distances=result.distances,frontier=result.questions,version=version,milliseconds=result.elapsed_ns/1_000_000,blocker_count=sum(map(len,result.questions.values())),truncated=False,start=result.start,start_missing=result.start_missing)
    def control(self,ctx):
        self.backend=ctx.backend
        if ctx.tick%100==0:print('progress',key(self.task),ctx.tick,tuple(round(v,3) for v in ctx.backend.state.position),'nodes',0 if self.cache is None else len(self.cache['nodes']),flush=True)
        step_planner(ctx)
        frame=ctx.session.ingest(ctx.driver.runtime.observation)
        view=frame.world;t=ctx.tick
        if self.task['kind']=='explore':
            version=view.geometry_revision
            if self.task['reach']=='walk-budget' or version!=self.last_version:
                data=self.reach_query(ctx)
                self.queries.append(dict(tick=t,version=version,milliseconds=data['milliseconds'],nodes=len(data['nodes']),blocker_count=data['blocker_count'],truncated=data['truncated'],dropped_count=data.get('dropped_count',0),dropped_attempts=data.get('dropped_attempts',0),unassigned_count=data.get('unassigned_count',0),unassigned_sample=data.get('unassigned_blockers',())[:8],assigned_blocker_counts=data.get('assigned_blocker_counts',{}),walk_only=data.get('walk_only'),offsets=data.get('offsets'),passage_counts=data.get('passage_counts',{}),passage_samples=data.get('passage_samples',[]) ))
                self.pending.append((t+self.task.get('query_delay',self.task['delay']),data));self.last_version=version
            while self.pending and self.pending[0][0]<=t:self.cache=self.pending.popleft()[1]
            desired=None;position=None
            if self.cache is not None:
                for n,signature in list(self.excluded.items()):
                    if any(known(view,p) for p in signature):self.excluded.pop(n);self.watch.pop(n,None)
                for n,watch in list(self.watch.items()):
                    if any(known(view,p) for p in watch[1]):
                        self.watch.pop(n,None)
                    elif t-watch[0]>=10:
                        self.excluded[n]=watch[1];self.watch.pop(n,None)
                reaches=[n for n,node in self.cache['nodes'].items() if math.floor(node.position[0])==math.floor(self.goal[0]) and math.floor(node.position[2])==math.floor(self.goal[2]) and in_goal(node.position,self.goal)]
                if self.task['reach']=='walk-budget':
                    result=self.reach_view
                    if result.goal_node is not None:
                        desired='G';position=self.goal
                    elif self.current in self.cache['nodes'] and self.unknowns(view,self.current) and self.current not in self.excluded:
                        desired=self.current;position=self.cache['nodes'][desired].position
                    elif result.best_final and result.best is not None:
                        desired=result.best;position=self.cache['nodes'][desired].position
                    elif result.complete and result.best is None:
                        self.result='no_frontier';self.reason='complete reach query has no candidate';self.end_frame=dict(decision_tick=t,position=frame.body.position,excluded=[node_key(n) for n in self.excluded],start_missing=list(result.start_missing),nodes=len(result.nodes));raise ExperimentStop()
                    else:
                        desired=self.current;position=self.current_position
                elif reaches:
                    desired='G';position=self.goal
                elif self.current in self.cache['nodes'] and self.unknowns(view,self.current) and self.current not in self.excluded:
                    desired=self.current;position=self.cache['nodes'][desired].position
                else:
                    candidates=[n for n in self.cache['nodes'] if self.unknowns(view,n) and n not in self.excluded]
                    if candidates:
                        desired=min(candidates,key=lambda n:(self.score(n),-self.cache['distances'][n],n));position=self.cache['nodes'][desired].position
                    elif not self.pending:
                        self.result='no_frontier';self.reason='no reachable node with unanswered unknown cells';self.end_frame=dict(decision_tick=t,position=frame.body.position,excluded=[node_key(n) for n in self.excluded],start_missing=list(self.cache.get('start_missing',())),nodes=len(self.cache['nodes']));raise ExperimentStop()
                self.current=desired;self.current_position=position
                if desired not in (None,'G') and in_observation_goal(frame.body.position,position) and desired not in self.watch and desired not in self.excluded:
                    self.watch[desired]=(t,self.unknowns(view,desired))
            request=[];seen=set();cell_scores={}
            if self.cache:
                for n in self.cache['frontier']:
                    score=self.score(n)
                    for p in self.unknowns(view,n):
                        cell_scores[p]=min(score,cell_scores.get(p,math.inf))
                request=sorted(cell_scores,key=lambda p:(cell_scores[p],p));seen=set(request)
            own=ctx.driver.runtime.observation.self_state.value
            eye=(own.position.x,own.position.y+own.eye_height_blocks,own.position.z)
            range_filtered=[p for p in request if math.dist(eye,tuple(v+.5 for v in p))>16.]
            request=[p for p in request if math.dist(eye,tuple(v+.5 for v in p))<=16.]
            if desired is not None and (desired!=self.submitted or position!=self.submitted_position):
                old_unreachable=self.submitted not in (None,'G') and self.submitted not in self.cache['nodes']
                old_reached=self.submitted_position is not None and (in_goal(frame.body.position,self.submitted_position) if self.submitted=='G' else in_observation_goal(frame.body.position,self.submitted_position))
                report=ctx.session.report
                plan_pending=os.environ.get('T189_PLAN_GATE')=='1' and (report.state.value=='planning' or report.reason in ('executing_safe_prefix_during_replan','replacement_plan_still_running'))
                if (t-self.last_submit>=5 and not plan_pending) or old_unreachable or old_reached:
                    self.latest_attempt_revision=self.revision+1
                    goal_state=_goal(position) if desired=='G' else observation_goal(position)
                    accepted=ctx.driver.replace_goal('goal',self.latest_attempt_revision,goal_state,ctx.clock[0])
                    self.submissions.append(dict(tick=t,revision=self.latest_attempt_revision,accepted=accepted,target=node_key(desired),position=position,navigation_revision_after_replace=ctx.session.diagnostics.goal_revision,body_position=frame.body.position,distance=horizontal(frame.body.position,position),is_final_goal=desired=='G',goal_region=goal_state.region.as_tuple()))
                    if accepted:
                        self.revision+=1;self.last_submit=t;self.submitted=desired;self.submitted_position=position
                        ctx.goal_state=goal_state;ctx.goal_position=position
                else:self.postponed+=1
            cells=self.unknowns(view,self.current) if self.current not in (None,'G') else ()
            aim=(tuple(sum(p[i]+.5 for p in cells)/len(cells) for i in range(3)) if cells else self.current_position) if self.task['look']=='on' else None
            self.pre=dict(s=node_key(self.current) if self.current is not None else None,s_position=self.current_position,s_distance=None if self.current_position is None else horizontal(frame.body.position,self.current_position),s_unknown=list(cells),frontier_unknown_count=len(seen),query_version=None if self.cache is None else self.cache['version'],world_version=version,pending_queries=len(self.pending),excluded_count=len(self.excluded),desired_air_count=len(request),range_filtered_count=len(range_filtered),range_filtered_sample=range_filtered[:16],eye_position=eye)
            if self.reach_view is not None:self.pre.update(reach_best_final=self.reach_view.best_final,reach_complete=self.reach_view.complete,reach_best=node_key(self.reach_view.best) if self.reach_view.best is not None else None,reach_start=node_key(self.reach_view.start),cache_hits=self.advance_records[-1]['cache_hits'],connections_computed=self.reach_view.connections_computed)
            extra=bridge_tick(ctx,tuple(request),aim=aim)
        else:
            self.pre=dict(s='G',s_position=self.goal,s_distance=horizontal(frame.body.position,self.goal),s_unknown=[],frontier_unknown_count=0,desired_air_count=0)
            extra=bridge_tick(ctx,(),aim=None)
        self.pre['bridge']=extra
        return ()
    def sink(self,row):
        b=self.backend
        obs=self.last_observation
        r={k:row.get(k) for k in ('movement_tick','loop_tick','position','velocity','yaw_radians','pitch_radians','session_state','session_reason','driver_state','driver_reason','runtime_failure','applied_movement','route_id','action_kind','active_waits','source_bound')}
        r.update(self.pre)
        r['horizontal_collision']=b.state.horizontal_collision
        session=self.ctx_session
        r['navigation_goal_revision']=session.diagnostics.goal_revision
        r['prototype_goal_revision']=self.revision
        r['prototype_latest_submitted_revision']=self.latest_attempt_revision
        r['request_goal_revision']=None if session._request is None else session._request.goal_revision
        r['active_route_goal_revision']=getattr(session._active_route,'goal_revision',None)
        retained=session._supervisor.incumbent_route
        r['incumbent_route_goal_revision']=None if retained is None else retained.route.goal_revision
        r['pending_goal_revision']=None if session._pending_goal is None else session._pending_goal.goal_revision
        r['s_distance']=None if r['s_position'] is None else horizontal(b.state.position,r['s_position'])
        post_view=self.ctx_session._adapter.latest_frame.world
        r['s_known_after']=[p for p in r['s_unknown'] if known(post_view,p)]
        r['s_unknown_after']=[p for p in r['s_unknown'] if not known(post_view,p)]
        r['observation']=obs
        r['report_state']=b and self.ctx_session.report.state.value
        r['report_reason']=str(self.ctx_session.report.reason)
        r['missing_cells']=list(self.ctx_session.report.missing_cells)
        r['s_statuses']=[dict(position=p,**{k:v for k,v in self.history_status.get(tuple(p),dict(status='no_answer',tick=None,sequence=None)).items() if k!='position'}) for p in r['s_unknown']]
        r['missing_statuses']=[dict(position=p,**{k:v for k,v in self.history_status.get(tuple(p),dict(status='no_answer',tick=None,sequence=None)).items() if k!='position'}) for p in r['missing_cells']]
        r['fixed_route_candidates']=self.candidate_probe.take()
        self.frames.append(r)
        speed=math.hypot(b.state.velocity_blocks_per_tick[0],b.state.velocity_blocks_per_tick[2])
        if in_goal(b.state.position,self.goal) and speed<=.6/20:
            self.result='arrived';self.reason='body in G region and horizontal speed <= 0.6 blocks/s';raise ExperimentStop()
        if row['driver_state'] in ('failed','cancelled','stopped','interaction_required','unresolved') or r['report_state'] in ('failed','cancelled','closed'):
            self.result='session_failed';self.reason=r['report_reason'];raise ExperimentStop()
        if row['movement_tick']>=800:
            self.result='timeout';self.reason='800 movement tick limit (undetermined)';raise ExperimentStop()
    def wrapper_control(self,ctx):
        self.ctx_session=ctx.session
        return self.control(ctx)

def analyze(proto,start):
    frames=proto.frames
    previous=start;dist=0.;first=None;angles=[];all_angles=[];stalls=[];active=[]
    for r in frames:
        p=r['position'];d=horizontal(p,previous);dist+=d
        v=math.hypot(r['velocity'][0],r['velocity'][2]);r['horizontal_speed']=v;r['displacement']=d
        if first is None and d>1e-6:first=r['movement_tick']
        if first is not None and r['movement_tick']>first and (proto.result!='arrived' or r['movement_tick']<frames[-1]['movement_tick']):
            if d<.03:active.append(r)
            else:
                if len(active)>=2:stalls.append(active)
                active=[]
        if d>1e-6:
            direction=math.atan2(-(p[0]-previous[0]),p[2]-previous[2])
            angle=abs(math.degrees((r['yaw_radians']-direction+math.pi)%(2*math.pi)-math.pi))
            all_angles.append(angle)
            r['look_move_angle_degrees']=angle
            r['movement_heading_degrees']=math.degrees(direction)
            if d>=.03:angles.append(angle)
        previous=p
    if len(active)>=2:stalls.append(active)
    pauses=[]
    for block in stalls:
        pauses.append(dict(start_tick=block[0]['movement_tick'],end_tick=block[-1]['movement_tick'],ticks=len(block),start_position=block[0]['position'],end_position=block[-1]['position'],start_yaw=math.degrees(block[0]['yaw_radians']),end_yaw=math.degrees(block[-1]['yaw_radians']),states=dict(Counter((r['report_state']+':'+r['report_reason']) for r in block)),s=block[0]['s'],s_position=block[0]['s_position'],s_distance=block[0]['s_distance'],s_unknown_count=len(block[0]['s_unknown']),status_counts=dict(Counter(p['status'] for r in block for p in r['s_statuses'])),frame_ticks=[r['movement_tick'] for r in block],reason_frame_counts=dict(Counter(r['report_reason'] for r in block))))
    arrival=frames[-1]['movement_tick'] if frames and proto.result=='arrived' else None
    return dict(result=proto.result or 'timeout',reason=proto.reason or '800 tick limit (undetermined)',total_ticks=frames[-1]['movement_tick'] if frames else 0,first_movement_tick=first,arrival_tick=arrival,distance=dist,average_speed=None if arrival is None or first is None or arrival==first else dist/((arrival-first)*.05),replace_accepted=sum(r['accepted'] for r in proto.submissions),replace_rejected=sum(not r['accepted'] for r in proto.submissions),replace_postponed=proto.postponed,planning_ticks=sum(r['report_state']=='planning' for r in frames),information_wait_ticks=sum(r['report_state'] in ('needs_information','waiting_information','waiting_for_information') or r['report_state'].startswith('waiting_for_') and 'information' in r['report_state'] for r in frames),collision_frames=sum(r['horizontal_collision'] for r in frames),air_requests=stats([len(r['observation'].get('sent',[])) for r in frames]),query_ms=stats([r['milliseconds'] for r in proto.queries]),max_reachable_nodes=max((r['nodes'] for r in proto.queries),default=0),truncated_queries=sum(bool(r['truncated']) for r in proto.queries),query_count=len(proto.queries),look_move_angle=stats(angles),look_move_angle_all_nonzero=stats(all_angles),stall_count=len(pauses),stall_ticks=sum(r['ticks'] for r in pauses),stalls=pauses,final_position=frames[-1]['position'] if frames else start)

def key(task):return f"{task['name']}__{task['kind']}__{task['backend']}__look-{task['look']}__d{task['delay']}__m{task['margin']}"+('__serial' if task.get('serial') else '')+(f"__q{task['query_delay']}" if 'query_delay' in task else '')
def one(task):
    global OUT
    OUT=Path(__file__).resolve().parent/'measurements'/task['output_label'];OUT.mkdir(parents=True,exist_ok=True)
    if task.get('tracemalloc'):
        import tracemalloc
        tracemalloc.start()
    scene,start,goal,yaw=geometry(task['name']);proto=Prototype(task,goal)
    base=NativeVisionBackend if task['backend']=='native' else CalculatorBackend
    class Recording(base):
        def _build_truth(self):
            super()._build_truth()
            self.fixture_truth_padding=complete_truth_halo(self)
        def observation(self,**kwargs):
            snapshot=super().observation(**kwargs)
            proto.observation(self,snapshot,kwargs.get('air_positions',()))
            return snapshot
    scenario=Scenario(task['name'],scene,start,start if task['kind']=='explore' else goal,yaw_degrees=yaw,max_ticks=800,preload_map=task['kind']=='known')
    begin=time.perf_counter();error=None
    try:
        with install_session_wrapper(task['margin']), capture_candidates() as candidate_probe:
            proto.candidate_probe=candidate_probe
            result=runner.run(scenario,backend_factory=Recording,motion_factory=LatencyMotionWorker,planner_factory=planner_factory(task['delay']),reach_policy=GoalReachPolicy.KEEP_ACTIVE_ON_REACH,control_step=proto.wrapper_control,trace_sink=proto.sink)
    except ExperimentStop:pass
    except BaseException:
        error=traceback.format_exc();proto.result='exception';proto.reason=error.splitlines()[-1]
    reach=proto.cache
    row=dict(task=task,id=key(task),wall_seconds=time.perf_counter()-begin,**analyze(proto,start),submissions=proto.submissions,queries=proto.queries,end_decision=proto.end_frame,last_reach=None if reach is None else dict(version=reach['version'],nodes=len(reach['nodes']),frontier_nodes=len(reach['frontier']),start_missing=reach.get('start_missing',()),unassigned_count=reach.get('unassigned_count',0),unassigned_blockers=reach.get('unassigned_blockers',())[:8],frontier_sample=[dict(node=node_key(n),unknown=cells[:16]) for n,cells in list(reach['frontier'].items())[:8]]))
    row['advance_ms']=stats([r['elapsed_ns']/1_000_000 for r in proto.advance_records])
    row['connections_computed']=stats([r['connections_computed'] for r in proto.advance_records])
    row['connections_computed_counts']=dict(Counter(r['connections_computed'] for r in proto.advance_records))
    row['connection_max_ns']=max(proto.connection_ns,default=None)
    row['best_final_latency_ticks']=stats([r['ticks'] for r in proto.best_final_ticks])
    row['best_final_latencies']=proto.best_final_ticks
    row['best_final_pending']=proto.pending_changes
    row['advance_records']=proto.advance_records
    row['cache_connections']=0 if proto.reach is None else len(proto.reach._connections)
    row['cache_estimate_bytes']=None if proto.reach is None else cache_size(proto.reach)
    if task.get('tracemalloc'):
        row['tracemalloc_current_bytes'],row['tracemalloc_peak_bytes']=tracemalloc.get_traced_memory()
        row['tracemalloc_reach_files_bytes']=sum(s.size for s in tracemalloc.take_snapshot().statistics('filename') if any(p in s.traceback[0].filename for p in ('walk_reach.py','known_map_planner.py')))
        tracemalloc.stop()
    row['fixture_truth_padding']=None if proto.backend is None else proto.backend.fixture_truth_padding
    row['fixed_route_failure_candidates']=proto.candidate_probe.samples
    if error:row['traceback']=error
    row=enrich(row,proto.frames)
    for stall in row['stalls']:stall.pop('frame_ticks',None)
    # T187c retention: successes keep no frames; failures retain only last100.
    frames_path=OUT/(row['id']+'__frames.json')
    if task.get('keep_frames'):
        frames_path.write_text(json.dumps(proto.frames,ensure_ascii=False,separators=(',',':'))+'\n',encoding='utf-8',newline='\n')
    elif row['result']!='arrived':
        frames_path.write_text(json.dumps(proto.frames[-100:],ensure_ascii=False,separators=(',',':'))+'\n',encoding='utf-8',newline='\n')
    elif frames_path.exists():
        frames_path.unlink()
    (OUT/(row['id']+'__summary.json')).write_text(json.dumps(row,ensure_ascii=False,separators=(',',':'))+'\n',encoding='utf-8',newline='\n')
    print(row['id'],row['result'],row['total_ticks'],row['first_movement_tick'],row['stall_count'],flush=True)
    return row

def tasks(names):
    return [dict(name=n,kind='explore',backend='native',look='on',delay=d,margin=1,query_delay=0) for n in names for d in (1,5)]

def main():
    global OUT
    parser=argparse.ArgumentParser()
    parser.add_argument('--jobs',type=int,default=16)
    parser.add_argument('--names',nargs='+',default=NAMES)
    parser.add_argument('--delays',nargs='+',type=int,default=[1,5])
    parser.add_argument('--reach',choices=['prototype','walk','walk-budget'],default='prototype')
    parser.add_argument('--budget-ms',type=float,default=3.)
    parser.add_argument('--keep-frames',action='store_true')
    parser.add_argument('--tracemalloc',action='store_true')
    parser.add_argument('--label')
    args=parser.parse_args()
    if args.reach=='walk-budget' and args.jobs!=1:parser.error('wall-clock budget measurements require --jobs 1')
    if args.tracemalloc and (args.jobs!=1 or len(args.names)!=1 or len(args.delays)!=1):parser.error('tracemalloc requires exactly one serial configuration')
    label=args.label or (args.reach+('-'+str(args.budget_ms).rstrip('0').rstrip('.')+'ms' if args.reach=='walk-budget' else ''))
    todo=[dict(t,reach=args.reach,budget_ms=args.budget_ms,keep_frames=args.keep_frames,tracemalloc=args.tracemalloc,output_label=label) for t in tasks(args.names) if t['delay'] in args.delays]
    begin=time.perf_counter()
    if args.jobs==1:rows=[one(task) for task in todo]
    else:
        with concurrent.futures.ProcessPoolExecutor(max_workers=args.jobs,max_tasks_per_child=1) as pool:rows=list(pool.map(one,todo))
    OUT=Path(__file__).resolve().parent/'measurements'/label;OUT.mkdir(parents=True,exist_ok=True)
    (OUT/'matrix-summary.json').write_text(json.dumps(dict(jobs=args.jobs,wall_seconds=time.perf_counter()-begin,rows=rows),ensure_ascii=False,separators=(',',':'))+'\n',encoding='utf-8',newline='\n')
if __name__=='__main__':main()