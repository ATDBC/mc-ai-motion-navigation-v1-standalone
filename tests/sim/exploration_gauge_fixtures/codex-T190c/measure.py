"""T190b measurements. Run from the worktree root; no production monkeypatches."""
from __future__ import annotations
import argparse, concurrent.futures, gzip, hashlib, json, math, statistics, sys, time, traceback
from pathlib import Path
from unittest.mock import patch
ROOT=Path.cwd();OUT=ROOT/'tests/sim/exploration_gauge_fixtures/codex-T190c'
sys.path[:0]=[str(ROOT),str(ROOT/'tests/sim/exploration_gauge_fixtures/codex-T189')]
sys.path.insert(0,str(OUT))
from scenes import NEW_NAMES, build
from variants import install
from experiment import geometry
from control_bridge import planner_factory
from tests.sim.maze_scenes import (long_dead_end_scene,bent_dead_end_scene,open_yard_scene,far_corridor_scene,far_open_scene,sealed_goal_scene,dead_end_scene)
from tests.sim.explore_runner import run_exploration,complete_truth_halo
from tests.sim import runner
from tests.sim.native_vision import NativeVisionBackend
NAMES=['corridor-40','corner','open-30','wall-detour','corner-back',*[f'maze_{i:02}' for i in range(1,7)],'dead-end','yard-40','yard-64','yard-64-side','corridor-100','open-100','long-dead-end-45','bent-dead-end-30','bent-dead-end-60','sealed-goal']
NAMES += NEW_NAMES
def scene_for(name):
    if name in NEW_NAMES:return build(name)
    funcs={'dead-end':dead_end_scene,'yard-40':lambda:open_yard_scene(40),'yard-64':lambda:open_yard_scene(64),'yard-64-side':lambda:open_yard_scene(64,20),'yard-96':lambda:open_yard_scene(96),'corridor-100':lambda:far_corridor_scene(100),'open-100':lambda:far_open_scene(100),'long-dead-end-45':lambda:long_dead_end_scene(45),'bent-dead-end-30':lambda:bent_dead_end_scene(30),'bent-dead-end-60':lambda:bent_dead_end_scene(60),'sealed-goal':sealed_goal_scene}
    if name in funcs:
        scene,start,goal=funcs[name]();return scene,start,goal,0.
    return geometry(name)
def write(path,value):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,ensure_ascii=False,indent=2,default=str)+'\n',encoding='utf-8',newline='\n')
def angle(a,b):
    na,nb=math.hypot(*a),math.hypot(*b)
    return 0. if na==0 or nb==0 else math.degrees(math.acos(max(-1.,min(1.,sum(x*y for x,y in zip(a,b))/(na*nb)))))
def quality(frames,start,arrival,submissions):
    measured=[f for f in frames if arrival is None or f['movement_tick']<=arrival]
    previous=start;steps=[];angles=[];path=[(start[0],start[2])]
    for f in measured:
        p=f['position'];dx,dz=p[0]-previous[0],p[2]-previous[2]
        d=math.hypot(dx,dz);steps.append(d);path.append((p[0],p[2]))
        if d>1e-6:
            heading=math.atan2(-dx,dz);angles.append(abs(math.degrees((f['yaw_radians']-heading+math.pi)%(2*math.pi)-math.pi)))
        previous=p
    first=next((i for i,s in enumerate(steps) if s>=.108),len(steps))
    last=next((i for i in range(len(steps)-1,-1,-1) if steps[i]>=.108),-1)
    inner=steps[first:last+1];slow=[];active=[]
    for i,s in enumerate(inner):
        if s<.108:active.append(measured[first+i]['movement_tick'])
        else:
            if len(active)>=3:slow.append(dict(start=active[0],end=active[-1],ticks=len(active)))
            active=[]
    if len(active)>=3:slow.append(dict(start=active[0],end=active[-1],ticks=len(active)))
    segments=[];anchor=path[0]
    for p in path[1:]:
        if math.dist(anchor,p)>=.5:
            segments.append((p[0]-anchor[0],p[1]-anchor[1]));anchor=p
    moving=sum(d>1e-6 for d in steps)
    return dict(distance=sum(steps),submissions=sum(bool(s.get('accepted')) for s in submissions),submission_attempts=len(submissions),slow_segments=len(slow),slow_ticks=sum(s['ticks'] for s in slow),longest_slow=max((s['ticks'] for s in slow),default=0),slow_windows=slow,reversals=sum(angle(a,b)>120 for a,b in zip(segments,segments[1:])),sprint_fraction=None if not moving else sum(d>.24 for d in steps)/moving,head_walk_angle_median=None if not angles else statistics.median(angles),pitch_over_45_fraction=None if not measured else sum(f['pitch_radians']>math.pi/4 for f in measured)/len(measured),collision_frames=sum(bool(f.get('horizontal_collision')) for f in measured),moving_frames=moving)
def stable_hash(frames,submissions):
    fields=['movement_tick','position','velocity','yaw_radians','pitch_radians','horizontal_collision','s','s_position','s_unknown','session_state','session_reason','goal_revision','exploration_state','exploration_reason','submitted','same_task_continuations']
    value=dict(frames=[{k:r.get(k) for k in fields} for r in frames],submissions=submissions)
    return hashlib.sha256(json.dumps(value,sort_keys=True,default=str,separators=(',',':')).encode()).hexdigest()
def percentiles(values):
    import numpy as np
    return dict(count=len(values),p50_ms=None if not values else float(np.percentile(values,50))/1e6,p95_ms=None if not values else float(np.percentile(values,95))/1e6,p99_ms=None if not values else float(np.percentile(values,99))/1e6,max_ms=None if not values else max(values)/1e6)
def execute(task):
    label,phase,name,delay,rep=task;path=OUT/'measurements'/label/phase;key=f'{name}__d{delay}__r{rep:02}'
    scene,start,goal,yaw=scene_for(name);begin=time.perf_counter()
    try:
        if phase=='known':
            class Halo(NativeVisionBackend):
                def _build_truth(self):super()._build_truth();complete_truth_halo(self)
            base_session=runner.NavigationSession
            class KnownSession(base_session):
                def __init__(self,*args,**kwargs):kwargs['planning_margin_cells']=16;super().__init__(*args,**kwargs)
            tick=[];original=runner.RuntimeNavigationDriver.tick
            def timed(driver,*args,**kwargs):
                t=time.perf_counter_ns()
                try:return original(driver,*args,**kwargs)
                finally:tick.append(time.perf_counter_ns()-t)
            with patch.object(runner,'NavigationSession',KnownSession),patch.object(runner.RuntimeNavigationDriver,'tick',timed):
                result=runner.run(runner.Scenario(name,scene,start,goal,yaw_degrees=yaw,max_ticks=3000,preload_map=True),backend_factory=Halo,planner_factory=planner_factory(0),motion_factory=runner.LatencyMotionWorker)
            trace=result.trace;region=runner._goal(goal).region.as_tuple()
            arrival=next((r['movement_tick'] for r in trace if all(lo<=v<=hi for lo,v,hi in zip(region[:3],r['position'],region[3:])) and math.hypot(r['velocity'][0],r['velocity'][2])*20<=.6),None)
            status='arrived' if arrival is not None else result.outcome;reason=result.reason;submissions=[]
            row=dict(result=status,reason=reason,arrival_tick=arrival,total_ticks=trace[-1]['movement_tick'],same_task_continuations=0,driver_arrival_tick=None,final_position=trace[-1]['position'],timing=dict(tick=percentiles(tick)))
        else:
            budget=int(label.split('@')[1])*1_000_000 if '@' in label else 3_000_000 if phase=='B' else None
            from contextlib import nullcontext
            probe=None
            if phase=='B' and name=='yard-40' and label=='diagnostic':
                sys.path.insert(0,str(OUT))
                from probe_yard_failure import Probe
                probe=Probe()
            with install(label.split('@')[0]) as variant:
                result=run_exploration(scene,start,goal,yaw_degrees=yaw,max_ticks=3000,planner_factory=planner_factory(delay),reach_budget_ns=budget)
            if probe is not None and result.result!='arrived':
                write(path/(key+'__candidate-diagnostics.json'),dict(no_safe_frames=probe.bad_frames,continuation_attempts=probe.continuations))
            trace=result.trace;arrival=result.arrival_tick;submissions=result.submissions
            extras=dict(r_recompute=percentiles(variant.recompute),r_recompute_ns=variant.recompute,r_extra_ms_per_tick=variant.total_extra/max(1,len(trace))/1e6,r_unreachable_heuristic_calls=variant.r_outside,l_frames=variant.l_frames,b_switches=variant.b_switches,p_choices=variant.p_choices)
            row=dict(result=result.result,reason=result.reason,arrival_tick=arrival,total_ticks=result.total_ticks,same_task_continuations=result.same_task_continuations,driver_arrival_tick=result.driver_arrival_tick,final_position=result.final_position,timing={k:percentiles([f[k] for f in trace if k!='advance_ns' or f[k]>0]) for k in ['tick_ns','advance_ns']})
        if phase!='known':row.update(extras)
        row.update(quality(trace,start,arrival,submissions));row.update(name=name,phase=phase,label=label,delay=delay,rep=rep,wall_seconds=time.perf_counter()-begin,submissions_sequence=submissions,behavior_sha256=stable_hash(trace,submissions))
        if phase=='known':row['submissions']=1
        if row['result']=='arrived':row['failure_class']=None
        elif name=='sealed-goal':row['failure_class']='expected_failure';row['classification_basis']='Goal stands inside a complete three-high closed stone room; no legal walk path crosses its walls.'
        elif scene.volume[0][0]<=row['final_position'][0]<=scene.volume[0][1]+1 and scene.volume[2][0]<=row['final_position'][2]<=scene.volume[2][1]+1 and abs(row['final_position'][1]-64)<.1:
            row['failure_class']='true_failure';row['classification_basis']='Fixture has an explicit connected flat walk corridor to goal; body remains supported inside scene, but exploration did not arrive.'
        else:row['failure_class']='undetermined';row['classification_basis']='Body ended outside original floor volume or supported level; cause needs trace inspection.'
        if row['result']!='arrived':
            path.mkdir(parents=True,exist_ok=True)
            with gzip.open(path/(key+'__frames.json.gz'),'wt',encoding='utf-8',newline='\n') as stream:json.dump(trace,stream,ensure_ascii=False,default=str)
        write(path/(key+'__summary.json'),row)
        print(label,phase,key,row['result'],arrival,round(row['distance'],2),row['submissions'],flush=True)
        return row
    except BaseException:
        row=dict(name=name,phase=phase,label=label,delay=delay,rep=rep,result='exception',reason=traceback.format_exc(),failure_class='undetermined',wall_seconds=time.perf_counter()-begin)
        write(path/(key+'__summary.json'),row);print('EXCEPTION',label,phase,key,row['reason'],flush=True);return row

def read(p):return json.loads(p.read_text(encoding='utf-8'))
def main():
    parser=argparse.ArgumentParser();parser.add_argument('phase',choices=['A','B','known','repeat','budget']);parser.add_argument('--labels',nargs='+',default=['V0']);parser.add_argument('--jobs',type=int,default=16);parser.add_argument('--names',nargs='+',default=NAMES);parser.add_argument('--resume',action='store_true');a=parser.parse_args()
    tasks=[]
    # Interleave methods, delay and repetition, rather than running methods in blocks.
    for rep in (range(8) if a.phase in ('B','budget') else range(2) if a.phase=='repeat' else range(1)):
        for n in a.names:
            for d in ([1,5] if a.phase=='B' else [0] if a.phase=='known' else [1]):
                labels=a.labels if a.phase!='budget' else ['V0@1','V0@3','V0@5']
                shift=(rep+a.names.index(n))%len(labels);labels=labels[shift:]+labels[:shift]
                for label in labels:tasks.append((label,'B' if a.phase=='budget' else a.phase,n,d,rep))
    todo=[]
    for t in tasks:
        p=OUT/'measurements'/t[0]/t[1]/f'{t[2]}__d{t[3]}__r{t[4]:02}__summary.json'
        if not (a.resume and p.exists()):todo.append(t)
    print('TASKS',len(tasks),'TODO',len(todo),'JOBS',a.jobs,flush=True)
    if a.jobs==1:
        for t in todo:execute(t)
    elif todo:
        with concurrent.futures.ProcessPoolExecutor(max_workers=a.jobs,max_tasks_per_child=1) as pool:
            for row in pool.map(execute,todo):pass
    write(OUT/f'{a.phase}-batch.json',dict(tasks=tasks,jobs=a.jobs,finished=True))
if __name__=='__main__':main()