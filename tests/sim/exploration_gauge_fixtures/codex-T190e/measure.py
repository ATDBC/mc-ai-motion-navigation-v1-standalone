"""T190e production measurements; metrics reuse T190c without algorithm patches."""
from __future__ import annotations
import argparse,ast,concurrent.futures,gzip,importlib.util,inspect,json,sys,textwrap,time,traceback
from pathlib import Path
from contextlib import contextmanager
from unittest.mock import patch
ROOT=Path.cwd();OUT=ROOT/'.tmp/codex-T190e';C=ROOT/'tests/sim/exploration_gauge_fixtures/codex-T190c'
sys.path[:0]=[str(ROOT),str(C),str(ROOT/'tests/sim/exploration_gauge_fixtures/codex-T189')]
spec=importlib.util.spec_from_file_location('_metrics_c',C/'measure.py');c=importlib.util.module_from_spec(spec);spec.loader.exec_module(c)
import mc2p.motion_nav.walk_reach as wr
import mc2p.skills.exploration_driver as ed
from tests.sim.maze_scenes import scatter_scene,long_wall_scene,u_trap_scene
B_NAMES=[*[f'maze_{i:02}'for i in range(1,7)],'dead-end','long-dead-end-45','bent-dead-end-30','bent-dead-end-60','yard-40','yard-64','yard-64-side','scatter-5-s1','scatter-5-s2','scatter-5-s3','scatter-15-s1','long-wall','u-trap']
TIMING_NAMES=['maze_02','yard-64','yard-96','long-wall','u-trap','scatter-15-s1','sealed-goal']
def scene_for(name):
    if name.startswith('scatter-'):
        _,percent,seed=name.split('-');return (*scatter_scene(int(percent),int(seed[1:])),0.)
    if name=='long-wall':return (*long_wall_scene(),0.)
    if name=='u-trap':return (*u_trap_scene(),0.)
    return c.scene_for(name)

@contextmanager
def observe():
    events=[];frame=[0];start=[0]
    original=wr.select_optimistic_candidate
    def done(local):
        elapsed=time.perf_counter_ns()-start[0]
        # Only one callback at function exit; no per-expansion profiling.
        events.append(dict(loop_tick=frame[0],selection_ns=elapsed,expanded=local.get('expanded',0),
            heap_remaining=bool(local.get('heap')),geometry_revision=local['world'].geometry_revision,
            selected=str(local.get('selected')) if 'selected'in local else None))
    tree=ast.parse(textwrap.dedent(inspect.getsource(original)));fn=tree.body[0]
    fn.body=[ast.Try(body=fn.body,handlers=[],orelse=[],finalbody=[ast.Expr(value=ast.Call(func=ast.Name(id='_selection_done',ctx=ast.Load()),args=[ast.Call(func=ast.Name(id='locals',ctx=ast.Load()),args=[],keywords=[])],keywords=[]))])]
    ast.fix_missing_locations(tree);namespace=dict(vars(wr),_selection_done=done);exec(compile(tree,'<T190e-exit-observer>','exec'),namespace);observed=namespace[original.__name__]
    def selection(*args,**kwargs):
        start[0]=time.perf_counter_ns();result=observed(*args,**kwargs)
        events[-1].update(selected=None if result is None else str(result),fallback=result is None,
                         limit_hit=result is None and events[-1]['expanded']>=wr.OPTIMISTIC_SELECTION_MAX_EXPANSIONS)
        return result
    original_tick=ed.ExplorationDriver.tick
    def tick(*args,**kwargs):frame[0]+=1;return original_tick(*args,**kwargs)
    with patch.object(wr,'select_optimistic_candidate',selection),patch.object(ed,'select_optimistic_candidate',selection),patch.object(ed.ExplorationDriver,'tick',tick):yield events

def execute(task):
    phase,name,delay,rep=task;folder=OUT/'measurements'/'MSA'/phase;key=f'{name}__d{delay}__r{rep:02}';begin=time.perf_counter();frames=[]
    try:
        scene,start,goal,yaw=scene_for(name);budget=3_000_000 if phase in ('B','timing')else None
        with observe()as events:result=c.run_exploration(scene,start,goal,yaw_degrees=yaw,max_ticks=3000,planner_factory=c.planner_factory(delay),reach_budget_ns=budget)
        frames=result.trace;frame_map={f['loop_tick']:f for f in frames}
        for event in events:
            f=frame_map[event['loop_tick']];event.update(frame_ns=f['tick_ns'],advance_ns=f['advance_ns'],movement_tick=f['movement_tick'])
        row=dict(label='MSA',phase=phase,name=name,delay=delay,rep=rep,reach_budget_ns=budget,result=result.result,reason=result.reason,arrival_tick=result.arrival_tick,total_ticks=result.total_ticks,final_position=result.final_position,driver_arrival_tick=result.driver_arrival_tick,same_task_continuations=result.same_task_continuations,submissions_sequence=result.submissions,behavior_sha256=c.stable_hash(frames,result.submissions),timing={k:c.percentiles([f[k]for f in frames if k!='advance_ns'or f[k]>0])for k in ['tick_ns','advance_ns']},selection_events=events,selection_count=len(events),selection_timing=c.percentiles([e['selection_ns']for e in events]),limit_hits=sum(e['limit_hit']for e in events),fallbacks=sum(e['fallback']for e in events))
        import numpy as np
        counts=[e['expanded']for e in events];row['expansions']={k:float(np.percentile(counts,q))if counts else None for k,q in [('p50',50),('p95',95),('max',100)]}
        row.update(c.quality(frames,start,result.arrival_tick,result.submissions))
        if result.result=='arrived':row['failure_class']=None
        elif name=='sealed-goal':row.update(failure_class='expected_failure',classification_basis='Goal enclosed by complete three-high walls; ordinary flat walk has no solution.')
        elif scene.volume[0][0]<=result.final_position[0]<=scene.volume[0][1]+1 and scene.volume[2][0]<=result.final_position[2]<=scene.volume[2][1]+1 and abs(result.final_position[1]-64)<.1:row.update(failure_class='true_failure',classification_basis='Connected fixture, supported body inside scene; inspect retained trace for cause.')
        else:row.update(failure_class='undetermined',classification_basis='Outside supported fixture region; insufficient evidence without retained trace inspection.')
        if result.result!='arrived':
            folder.mkdir(parents=True,exist_ok=True)
            with gzip.open(folder/(key+'__frames.json.gz'),'wt',encoding='utf-8',newline='\n')as f:json.dump(frames,f,ensure_ascii=False,default=str)
        row['wall_seconds']=time.perf_counter()-begin;c.write(folder/(key+'__summary.json'),row)
        print(phase,key,result.result,result.arrival_tick,round(row['distance'],2),'select',len(events),'limit',row['limit_hits'],flush=True);return row
    except BaseException:
        row=dict(label='MSA',phase=phase,name=name,delay=delay,rep=rep,result='exception',reason=traceback.format_exc(),failure_class='undetermined',wall_seconds=time.perf_counter()-begin)
        c.write(folder/(key+'__summary.json'),row);print(row['reason'],flush=True);return row

def main():
    p=argparse.ArgumentParser();p.add_argument('phase',choices=['A','B','repeat','timing']);p.add_argument('--names',nargs='+');p.add_argument('--jobs',type=int);p.add_argument('--resume',action='store_true');a=p.parse_args()
    names=a.names or(B_NAMES if a.phase=='B'else TIMING_NAMES if a.phase=='timing'else ['maze_02','yard-64']if a.phase=='repeat'else c.NAMES)
    jobs=a.jobs or(8 if a.phase=='B'else 1 if a.phase=='timing'else 16)
    if a.phase=='timing'and jobs!=1:p.error('timing requires jobs=1')
    tasks=[(a.phase,n,d,r)for r in range(8 if a.phase=='B'else 2 if a.phase=='repeat'else 1)for n in names for d in([1,5]if a.phase=='B'else[1])]
    todo=[t for t in tasks if not(a.resume and(OUT/'measurements'/'MSA'/t[0]/f'{t[1]}__d{t[2]}__r{t[3]:02}__summary.json').exists())]
    print('TASKS',len(tasks),'TODO',len(todo),'JOBS',jobs,flush=True)
    if jobs==1:
        for t in todo:execute(t)
    else:
        with concurrent.futures.ProcessPoolExecutor(max_workers=jobs,max_tasks_per_child=1)as pool:
            for row in pool.map(execute,todo):pass
    c.write(OUT/(a.phase+'-batch.json'),dict(tasks=tasks,jobs=jobs,finished=True))
if __name__=='__main__':main()
