"""Deterministic delayed delivery for exploration behavior simulations."""
from mc2p.motion_nav.exploration_search import (
    ExplorationSearchEngine, ExplorationSearchWorker, _fact_scope, fact_value,
)
from mc2p.motion_nav.world_model import WorldView
from tests.sim.planning_clock import deterministic_planning_clock


class DeterministicExplorationSearchWorker:
    def __init__(self):
        self.engine=ExplorationSearchEngine()
        self.requests=[]
        self.delivery_poll_counts=[]
        self.delivery_ages=[]
        self._movement_tick=None
        self._due_tick=None
        self._delivery_polls=0
        self.closed=False
        self._ready=False
        self._scope=None
        self._task=None
        self._facts={}
        self._engine_facts={}
        self._changed={}
        self._forgotten=set()
        self._session=None
        self._revision=None
        self._reset=False
        self._parts={}
        self._result=None
        self._delay=0

    @property
    def ready(self):return self._ready and not self.closed

    def bind(self,world,task):
        self._task=task
        self._ready=True
        self.observe_world(world)

    _inside=staticmethod(ExplorationSearchWorker._inside)
    _expand_scope=ExplorationSearchWorker._expand_scope
    _add_time=ExplorationSearchWorker._add_time
    observed_facts=ExplorationSearchWorker.observed_facts

    def begin_frame(self, movement_tick):
        self._movement_tick=movement_tick

    def observe_world(self,world,changed_cells=None):
        return ExplorationSearchWorker.observe_world(self,world,changed_cells)

    def submit(self,task,world,changed_cells=None):
        if self.closed or not self.ready or self._result is not None:return False
        self._task=task
        self.observe_world(world,changed_cells)
        facts=dict(world.known_cells(_fact_scope(self._scope)))
        updates={p:f for p,f in facts.items() if p not in self._engine_facts or fact_value(f)!=fact_value(self._engine_facts[p])}
        self.engine.advance_facts(task,updates,set(self._engine_facts)-set(facts))
        snapshot=WorldView.detached(world.session,world.geometry_revision,world.evidence_revision,facts)
        with deterministic_planning_clock():
            self._result=self.engine.search(snapshot,task)
        self._engine_facts=facts
        self._delay=3
        self._due_tick=task.body.movement_tick_id+2 if task.body.movement_tick_id is not None else None
        self._delivery_polls=0
        self.requests.append(task)
        return True

    def poll(self):
        if self._result is None:return None
        self._delivery_polls+=1
        self._delay-=1
        if self._movement_tick is not None and self._due_tick is not None:
            if self._movement_tick < self._due_tick:return None
        elif self._delay>0:return None
        result=self._result;self._result=None
        self.delivery_poll_counts.append(self._delivery_polls)
        if self._movement_tick is not None and self._task.body.movement_tick_id is not None:
            self.delivery_ages.append(self._movement_tick-self._task.body.movement_tick_id)
        return result

    def take_timings(self):
        values,self._parts=self._parts,{}
        return values

    def close(self):
        self.closed=True
        self.release()

    def release(self):
        self._ready=False
        self._result=None
        self._facts.clear()
        self._engine_facts.clear()
        self._changed.clear()
        self._forgotten.clear()
        self._session=None
        self._scope=None
        self._revision=None
        self._task=None
        self._movement_tick=None
        self.engine=ExplorationSearchEngine()
