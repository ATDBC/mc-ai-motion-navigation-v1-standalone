"""Deterministic delivery of real plans, and a flat-world session driver.

Call ``begin_propose`` exactly once before each session ``propose``. A job
submitted at tick T with delay N becomes visible at tick T + N. Polling twice
in one control tick never advances the clock. Delays are consumed per accepted
submission; later submissions use ``default_delay``.
"""
from dataclasses import dataclass, replace
import math
from pathlib import Path

from mc2p.contracts.action_receipt import ClientInputApplicationV1
from mc2p.contracts.action_v1 import ActionSnapshotV1, MovementV1
from mc2p.contracts.observation import Vec3V0
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.planner_worker import _PlanningJob, _execute_job
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.online_motion import InputApplicationLedger, MotionTickPhase, StateAnchor, project_movement_command
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.runtime_adapter import TEST_ORACLE
from mc2p.motion_nav.world_model import Aabb, BlockGeometry
from tests.motion_nav.test_b10_online_motion import state as physics_state
from tests.motion_nav.test_navigation_session import _source
from tests.observation_v3_fixtures import valid_snapshot_v3


@dataclass(frozen=True)
class DelayedJob:
    request: object
    submitted_tick: int
    ready_tick: int
    candidate: object


class DelayedPlanner:
    def __init__(self, delays=(), *, default_delay=0):
        delays = tuple(delays)
        if any(type(n) is not int or n < 0 for n in (*delays, default_delay)):
            raise ValueError("planner delays must be nonnegative tick counts")
        self.delays = tuple(delays)
        self.default_delay = default_delay
        self.tick = -1
        self.jobs = []
        self.submissions = []
        self.deliveries = []
        self.closed = False

    def begin_propose(self):
        self.tick += 1

    def submit_surface_snapshot(self, snapshot, ground_profile, action_profiles,
                                request, *, ground_mode_profile=None):
        index = len(self.submissions)
        delay = self.delays[index] if index < len(self.delays) else self.default_delay
        candidate = _execute_job(_PlanningJob(
            snapshot, ground_profile, ground_mode_profile, action_profiles, request))
        job = DelayedJob(request, self.tick, self.tick + delay, candidate)
        self.jobs.append(job)
        self.submissions.append(job)
        return True

    def poll_available(self):
        ready = tuple(job for job in self.jobs if job.ready_tick <= self.tick)
        self.jobs[:] = [job for job in self.jobs if job.ready_tick > self.tick]
        self.deliveries.extend((self.tick, job) for job in ready)
        return tuple(job.candidate for job in ready)

    def poll_latest(self):
        ready = self.poll_available()
        return ready[-1] if ready else None

    def is_alive(self):
        return not self.closed

    def close(self):
        self.closed = True


class _NoAirMotionWorker:
    """Flat fixtures never need an air solve; fail if that assumption changes."""
    def submit(self, job):
        raise AssertionError("flat session unexpectedly submitted an air motion solve")

    def poll_available(self):
        return ()

    def close(self):
        pass

    def is_alive(self):
        return True


def flat_goal(position, *, radius=.12, maximum_speed=.6):
    x, y, z = position
    return GoalState(Aabb(x-radius, y-.1, z-radius, x+radius, y+.1, z+radius),
        GoalSupport.SOLID, frozenset({MovementMode.WALK, MovementMode.SPRINT}),
        frozenset({"standing"}), maximum_speed)


class FlatSessionDriver:
    """One ingest/propose/selected-input/physics tick; no wall clock or threads.

    ``advance(revisions={tick: goal})`` revises before that tick's propose.
    ``impulse`` changes velocity only; subsequent movement is real 1.21 physics.
    ``rows`` retains proposal, before/after body, selected input and revision.

    This fixture chooses the first intent and forces a one-tick input lease.
    It measures session/physics behavior, not Runtime arbitration or two-tick
    lease handoff; those contracts are covered by the T150b tests.
    """
    def __init__(self, *, delays=(), default_delay=0, sprint=False,
                 position=(.5, 64., .5), keep_active=False, direct_first=False):
        self.planner = DelayedPlanner(delays, default_delay=default_delay)
        self.session = NavigationSession("d148-flat",
            NavigationSessionProfiles.load(Path("config/motion-navigation")),
            planner_worker=self.planner, motion_worker=_NoAirMotionWorker(),
            clock_ns=lambda: 1_000_000_000)
        self.session.bind_source(_source())
        self.ledger = InputApplicationLedger(max_records=512)
        self.sequence = 1
        self.rows = []
        initial = valid_snapshot_v3(sequence=self.sequence)
        current = self.session.ingest(initial)
        self.state = replace(physics_state(), session=current.session,
            position=position, velocity_blocks_per_tick=(0., -.0784000015258789, 0.))
        blocks = {(x, 63, z): BlockGeometry.full_cube("minecraft:stone")
                  for x in range(-24, 24) for z in range(-24, 45)}
        air = tuple((x, y, z) for x in range(-24, 24)
                    for y in range(60, 70) for z in range(-24, 45)
                    if (x, y, z) not in blocks)
        self.frame = self.session._adapter.seed_test_oracle_memory(TEST_ORACLE, blocks, air)
        self.world = PhysicsWorldView(self.frame.world, JAVA_1_21_RULESET)
        if sprint:
            for _ in range(80):
                projected = project_movement_command(self.state, MovementV1(forward=1, sprint=True))
                self.state = step(self.state, projected.tick_input, self.world, JAVA_1_21_RULESET).next_state
            self.state = replace(self.state, position=position, movement_tick_id=0)
        self.keep_active = keep_active
        self.direct_first = direct_first
        self.revision = 1
        self._ingest()

    def _ingest(self):
        self.sequence += 1
        snapshot = valid_snapshot_v3(sequence=self.sequence)
        own = replace(snapshot.self_state.value, position=Vec3V0(*self.state.position),
            velocity=Vec3V0(*self.state.velocity_blocks_per_tick),
            yaw_degrees=math.degrees(self.state.yaw_radians),
            pitch_degrees=math.degrees(self.state.pitch_radians),
            is_on_ground=self.state.on_ground, horizontal_collision=self.state.horizontal_collision,
            vertical_collision=self.state.vertical_collision, is_sprinting=self.state.sprinting,
            is_sneaking=self.state.sneaking, movement_tick_id=self.state.movement_tick_id)
        snapshot = replace(snapshot, self_state=replace(snapshot.self_state, value=own),
            **{name: replace(getattr(snapshot, name), value=getattr(own, name))
               for name in ('position', 'yaw_degrees', 'pitch_degrees', 'is_on_ground',
                            'is_dead', 'health_points', 'food_points')})
        self.frame = self.session.ingest(snapshot)
        self.anchor = StateAnchor(self.frame.session, self.sequence, self.state.movement_tick_id,
            MotionTickPhase.AFTER_MOVEMENT, None, None, JAVA_1_21_RULESET.ruleset_id,
            JAVA_1_21_RULESET.state_schema, "mc2p.input-projection.v1", self.state)

    def start(self, goal):
        self.session.start_goal("target", self.revision, goal, self.frame,
            maximum_planning_seconds=10., reach_policy=(GoalReachPolicy.KEEP_ACTIVE_ON_REACH
                if self.keep_active else GoalReachPolicy.COMPLETE_ON_REACH),
            planning_policy=(GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND
                if self.direct_first else GoalPlanningPolicy.BACKGROUND_PLANNER))

    def revise(self, goal):
        self.revision += 1
        return self.session.update_goal("target", self.revision, goal)

    def impulse(self, velocity):
        self.state = replace(self.state, velocity_blocks_per_tick=velocity)
        self._ingest()

    def tick(self):
        self.planner.begin_propose()
        before = self.state
        proposal = self.session.propose(self.frame, self.anchor, 2_000_000_000,
                                        input_ledger=self.ledger)
        intents = proposal.control_frame.intents if proposal.control_frame else ()
        intent = intents[0].intent if intents else None
        movement = intent.movement if intent else MovementV1()
        look = intent.look if intent else None
        sequence = len(self.rows) + 1
        tick = before.movement_tick_id + 1
        action = ActionSnapshotV1("episode", sequence, self.sequence, 1_000_000,
                                  movement=movement, valid_for_ticks=1)
        self.ledger.submit(self.frame.session, action, requested_first_tick=tick)
        if intent is not None:
            self.session.register_verified_submission(proposal, control_sequence=sequence,
                                                       actual_movement=movement)
        yaw = before.yaw_radians + (math.radians(look.yaw_delta_degrees) if look else 0.)
        projected = project_movement_command(before, movement, movement_yaw_radians=yaw)
        result = step(before, projected.tick_input, self.world, JAVA_1_21_RULESET)
        assert result.next_state is not None, result
        self.state = result.next_state
        self.ledger.observe_sample(ClientInputApplicationV1("mc2p.input-application.v1", tick,
            "episode", sequence, 100+tick, "leased", float(movement.forward),
            float(movement.strafe), movement.jump, movement.sneak, movement.sprint))
        self.rows.append(dict(tick=self.planner.tick, before=before, after=self.state,
            proposal=proposal, movement=movement, revision=self.revision))
        self._ingest()
        return proposal

    def advance(self, ticks, *, revisions=None):
        revisions = {} if revisions is None else revisions
        for _ in range(ticks):
            next_tick = self.planner.tick + 1
            if next_tick in revisions:
                assert self.revise(revisions[next_tick])
            self.tick()

    def close(self):
        self.session.close_resources_only()
