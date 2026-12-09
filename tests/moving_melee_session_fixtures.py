"""Real navigation sessions for parent melee lifecycle tests."""
from dataclasses import asdict, is_dataclass, replace
import json
from pathlib import Path
from unittest.mock import patch

from mc2p.contracts.action_v1 import AttackEntityV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.intent_source import ControlFrameProposalV1
from mc2p.contracts.observation_v3 import DamageEventV3

from mc2p.motion_nav.body_control import HandoffDisposition
from mc2p.motion_nav.navigation_session import (
    NavigationSession, NavigationSessionProfiles, NavigationSessionState,
)
from tests.sim.c1_melee_jump import scene_from_commands
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory


# T262: terminal reports follow physical braking and input release evidence.
TERMINAL_RELEASE_MAX_FRAMES = 20
WORLD_CHANGE_RELEASE_MAX_FRAMES = 20


def change_physical_world(test, runtime, backend, navigation, clock):
    """Deliver a persistent new world identity through normal backend frames."""
    observation = backend.observation

    def next_world(**kwargs):
        return replace(observation(**kwargs), source_backend='fixture-next-world')

    changed = patch.object(backend, 'observation', next_world)
    changed.start()
    test.addCleanup(changed.stop)
    deadline = clock[0] + 500_000_000
    return runtime.control_frame(navigation._task(deadline), BehaviorProfileV0(), deadline,
        proposals=(ControlFrameProposalV1(
            observation_request=navigation.observation_request),))


def physical_melee_case(test, *, distance=2.5):
    """Real gauge game/input sampling with controllable attack receipt faults."""
    from mc2p.motion_nav import execution_supervisor, route_body_controller
    from tests.sim.melee_gauge import MeleeGaugeBackend, build_case

    target = patch('tests.sim.melee_gauge.TARGET', (.5, 64., .5 + distance))
    target.start()
    test.addCleanup(target.stop)
    case = build_case('still', target_damage_event_source=None)
    test.addCleanup(case.close)
    configure_session_test_evidence(case.session)
    backend = case.backend
    backend.confirm_hit = True
    backend.operation_reject_reason = None
    backend.reject_reason = None
    backend.scheduled_damage_by_tick = {}
    advance = backend.advance

    def scheduled_damage(*args, **kwargs):
        result = advance(*args, **kwargs)
        damage = backend.scheduled_damage_by_tick.pop(backend.movement_tick, None)
        if damage is not None:
            backend.apply_damage(damage)
            backend.damage_events.append(DamageEventV3(
                1000 + backend.sequence, 100 + backend.sequence,
                True, None, 'minecraft:mob_attack', True, False,
                case.driver._target.track_id, True, False, case.driver._target.track_id))
        return result

    backend.advance = scheduled_damage
    original_response = backend._step_response
    original_attack = backend.apply_attack
    original_admit = backend._client_timing.admit

    def fault_attack(action):
        if backend.operation_reject_reason is not None:
            return dict(status='operation_rejected', reason=backend.operation_reject_reason)
        if not backend.confirm_hit:
            return dict(status='pending_confirmation', reason='entity_attack_dispatched')
        return original_attack(action)

    backend.apply_attack = fault_attack

    def fault_admission(action, tick, now, observation):
        if (isinstance(action.operation, AttackEntityV1)
                and backend.operation_reject_reason is None
                and backend.reject_reason is not None):
            backend._client_timing.reject_admission(action, tick, now, observation)
            backend._timing_rejections[action.request_sequence_id] = backend.reject_reason
            return
        return original_admit(action, tick, now, observation)

    backend._client_timing.admit = fault_admission

    def fault_response(action, observation_request, sample_state, **kwargs):
        if isinstance(action.operation, AttackEntityV1):
            if backend.operation_reject_reason is not None:
                kwargs.update(status='operation_rejected', reason=backend.operation_reject_reason)
            elif backend.reject_reason is not None:
                # Preserve the sampler's actual admission rejection evidence.
                return super(MeleeGaugeBackend, backend)._step_response(
                    action, observation_request, sample_state, **kwargs)
            elif not backend.confirm_hit:
                kwargs.update(status='pending_confirmation', reason='entity_attack_dispatched')
            else:
                return original_response(action, observation_request, sample_state, **kwargs)
            return super(MeleeGaugeBackend, backend)._step_response(
                action, observation_request, sample_state, **kwargs)
        return original_response(action, observation_request, sample_state, **kwargs)

    backend._step_response = fault_response
    frames = []
    latest = dict(release=None, residual=None)
    evaluate = execution_supervisor.evaluate_body_release

    def release_evidence(*args, **kwargs):
        result = evaluate(*args, **kwargs)
        latest['release'] = asdict(result) if is_dataclass(result) else repr(result)
        return result

    residual = NavigationSession.motion_residual

    def residual_evidence(session, *args, **kwargs):
        result = residual(session, *args, **kwargs)
        latest['residual'] = asdict(result) if is_dataclass(result) else repr(result)
        return result

    for owner, name, replacement in (
        (execution_supervisor, 'evaluate_body_release', release_evidence),
        (route_body_controller, 'evaluate_body_release', release_evidence),
        (NavigationSession, 'motion_residual', residual_evidence),
    ):
        probe = patch.object(owner, name, replacement)
        probe.start()
        test.addCleanup(probe.stop)
    tick = case.driver.tick

    def recorded_tick(*args, **kwargs):
        result = None
        try:
            result = tick(*args, **kwargs)
            return result
        finally:
            navigation = case.driver.reach.navigation
            frames.append(dict(sequence=case.runtime.observation.sequence_id,
                tick=backend.movement_tick, report=asdict(case.driver.report),
                target_fact=(None if case.driver._fact is None else asdict(case.driver._fact)),
                target_horizontal_distance=((backend.target[0] - backend.state.position[0]) ** 2
                    + (backend.target[2] - backend.state.position[2]) ** 2) ** .5,
                body=asdict(backend.state),
                strike=(None if case.driver.strike_driver is None
                        else asdict(case.driver.strike_driver.report)),
                reach_mode=case.driver.reach.mode,
                reach_revision=case.driver.reach.revision,
                input=(None if result is None or result.decision is None
                       else asdict(result.decision.action)),
                navigation_state=navigation.state.value, navigation_reason=navigation.reason,
                released=case.driver.reach.released,
                runtime_state=case.runtime.state.value,
                runtime_failure=(None if result is None or result.report.failure is None
                                 else asdict(result.report.failure)),
                runtime_failure_disposition=case.runtime.last_failure_disposition,
                evaluate_body_release=latest['release'], residual=latest['residual']))

    case.driver.tick = recorded_tick

    def save_diagnostics():
        from tests.sim.melee_gauge import _jsonable
        path = Path('.tmp/T262/resume23') / (test._testMethodName + '-frames.json')
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(_jsonable(frames), ensure_ascii=False, indent=2) + '\n',
                        encoding='utf-8', newline='\n')

    test.addCleanup(save_diagnostics)
    return case


def real_melee_session(runtime, clock, *, cancel_steps=0):
    scene = scene_from_commands((
        'fill -12 63 -12 12 63 32 minecraft:stone',
        'fill -12 64 -12 12 68 32 minecraft:air',
    ))
    seed_memory(runtime, scene)
    session = NavigationSession('parent-melee-session',
        NavigationSessionProfiles.load(CONFIG), planner_worker=InlinePlannerWorker(),
        motion_worker=InlineMotionWorker(),
        observation_adapter=runtime.navigation_observation_adapter,
        clock_ns=lambda: clock[0])
    inbox = session._motion_result_inbox
    drain = inbox.drain_once

    def synchronized(worker, sequence):
        inbox.attach_worker(worker)
        if not inbox.wait_for_receiver(timeout=10.):
            raise AssertionError('motion result receiver did not deliver')
        return drain(worker, sequence)

    inbox.drain_once = synchronized
    configure_session_test_evidence(session, cancel_steps=cancel_steps)
    return session


def configure_session_test_evidence(session, *, cancel_steps=0):
    """Delay real release evidence and record conditioned looks in parent tests."""
    # Model delayed body evidence at the real supervisor boundary; all task,
    # route and input state continues through the production session.
    session.cancel_steps = cancel_steps
    evaluate = session._supervisor.evaluate_quiescence

    def delayed_evidence(*args, **kwargs):
        evidence = evaluate(*args, **kwargs)
        if session.report.state in {NavigationSessionState.CANCELLING,
                                    NavigationSessionState.CANCELLED} and session.cancel_steps:
            session.cancel_steps -= 1
            return replace(evidence, disposition=HandoffDisposition.RETAIN,
                           reason='test_body_evidence_pending')
        return evidence

    session._supervisor.evaluate_quiescence = delayed_evidence
    session.conditioned_look_requests = []
    propose = session.propose

    def record_conditioned_look(*args, **kwargs):
        yaw = kwargs.get('conditioned_yaw_delta_degrees')
        if yaw is not None:
            session.conditioned_look_requests.append(
                (yaw, kwargs['conditioned_look_intent_id']))
        return propose(*args, **kwargs)

    session.propose = record_conditioned_look
