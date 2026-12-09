"""The structure ruler must see dispatch hidden behind syntax or aliases."""
import ast
from collections import Counter
import tempfile
from pathlib import Path
import unittest

from scripts.navigation_design_metrics import (
    NON_IMPLEMENTATION_ENUMS,
    TYPED_LIFECYCLE_CLASSIFICATIONS,
    TYPED_PROOF_CLASSIFICATIONS,
    measure,
)


class NavigationDesignMetricsTests(unittest.TestCase):
    def test_hazard_grades_are_facts_but_unknown_hazard_dispatch_remains_visible(self):
        report = self.report({'grades.py': '''
from enum import IntEnum
class HazardGrade(IntEnum):
    SAFE = 0
    LETHAL = 3
class MotionEffect(IntEnum):
    HAZARD = 1
class HazardDispatchGrade(IntEnum):
    FLY = 1
''', 'hazards.py': '''
from .grades import HazardGrade, MotionEffect, HazardDispatchGrade
_SEVERITY = {HazardGrade.SAFE: 0, HazardGrade.LETHAL: 4}
_EFFECTS = {MotionEffect.HAZARD: "contact"}
_UNREVIEWED = {HazardDispatchGrade.FLY: 1}
def assess(grade):
    if grade is HazardGrade.LETHAL: reject()
    if grade is MotionEffect.HAZARD: describe_contact()
    if grade is HazardDispatchGrade.FLY: create_controller()
'''})
        self.assertEqual(report['direct_action_dispatch'], [])
        self.assertEqual(len(report['proxy_implementation_dispatch']), 2)
        self.assertEqual(len(report['unclassified']), 2)
        self.assertEqual({row['classification'] for row in report['unclassified']},
                         {'HazardDispatchGrade'})
        self.assertEqual({row['syntax'] for row in report['unclassified']},
                         {'comparison', 'mapping'})
        self.assertEqual(report['classification_notes']['HazardGrade'],
                         '危险后果等级，不选择动作实现或控制器')
        self.assertEqual(report['classification_notes']['MotionEffect'],
                         '方块运动效果标签，不选择动作实现或控制器')

    def assert_reviewed_registry_value_checks(self, report):
        # The scanner follows the entire registry constructor into its enums.
        # D143 exposes the registered edge set and merge declarations.
        # Review their exact consumers without changing scanner classification.
        expected = [
            # Registered membership replaces the old fixed set of edge types.
            ('known_map_planner.py', 'SurfaceGraph.__post_init__', 'type(edge) not in ACTION_REGISTRY.registered_edge_types'),
            # Existing optional owner/length results.
            ('route_admission.py', 'RouteAdmitter._surface_validation_plan', 'initial_owner is not None'),
            ('route_admission.py', 'ActiveRouteTracker.update', 'terminal_length is not None'),
            # A validation recipe still requires an existing edge.
            ('route_admission.py', 'RouteAdmitter._surface_validation_plan', 'edge is None'),
            # Merge only adjacent edges registered as the same type.
            ('route_admission.py', 'RouteAdmitter._surface_action_route', 'spec.edge_type is not pending_spec.edge_type'),
            # An exact terminal recipe still requires an existing edge.
            ('route_admission.py', 'RouteAdmitter._surface_action_route', 'final_edge is not None'),
            # Variant iteration replaces the old optional single-profile get.
            # Exact edge-id lookups still verify ownership by the capability.
            ('actions/jump_up.py', 'entry_limits',
             'profile not in context.action_profiles.profiles_for(JUMP_UP_SPEC.kind_name)'),
            # Mapping construction checks unique names without choosing behavior.
            ('actions/profiles.py', 'ActionProfiles.__init__',
             'len({pair[0] for pair in entries}) != len(entries)'),
            ('actions/step.py', 'create_controller', 'profile not in profiles'),
            ('actions/step.py', 'entry_limits',
             'profile not in context.action_profiles.profiles_for(STEP_SPEC.kind_name)'),
            # T118 checks whether a common failure already has a typed cause.
            ('motion_coordination.py', 'MotionRouteCoordinator._handle_motion_failure',
             'failure_kind is None'),
            # D164 exposes the missing-world failure separately from stale proof.
            ('motion_coordination.py', 'MotionRouteCoordinator._handle_motion_failure',
             'failure_kind is MotionTerminalFailureKind.NEEDS_WORLD'),
            # T336 checks whether a negative solve used a legal entry state.
            ('motion_coordination.py', 'MotionRouteCoordinator._handle_motion_failure',
             'failure_kind is MotionTerminalFailureKind.NO_SOLUTION'),
            # D147 selects the ground profile for an existing validation recipe.
            # Its registry-derived provenance is not a new action-kind choice.
            ('route_admission.py', 'RouteAdmitter._surface_validation_plan',
             'edge.transition.mode is MovementMode.SPRINT'),
            ('navigation_session.py', 'NavigationSession._evaluate_route_risk', 'type(verdict) is not RouteRiskVerdict'),
            ('navigation_session.py', 'NavigationSession._route_risk_admits',
             'verdict.disposition in { RouteRiskDisposition.ALLOW, RouteRiskDisposition.PREFER_REPLAN, }'),
            ('navigation_session.py', 'NavigationSession._route_risk_execution',
             'verdict.disposition is RouteRiskDisposition.UNSUPPORTED'),
            ('../skills/safe_travel_driver.py', 'SafeTravelDriver._consider_search',
             'order.index(current_risk) > order.index(self._last_risk)'),
            ('../skills/safe_travel_driver.py', 'SafeTravelDriver.prepare_proposals',
             'rank[back_band] <= rank[current_band]'),
            # D161/D169 check enabled capability membership, direct corridor
            # availability, and scope/budget/boundary status without selecting
            # a separate action implementation.
            ('exploration_search.py', 'ExplorationSearchEngine.search',
             'len(specs) != len(task.identity.enabled_actions)'),
            ('exploration_search.py', 'ExplorationSearchEngine.search',
             'candidate.information_need is not None'),
            ('exploration_search.py', 'ExplorationSearchEngine.search',
             'corridor is not None'),
            ('exploration_search.py', 'ExplorationSearchEngine.search',
             'corridor is not None'),
            ('exploration_search.py', 'ExplorationSearchEngine.search',
             'expanded >= remaining'),
            ('exploration_search.py', 'ExplorationSearchEngine.search',
             'candidate.boundary is not None'),
            ('exploration_search.py', 'ExplorationSearchEngine.search',
             '_grow_scope(bounds, axes) != bounds'),
            ('exploration_search.py', 'ExplorationSearchEngine.search',
             'candidate.boundary is None'),
            # D156 reads the mining payload and checks whether any terrain edit is pending.
            ('exploration_search.py', 'ExplorationSearchEngine.search',
             "exploration_stats[-1][0] == 'planned_mining'"),
            ('exploration_search.py', 'ExplorationSearchEngine.search',
             'candidate.planned_placement is None'),
            ('exploration_search.py', 'ExplorationSearchEngine.search',
             'planned_mining is None'),
            # D164 distinguishes strict-leg exclusions from Walk-face exclusions.
            ('exploration_search.py', 'ExplorationSearchEngine.search', "spec.kind_name != 'walk'"),
            ('exploration_search.py', 'ExplorationSearchEngine.search', 'key not in excluded_actions'),
            ('exploration_search.py', 'ExplorationSearchEngine._candidate_geometry', "spec.kind_name == 'walk'"),
            ('known_map_planner.py', 'plan_known_surface_snapshot', 'len(blockers) + len(additions) > 128'),
            # The shared registry identifies strict entries that need room to brake.
            ('flat_sprint.py', '_annotate_sprint_steps',
             'ACTION_REGISTRY.for_edge(type(edges[end])) .body_commitment is BodyCommitment.TRANSITION'),
            ('route_straightening.py', 'strict_landing_prefix_end',
             'spec.body_commitment is not BodyCommitment.TRANSITION'),
            ('route_straightening.py', 'straighten_candidate',
             'ACTION_REGISTRY.for_edge(type(candidate.segments[end])) .body_commitment is BodyCommitment.TRANSITION'),
            # D167 promotes an available low-descent proof to ground traversal.
            ('ground_navigation.py', 'GroundNavigation.prove_mixed_route_advice',
             'descent is not None'),
            # D170 platform candidate passes StandoffHeight.AT_STAND directly.
            ('../skills/stand_policy.py', 'StandPolicy._select',
             'surface_status(platform) != "unavailable"'),
            # T420 attack stand for both approach routes, also AT_STAND; the
            # check only skips an unstandable angle, no action kind is chosen.
            ('../skills/stand_policy.py', 'StandPolicy.attack_approach',
             'stand is not None'),
            # T421 checks for a known stand before sending a goal to Reach.
            ('../skills/moving_melee_driver.py', 'MovingMeleeDriver._advance_cover',
             'attack is None'),
        ]
        expected = Counter(expected)
        # T259 supplies StandoffHeight through a property. The scanner no
        # longer derives enum provenance for the other stand queries and
        # single coverage query; their surface checks live in StandPolicy.
        expected_unknown = Counter()
        expected_dependency_validation = {
            ('route_docking.py', 'ordinary_ground_strict_entry_distances',
             'action_spec(action).dependency_validation is DependencyValidation.STRICT_ACTION'),
            ('route_admission.py', 'RouteAdmitter._surface_validation_plan',
             'action_spec(action).dependency_validation is DependencyValidation.STRICT_ACTION'),
            ('route_admission.py', '_uses_strict_action_dependencies',
             'action_spec(action).dependency_validation is DependencyValidation.STRICT_ACTION'),
        }
        expected_factory = {
            # T282j R1/J: the ordinary-Walk predicate lives with the Walk action;
            # the supervisor's ground-handoff gate calls it.
            ('actions/walk.py', 'is_ordinary_walk_segment',
             'type(action) is WalkSegment', ('WalkSegment',)),
            ('execution_supervisor.py', 'ExecutionSupervisor._can_replace_ground_lease',
             'type(incumbent.route.action_route.actions[incumbent.action_index]) is not WalkSegment', ('WalkSegment',)),
            ('execution_supervisor.py', 'ExecutionSupervisor._can_replace_ground_lease',
             'type(candidate.route.action_route.actions[0]) is not WalkSegment', ('WalkSegment',)),
            # T229 extends ordinary ground input after checking its segment.
            ('actions/walk.py', 'extends_ordinary_input_lease',
             'type(action) is not WalkSegment', ('WalkSegment',)),
        }
        expected_solve_timing = [
            ('actions/contracts.py', 'ActionSpec.needs_background_solving',
             'self.solve_timing is SolveTiming.BACKGROUND'),
            ('motion_coordination.py', 'MotionRouteCoordinator.preserves_sync_program_window',
             'action_spec(self.route.action_route.actions[index]).solve_timing is SolveTiming.SYNC_TAKEOFF'),
            ('motion_coordination.py', 'MotionRouteCoordinator._sync_takeoff_index',
             'action_spec(actions[index]).solve_timing is SolveTiming.SYNC_TAKEOFF'),
            *[('motion_coordination.py', 'MotionRouteCoordinator.decide',
               'action_spec(self.route.action_route.actions[self.executor.action_index]).solve_timing is SolveTiming.SYNC_TAKEOFF')] * 2,
        ]
        expected_sync_approach = {
            ('motion_coordination.py', 'MotionRouteCoordinator._sync_takeoff_has_no_approach',
             'self.executor.sync_takeoff_approach_state() in { SyncTakeoffApproachState.STOPPED, SyncTakeoffApproachState.BLOCKED}'),
            ('navigation_session.py', 'NavigationSession._advance_route_advice',
             'incumbent.executor.sync_takeoff_approach_state() in (SyncTakeoffApproachState.APPROACHING, SyncTakeoffApproachState.STOPPED)'),
        }
        expected_terminal_failure = {
            ('motion_coordination.py', 'MotionRouteCoordinator._handle_motion_failure',
             'failure_kind is MotionTerminalFailureKind.NEEDS_WORLD'),
            ('motion_coordination.py', 'MotionRouteCoordinator._handle_motion_failure',
             'failure_kind is MotionTerminalFailureKind.NO_SOLUTION'),
            ('navigation_session.py', 'NavigationSession._return_failed_advice',
             'failure.kind is MotionTerminalFailureKind.NO_SOLUTION'),
        }
        expected_urgency = {
            # Caller-owned segments expose the existing direct Sprint choice.
            ('route_admission.py', 'RouteAdmitter.admit_ground_direct',
             'request.urgency is not NavigationUrgency.UNHURRIED'),
            ('route_admission.py', 'RouteAdmitter.admit_ground_polyline',
             'request.urgency is not NavigationUrgency.UNHURRIED'),
            # Task travel preference selects food margin and permits annotation.
            # Review exact consumers, leaving unknown enum sources visible.
            ('ground_modes.py', 'NavigationUrgency.minimum_food_points',
             'self is NavigationUrgency.URGENT'),
            ('flat_sprint.py', 'annotate_sprint_candidate',
             'request.urgency is NavigationUrgency.UNHURRIED'),
        }
        expected_route_risk = {
            ('navigation_session.py', 'NavigationSession._route_risk_admits',
             'verdict.disposition in { RouteRiskDisposition.ALLOW, RouteRiskDisposition.PREFER_REPLAN, }'),
            ('navigation_session.py', 'NavigationSession._route_risk_execution',
             'verdict.disposition is RouteRiskDisposition.UNSUPPORTED'),
            ('../skills/safe_travel_driver.py', 'SafeTravelDriver.prepare_proposals', 's.disposition is D.UNSUPPORTED'),
            ('../skills/safe_travel_driver.py', 'SafeTravelDriver.prepare_proposals', 's.disposition is D.RETREAT_REQUIRED'),
            ('../skills/safe_travel_driver.py', 'SafeTravelDriver.prepare_proposals',
             '{D.ALLOW: 0, D.PREFER_REPLAN: 1, D.RETREAT_REQUIRED: 2, D.UNSUPPORTED: 3}'),
            ('../skills/safe_travel_driver.py', 'SafeTravelDriver.prepare_proposals', '{D.ALLOW: 0, D.UNSUPPORTED: 3}'),
        }
        expected_driver_states = Counter([
            *[('EvasionState', '../skills/evasion_driver.py', 'EvasionDriver.prepare_proposals',
               'self.state is EvasionState.FAILED')] * 2,
            ('EvasionState', '../skills/evasion_driver.py', 'EvasionDriver._update_state', 'self.state is EvasionState.IDLE'),
            ('EvasionState', '../skills/evasion_driver.py', 'EvasionDriver._update_state', 'self.state is EvasionState.EVADING'),
            ('EvasionState', '../skills/evasion_driver.py', 'EvasionDriver.prepare_proposals', 'self.state is EvasionState.IDLE'),
            *[('EvasionState', '../skills/evasion_driver.py', 'EvasionDriver.prepare_proposals',
               'self.state is EvasionState.EVADING')] * 3,
            ('SafeTravelState', '../skills/safe_travel_driver.py', 'SafeTravelDriver._decision',
             'self.state is not SafeTravelState.NEEDS_DECISION'),
            ('SafeTravelState', '../skills/safe_travel_driver.py', 'SafeTravelDriver.prepare_proposals',
             'self.state is SafeTravelState.NEEDS_DECISION'),
            *[('SafeTravelState', '../skills/safe_travel_driver.py', 'SafeTravelDriver.prepare_proposals',
               'self.state is not SafeTravelState.RETREATING')] * 2,
            ('SafeTravelState', '../skills/safe_travel_driver.py', 'SafeTravelDriver.prepare_proposals',
             'self.state not in {SafeTravelState.NEEDS_DECISION, SafeTravelState.ARRIVED, SafeTravelState.FAILED}'),
            ('SafeTravelState', '../skills/safe_travel_driver.py', 'SafeTravelDriver.prepare_proposals',
             'self.state is SafeTravelState.RETREATING'),
            ('SafeTravelState', '../skills/safe_travel_driver.py', 'SafeTravelDriver.prepare_proposals',
             'self.state is SafeTravelState.TRAVELLING'),
            ('RouteRiskHook', '../skills/safe_travel_driver.py', 'risk_disposition', 'hook is H.EXECUTION'),
            ('RouteRiskHook', '../skills/safe_travel_driver.py', 'SafeTravelDriver.prepare_proposals', 's.hook is H.EXECUTION'),
        ])
        root = Path(__file__).resolve().parents[2] / 'mc2p/motion_nav'
        observed = Counter()
        observed_unknown = Counter()
        observed_dependency_validation = set()
        observed_factory = set()
        observed_solve_timing = []
        observed_sync_approach = set()
        observed_terminal_failure = set()
        observed_urgency = set()
        observed_route_risk = set()
        observed_driver_states = Counter()
        for row in report['unclassified']:
            tree = ast.parse((root / row['file']).read_text(encoding='utf-8'))
            methods = [f'{owner.name}.{method.name}'
                       for owner in tree.body if isinstance(owner, ast.ClassDef)
                       for method in owner.body if isinstance(method, ast.FunctionDef)
                       and method.lineno <= row['line'] <= method.end_lineno]
            methods.extend(method.name for method in tree.body
                           if isinstance(method, ast.FunctionDef)
                           and method.lineno <= row['line'] <= method.end_lineno)
            self.assertEqual(len(methods), 1)
            if 'classification' in row:
                if row['classification'] == 'DependencyValidation':
                    observed_dependency_validation.add((row['file'], methods[0], row['source']))
                elif row['classification'] == 'SolveTiming':
                    observed_solve_timing.append((row['file'], methods[0],
                                                  ' '.join(row['source'].split())))
                elif row['classification'] == 'SyncTakeoffApproachState':
                    observed_sync_approach.add((row['file'], methods[0],
                                                ' '.join(row['source'].split())))
                elif row['classification'] == 'MotionTerminalFailureKind':
                    observed_terminal_failure.add((row['file'], methods[0], row['source']))
                elif row['classification'] == 'NavigationUrgency':
                    observed_urgency.add((row['file'], methods[0], row['source']))
                elif row['classification'] == 'RouteRiskDisposition':
                    observed_route_risk.add((row['file'], methods[0], ' '.join(row['source'].split())))
                elif row['classification'] in {'EvasionState', 'SafeTravelState', 'RouteRiskHook'}:
                    observed_driver_states[(row['classification'], row['file'], methods[0],
                                            ' '.join(row['source'].split()))] += 1
                elif row['classification'] == 'UNKNOWN':
                    observed_unknown[(row['file'], methods[0], ' '.join(row['source'].split()))] += 1
                else:
                    self.assertEqual(row['classification'], 'UNKNOWN_ENUM_DERIVED')
                    observed[(row['file'], methods[0], ' '.join(row['source'].split()))] += 1
            else:
                self.assertIsNone(row['category'])
                self.assertEqual(row['syntax'], 'comparison')
                observed_factory.add((row['file'], methods[0], row['source'], tuple(row['actions'])))
        self.assertEqual(len(report['unclassified']),
                         expected.total() + expected_unknown.total() + len(expected_factory) + len(expected_dependency_validation)
                         + len(expected_solve_timing) + len(expected_sync_approach)
                         + len(expected_terminal_failure)
                         + len(expected_urgency) + len(expected_route_risk) + expected_driver_states.total())
        self.assertEqual(observed, expected)
        self.assertEqual(observed_unknown, expected_unknown)
        self.assertEqual(observed_dependency_validation, expected_dependency_validation)
        self.assertEqual(observed_factory, expected_factory)
        self.assertEqual(Counter(observed_solve_timing), Counter(expected_solve_timing))
        self.assertEqual(observed_sync_approach, expected_sync_approach)
        self.assertEqual(observed_terminal_failure, expected_terminal_failure)
        self.assertEqual(observed_urgency, expected_urgency)
        self.assertEqual(observed_route_risk, expected_route_risk)
        self.assertEqual(observed_driver_states, expected_driver_states)
        # Profile and exploration checks also inherit BodyCommitment from
        # the complete spec constructor. Keep those entries visible.
        registry_files = {'actions/jump_gap.py', 'actions/jump_up.py',
                          'actions/step.py', 'exploration_search.py'}
        self.assertEqual(
            {(row['file'], row['source']) for row in report['capability_checks']
             if row['file'] in registry_files},
            {(file, source) for file, _, source in expected if file in registry_files},
        )
        return {(row['file'], row['line'], row['source']) for row in report['unclassified']
                if row.get('classification') is not None}

    def test_fallback_types_have_reviewed_proof_roles(self):
        expected = {'FallbackTerminalMode', 'FallbackYawMode'}
        self.assertEqual(set(TYPED_PROOF_CLASSIFICATIONS), expected)
        self.assertTrue(expected.issubset(NON_IMPLEMENTATION_ENUMS))
        self.assertTrue(expected.isdisjoint(TYPED_LIFECYCLE_CLASSIFICATIONS))
        self.assertTrue(all(TYPED_PROOF_CLASSIFICATIONS[name] for name in expected))

    def test_fallback_proof_semantics_do_not_hide_unknown_enum_sources(self):
        report = self.report({'proof.py': '''
from enum import StrEnum
class FallbackTerminalMode(StrEnum):
    SNEAK_EDGE_STABLE = "sneak_edge_stable"
class FallbackYawMode(StrEnum):
    PRESERVE_CURRENT = "preserve_current"
class FallbackDispatchMode(StrEnum):
    FLY = "fly"
''', 'motion_coordination.py': '''
from .proof import FallbackTerminalMode, FallbackYawMode as Yaw, FallbackDispatchMode
def validate(mode):
    if mode is FallbackTerminalMode.SNEAK_EDGE_STABLE: check_terminal()
    if mode is Yaw.PRESERVE_CURRENT: check_yaw()
    safe = getattr(Yaw, "PRESERVE_CURRENT")
    if mode is safe: check_yaw()
    if mode is FallbackDispatchMode.FLY: create()
    mixed = [Yaw.PRESERVE_CURRENT, FallbackDispatchMode.FLY][0]
    if mode is mixed: create()
'''})
        self.assertEqual(report['direct_action_dispatch'], [])
        self.assertEqual(len(report['proxy_implementation_dispatch']), 2)
        self.assertEqual({row['classification'] for row in report['unclassified']},
                         {'FallbackDispatchMode', 'UNKNOWN_ENUM_DERIVED'})
        self.assertEqual(len(report['unclassified']), 2)
        self.assertEqual([row['safe_only'] for row in report['derived_checks']],
                         [True, False])

    def test_prepared_pipeline_types_have_reviewed_non_dispatch_roles(self):
        expected = {
            'ActivationStatus',
            'ClientTimingStatusV1',
            'CommittedExecutionPhase',
            'DependencyStatus',
            'MotionInboxRegistration',
            'PreparedAdmissionStatus',
            'PreparedComputeStatus',
            'PreparedHandoffRejectReason',
            'PreparedHandoffStatus',
            'PreparedQueryStatus',
            'PreparedRejectReason',
            'PreparedSubmitStatus',
            'ProofUse',
            'ReferenceStatus',
            'ReferenceRejectReason',
            'SnapshotBorrowStatus',
            'SnapshotLeaseStatus',
            'SnapshotPublishStatus',
            'StreamApplicationReason',
            'StreamApplicationStatus',
            'StreamStartBranch',
            'TransportLifecycleKind',
        }
        self.assertEqual(set(TYPED_LIFECYCLE_CLASSIFICATIONS), expected)
        self.assertTrue(expected.issubset(NON_IMPLEMENTATION_ENUMS))
        self.assertTrue(all(TYPED_LIFECYCLE_CLASSIFICATIONS[name]
                            for name in expected))

    def test_inbox_resource_result_does_not_hide_unknown_dispatch(self):
        report = self.report({'statuses.py': '''
from enum import StrEnum
class MotionInboxRegistration(StrEnum):
    UNFINISHED_FULL = "unfinished_full"
class MotionInboxDispatchStatus(StrEnum):
    FLY = "fly"
''', 'motion_coordination.py': '''
from .statuses import MotionInboxRegistration as Registration
from .statuses import MotionInboxDispatchStatus
def select(status):
    if status is Registration.UNFINISHED_FULL: wait()
    resource_result = Registration.UNFINISHED_FULL
    if status is resource_result: wait()
    if status is MotionInboxDispatchStatus.FLY: create_controller()
    mixed = [Registration.UNFINISHED_FULL, MotionInboxDispatchStatus.FLY][0]
    if status is mixed: create_controller()
'''})
        self.assertEqual(report['direct_action_dispatch'], [])
        self.assertEqual(len(report['proxy_implementation_dispatch']), 2)
        self.assertEqual({row['classification'] for row in report['unclassified']},
                         {'MotionInboxDispatchStatus', 'UNKNOWN_ENUM_DERIVED'})
        self.assertEqual(len(report['unclassified']), 2)
        self.assertEqual([row['safe_only'] for row in report['derived_checks']], [False])
        self.assertEqual(report['classification_notes']['MotionInboxRegistration'],
                         '运动收件箱注册的资源容量与身份结果，不选择动作或控制器')

    def test_snapshot_lifecycle_roles_do_not_hide_unknown_enum_sources(self):
        report = self.report({'statuses.py': """
from enum import StrEnum
class SnapshotBorrowStatus(StrEnum):
    BUSY = "busy"
class SnapshotPublishStatus(StrEnum):
    CAPACITY = "capacity"
class SnapshotLeaseStatus(StrEnum):
    NOT_READY = "not_ready"
class PreparedComputeStatus(StrEnum):
    WORKER_FAILED = "worker_failed"
class SnapshotDispatchStatus(StrEnum):
    FLY = "fly"
""", 'motion_coordination.py': """
from .statuses import SnapshotBorrowStatus as Borrow
from .statuses import SnapshotPublishStatus, SnapshotLeaseStatus
from .statuses import PreparedComputeStatus, SnapshotDispatchStatus

def select(status):
    if status is Borrow.BUSY: wait()
    if status is SnapshotPublishStatus.CAPACITY: wait()
    if status is SnapshotLeaseStatus.NOT_READY: wait()
    if status is PreparedComputeStatus.WORKER_FAILED: wait()
    computed = getattr(PreparedComputeStatus, "WORKER_FAILED")
    if status is computed: wait()
    if status is SnapshotDispatchStatus.FLY: create()
    mixed = [SnapshotLeaseStatus.NOT_READY, SnapshotDispatchStatus.FLY][0]
    if status is mixed: create()
"""})
        self.assertEqual(report['direct_action_dispatch'], [])
        self.assertEqual(len(report['proxy_implementation_dispatch']), 2)
        self.assertEqual({row['classification'] for row in report['unclassified']},
                         {'SnapshotDispatchStatus', 'UNKNOWN_ENUM_DERIVED'})
        self.assertEqual(len(report['unclassified']), 2)
        self.assertEqual([row['safe_only'] for row in report['derived_checks']],
                         [True, False])

    def test_handoff_disposition_is_internal_lifecycle(self):
        self.assertIn('HandoffDisposition', NON_IMPLEMENTATION_ENUMS)
        root = Path(__file__).resolve().parents[2]
        report = measure(root)
        reviewed = self.assert_reviewed_registry_value_checks(report)
        # Reviewed registry, profile ownership and dependency strategy checks
        # remain visible to the conservative scanner.
        self.assertEqual(len(report['capability_checks']), 32)
        self.assertEqual(len(report['proxy_implementation_dispatch']), 81)
        self.assertEqual({(row['file'], row['line'], row['source'])
                          for row in report['proxy_implementation_dispatch']}, reviewed)
        # The synchronous approach explicitly selects the immediately following
        # action only when the current segment is a Walk; keep this visible.
        self.assertEqual({(row['file'], row['source'])
                          for row in report['direct_action_dispatch']}, {
            ('motion_coordination.py', 'type(actions[index]) is WalkSegment'),
            ('execution_supervisor.py',
             'type(incumbent.route.action_route.actions[incumbent.action_index]) is not WalkSegment'),
            ('execution_supervisor.py', 'type(candidate.route.action_route.actions[0]) is not WalkSegment'),
            ('actions/walk.py', 'type(action) is WalkSegment'),
            ('actions/walk.py', 'type(action) is not WalkSegment'),
            ('action_route_executor.py', 'type(action) is WalkSegment'),
            ('action_route_executor.py', 'type(action) is not WalkSegment'),
            ('navigation_session.py', 'type(action) is WalkSegment'),
        })
        for rows in (report['proxy_implementation_dispatch'], report['direct_action_dispatch']):
            self.assertFalse(any(row.get('classification') == 'HandoffDisposition' for row in rows))

    def test_reassigned_module_name_uses_aggregate_before_last_binding(self):
        declarations = '''
from enum import StrEnum
class dispatch_mode(StrEnum):
    hover = "hover"
class BodyCommitment(StrEnum):
    TRANSITION = "transition"
class QueryStatus(StrEnum):
    READY = "ready"
'''
        for assignments, proxy, derived in (
            ('selected=dispatch_mode.hover\nselected=BodyCommitment.TRANSITION\n', 1, 1),
            ('selected=BodyCommitment.TRANSITION\nselected=dispatch_mode.hover\n', 1, 1),
            ('selected=BodyCommitment.TRANSITION\nselected=QueryStatus.READY\n', 0, 1),
            ('selected=BodyCommitment.TRANSITION\n', 0, 0),
        ):
            with self.subTest(assignments=assignments):
                report = self.report({'action_route_executor.py': declarations + assignments + 'if mode is selected: create()\n'})
                self.assertEqual(len(report['proxy_implementation_dispatch']), proxy)
                self.assertEqual(len(report['unclassified']), proxy)
                self.assertEqual(len(report['capability_checks']), 1)
                self.assertEqual(len(report['derived_checks']), derived)

    def test_simple_module_links_do_not_erase_reassignment_aggregate(self):
        declarations = '''
from enum import StrEnum
class dispatch_mode(StrEnum):
    hover = "hover"
class BodyCommitment(StrEnum):
    TRANSITION = "transition"
'''
        for assignments, proxy, derived in (
            ('selected=dispatch_mode.hover\nselected=BodyCommitment.TRANSITION\n', 2, 2),
            ('selected=BodyCommitment.TRANSITION\nselected=dispatch_mode.hover\n', 2, 2),
            ('selected=BodyCommitment.TRANSITION\n', 0, 0),
        ):
            with self.subTest(assignments=assignments):
                source = declarations + assignments + 'copy=selected\nlater: object=copy\nif mode is later: create()\n'
                report = self.report({'kinds.py': source,
                    'action_route_executor.py': 'from .kinds import later\nif mode is later: create()\n'})
                self.assertEqual(len(report['proxy_implementation_dispatch']), proxy)
                self.assertEqual(len(report['unclassified']), proxy)
                self.assertEqual(len(report['capability_checks']), 2)
                self.assertEqual(len(report['derived_checks']), derived)

    def test_module_dynamic_sources_survive_direct_use_and_reexports(self):
        report = self.report({'kinds.py': '''
from enum import StrEnum
class dispatch_mode(StrEnum):
    hover = "hover"
class BodyCommitment(StrEnum):
    TRANSITION = "transition"
selected = getattr(dispatch_mode, "hover")
container: object = [dispatch_mode.hover][0]
hold = getattr(BodyCommitment, "TRANSITION")
ordinary = build_number()
if mode is selected: create()
''', 'facade.py': 'from .kinds import selected as Export, container as Member, hold as Hold, ordinary as Count\n',
            'action_route_executor.py': '''
from .facade import Export, Member, Hold, Count
if mode is Export: create()
if mode is Member: create()
if hold is Hold: protect()
if count == Count: pass
'''})
        self.assertEqual(len(report['proxy_implementation_dispatch']), 3)
        self.assertEqual(len(report['unclassified']), 3)
        self.assertEqual(len(report['capability_checks']), 1)
        self.assertEqual(len(report['derived_checks']), 4)

    def test_package_reexport_and_reassigned_module_symbol_keep_sources(self):
        report = self.report({'package/kinds.py': 'from enum import StrEnum\nclass choice(StrEnum):\n    hover="hover"\n',
            'package/__init__.py': 'from .kinds import choice\nselected = choice.hover\nselected = 1\n',
            'action_route_executor.py': 'from .package import choice as Mode, selected\nif mode is Mode.hover: create()\nif mode is selected: create()\n'})
        self.assertEqual(len(report['proxy_implementation_dispatch']), 2)
        self.assertEqual(len(report['unclassified']), 2)
        self.assertEqual(len(report['derived_checks']), 1)

    def test_source_detail_preserves_utf8_ast_byte_offsets(self):
        source = '说明 = "测试"; result = mode is NewChoice.hover\n'
        report = self.report({'action_route_executor.py': source})
        self.assertEqual(report['unclassified'][0]['source'], 'mode is NewChoice.hover')

    def test_dynamic_sources_keep_safe_unknown_and_mixed_classifications(self):
        report = self.report({'kinds.py': '''
from enum import StrEnum
class dispatch_mode(StrEnum):
    hover = "hover"
class BodyCommitment(StrEnum):
    TRANSITION = "transition"
class QueryStatus(StrEnum):
    READY = "ready"
''', 'action_route_executor.py': '''
from .kinds import dispatch_mode, BodyCommitment, QueryStatus
import missing as unknown_module
def choose(mode):
    safe = [BodyCommitment.TRANSITION, QueryStatus.READY][0]
    unknown = getattr(dispatch_mode, "hover")
    mixed = [dispatch_mode.hover, BodyCommitment.TRANSITION][0]
    opaque = getattr(unknown_module, "hover")
    if mode is safe: wait()
    if mode is unknown: create()
    if mode is mixed: create()
    if mode is opaque: create()
    if mode > unknown: create()
'''})
        self.assertEqual(len(report['proxy_implementation_dispatch']), 4)
        self.assertEqual(len(report['unclassified']), 4)
        self.assertEqual(len(report['capability_checks']), 2)
        self.assertEqual(len(report['derived_checks']), 5)
        self.assertEqual([r['safe_only'] for r in report['derived_checks']], [True, False, False, False, False])

    def test_repository_derived_details_are_deterministic_and_constraints_are_visible(self):
        root = Path(__file__).resolve().parents[2]
        first, second = measure(root), measure(root)
        self.assertEqual(first['derived_checks'], second['derived_checks'])
        reviewed = self.assert_reviewed_registry_value_checks(first)
        self.assertEqual(len(first['capability_checks']), 32)
        constraints = [r for r in first['derived_checks'] if not r['safe_only']
                       and r['classification_role'] != 'declaration_validation'
                       and (r['file'], r['line'], r['source']) not in reviewed]
        # The old request-type-to-kind expression was deleted with the Gap
        # request type; no runtime kind is now derived from that selection.
        self.assertEqual(constraints, [])
        self.assertEqual(len(first['proxy_implementation_dispatch']), 81)

        # Removing that selection must retain the public kind/policy contract.
        from mc2p.contracts.common import ContractViolation
        from mc2p.motion_nav.motion_solver import (
            AirTransitionSolveRequest, DEFAULT_AIR_TRANSITION_POLICIES,
            LandingRegion,
        )
        from mc2p.motion_nav.online_motion import CandidateExecutionWindow
        with self.assertRaises(ContractViolation):
            AirTransitionSolveRequest(
                'jump_up', (0, 1),
                LandingRegion(.3, .7, 2.3, 2.7, 65.),
                CandidateExecutionWindow(11, 12),
                policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
            )

    def test_function_aliases_and_dynamic_enum_sources_cannot_disappear(self):
        for statement, comparison in (
            ('Alias = dispatch_mode', 'Alias.hover'),
            ('Alias: object = dispatch_mode\n    member: object = Alias.hover', 'member'),
            ('Alias = getattr(dispatch_mode, "hover")', 'Alias'),
            ('Alias = [dispatch_mode.hover][0]', 'Alias'),
        ):
            with self.subTest(statement=statement):
                source = 'from .kinds import dispatch_mode\ndef choose(mode):\n    ' + statement + '\n    if mode is ' + comparison + ': create()\n'
                report = self.report({'kinds.py': 'from enum import StrEnum\nclass dispatch_mode(StrEnum):\n    hover="hover"\n',
                    'action_route_executor.py': source})
                self.assertEqual(len(report['proxy_implementation_dispatch']), 1)
                self.assertEqual(len(report['unclassified']), 1)

    def test_function_scopes_do_not_share_local_aliases(self):
        report = self.report({'kinds.py': 'from enum import StrEnum\nclass dispatch_mode(StrEnum):\n    hover="hover"\n',
            'action_route_executor.py': '''
from .kinds import dispatch_mode
def first(mode):
    Alias = dispatch_mode
    if mode is Alias.hover: create()
def second(mode, frame, request):
    Alias = request
    ordinary = frame.sequence_id
    if ordinary == Alias.sequence_id: pass
def third(mode):
    Alias = dispatch_mode
    Alias = 1
    if mode is Alias: create()
def fourth(mode, condition):
    if condition:
        Alias = dispatch_mode
    if mode is Alias: create()
'''})
        self.assertEqual(len(report['proxy_implementation_dispatch']), 3)
        self.assertEqual(len(report['unclassified']), 3)
        self.assertEqual({r['line'] for r in report['unclassified']}, {5, 13, 17})

    def test_module_type_and_member_reexports_preserve_enum_identity(self):
        report = self.report({'kinds.py': '''
from enum import StrEnum
class dispatch_mode(StrEnum):
    hover = "hover"
Alias = dispatch_mode
Later: object = Alias
hover = Later.hover
''', 'facade.py': '''
from .kinds import Later as Choice, hover as selected
Export = Choice
''', 'action_route_executor.py': '''
from .kinds import Alias, hover
from .facade import Export as Renamed, selected
if mode is Alias.hover: create()
if mode is hover: create()
if mode is Renamed.hover: create()
if mode is selected: create()
'''})
        self.assertEqual(len(report['proxy_implementation_dispatch']), 4)
        self.assertEqual(len(report['unclassified']), 4)
        self.assertEqual({r['classification'] for r in report['unclassified']}, {'dispatch_mode'})

    def test_module_reexports_preserve_capability_and_neutral_classification(self):
        report = self.report({'contracts.py': '''
from enum import StrEnum
class BodyCommitment(StrEnum):
    TRANSITION = "transition"
class _ReleaseResult(StrEnum):
    PENDING = "pending"
''', 'facade.py': '''
from .contracts import BodyCommitment as Choice, _ReleaseResult as Result
Hold = Choice.TRANSITION
Wait = Result.PENDING
''', 'action_route_executor.py': '''
from .facade import Choice, Result, Hold, Wait
if hold is Choice.TRANSITION: protect()
if outcome is Result.PENDING: wait()
if hold is Hold: protect()
if outcome is Wait: wait()
'''})
        self.assertEqual(len(report['capability_checks']), 2)
        self.assertEqual(report['proxy_implementation_dispatch'], [])
        self.assertEqual(report['unclassified'], [])

    def test_cyclic_module_aliases_are_visible_without_recursion_failure(self):
        report = self.report({'kinds.py': 'first = second\nsecond: object = first\n',
            'action_route_executor.py': 'from .kinds import first as Choice\nif mode is Choice.hover: create()\n'})
        self.assertEqual(len(report['proxy_implementation_dispatch']), 1)
        self.assertEqual(len(report['unclassified']), 1)

    def test_unresolved_module_symbols_and_cross_module_cycles_are_visible(self):
        report = self.report({'kinds.py': 'from .facade import Choice\nimport missing as factory\nDynamic = getattr(factory, "enum")\n',
            'facade.py': 'from .kinds import Choice\n', 'action_route_executor.py': '''
from .kinds import Dynamic, Choice
if mode is Dynamic.hover: create()
if mode is Choice: create()
'''})
        self.assertEqual(len(report['proxy_implementation_dispatch']), 2)
        self.assertEqual(len(report['unclassified']), 2)

    def test_protocol_identity_value_survives_alias_without_hiding_unknowns(self):
        report = self.report({'physics_types.py': 'JAVA_1_21_RULESET = build_rules()\n',
            'kinds.py': 'from enum import StrEnum\nclass Unknown(StrEnum):\n    ruleset_id = "unknown"\n',
            'facade.py': 'from .physics_types import JAVA_1_21_RULESET as Rules\nfrom .kinds import Unknown\nAlias = Rules\nOther = getattr(Unknown, "ruleset_id")\nContainer = [Unknown.ruleset_id]\n',
            'action_route_executor.py': '''
from .facade import Alias as Renamed, Other, Container
if identity != Renamed.ruleset_id: reject()
if identity != Other.ruleset_id: reject()
if identity is Container: reject()
'''})
        self.assertEqual(len(report['neutral_value_checks']), 1)
        self.assertEqual(report['neutral_value_checks'][0]['classification'],
                         'mc2p.motion_nav.physics_types.JAVA_1_21_RULESET')
        self.assertEqual(len(report['proxy_implementation_dispatch']), 2)
        self.assertEqual(len(report['unclassified']), 2)

    def test_imported_closed_enum_comparison_does_not_depend_on_case(self):
        report = self.report({'kinds.py': 'from enum import StrEnum\nclass dispatch_mode(StrEnum):\n    hover = "hover"\n',
            'action_route_executor.py': 'from .kinds import dispatch_mode\nif mode is dispatch_mode.hover: create()\n'})
        self.assertEqual(len(report['proxy_implementation_dispatch']), 1)
        self.assertEqual(len(report['unclassified']), 1)

    def test_imported_enum_aliases_and_non_selector_values(self):
        report = self.report({'kinds.py': '''
from enum import Enum as enum_base
class dispatch_mode(enum_base):
    hover = 1
limit = 42
''', 'action_route_executor.py': '''
from .kinds import dispatch_mode as Mode
import mc2p.motion_nav.kinds as kinds
family = kinds.dispatch_mode
member = family.hover
if mode is Mode.hover: create()
if mode is member: create()
def validate(frame, request):
    if frame.sequence_id == request.sequence_id: pass
from .kinds import limit
reserved = limit
if value != reserved: pass
''', 'body.py': '''
from mc2p.motion_nav.body_control import BodyCommitment as Commitment
from missing import _ReleaseResult as Release
if hold is Commitment.TRANSITION: wait()
if result is Release.PENDING: wait()
'''})
        self.assertEqual(len(report['proxy_implementation_dispatch']), 2)
        self.assertEqual(len(report['unclassified']), 2)
        self.assertEqual(len(report['capability_checks']), 1)

    def test_local_enum_members_and_simple_aliases_ignore_case(self):
        for source, unknown in (
            ('from enum import StrEnum\nclass dispatch_mode(StrEnum):\n    HOVER = "hover"\nif mode is dispatch_mode.HOVER: create()\n', True),
            ('from enum import StrEnum\nclass DispatchMode(StrEnum):\n    hover = "hover"\nif mode is DispatchMode.hover: create()\n', True),
            ('import kinds\nfamily = kinds.ControllerFamily\nif mode is family.AIR: create()\n', False),
            ('from enum import Enum as E\nclass mode(E):\n    hover = 1\nFirst = mode\nSecond = First\nselected = Second.hover\nif value is selected: create()\n', True),
        ):
            with self.subTest(source=source):
                report = self.report({'action_route_executor.py': source})
                self.assertEqual(len(report['proxy_implementation_dispatch']), 1)
                self.assertEqual(len(report['unclassified']), int(unknown))

    def test_known_private_handoff_results_are_not_action_dispatch(self):
        report = self.report({'action_route_executor.py': '''
if release is _ReleaseResult.PENDING: wait()
if handoff is _ApproachHandoff.PENDING: wait()
if exit_status is _ApproachExit.RUNNING: wait()
'''})
        self.assertEqual(report['proxy_implementation_dispatch'], [])
        self.assertEqual(report['unclassified'], [])

    def test_proxy_dispatch_survives_rename_attribute_chain_and_match_value(self):
        for source in (
            'if mode is DispatchMode.AIR: create()\n',
            'class _DispatchMode(StrEnum):\n    HOVER = "hover"\nif mode is _DispatchMode.HOVER: create()\n',
            'if family is kinds.ControllerFamily.AIR: create()\n',
            'match spec.controller_family:\n    case ControllerFamily.AIR: create()\n',
            'match mode:\n    case DispatchMode.HOVER: create()\n',
        ):
            with self.subTest(source=source):
                report = self.report({'action_route_executor.py': source})
                self.assertEqual(len(report['proxy_implementation_dispatch']), 1)
                self.assertEqual(len(report['unclassified']), int('DispatchMode' in source))

    def test_registry_completeness_check_is_separate_from_runtime_selection(self):
        report = self.report({'actions/registry.py': '''
if spec.controller_family is ControllerFamily.AIR and not callable(spec.factory): reject()
'''})
        self.assertEqual(report['proxy_implementation_dispatch'], [])
        self.assertEqual(len(report['declaration_validation_checks']), 1)

    def test_renamed_controller_classification_is_not_silently_ignored(self):
        report = self.report({'action_route_executor.py': '''
if spec.controller is NewControllerKind.HOVER: create()
'''})
        self.assertEqual(len(report['proxy_implementation_dispatch']), 1)
        self.assertEqual(len(report['unclassified']), 1)

    def test_proxy_dispatch_and_capabilities_are_separate(self):
        report = self.report({'action_route_executor.py': '''
from x import ControllerFamily as Family, ControllerFamily as OtherFamily
if spec.controller_family is Family.AIR: create()
if spec.controller_family is OtherFamily.GROUND: choose_policy()
if spec.body_commitment is BodyCommitment.TRANSITION: hold()
'''})
        self.assertEqual(report['schema_version'], 'navigation-design-metrics-v3')
        self.assertEqual(report['action_branch_count'], 0)
        self.assertEqual(len(report['proxy_implementation_dispatch']), 2)
        self.assertEqual(len(report['capability_checks']), 1)
        self.assertEqual(report['unclassified'], [])

    def report(self, files):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name, source in files.items():
                path = root / 'mc2p/motion_nav' / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(source, encoding='utf-8')
            return measure(root)

    def test_dispatch_alias_mapping_match_and_string_are_visible(self):
        report = self.report({'navigation_session.py': '''
from x import ControlledDropSegment as Drop
Alias = Drop
def select(action):
    if type(action) is Alias: return 1
    mapping = {Drop: 2}
    if type(action).__name__ == "ControlledDropSegment": return 3
    match action:
        case Drop(): return 4
'''})
        self.assertEqual(report['action_branch_count'], 4)
        self.assertEqual(report['branches_by_action']['ControlledDropSegment'], 4)
        self.assertEqual({row['syntax'] for row in report['action_branches']},
                         {'comparison', 'mapping', 'match'})

    def test_only_specific_implementations_are_excluded(self):
        source = 'if type(action) is ControlledDropSegment: pass\n'
        report = self.report({'actions/controlled_drop.py': source,
                              'actions/registry.py': source,
                              'actions/walk.py': source,
                              'mystery.py': source})
        self.assertEqual(report['action_branch_count'], 3)
        self.assertEqual(len(report['unclassified']), 3)
        self.assertEqual(report['action_files']['ControlledDropSegment'],
                         ['actions/registry.py', 'actions/walk.py', 'mystery.py'])

    def test_session_fields_long_methods_and_driver_flow_strings(self):
        report = self.report({'navigation_session.py': '''
class NavigationSession:
    def __init__(self): self._owner = None
    def propose(self): self._owner = 1
''', 'known_world_navigation_driver.py': '''
class Driver:
    def advance(self):
        if self.state == "ready": self.state = "failed"
    def report(self): return {"ready": "正在运行"}
'''})
        self.assertEqual(report['session']['methods'], 2)
        self.assertEqual(report['session']['fields'], ['_owner'])
        self.assertEqual(report['driver_flow_strings']['known_world_navigation_driver.py'],
                         ['failed', 'ready'])

    def test_unknown_segment_is_unclassified_instead_of_silently_ignored(self):
        report = self.report({'mystery.py': 'if type(action) is NewSegment: pass\n'})
        self.assertEqual(report['action_branch_count'], 1)
        self.assertEqual(len(report['unclassified']), 1)

    def test_session_methods_and_owned_fields_exclude_port_and_forwarded_properties(self):
        report = self.report({'navigation_session.py': '''
class NavigationSessionPort:
    def foreign(self): pass
class NavigationSession:
    def __init__(self):
        self._stored = None
        self.owner = None
    @property
    def owner(self): return self._stored
    @owner.setter
    def owner(self, value): self._stored = value
    def propose(self):
        def local(): pass
        self.owner = 1
'''})
        self.assertEqual(report['session']['methods'], 2)
        self.assertEqual(report['session']['fields'], ['_stored'])
        self.assertEqual(report['session']['assigned_properties'], ['owner'])
        self.assertEqual(report['session']['property_accessors'], 2)

    def test_driver_state_literals_are_not_limited_to_a_frozen_vocabulary(self):
        report = self.report({'navigation_driver.py': '''
class Driver:
    def advance(self):
        if self.state == "braking": self.state = "stopped"
        self.state, self.reason = "draining", "unrelated_reason"
    def report(self): return {"ready": "正在运行"}
'''})
        self.assertEqual(report['driver_flow_strings']['navigation_driver.py'],
                         ['braking', 'draining', 'stopped'])

    def test_generic_body_phase_alias_is_neutral(self):
        report = self.report({'route_body_controller.py': '''
phase = BodyControlPhase.RETAIN
if phase is None: pass
if phase is BodyControlPhase.QUIESCENT: pass
'''})
        self.assertEqual(report['proxy_implementation_dispatch'], [])
        self.assertEqual(report['unclassified'], [])

    def test_body_state_facts_are_neutral_but_unknown_body_dispatch_is_reviewed(self):
        report = self.report({'body_state.py': '''
from enum import StrEnum
class BodyStateKind(StrEnum):
    GROUND = "ground"
    AIR = "air"
class BodyDispatchKind(StrEnum):
    SWIM = "swim"
''', 'safety.py': '''
from .body_state import BodyStateKind, BodyDispatchKind
def classify(kind):
    if kind in (BodyStateKind.GROUND, BodyStateKind.AIR): observe_contact()
    if kind is BodyStateKind.GROUND: observe_contact()
    if kind is BodyDispatchKind.SWIM: create_controller()
    mixed = [BodyStateKind.GROUND, BodyDispatchKind.SWIM][0]
    if kind is mixed: create_controller()
'''})
        self.assertEqual(report['direct_action_dispatch'], [])
        self.assertEqual(len(report['proxy_implementation_dispatch']), 2)
        self.assertEqual(len(report['unclassified']), 2)
        self.assertEqual({row['classification'] for row in report['unclassified']},
                         {'BodyDispatchKind', 'UNKNOWN_ENUM_DERIVED'})
        self.assertFalse(report['derived_checks'][0]['safe_only'])
        self.assertTrue(report['classification_notes']['BodyStateKind'])

    def test_route_type_declarations_are_separate_from_runtime_dispatch(self):
        report = self.report({'action_route.py': '''
class ControlledDropSegment: pass
RouteAction = WalkSegment | ControlledDropSegment
''', 'route_admission.py': 'def edge(value): return ControlledDropSegment(value)\n'})
        self.assertEqual(report['action_files']['ControlledDropSegment'], ['route_admission.py'])
        self.assertEqual(len(report['action_declarations']), 2)
        self.assertEqual(report['action_branch_count'], 0)


if __name__ == '__main__':
    unittest.main()
