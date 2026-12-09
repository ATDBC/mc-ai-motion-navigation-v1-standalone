"""Fixed, validated action declarations. No runtime registration or fallback."""
import math
from types import MappingProxyType
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.motion_solver import AirTransitionCommandTemplate
from mc2p.motion_nav.actions.contracts import ActionSpec, BodyCommitment, StopHold, ExecutionMode, AirTemplateOrder, DependencyValidation, SolveTiming


class ActionRegistry:
    __slots__ = ('_specs', '_by_type', '_by_edge', '_edge_generation_specs')

    def __init__(self, specs: tuple[ActionSpec, ...]):
        if type(specs) is not tuple:
            raise ContractViolation('action declarations must be immutable')
        by_type, by_edge, by_name = {}, {}, {}
        for spec in specs:
            if (type(spec) is not ActionSpec or not isinstance(spec.segment_type, type)
                    or not isinstance(spec.edge_type, type)
                    or type(spec.kind_name) is not str or not spec.kind_name
                    or type(spec.execution_mode) is not ExecutionMode
                    or type(spec.dependency_validation) is not DependencyValidation
                    or type(spec.tracking_activity) is not bool
                    or type(spec.body_commitment) is not BodyCommitment
                    or type(spec.requires_verified_motion) is not bool
                    or (spec.solve_timing is not None and type(spec.solve_timing) is not SolveTiming)
                    or type(spec.tracks_damage) is not bool
                    or any(type(getattr(spec, member)) is not bool for member in (
                        'owns_segmented_validation_plan', 'previews_successor_landing',
                        'merges_consecutive_edges', 'forms_ground_traversal_run', 'requires_sprint_food', 'checks_entry_velocity_direction',
                        'allows_wall_contact_while_preparing', 'can_settle_on_ground_before_start',
                        'may_start_from_own_entry_window', 'requires_observed_takeoff',
                        'allows_horizontal_collision', 'allows_successor_prewarm',
                        'checks_precomputed_kind_and_budget'))
                    or type(spec.entry_poses) is not frozenset or not spec.entry_poses
                    or any(type(pair) is not tuple or len(pair) != 2
                           or type(pair[0]) is not str
                           or pair[1] is not None and type(pair[1]) is not bool
                           for pair in spec.entry_poses)
                    or type(spec.stop_hold) is not StopHold
                    or any(not callable(getattr(spec, member)) for member in (
                        'load_profile', 'can_attach_completion_contract', 'allows_completion_execution',
                        'allows_goal_tail_continuation',
                        'build_edges', 'edge_profile', 'search_offsets',
                        'edge_to_segment', 'promote_consecutive_edges', 'validate_profile_geometry',
                        'create_controller', 'accepts_route_look_binding',
                        'expected_damage_points', 'completed', 'entry_observation',
                        'precondition', 'damage_committed', 'segment_end_position',
                        'following_motion_base_position', 'segment_path_length',
                        'edge_route_profile_id', 'edge_identity_profile_id',
                        'progress_fingerprint', 'initial_connection_fixed_route_id',
                        'terminal_path_length_override', 'entry_limits',
                        'accepts_moving_handoff', 'route_entry_window', 'ground_continuation',
                        'may_continue_during_direct', 'allows_forward_route_entry',
                        'edge_requires_ground_traversal_proof', 'requires_height_traversal_proof',
                        'accepts_ground_continuation', 'following_fixed_route',
                        'solve_damage_budget', 'solve_policy', 'landing_height_matches',
                        'permits_rejected_candidate_replay'))):
                raise ContractViolation('action requires explicit safety and behavior declarations')
            lookahead = spec.entry_lookahead_blocks
            if lookahead is not None and (
                    type(lookahead) not in (int, float)
                    or not math.isfinite(lookahead) or lookahead <= 0):
                raise ContractViolation('action entry lookahead must be finite and positive')
            if (type(spec.template_order) is not AirTemplateOrder
                    or any(type(getattr(spec, name)) is not int or getattr(spec, name) < 0
                           for name in ('maximum_start_ticks', 'minimum_prewarm_prefix_ticks',
                                        'maximum_solve_candidates'))):
                raise ContractViolation('action solve declarations must be typed')
            if (type(spec.edge_generation_order) is not int or spec.edge_generation_order < 0
                    or type(spec.edge_source_modes) is not frozenset or not spec.edge_source_modes
                    or any(type(mode) is not MovementMode for mode in spec.edge_source_modes)):
                raise ContractViolation('action edge generation declarations must be typed')
            hold = spec.stop_hold
            if (type(hold.same_frame_protection) is not bool
                    or any(value is not None and type(value) is not MovementV1
                           for value in (hold.information_movement, hold.dependency_movement))):
                raise ContractViolation('action stop declaration must be typed')
            if spec.needs_solving:
                if type(spec.solve_kind) is not str or spec.solve_kind != spec.kind_name or not callable(spec.solve_geometry):
                    raise ContractViolation('solving action requires solve kind and geometry')
            elif spec.solve_kind is not None or spec.solve_geometry is not None:
                raise ContractViolation('non-solving action must explicitly omit solve geometry')
            if (spec.sync_takeoff_templates is not None and (
                    spec.solve_timing is not SolveTiming.SYNC_TAKEOFF
                    or type(spec.sync_takeoff_templates) is not tuple
                    or not spec.sync_takeoff_templates
                    or any(type(template) is not AirTransitionCommandTemplate
                           for template in spec.sync_takeoff_templates)
                    or len(set(spec.sync_takeoff_templates)) != len(spec.sync_takeoff_templates))):
                raise ContractViolation('synchronous action templates must be typed and unique')
            if spec.kind_name in by_name:
                raise ContractViolation('duplicate action kind name')
            by_name[spec.kind_name] = spec
            if spec.segment_type in by_type:
                raise ContractViolation('duplicate action declaration')
            if spec.edge_type in by_edge:
                raise ContractViolation('duplicate action edge declaration')
            by_type[spec.segment_type] = spec
            by_edge[spec.edge_type] = spec
        if len({spec.edge_generation_order for spec in specs}) != len(specs):
            raise ContractViolation('duplicate edge generation order')
        self._edge_generation_specs = tuple(sorted(specs, key=lambda spec: spec.edge_generation_order))
        self._specs, self._by_type = specs, MappingProxyType(by_type)
        self._by_edge = MappingProxyType(by_edge)

    @property
    def specs(self): return self._specs

    @property
    def registered_types(self): return frozenset(self._by_type)

    @property
    def registered_edge_types(self): return frozenset(self._by_edge)

    @property
    def edge_generation_specs(self): return self._edge_generation_specs

    def for_type(self, segment_type: type) -> ActionSpec:
        try:
            return self._by_type[segment_type]
        except KeyError:
            raise ContractViolation('unregistered route action') from None

    def for_edge(self, edge_type: type) -> ActionSpec:
        try:
            return self._by_edge[edge_type]
        except KeyError:
            raise ContractViolation('unregistered surface edge') from None

    def require(self, action) -> ActionSpec:
        return self.for_type(type(action))


from mc2p.motion_nav.actions.walk import WALK_SPEC
from mc2p.motion_nav.actions.step import STEP_SPEC
from mc2p.motion_nav.actions.jump_up import JUMP_UP_SPEC
from mc2p.motion_nav.actions.jump_gap import JUMP_GAP_SPEC
from mc2p.motion_nav.actions.controlled_drop import CONTROLLED_DROP_SPEC
from mc2p.motion_nav.actions.long_jump import LONG_JUMP_SPEC
ACTION_REGISTRY = ActionRegistry((WALK_SPEC, STEP_SPEC, JUMP_UP_SPEC, JUMP_GAP_SPEC, CONTROLLED_DROP_SPEC, LONG_JUMP_SPEC))


def solving_action_spec(kind) -> ActionSpec | None:
    return next((spec for spec in ACTION_REGISTRY.specs
                 if spec.needs_solving and spec.kind_name == kind), None)


def action_spec(action) -> ActionSpec:
    return ACTION_REGISTRY.require(action)
