"""Run the finite continuity pilot on the existing isolated Fabric launcher."""
import argparse
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from scripts.probe_fabric_deployment_observation import main as launcher_main


def main(argv=None):
    parser = argparse.ArgumentParser(add_help=False)
    from scripts.risk_tiered_tracking import add_risk_tiered_tracking_argument
    add_risk_tiered_tracking_argument(parser)
    from scripts.exploration_fabric_cli import add_exploration_arguments, configure_exploration
    add_exploration_arguments(parser)
    from tests.sim.continuity_courses import all_courses, long_jump_courses, sprint_courses
    parser.add_argument('--d138', action='store_true', help='measure ordinary terrain continuity')
    parser.add_argument('--d138-course', action='append', choices=[c.name for c in all_courses() + long_jump_courses() + sprint_courses()])
    parser.add_argument('--d142-push', action='append', metavar='SPEC',
                        help='D138 independent push trial: course:tick:method:direction')
    parser.add_argument('--d151-revise', action='append', metavar='ANGLE:DELAY[:SCENE]',
                        help='D151 independent revision: angle 90/180, result delay ticks, optional terrain scene')
    parser.add_argument('--d143-resource', action='store_true',
                        help='D138 normal-difficulty resource depletion trial')
    parser.add_argument('--d143-resource-food', type=int, metavar='N',
                        help='food upper target after depletion (8-19; default 18)')
    parser.add_argument('--direction', type=int, choices=range(4))
    parser.add_argument('--start-delivery', action='store_true',
                        help='run D055 five-action startup/window checks')
    parser.add_argument('--kind', choices=('moving_gap', 'cold_gap', 'jump_up', 'drop_2', 'drop_5'))
    parser.add_argument('--flat-drop-view', action='store_true',
                        help='start the selected drop with a horizontal view')
    parser.add_argument('--r28-3-operation', choices=('planning', 'revision', 'cancel', 'double'),
                        help='run a bounded real-worker revision/cancellation representative')
    extra, rest = parser.parse_known_args(argv)
    configure_exploration(parser, extra, rest)
    if extra.d143_resource and not extra.d138:
        parser.error('--d143-resource requires --d138')
    if extra.d143_resource and extra.d142_push:
        parser.error('--d143-resource cannot combine with --d142-push')
    if extra.d143_resource_food is not None:
        if not extra.d143_resource:
            parser.error('--d143-resource-food requires --d143-resource')
        if not 8 <= extra.d143_resource_food <= 19:
            parser.error('--d143-resource-food must be between 8 and 19')
    if extra.d142_push:
        if not extra.d138:
            parser.error('--d142-push requires --d138')
        if extra.d138_course:
            parser.error('--d142-push cannot combine with --d138-course')
        from scripts.d138_continuity_fabric_runtime import parse_d142_push
        for spec in extra.d142_push:
            try:
                parse_d142_push(spec)
            except ValueError as error:
                parser.error(str(error))
    if extra.d151_revise:
        if not extra.d138:
            parser.error('--d151-revise requires --d138')
        if extra.d138_course or extra.d142_push:
            parser.error('--d151-revise cannot combine with --d138-course or --d142-push')
        from scripts.d138_continuity_fabric_runtime import parse_d151_revise
        for spec in extra.d151_revise:
            try:
                parse_d151_revise(spec)
            except ValueError as error:
                parser.error(str(error))
    if extra.d138_course and not extra.d138:
        parser.error('--d138-course requires --d138')
    if extra.d138 and (extra.start_delivery or extra.kind or extra.flat_drop_view
                       or extra.r28_3_operation or extra.direction not in (None, 0)):
        parser.error('--d138 uses direction 0 and cannot combine with other probe families')
    if extra.d138:
        import json
        os.environ['MC2P_D138_CONTINUITY_PROBE'] = '1'
        os.environ['MC2P_D138_COURSES'] = json.dumps(extra.d138_course or [])
    else:
        os.environ.pop('MC2P_D138_CONTINUITY_PROBE', None)
        os.environ.pop('MC2P_D138_COURSES', None)
    if extra.d142_push:
        os.environ['MC2P_D142_PUSHES'] = json.dumps(extra.d142_push)
    else:
        os.environ.pop('MC2P_D142_PUSHES', None)
    if extra.d151_revise:
        os.environ['MC2P_D151_REVISIONS'] = json.dumps(extra.d151_revise)
    else:
        os.environ.pop('MC2P_D151_REVISIONS', None)
    if extra.d143_resource:
        os.environ['MC2P_D143_RESOURCE'] = '1'
        os.environ['MC2P_D143_RESOURCE_FOOD'] = str(extra.d143_resource_food or 18)
    else:
        os.environ.pop('MC2P_D143_RESOURCE', None)
        os.environ.pop('MC2P_D143_RESOURCE_FOOD', None)
    if extra.kind is not None and not extra.start_delivery:
        parser.error('--kind requires --start-delivery')
    if extra.flat_drop_view and (not extra.start_delivery or extra.kind not in {'drop_2', 'drop_5'}):
        parser.error('--flat-drop-view requires --start-delivery and --kind drop_2/drop_5')
    if extra.r28_3_operation and not extra.start_delivery:
        parser.error('--r28-3-operation requires --start-delivery')
    if extra.r28_3_operation:
        os.environ['MC2P_R28_3_OPERATION'] = extra.r28_3_operation
    else:
        os.environ.pop('MC2P_R28_3_OPERATION', None)
    os.environ['MC2P_ACTION_CONTINUITY_PROBE'] = '1'
    if extra.direction is not None:
        os.environ['MC2P_ACTION_CONTINUITY_DIRECTION'] = str(extra.direction)
    if extra.start_delivery:
        os.environ['MC2P_MOTION_START_DELIVERY_PROBE'] = '1'
    if extra.kind is not None:
        os.environ['MC2P_MOTION_START_DELIVERY_KIND'] = extra.kind
    if extra.flat_drop_view:
        os.environ['MC2P_MOTION_FLAT_DROP_VIEW'] = '1'
    else:
        os.environ.pop('MC2P_MOTION_FLAT_DROP_VIEW', None)
    tracking_args = (['--risk-tiered-tracking', extra.risk_tiered_tracking]
                     if extra.risk_tiered_tracking != 'off' else [])
    return launcher_main(['--r25-planning-information-probe', *tracking_args, *rest])


if __name__ == '__main__':
    raise SystemExit(main())
