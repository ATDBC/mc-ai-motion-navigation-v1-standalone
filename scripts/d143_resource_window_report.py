"""Offline resource/solve window evidence from a Fabric run; starts no game."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from mc2p.motion_nav.async_work import AsyncComputationScope, AsyncWorkIdentity, AsyncWorkKind
from scripts.d138_continuity_fabric_runtime import resource_changes


ENTRY_REJECTION_REASONS = ('entry_state_changed', 'state_identity_changed',
    'world_dependency_changed', 'risk_policy_changed', 'damage_budget_or_vitality_changed',
    'motion_negative_basis_changed')


def is_entry_rejection(reason):
    return any(part in (reason or '') for part in ENTRY_REJECTION_REASONS)


def action_at(row):
    activity = row.get('winning_activity') or next(iter(row.get('body_control_activities', ())), {})
    return dict(action_kind=row.get('action_kind'), route_id=activity.get('route_id'),
                action_index=activity.get('action_index'))


def action_subject(action):
    if action['route_id'] is None or action['action_index'] is None:
        return None
    return f"{action['route_id']}/action-{action['action_index']}"


def solve_windows(frames):
    requests = {}
    subjects = {}
    for row in frames:
        for diagnostic in row.get('motion_solve_diagnostics', ()):
            for event in diagnostic.get('events', ()):
                identity = event['identity']
                key = repr(AsyncWorkIdentity(AsyncComputationScope(**identity['scope']),
                    identity['owner_instance_id'], AsyncWorkKind(identity['work_kind']),
                    identity['subject_id'], identity['revision']).key)
                subjects[key] = identity['subject_id']
        for event in row.get('motion_solve_timing', ()):
            request = requests.setdefault(event['identity'], dict(identity=event['identity']))
            if event['event'] == 'worker_submit':
                request['basis_tick'] = event.get('job_anchor_movement_tick')
            elif event['event'] == 'coordinator_processed_result':
                request.update(processed_tick=event.get('movement_tick'),
                               disposition=event.get('disposition'), reason=event.get('reason'))

    departures = []
    previous = None
    for row in frames:
        if row.get('phase') not in {'initial', 'navigation'}:
            continue
        if previous is not None and previous.get('on_ground') and row.get('on_ground') is False:
            lo, hi = previous['movement_tick'], row['movement_tick']
            jumps = [s['movement_tick_id'] for s in row.get('input_samples', ())
                     if s.get('jump') and lo < s['movement_tick_id'] <= hi]
            # A gap cannot locate the body's departure, even with jump input.
            takeoff = hi if hi == lo + 1 else None
            departures.append(dict(takeoff_tick=takeoff, observed_airborne_tick=hi,
                previous_grounded_tick=lo, applied_jump_ticks=jumps,
                takeoff_source=('observation_gap' if takeoff is None else
                                'applied_jump_and_airborne' if jumps else 'on_ground_transition'),
                action=action_at(row)))
        previous = row

    windows = []
    used_departures = set()
    for request in sorted(requests.values(), key=lambda r: r.get('processed_tick') or -1, reverse=True):
        if request.get('disposition') != 'applied':
            continue
        subject = subjects.get(request['identity'])
        departure = next((d for i, d in enumerate(departures) if i not in used_departures
            and subject is not None and action_subject(d['action']) == subject
            and request.get('processed_tick') is not None
            and d['observed_airborne_tick'] > request['processed_tick']), None)
        if departure is not None:
            used_departures.add(departures.index(departure))
        window = dict(**request, subject_id=subject,
            takeoff_tick=None if departure is None else departure['takeoff_tick'],
            action=None if departure is None else departure['action'], departure=departure)
        window['missing'] = [key for key in ('basis_tick', 'takeoff_tick', 'subject_id')
                             if window.get(key) is None]
        windows.append(window)
    return sorted(windows, key=lambda w: w.get('processed_tick') or -1)


def window_membership(change, window):
    """Changes occur in (previous observation, current observation]; basis is excluded."""
    basis, takeoff = window.get('basis_tick'), window.get('takeoff_tick')
    if basis is None or takeoff is None:
        return None
    lo, hi = change['previous_movement_tick'], change['movement_tick']
    if hi <= basis or lo >= takeoff:
        return False
    if lo >= basis and hi <= takeoff:
        return True
    return None  # Observation gap straddles a window boundary.


def analyze_trial(trial, frames):
    navigation = [r for r in frames if r.get('phase') in {'initial', 'navigation'}]
    windows = solve_windows(frames)
    missing = [key for key in ('food_points', 'saturation_points', 'status_effects', 'motion_solve_timing')
               if not navigation or any(key not in r or r[key] is None for r in navigation)]
    changes = [] if any(k in missing for k in ('food_points', 'saturation_points')) else resource_changes(navigation)
    for change in changes:
        row = next(r for r in navigation if r['movement_tick'] == change['movement_tick'])
        change['action'] = action_at(row)
        change['solve_windows'] = [dict(identity=w['identity'],
            basis_tick=w.get('basis_tick'), takeoff_tick=w['takeoff_tick'],
            action=w['action'], within=window_membership(change, w)) for w in windows]
        answers = [w['within'] for w in change['solve_windows']]
        change['in_solve_window'] = (True if True in answers else None
                                    if None in answers or 'motion_solve_timing' in missing else False)
    rejections, seen = [], set()
    for row in frames:
        for event in row.get('motion_solve_timing', ()):
            if (event['event'] == 'coordinator_processed_result'
                    and is_entry_rejection(event.get('reason'))):
                key = (event.get('movement_tick'), event['identity'], event.get('reason'))
                if key not in seen:
                    rejections.append(dict(movement_tick=key[0], identity=key[1], reason=key[2],
                                           source='coordinator_processed_result'))
                    seen.add(key)
        reason = row.get('reason') or ''
        # Older recordings may only retain the terminal reason. Do not invent a decision tick.
        if is_entry_rejection(reason) and not any(r['reason'] in reason for r in rejections):
            key = (row['movement_tick'], reason)
            if key not in seen:
                rejections.append(dict(movement_tick=None, observed_tick=row['movement_tick'],
                                       reason=reason, source='frame_reason_only'))
                seen.add(key)
    return dict(id=trial['id'], passed=trial.get('passed'), outcome=trial.get('outcome'),
        reason=trial.get('reason'), movement_ticks=trial.get('movement_ticks'), damage=trial.get('damage'),
        resource_drain=trial.get('resource_drain'), missing=missing,
        resource_changes=changes, solve_windows=windows, entry_rejections=rejections)


def build_report(run_directory):
    directory = Path(run_directory)
    summaries = sorted(directory.rglob('d138-continuity-summary.json'))
    if not summaries:
        raise ValueError(f'no d138-continuity-summary.json under {directory}')
    reports = []
    for path in summaries:
        summary = json.loads(path.read_text(encoding='utf-8'))
        frames_path = path.with_name('d138-continuity-frames.jsonl')
        frames = ([json.loads(line) for line in frames_path.read_text(encoding='utf-8').splitlines()
                   if line.strip()] if frames_path.exists() else [])
        reports.append(dict(source=str(path), d143_resource=summary.get('d143_resource'),
            d143_resource_food=summary.get('d143_resource_food'),
            missing=[key for key in ('d143_resource', 'd143_resource_food') if key not in summary],
            trials=[analyze_trial(t, [r for r in frames if r.get('trial') == t['id']])
                    for t in summary['trials']]))
    return dict(run_directory=str(directory), runs=reports,
        window_definition='(job_anchor_movement_tick, actual_takeoff_tick]; observation gaps crossing a boundary are unknown',
        evidence_boundary='仅记录客户端观察到的变化；同窗不证明资源导致拒绝。起跳取相邻 tick 的离地观察，并保留实际跳跃输入；跨 tick 缺口不推算起跳。')


def markdown_report(report):
    lines = ['# Fabric 资源变化与起跳窗口', '', report['evidence_boundary'], '',
        '窗口为（求解依据 tick，实际起跳 tick]。跨窗口边界的观察缺口记为无法确定。', '']
    for run in report['runs']:
        lines += [f"来源：`{run['source']}`", '',
            f"资源场景：{run['d143_resource'] if run['d143_resource'] is not None else '缺失'}；"
            f"food 目标：{run['d143_resource_food'] if run['d143_resource_food'] is not None else '缺失'}。", '',
            '| 地形 | 成功 | 总 tick | 伤害 | 资源变化 / 窗口内 | 入口拒绝 | 缺失字段 |',
            '|---|---|---|---|---|---|---|']
        for trial in run['trials']:
            changes, refusals = trial['resource_changes'], trial['entry_rejections']
            counts = ('缺失' if any(k in trial['missing'] for k in ('food_points', 'saturation_points'))
                      else f"{len(changes)} / {sum(c['in_solve_window'] is True for c in changes)}")
            lines.append(f"| {trial['id']} | {trial['passed']} | {trial['movement_ticks']} | {trial['damage']} | "
                f"{counts} | {len(refusals)} | "
                f"{', '.join(trial['missing']) or '无'} |")
        lines.append('')
        for trial in run['trials']:
            for change in trial['resource_changes']:
                status = {True: '窗口内', False: '窗口外', None: '无法确定'}[change['in_solve_window']]
                lines.append(f"- {trial['id']} tick {change['movement_tick']}：{change['before']} → "
                    f"{change['after']}；动作 {change['action']}；{status}。")
            for rejection in trial['entry_rejections']:
                tick = rejection['movement_tick']
                lines.append(f"- {trial['id']} 入口拒绝 tick {tick if tick is not None else '缺失'}："
                             f"`{rejection['reason']}`。")
    lines += ['', '逐次窗口、动作及缺失端点见同名 JSON。旧帧缺少资源字段时，变化次数无法判断。', '']
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_directory', type=Path)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args(argv)
    report = build_report(args.run_directory)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    for suffix, content in (('json', json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n'),
                            ('md', markdown_report(report))):
        (args.output_dir / f'd143-resource-window-report.{suffix}').write_text(
            content, encoding='utf-8', newline='\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
