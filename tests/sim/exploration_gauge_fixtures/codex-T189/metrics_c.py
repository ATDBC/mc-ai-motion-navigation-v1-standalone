"""T187c measurements from observed frames; no inferred stall classification."""
from __future__ import annotations
from collections import Counter
import math


def _stats(values):
    values = list(values)
    if not values:
        return dict(p50=None, p95=None, max=None, count=0)
    import numpy as np
    return dict(p50=float(np.percentile(values, 50)),
                p95=float(np.percentile(values, 95)), max=max(values), count=len(values))


def _sample(frame):
    wanted = {tuple(p) for p in frame.get('s_unknown_after', frame.get('s_unknown', ()))} 
    question_statuses = [p for p in frame.get('s_statuses', ()) if tuple(p['position']) in wanted]
    return dict(tick=frame['movement_tick'], loop_tick=frame.get('loop_tick'),
                body=frame.get('position'),
                yaw_degrees=math.degrees(frame.get('yaw_radians', 0)),
                pitch_degrees=math.degrees(frame.get('pitch_radians', 0)),
                velocity=frame.get('velocity'), horizontal_speed=frame.get('horizontal_speed'),
                displacement=frame.get('displacement'),
                session_state=frame.get('report_state'),
                session_reason=frame.get('report_reason'),
                s=frame.get('s'), s_position=frame.get('s_position'),
                s_distance=frame.get('s_distance'),
                s_unknown_count=len(frame.get('s_unknown_after', frame.get('s_unknown', ()))),
                question_sample=question_statuses[:8],
                missing_cells=frame.get('missing_cells', ()),
                missing_statuses=frame.get('missing_statuses', ())[:8],
                navigation_goal_revision=frame.get('navigation_goal_revision'),
                prototype_goal_revision=frame.get('prototype_goal_revision'))


def _revision_intervals(frames, field):
    intervals = []
    active = []
    def finish():
        if active:
            counts = Counter((p.get(field), p.get('navigation_goal_revision')) for p in active)
            intervals.append(dict(start_tick=active[0]['movement_tick'],
                                  end_tick=active[-1]['movement_tick'], ticks=len(active),
                                  start_body=active[0].get('position'), end_body=active[-1].get('position'),
                                  version_pairs=[dict(prototype=p, navigation=n, ticks=c)
                                                 for (p, n), c in counts.items()]))
            active.clear()
    previous = None
    for frame in frames:
        tick = frame['movement_tick']
        p, n = frame.get(field), frame.get('navigation_goal_revision')
        if previous is not None and tick != previous + 1:
            finish()
        if p is not None and n is not None and p != n:
            active.append(frame)
        else:
            finish()
        previous = tick
    finish()
    return intervals


def _corner_evidence(row, frames):
    if row['task']['name'] not in ('corner', 'corner-back'):
        return None
    near = [f for f in frames if f.get('position') and f['position'][2] >= 17.]
    leg = [f for f in near if f['position'][0] >= 2.]
    answers, examples = Counter(), {}
    by_cell = {}
    changed = []
    for f in near:
        for answer in f.get('observation', {}).get('answers', ()):
            x, y, z = answer['position']
            if x >= 2 and z in (18, 19) and 64 <= y <= 65:
                status = answer['status']
                answers[status] += 1
                sample = dict(tick=f['movement_tick'], body=f['position'],
                              yaw_degrees=math.degrees(f.get('yaw_radians', 0)),
                              cell=answer['position'], status=status,
                              displacement=f.get('displacement'))
                examples.setdefault(status, sample)
                cell = tuple(answer['position'])
                before = by_cell.get(cell)
                if before and before['status'] != status and len(changed) < 8:
                    changed.append(dict(before=before, after=sample))
                by_cell[cell] = sample
    return dict(near_corner_first_tick=near[0]['movement_tick'] if near else None,
                horizontal_leg_first_tick=leg[0]['movement_tick'] if leg else None,
                fresh_forward_air_answer_counts=dict(answers), examples=examples,
                answer_transitions=changed,
                evidence='未到转角附近，实际转角视野未测' if not near else
                '记录转角附近前方格的实际答复；身体和朝向可能同时改变，不能单独归因于转头')


def _submission_distance(submission, frames):
    distance = submission.get('distance', submission.get('s_distance'))
    if distance is not None:
        return distance
    position = submission.get('position')
    body = submission.get('body_position')
    if body is None:
        # The callback uses the observed body before the post-control frame.
        # A pre_s_distance is usable only if explicitly recorded for that tick.
        for frame in frames:
            if frame.get('loop_tick') == submission.get('tick'):
                if frame.get('s_position') == position:
                    return frame.get('pre_s_distance')
    if body is not None and position is not None:
        return math.hypot(body[0] - position[0], body[2] - position[2])
    return None


def _final_window(frames):
    block = frames[-100:]
    if not block:
        return None
    last = block[-1]
    wanted = {tuple(p) for p in last.get('s_unknown_after', last.get('s_unknown', ()))} 
    question_statuses = [p for p in last.get('s_statuses', ()) if tuple(p['position']) in wanted]
    return dict(start_tick=block[0]['movement_tick'], end_tick=last['movement_tick'],
                frame_count=len(block),
                position_min=[min(f['position'][axis] for f in block) for axis in range(3)],
                position_max=[max(f['position'][axis] for f in block) for axis in range(3)],
                horizontal_speed=_stats(f['horizontal_speed'] for f in block
                                        if f.get('horizontal_speed') is not None),
                displacement=_stats(f['displacement'] for f in block
                                   if f.get('displacement') is not None),
                reason_frame_counts=dict(Counter(str(f.get('report_reason')) for f in block)),
                final=_sample(last),
                final_question_cells=last.get('s_unknown_after', last.get('s_unknown', ())),
                final_question_statuses=question_statuses,
                final_question_status_counts=dict(Counter(p.get('status', 'no_answer')
                                                          for p in question_statuses)),
                final_missing_cells=last.get('missing_cells', ()),
                final_missing_statuses=last.get('missing_statuses', ()),
                final_revision=dict(navigation=last.get('navigation_goal_revision'),
                                    prototype=last.get('prototype_goal_revision'),
                                    request=last.get('request_goal_revision'),
                                    route=last.get('active_route_goal_revision')))


def enrich(row, frames):
    """Summarize full frame evidence before successful traces are discarded."""
    total, counts, examples = Counter(), Counter(), {}
    by_tick = {f['movement_tick']: f for f in frames}
    for stall in row.get('stalls', ()):
        labels, samples, statuses = Counter(), {}, Counter()
        block = [by_tick[t] for t in range(stall['start_tick'], stall['end_tick'] + 1)
                 if t in by_tick]
        if len(block) != stall['ticks']:
            raise AssertionError('T187c stall frame coverage is incomplete')
        for frame in block:
            reason = str(frame.get('report_reason'))
            labels[reason] += 1
            samples.setdefault(reason, _sample(frame))
            examples.setdefault(reason, _sample(frame))
            statuses.update(p.get('status', 'no_answer') for p in frame.get('s_statuses', ()))
        for name in ('category', 'category_frame_counts', 'examples'):
            stall.pop(name, None)
        stall.update(reason_frame_counts=dict(labels), reason_examples=samples,
                     status_counts=dict(statuses))
        total.update(labels)
        counts.update(labels.keys())
    intervals = _revision_intervals(frames, 'prototype_goal_revision')
    latest = _revision_intervals(frames, 'prototype_latest_submitted_revision')
    submissions = [s for s in row.get('submissions', ()) if s.get('accepted')]
    frontier_submissions = [s for s in submissions
                            if not s.get('is_final_goal', s.get('target') == 'G')]
    submission_distances = [_submission_distance(s, frames) for s in frontier_submissions]
    for field in list(row):
        if field.startswith('category_'):
            row.pop(field)
    row.update(
        revision_comparison_frames=sum(f.get('prototype_goal_revision') is not None and
                                       f.get('navigation_goal_revision') is not None for f in frames),
        revision_observed_frames=len(frames),
        stall_reason_frame_counts=dict(total), stall_reason_stall_counts=dict(counts),
        stall_reason_examples=examples,
        revision_mismatches=[r for r in intervals if r['ticks'] > 20],
        revision_mismatch_longest_ticks=max((r['ticks'] for r in intervals), default=0),
        revision_mismatch_tick_count=sum(r['ticks'] for r in intervals),
        latest_submission_revision_mismatches=[r for r in latest if r['ticks'] > 20],
        latest_submission_revision_mismatch_longest_ticks=max((r['ticks'] for r in latest), default=0),
        s_distance=_stats(f['s_distance'] for f in frames if f.get('s_distance') is not None),
        s_frontier_distance=_stats(f['s_distance'] for f in frames
                                   if f.get('s_distance') is not None and f.get('s') not in (None, 'G')),
        submitted_s_distance=_stats(d for d in submission_distances if d is not None),
        submitted_s_distance_unmeasured_count=sum(d is None for d in submission_distances),
        frontier_submission_count=len(frontier_submissions),
        final_goal_submission_count=len(submissions) - len(frontier_submissions),
        final_goal_first_submit_tick=min((s['tick'] for s in submissions
                                         if s.get('is_final_goal', s.get('target') == 'G')), default=None),
        corner_visibility=_corner_evidence(row, frames),
        final_window_summary=_final_window(frames) if row.get('result') != 'arrived' else None)
    if sum(total.values()) != row.get('stall_ticks', 0):
        raise AssertionError('T187c reason counts do not cover all low-displacement stall frames')
    return row
