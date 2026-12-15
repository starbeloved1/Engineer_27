"""Accumulate snapshots, never sum cumulative planning counters."""
from collections import Counter
from statistics import fmean


def update(summary, kind, data, stamp):
    if kind == 'status':
        phase = data['phase']
        if 'task_id' not in summary:
            name = {1: 'pick', 2: 'place', 3: 'exchange'}.get(data['task_type'], 'unknown')
            summary.update(task_id=data['task_id'], vision_token=data['vision_token'],
                           type='multi_pick' if data['multi_target'] else name,
                           automatic=data['automatic'], execution_mode=data['execution_mode'])
        summary.update(phase=phase, stage=data['stage'], target_id=data['target_id'],
                       pick_index=data['pick_index'], message=data['message'])
        if phase in (8, 9):
            summary.setdefault('sampling_start_ns', stamp)
        elif 'sampling_start_ns' in summary:
            summary.setdefault('sampling_s', (stamp-summary['sampling_start_ns']) / 1e9)
        if phase in (5, 6, 7):
            summary['result'] = {5: 'succeeded', 6: 'failed', 7: 'canceled'}[phase]
            summary['end_ns'] = stamp
            if phase == 6:
                summary['failure_reason'] = data['message']
                summary['failed_target'] = data['target_id'] if data['pick_index'] else None
                # Keep uncertain failures separate from confirmed sampling/planner failures.
                summary['failure_stage'] = summary.get('last_active', 'unknown')
        else:
            summary['last_active'] = {8: 'vision', 9: 'vision', 1: 'planning', 3: 'execution',
                                      10: 'storage'}.get(phase, 'other')
    elif kind == 'icp':
        update_icp(summary.setdefault('vision', {}), data)
    elif kind == 'layout':
        summary.setdefault('vision_layout', {}).update(
            samples=data['samples'], valid=data['valid'], observed=data['observed'],
            observation_count=data['observation_count'], radius_mm=data['radius']*1000,
            fitting_error_mm=data['fitting_error']*1000)
    elif kind == 'planning':
        rows = summary.setdefault('planning', {})
        attempt = data.get('plan_attempt', 0)
        key = str(data['pick_index']) + (f'_{attempt}' if attempt else '')
        rows[key] = {k: v for k, v in data.items()
                     if k not in ('paths', 'examples', 'header', 'by_direction')}
        total = sum(row['elapsed'] for row in rows.values())
        summary['planning_compute_seconds'] = total
        if 'queue' not in summary:
            summary['planning_blocking_seconds'] = total
    elif kind == 'queue':
        plans = data['plans']
        summary['queue'] = plans
        retried = [p for p in plans if p['planning_source'] == 2]
        summary.update(
            planning_blocking_seconds=sum(p['blocking_seconds'] for p in plans),
            background_wait_seconds=sum(p['waiting_seconds'] for p in plans),
            background_hits=sum(p['cache_hit'] for p in plans),
            background_misses=sum(p['planning_source'] == 2 or (
                p['planning_source'] == 1 and p['state'] == 5 and
                p['pick_index'] <= data['current_pick']) for p in plans),
            replan_count=len(retried),
            replan_reasons=[p['invalidation_reason'] for p in retried])


def aggregate(tasks):
    planned = [p for t in tasks for p in t.get('planning', {}).values()]
    def mean(values):
        return fmean(values) if values else None
    return dict(tasks=len(tasks), results=dict(Counter(t['result'] for t in tasks)),
                failed_by_stage=dict(Counter(t['failure_stage'] for t in tasks if t['result'] == 'failed')),
                mean_sampling_s=mean([t['sampling_s'] for t in tasks if 'sampling_s' in t]),
                mean_planning_s=mean([p['elapsed'] for p in planned]),
                mean_candidates=mean([p['candidates'] for p in planned]),
                mean_detour_ratio=mean([p['detour_ratio'] for p in planned if p['tcp_distance'] > 1e-8]),
                index=[{k: t.get(k) for k in ('directory', 'task_id', 'type', 'result', 'failure_reason')}
                       for t in tasks])


def update_icp(stats, data):
    frames = stats.get('frames', 0) + 1
    stats['frames'] = frames
    stats['valid_frames'] = stats.get('valid_frames', 0) + int(data['reason'] == 'ok')
    mean = stats.get('mean_frame_ms', 0)
    stats['mean_frame_ms'] = mean + (data['frame_ms']-mean) / frames
    stats['max_frame_ms'] = max(data['frame_ms'], stats.get('max_frame_ms', 0))
    reasons = stats.setdefault('reasons', {})
    reasons[data['reason']] = reasons.get(data['reason'], 0) + 1
    for row in data.get('rois', []):
        key = str(row['roi_id'])
        roi = stats.setdefault('rois', {}).setdefault(key, dict(frames=0, accepted=0, mean_ms=0, rejected={}))
        roi['frames'] += 1
        roi['mean_ms'] += (row['total_ms'] - roi['mean_ms']) / roi['frames']
        if row['accepted']:
            roi['accepted'] += 1
        else:
            rejected = roi['rejected']
            rejected[row['reason']] = rejected.get(row['reason'], 0) + 1
