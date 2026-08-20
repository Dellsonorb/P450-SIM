from __future__ import division


def _stats(values):
    if not values:
        return {'mean': None, 'median': None, 'max': None}
    ordered = sorted(float(value) for value in values)
    middle = len(ordered) // 2
    median = ordered[middle] if len(ordered) % 2 else \
        0.5 * (ordered[middle - 1] + ordered[middle])
    return {'mean': sum(ordered) / len(ordered), 'median': median,
            'max': ordered[-1]}


def summarize_trials(trials):
    valid = [item for item in trials if item['expect_success']]
    controls = [item for item in trials if not item['expect_success']]
    detected = [item for item in valid if item.get('detected')]
    ready_records = [item.get('ready_motion') for item in trials
                     if item.get('ready_motion') is not None]
    motion_records = [record for item in trials
                      for record in item.get('motion_history', [])]
    per_view = {}
    for name in sorted(set(record.get('view') for record in motion_records)):
        records = [record for record in motion_records
                   if record.get('view') == name]
        successes = sum(bool(record.get('success')) for record in records)
        per_view[name] = {
            'attempts': len(records),
            'successes': successes,
            'failures': len(records) - successes,
            'success_rate': 0.0 if not records else
            successes / len(records),
            'arrival_max_error': _stats([
                record['arrival_max_error'] for record in records
                if record.get('arrival_max_error') is not None]),
            'duration': _stats([record['duration'] for record in records
                                if record.get('duration') is not None]),
            'planned_duration': _stats([
                record['planned_duration'] for record in records
                if record.get('planned_duration') is not None]),
        }
    ready_successes = sum(bool(record.get('success'))
                          for record in ready_records)
    motion_successes = sum(bool(record.get('success'))
                           for record in motion_records)
    return {
        'trial_count': len(trials),
        'valid_trials': len(valid),
        'control_trials': len(controls),
        'detections': len(detected),
        'detection_success_rate': 0.0 if not valid else
        len(detected) / len(valid),
        'safe_rejections': sum(not item.get('detected', False)
                               for item in controls),
        'xy_error': _stats([item['xy_error'] for item in detected]),
        'z_error': _stats([item['z_error'] for item in detected]),
        'position_error': _stats(
            [item['position_error'] for item in detected]),
        'yaw_error': _stats([item['yaw_error'] for item in detected]),
        'search_time': _stats([item['search_time'] for item in trials
                               if item.get('search_time') is not None]),
        'ready_motion': {
            'attempts': len(ready_records),
            'successes': ready_successes,
            'failures': len(ready_records) - ready_successes,
            'success_rate': 0.0 if not ready_records else
            ready_successes / len(ready_records),
            'arrival_max_error': _stats([
                record['arrival_max_error'] for record in ready_records
                if record.get('arrival_max_error') is not None]),
            'duration': _stats([record['duration']
                                for record in ready_records
                                if record.get('duration') is not None]),
        },
        'view_motion': {
            'attempts': len(motion_records),
            'successes': motion_successes,
            'failures': len(motion_records) - motion_successes,
            'success_rate': 0.0 if not motion_records else
            motion_successes / len(motion_records),
            'observed_views': len(per_view),
            'arrival_max_error': _stats([
                record['arrival_max_error'] for record in motion_records
                if record.get('arrival_max_error') is not None]),
            'duration': _stats([record['duration'] for record in motion_records
                                if record.get('duration') is not None]),
            'per_view': per_view,
        },
        'all_passed': all(item.get('passed', False) for item in trials),
    }


def acceptance_passed(summary, required_valid=15, required_controls=3):
    expected_trials = int(required_valid) + int(required_controls)
    return bool(
        summary.get('all_passed') and
        summary.get('valid_trials') == int(required_valid) and
        summary.get('control_trials') == int(required_controls) and
        summary.get('detections') == int(required_valid) and
        summary.get('safe_rejections') == int(required_controls) and
        summary.get('ready_motion', {}).get('attempts') == expected_trials and
        summary.get('ready_motion', {}).get('successes') == expected_trials and
        summary.get('view_motion', {}).get('failures') == 0 and
        summary.get('view_motion', {}).get('observed_views') == 9)


def matrix_has_required_coverage(matrix):
    valid = [item for item in matrix.get('scenarios', [])
             if item.get('expect_success')]
    if not valid:
        return False
    xs = [float(item['brick_x']) for item in valid]
    ys = [float(item['brick_y']) for item in valid]
    yaws = [float(item['brick_yaw']) for item in valid]
    return bool(min(xs) <= 0.75 and max(xs) >= 1.65 and
                min(ys) <= -0.50 and max(ys) >= 0.50 and
                min(yaws) <= -1.0 and max(yaws) >= 1.4)
