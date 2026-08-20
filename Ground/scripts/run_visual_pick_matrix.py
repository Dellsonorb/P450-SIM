#!/usr/bin/env python3
"""Run isolated Gazebo visual-pick trials and aggregate their outcomes."""

import argparse
import datetime
import json
import os
import pathlib
import subprocess
import sys
import time

import yaml


WORKSPACE = pathlib.Path(__file__).resolve().parents[1]
PACKAGE = WORKSPACE / 'src/bunker_aubo_project/brick_visual_pick'
sys.path.insert(0, str(PACKAGE / 'src'))

from brick_visual_pick.matrix_report import (acceptance_passed,  # noqa: E402
                                             build_matrix_summary)


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    with temporary.open('w') as stream:
        json.dump(value, stream, indent=2, sort_keys=True)
        stream.write('\n')
    temporary.replace(path)


def command_output(command):
    return subprocess.check_output(command, cwd=str(WORKSPACE),
                                   text=True).strip()


def provenance(matrix):
    try:
        git_sha = command_output(['git', 'rev-parse', 'HEAD'])
        git_status = command_output(['git', 'status', '--short'])
    except (OSError, subprocess.CalledProcessError):
        git_sha, git_status = '', 'unavailable'
    try:
        image_id = command_output([
            'docker', 'image', 'inspect', 'bunker-aubo:melodic',
            '--format', '{{.Id}}'])
    except (OSError, subprocess.CalledProcessError):
        image_id = ''
    return {
        'git_head': git_sha,
        'git_dirty': bool(git_status),
        'git_status': git_status.splitlines(),
        'docker_image': 'bunker-aubo:melodic',
        'docker_image_id': image_id,
        'scenario_config': matrix,
        'command': './scripts/run_visual_pick_matrix.py',
    }


def markdown(summary, control):
    rates = summary['rates']
    worst = summary['worst_pose_case']
    slowest = summary['slowest_case']
    lines = [
        '# Ground-only V0.2 Visual Pick Matrix', '',
        '- Valid trials: {}'.format(rates['trial_count']),
        '- Perception success: {:.1%}'.format(rates['perception_rate']),
        '- Planning success: {:.1%}'.format(rates['planning_rate']),
        '- Grasp success: {:.1%}'.format(rates['grasp_rate']),
        '- End-to-end success: {:.1%}'.format(rates['end_to_end_rate']),
        '- Failure counts: `{}`'.format(json.dumps(
            rates['failure_counts'], sort_keys=True)), '',
    ]
    if worst:
        lines.extend([
            'Worst pose-error case: `{}` (position {:.3f} mm, XY {:.3f} mm, '
            'Z {:.3f} mm, yaw {:.3f} deg).'.format(
                worst['scenario_id'],
                1000.0 * worst['pose_error']['position'],
                1000.0 * worst['pose_error']['xy'],
                1000.0 * worst['pose_error']['z'],
                57.295779513 * worst['pose_error']['yaw']), '',
        ])
    if slowest:
        lines.extend([
            'Slowest case: `{}` ({:.2f} s).'.format(
                slowest['scenario_id'], slowest['wall_duration']), '',
        ])
    lines.extend(['## Failed cases', ''])
    if summary['failed_cases']:
        for item in summary['failed_cases']:
            lines.append('- `{}`: {} — {}'.format(
                item['scenario_id'], item['failure_type'],
                item['failure_detail']))
    else:
        lines.append('- None')
    lines.extend(['', '## Rejection safety control', ''])
    if control:
        lines.append('- `{}`: status `{}`, control_safe `{}`.'.format(
            control['scenario_id'], control['status'],
            control['control_safe']))
    else:
        lines.append('- Not run')
    lines.append('')
    return '\n'.join(lines)


def run_trial(scenario, result_path, log_path, expect_pose, timeout):
    if result_path.exists():
        result_path.unlink()
    relative_result = result_path.relative_to(WORKSPACE)
    container_name = 'visual_pick_matrix_{}_{}'.format(
        os.getpid(), scenario['id'].replace('-', '_'))
    command = [
        'docker', 'run', '--rm', '--name', container_name,
        '--gpus', 'all', '--network=host', '--ipc=host',
        '-e', 'DISPLAY={}'.format(os.environ.get('DISPLAY', ':0')),
        '-e', 'QT_X11_NO_MITSHM=1',
        '-e', 'NVIDIA_DRIVER_CAPABILITIES=all',
        '-v', '/tmp/.X11-unix:/tmp/.X11-unix:rw',
        '-v', '{}:/ws'.format(WORKSPACE), '-w', '/ws',
        'bunker-aubo:melodic', 'bash', '-lc',
        ('source /opt/ros/melodic/setup.bash; '
         'source /ws/vendor_ws/devel/setup.bash; '
         'source /ws/devel/setup.bash; '
         'roslaunch brick_visual_pick visual_pick_trial.launch '
         'scenario_id:={sid} brick_x:={x} brick_y:={y} brick_yaw:={yaw} '
         'expect_pose:={expect} result_file:=/ws/{result}').format(
             sid=scenario['id'], x=scenario['x'], y=scenario['y'],
             yaw=scenario['yaw'], expect=str(expect_pose).lower(),
             result=relative_result),
    ]
    started = time.time()
    with log_path.open('w') as log_stream:
        process = subprocess.Popen(command, stdout=log_stream,
                                   stderr=subprocess.STDOUT)
        try:
            return_code = process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            subprocess.run(['docker', 'stop', '-t', '5', container_name],
                           stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL, check=False)
            process.wait(timeout=15)
            return_code = 124
    if result_path.exists() and return_code == 0:
        with result_path.open() as stream:
            result = json.load(stream)
        if (result.get('scenario_id') != scenario['id'] or
                bool(result.get('expect_pose')) != bool(expect_pose)):
            result = None
    else:
        result = None
    if result is None:
        result = {
            'scenario_id': scenario['id'], 'expect_pose': expect_pose,
            'perception_success': False, 'planning_success': False,
            'grasp_success': False, 'end_to_end_success': False,
            'failure_type': 'harness_failed',
            'failure_detail': 'container exit {} without result'.format(
                return_code), 'wall_duration': time.time() - started,
            'pose_error': None, 'control_safe': False,
        }
    result['input_pose'] = {
        'x': scenario['x'], 'y': scenario['y'], 'yaw': scenario['yaw']}
    result['container_exit_code'] = return_code
    write_json(result_path, result)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--timeout', type=float, default=120.0)
    parser.add_argument('--output-dir')
    args = parser.parse_args()

    with (PACKAGE / 'config/visual_pick_scenarios.yaml').open() as stream:
        matrix = yaml.safe_load(stream)
    scenarios = matrix['valid_scenarios']
    run_id = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    output = pathlib.Path(args.output_dir) if args.output_dir else (
        WORKSPACE / 'docs/results/visual_pick_e2e' / run_id)
    output.mkdir(parents=True, exist_ok=True)

    results = []
    for index, scenario in enumerate(scenarios, 1):
        print('[{}/{}] starting {}'.format(
            index, len(scenarios), scenario['id']), flush=True)
        result = run_trial(
            scenario, output / (scenario['id'] + '.json'),
            output / (scenario['id'] + '.log'), True, args.timeout)
        results.append(result)
        print('[{}/{}] {} perception={} planning={} grasp={} e2e={} '
              'duration={:.2f}s'.format(
                  index, len(scenarios), scenario['id'],
                  result['perception_success'], result['planning_success'],
                  result['grasp_success'], result['end_to_end_success'],
                  result['wall_duration']), flush=True)

    scenario = matrix['rejection_control']
    print('[control] starting {}'.format(scenario['id']), flush=True)
    control = run_trial(
        scenario, output / (scenario['id'] + '.json'),
        output / (scenario['id'] + '.log'), False, args.timeout)
    print('[control] {} status={} safe={}'.format(
        scenario['id'], control.get('status'),
        control.get('control_safe')), flush=True)

    summary = build_matrix_summary(results)
    artifact = {
        'run_id': run_id, 'valid_trials': results,
        'summary': summary, 'rejection_control': control,
        'provenance': provenance(matrix),
    }
    write_json(output / 'summary.json', artifact)
    (output / 'SUMMARY.md').write_text(markdown(summary, control))
    print('results: {}'.format(output), flush=True)
    return 0 if acceptance_passed(summary, len(scenarios), control) else 1


if __name__ == '__main__':
    raise SystemExit(main())
