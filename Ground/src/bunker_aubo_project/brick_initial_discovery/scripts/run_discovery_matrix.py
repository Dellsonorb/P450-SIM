#!/usr/bin/env python3
import datetime
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

import yaml


WORKSPACE = Path(__file__).resolve().parents[4]
PACKAGE = Path(__file__).resolve().parents[1]


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, sort_keys=True) + '\n')


def source_hash():
    digest = hashlib.sha256()
    for path in sorted(PACKAGE.rglob('*')):
        if (not path.is_file() or '__pycache__' in path.parts or
                path.suffix in ('.pyc', '.pyo')):
            continue
        digest.update(str(path.relative_to(PACKAGE)).encode())
        digest.update(path.read_bytes())
    return digest.hexdigest()


def run_trial(item, output):
    result = output / (item['id'] + '.json')
    log = output / (item['id'] + '.log')
    if result.exists():
        result.unlink()
    arguments = {
        'scenario_id': item['id'], 'brick_x': item['brick_x'],
        'brick_y': item['brick_y'], 'brick_yaw': item['brick_yaw'],
        'expect_success': str(item['expect_success']).lower(),
        'result_file': '/ws/' + str(result.relative_to(WORKSPACE)),
    }
    launch_args = ' '.join('{}:={}'.format(key, value)
                           for key, value in arguments.items())
    name = 'v04_discovery_{}_{}'.format(os.getpid(), item['id'])
    command = [
        'docker', 'run', '--rm', '--name', name, '--gpus', 'all',
        '--network=host', '--ipc=host', '-e',
        'DISPLAY=' + os.environ.get('DISPLAY', ':0'), '-e',
        'QT_X11_NO_MITSHM=1', '-e', 'NVIDIA_DRIVER_CAPABILITIES=all',
        '-v', '/tmp/.X11-unix:/tmp/.X11-unix:rw', '-v',
        str(WORKSPACE) + ':/ws', '-w', '/ws', 'bunker-aubo:melodic',
        'bash', '-lc',
        'umask 000; source /opt/ros/melodic/setup.bash; '
        'source /ws/vendor_ws/devel/setup.bash; '
        'source /ws/devel/setup.bash; '
        'roslaunch brick_initial_discovery initial_discovery_trial.launch ' +
        launch_args]
    with log.open('w') as stream:
        process = subprocess.Popen(command, stdout=stream,
                                   stderr=subprocess.STDOUT)
        try:
            code = process.wait(timeout=110)
        except subprocess.TimeoutExpired:
            subprocess.call(['docker', 'stop', '-t', '3', name],
                            stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL)
            process.wait(timeout=10)
            code = 124
    data = json.loads(result.read_text()) if result.exists() else {
        'scenario_id': item['id'], 'expect_success': item['expect_success'],
        'state': 'HARNESS_FAILED', 'detected': False, 'passed': False}
    data['container_exit_code'] = code
    data['passed'] = bool(data.get('passed') and code == 0)
    write_json(result, data)
    return data


def main():
    sys.path.insert(0, str(PACKAGE / 'src'))
    from brick_initial_discovery.validation import (
        acceptance_passed, matrix_has_required_coverage, summarize_trials)
    matrix = yaml.safe_load(
        (PACKAGE / 'config/discovery_scenarios.yaml').read_text())
    run_id = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    output = WORKSPACE / 'docs/results/ground_pick_v04_step2' / run_id
    output.mkdir(parents=True)
    trials = []
    for index, item in enumerate(matrix['scenarios'], 1):
        print('[{}/{}] {}'.format(index, len(matrix['scenarios']), item['id']),
              flush=True)
        trial = run_trial(item, output)
        trials.append(trial)
        print(json.dumps(trial, sort_keys=True), flush=True)
    summary = summarize_trials(trials)
    passed = (acceptance_passed(summary, 15, 3) and
              matrix_has_required_coverage(matrix))
    artifact = {
        'run_id': run_id, 'summary': summary, 'trials': trials,
        'acceptance_passed': passed,
        'provenance': {
            'git_head': subprocess.check_output(
                ['git', 'rev-parse', 'HEAD'], cwd=str(WORKSPACE),
                text=True).strip(),
            'git_status': subprocess.check_output(
                ['git', 'status', '--short'], cwd=str(WORKSPACE),
                text=True).splitlines(),
            'source_tree_sha256': source_hash(),
            'docker_image_id': subprocess.check_output(
                ['docker', 'image', 'inspect', 'bunker-aubo:melodic',
                 '--format', '{{.Id}}'], text=True).strip(),
            'scenario_config': matrix,
        },
    }
    write_json(output / 'summary.json', artifact)
    print('results:', output, flush=True)
    return 0 if artifact['acceptance_passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
