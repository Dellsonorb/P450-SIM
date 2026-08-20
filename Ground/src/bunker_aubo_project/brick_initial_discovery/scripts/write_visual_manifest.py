#!/usr/bin/env python3
import argparse
import hashlib
import json
import subprocess
from pathlib import Path


PACKAGE = Path(__file__).resolve().parents[1]
WORKSPACE = Path(__file__).resolve().parents[4]


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def source_hash():
    digest = hashlib.sha256()
    for path in sorted(PACKAGE.rglob('*')):
        if (not path.is_file() or '__pycache__' in path.parts or
                path.suffix in ('.pyc', '.pyo')):
            continue
        digest.update(str(path.relative_to(PACKAGE)).encode())
        digest.update(path.read_bytes())
    return digest.hexdigest()


def terminal_statuses(log_text):
    marker = '[INITIAL_DISCOVERY] '
    statuses = []
    for line in log_text.splitlines():
        if marker not in line:
            continue
        candidate = line.split(marker, 1)[1].strip()
        try:
            payload = json.loads(candidate)
        except json.JSONDecodeError:
            continue
        if payload.get('state') in ('FOUND', 'REJECTED'):
            statuses.append(payload)
    return statuses


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run_dir', type=Path)
    parser.add_argument('--scenario-id', required=True)
    parser.add_argument('--state', default='FOUND')
    parser.add_argument('--view', required=True)
    args = parser.parse_args()
    summary_path = args.run_dir / 'summary.json'
    summary = json.loads(summary_path.read_text())
    current_source = source_hash()
    recorded_source = summary['provenance']['source_tree_sha256']
    if current_source != recorded_source:
        raise SystemExit('source hash differs from matrix evidence')
    trial = next((item for item in summary['trials']
                  if item['scenario_id'] == args.scenario_id), None)
    if (trial is None or not trial.get('passed') or
            trial.get('state') != args.state or
            trial.get('view') != args.view):
        raise SystemExit('visual scenario has no passing matrix trial')
    log_path = args.run_dir / 'visual_demo.log'
    log_text = log_path.read_text(errors='replace')
    matches = [payload for payload in terminal_statuses(log_text)
               if payload.get('scenario_id') == args.scenario_id and
               payload.get('state') == args.state and
               payload.get('view') == args.view]
    if len(matches) != 1:
        raise SystemExit('visual log does not contain requested terminal state')
    artifact_paths = [summary_path, log_path,
                      args.run_dir / 'gazebo_visual.png',
                      args.run_dir / 'rviz_visual.png']
    if not all(path.is_file() and path.stat().st_size > 0
               for path in artifact_paths):
        raise SystemExit('visual artifact is missing or empty')
    git_head = subprocess.check_output(
        ['git', 'rev-parse', 'HEAD'], cwd=str(WORKSPACE),
        text=True).strip()
    image_id = subprocess.check_output(
        ['docker', 'image', 'inspect', 'bunker-aubo:melodic',
         '--format', '{{.Id}}'], text=True).strip()
    if (git_head != summary['provenance']['git_head'] or
            image_id != summary['provenance']['docker_image_id']):
        raise SystemExit('visual environment differs from matrix evidence')
    manifest = {
        'scenario_id': args.scenario_id,
        'terminal_state': args.state,
        'accepted_view': args.view,
        'matrix_trial': trial,
        'terminal_status': matches[0],
        'source_tree_sha256': current_source,
        'git_head': git_head,
        'docker_image_id': image_id,
        'artifacts': {
            path.name: {'sha256': sha256_file(path),
                        'size_bytes': path.stat().st_size}
            for path in artifact_paths
        },
    }
    output = args.run_dir / 'visual_manifest.json'
    output.write_text(json.dumps(manifest, indent=2, sort_keys=True) + '\n')
    print(output)


if __name__ == '__main__':
    main()
