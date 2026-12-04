#!/usr/bin/env python3
"""Dry-run by default; execute starts a real recording with preflight checks."""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
from common import ROOT, git, read_json, require_domain, validate_attempt
from check_time_sync import check_local_time


def required_topics():
    return [t for t in read_json(ROOT / 'config/topics.json')['topics'] if t['bag_required']]


def command(output):
    return ['ros2', 'bag', 'record', '-o', str(output),
            '--qos-profile-overrides-path', str(ROOT / 'config/bag_qos.yaml'),
            *[t['name'] for t in required_topics()]]


def preflight_topics():
    text = subprocess.check_output(['ros2', 'topic', 'list', '-t'], text=True, timeout=30)
    actual = {}
    for line in text.splitlines():
        match = re.fullmatch(r'(\S+) \[(.*)\]', line.strip())
        if match:
            actual[match[1]] = [t.strip() for t in match[2].split(',')]
    for topic in required_topics():
        name = topic['name']
        if actual.get(name) != [topic['type']]:
            raise ValueError('Topic missing or type conflict: ' + name)
        info = subprocess.check_output(['ros2', 'topic', 'info', name], text=True, timeout=10)
        match = re.search(r'Publisher count:\s*(\d+)', info)
        if not match or int(match[1]) < 1:
            raise ValueError('No publisher: ' + name)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--attempt', required=True)
    parser.add_argument('--output-root', type=Path, default=ROOT / 'attempts')
    parser.add_argument('--execute', action='store_true')
    args = parser.parse_args()
    attempt = validate_attempt(args.attempt)
    folder = args.output_root.resolve() / attempt / 'recording'
    cmd = command(folder / 'bag')
    print(shlex.join(cmd), flush=True)
    if not args.execute:
        print('Dry-run only. No recorder started and no attempt created.')
        return 0
    domain = require_domain(os.environ)
    if git('status', '--porcelain'):
        raise ValueError('Commit source changes before recording a versioned attempt')
    if folder.exists():
        raise ValueError('Attempt already exists; choose a fresh ID')
    time_sync = check_local_time()
    preflight_topics()
    folder.mkdir(parents=True, exist_ok=False)
    manifest = {
        'attempt_id': attempt, 'source_commit': git('rev-parse', 'HEAD'),
        'started_at_utc': datetime.now(timezone.utc).isoformat(),
        'ros_domain_id': domain, 'command': cmd, 'local_time_sync': time_sync,
        'head_image': os.environ.get('HEAD_IMAGE', 'UNSET'),
        'camera_image': os.environ.get('CAMERA_IMAGE', 'UNSET'),
        'topics': required_topics(), 'recording_status': 'starting',
    }
    path = folder / 'manifest.json'
    def save():
        path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n')
    save()
    process = subprocess.Popen(cmd)
    manifest['recording_status'] = 'running'
    save()
    try:
        result = process.wait()
    except KeyboardInterrupt:
        # Terminal SIGINT reaches ros2 too; give rosbag2 time to flush metadata.
        try:
            result = process.wait(timeout=30)
        except subprocess.TimeoutExpired:
            manifest['recording_status'] = 'flush_timeout'
            save()
            raise RuntimeError('Recorder did not finish. Inspect running process and bag metadata.')
    manifest['ended_at_utc'] = datetime.now(timezone.utc).isoformat()
    manifest['exit_code'] = result
    metadata = folder / 'bag/metadata.yaml'
    manifest['recording_status'] = 'stopped_requires_verification' if metadata.exists() else 'failed'
    save()
    print('Inspect ros2 bag info and replay; recorder exit alone is not data validation.')
    return 0 if metadata.exists() and result in (0, -2, 130) else 1

if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (ValueError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
        print('FAILED:', exc, file=sys.stderr)
        raise SystemExit(1)
