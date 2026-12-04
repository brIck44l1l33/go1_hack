#!/usr/bin/env python3
"""Prepare a release manifest. Does not tag, push or publish images."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import sys
from common import ROOT, git, is_digest, read_json


def validate_inputs(inputs):
    for key in ['head_image', 'camera_image']:
        if not is_digest(inputs.get(key)):
            raise ValueError(key + ' must pin an actual registry digest: name@sha256:<64 hex>')
    for key in ['freedog_sdk_commit', 'camera_sdk_commit']:
        if not re.fullmatch(r'[0-9a-f]{40}', str(inputs.get(key, ''))):
            raise ValueError(key + ' must be a full Git commit')
    lock = read_json(ROOT / 'config/freedog_sdk.lock.json')
    if inputs['freedog_sdk_commit'] != lock['commit']:
        raise ValueError('Release FreeDog commit differs from the SDK lock')
    if inputs.get('gait_kind') not in ('rl', 'classical'):
        raise ValueError('Set gait_kind to rl or classical')
    if inputs['gait_kind'] == 'rl' and not re.fullmatch(
            r'[0-9a-f]{64}', str(inputs.get('policy_sha256', ''))):
        raise ValueError('Set actual exported policy SHA256 for an RL release')
    for key in ['map_revision', 'calibration_revision']:
        if not inputs.get(key) or inputs[key] == 'UNSET':
            raise ValueError('Set ' + key)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--tag', required=True)
    parser.add_argument('--inputs', type=Path, required=True)
    args = parser.parse_args()
    if not re.fullmatch(r'onsite-v[0-9]+\.[0-9]+\.[0-9]+', args.tag):
        raise ValueError('Expected onsite-vX.Y.Z')
    if git('status', '--porcelain'):
        raise ValueError('Source tree must be clean before freeze')
    inputs = read_json(args.inputs)
    validate_inputs(inputs)
    files = sorted((ROOT / 'config').rglob('*'))
    manifest = {
        'tag': args.tag, 'source_commit': git('rev-parse', 'HEAD'),
        'created_at_utc': datetime.now(timezone.utc).isoformat(), **inputs,
        'config_sha256': {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                          for p in files if p.is_file()},
        'note': 'Tag commit must only add this manifest over source_commit.',
    }
    output = ROOT / 'releases' / (args.tag + '.json')
    output.parent.mkdir(exist_ok=True)
    with output.open('x') as out:
        out.write(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n')
    print(output)
    print('Review and commit only the manifest, then create the tag. Nothing was pushed.')

if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError) as exc:
        print('FAILED:', exc, file=sys.stderr)
        raise SystemExit(1)
