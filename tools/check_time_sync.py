#!/usr/bin/env python3
"""Read-only host Chrony check. Never changes the clock or host configuration."""
import argparse
import math
import re
import subprocess
import sys
from common import ROOT, read_json


def evaluate_sources(sources, tracking, expected_ip, max_correction_s):
    if not math.isfinite(max_correction_s) or max_correction_s <= 0:
        raise ValueError('max correction must be positive and finite')
    selected = re.findall(r'^\^\*\s+(\S+)', sources, flags=re.MULTILINE)
    if selected != [expected_ip]:
        raise ValueError('Chrony must select ^* ' + expected_ip + '; selected: ' + str(selected))
    if not re.search(r'^Leap status\s*:\s*Normal\s*$', tracking, re.MULTILINE):
        raise ValueError('Chrony Leap status is not Normal')
    match = re.search(r'^System time\s*:\s*([-+0-9.eE]+)\s+seconds', tracking, re.MULTILINE)
    if not match:
        raise ValueError('Cannot read Chrony System time correction')
    correction = abs(float(match[1]))
    if not math.isfinite(correction) or correction > max_correction_s:
        raise ValueError('Chrony residual correction exceeds the configured threshold')
    return {'selected_ntp_ip': expected_ip, 'system_correction_s': correction,
            'max_system_correction_s': max_correction_s, 'leap_status': 'Normal',
            'scope': 'local_host_only; does not attest other robot hosts or absolute UTC'}


def check_local_time(max_correction_s=None):
    ntp = read_json(ROOT / 'config/network.json')['ntp']
    if max_correction_s is None:
        max_correction_s = ntp['max_system_correction_s']
    sources = subprocess.check_output(['chronyc', '-n', 'sources'], text=True, timeout=10)
    tracking = subprocess.check_output(['chronyc', '-n', 'tracking'], text=True, timeout=10)
    return evaluate_sources(sources, tracking, ntp['ip'], max_correction_s)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--max-correction-s', type=float)
    args = parser.parse_args()
    result = check_local_time(args.max_correction_s)
    print('OK:', result)

if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, subprocess.SubprocessError) as exc:
        print('FAILED:', exc, 'See docs/network_and_time.md; run this on the host.', file=sys.stderr)
        raise SystemExit(1)
