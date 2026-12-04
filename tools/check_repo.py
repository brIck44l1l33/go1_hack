#!/usr/bin/env python3
"""Validate tracked scaffold contracts without ROS/hardware dependencies."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET
from common import ROOT, read_json

REQUIRED = {
    '/cmd_vel', '/tf', '/tf_static', '/odom', '/map', '/scan',
    '/global_costmap/costmap', '/local_costmap/costmap',
    '/perception/aruco/detections',
    *('/camera/' + side + '/image_raw/compressed' for side in ['left', 'right', 'front']),
}

def check(root=ROOT, hardware=False):
    topics = read_json(root / 'config/topics.json')['topics']
    names = [t['name'] for t in topics]
    if len(set(names)) != len(names):
        raise ValueError('Duplicate topic names')
    if any(not re.fullmatch(r'/[A-Za-z][A-Za-z0-9_/]*', n) for n in names):
        raise ValueError('Invalid absolute topic name')
    recorded = {t['name'] for t in topics if t['bag_required']}
    if REQUIRED - recorded:
        raise ValueError('Missing mandatory bag topics: ' + str(REQUIRED - recorded))
    if next(t for t in topics if t['name'] == '/cmd_vel')['type'] != 'geometry_msgs/msg/Twist':
        raise ValueError('/cmd_vel must be Twist according to the specification')
    qos_names = {line[:-1] for line in (root / 'config/bag_qos.yaml').read_text().splitlines()
                 if line.startswith('/') and line.endswith(':')}
    if qos_names != recorded:
        raise ValueError('Bag QoS overrides and registry are out of sync')
    packages = {}
    for path in sorted((root / 'src').glob('*/package.xml')):
        package = ET.parse(path).getroot()
        name = package.findtext('name')
        if name != path.parent.name or name in packages:
            raise ValueError('Package name mismatch/duplicate: ' + str(path))
        packages[name] = package
        if not (path.parent / 'README.md').is_file():
            raise ValueError('Missing package README: ' + name)
        build = package.findtext('export/build_type')
        if build == 'ament_python':
            for item in ['setup.py', 'setup.cfg', 'resource/' + name, name + '/__init__.py']:
                if not (path.parent / item).is_file():
                    raise ValueError('Missing ament_python file: ' + item)
        elif build != 'ament_cmake' or not (path.parent / 'CMakeLists.txt').is_file():
            raise ValueError('Missing/unknown build metadata: ' + name)
    for name, package in packages.items():
        for dep in package.findall('exec_depend') + package.findall('depend'):
            if dep.text.startswith('go1_') and dep.text not in packages:
                raise ValueError('Unknown internal dependency: ' + dep.text)
    for base in ['src', 'tools', 'tests', 'docker']:
        for path in (root / base).rglob('*.py'):
            ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
    for base in ['config', 'deploy', 'models', 'evidence', 'docs/requirements']:
        for path in (root / base).rglob('*.json'):
            read_json(path)
    profiles = read_json(root / 'config/profiles.json')
    if profiles['gait']['gait'] != 'custom' or profiles['navigation']['command_source'] != 'navigation':
        raise ValueError('Contest profiles violate command/gait isolation')
    source = read_json(root / 'docs/requirements/source.json')
    digest = hashlib.sha256((root / 'docs/requirements/onsite_spec.docx').read_bytes()).hexdigest()
    if digest != source['sha256']:
        raise ValueError('Supplied specification was modified')
    integration = read_json(root / 'config/integration.json')
    lock = read_json(root / 'config/freedog_sdk.lock.json')
    if (integration['freedog_sdk_url'] != lock['repository']
            or integration['freedog_sdk_commit'] != lock['commit']):
        raise ValueError('FreeDog configuration does not match the reviewed SDK lock')
    if not re.fullmatch(r'[0-9a-f]{40}', lock['commit']):
        raise ValueError('SDK lock must contain a complete source commit')
    pending = [k for k, v in integration.items() if v == 'UNSET' or v is False]
    if integration['ros_distro'] != 'humble' or integration['camera_opencv_version'] != '4.1.1':
        raise ValueError('Organizer ROS / vendor OpenCV versions changed without review')
    network = read_json(root / 'config/network.json')
    pending += ['network.' + k for k, value in network['deployment'].items() if value == 'UNSET']
    camera_pkg = packages['go1_cameras']
    if camera_pkg.findtext('export/build_type') != 'ament_cmake':
        raise ValueError('Camera SDK scaffold must use the C++/ament_cmake package')
    camera_deps = {d.text for d in camera_pkg.findall('depend') + camera_pkg.findall('exec_depend')}
    if 'cv_bridge' in camera_deps:
        raise ValueError('cv_bridge must not enter the vendor camera process')
    source_index = read_json(root / 'docs/organizer/source_index.json')
    for item in source_index['sources']:
        stored = root / item['stored_path']
        if hashlib.sha256(stored.read_bytes()).hexdigest() != item['stored_sha256']:
            raise ValueError('Organizer source snapshot was modified: ' + item['stored_path'])
    if hardware and pending:
        raise ValueError('Hardware integration is pending: ' + ', '.join(pending))
    return len(packages), len(recorded), pending

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--hardware', action='store_true')
    args = parser.parse_args()
    try:
        packages, recorded, pending = check(hardware=args.hardware)
    except (ValueError, KeyError, OSError, ET.ParseError, SyntaxError) as exc:
        print('FAILED:', exc, file=sys.stderr)
        return 1
    print(f'OK: {packages} packages, {recorded} recorded topics; contracts and Python syntax valid')
    if pending:
        print('Hardware integration pending:', ', '.join(pending))
    print('This check does not verify ROS build, SDK safety or physical operation.')
    return 0

if __name__ == '__main__':
    raise SystemExit(main())
