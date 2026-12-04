#!/usr/bin/env python3
"""Build the pinned fork and native Unitree binding for the ROS interpreter.

Build-time only. Does not instantiate Go1Client, open robot sockets or send packets.
"""
import argparse
import importlib
import json
import os
from pathlib import Path
import platform
import re
import subprocess
import sys
import sysconfig
import tempfile


def run(*args, **kwargs):
    subprocess.run(list(map(str, args)), check=True, **kwargs)


def checkout(repository, commit, destination):
    if not repository.startswith('https://github.com/') or '@' in repository:
        raise ValueError('Expected a public HTTPS GitHub repository without credentials')
    if not re.fullmatch(r'[0-9a-f]{40}', commit):
        raise ValueError('Full source commit required')
    run('git', 'init', '-q', destination)
    run('git', '-C', destination, 'fetch', '-q', '--depth=1', repository, commit)
    run('git', '-C', destination, 'checkout', '-q', '--detach', 'FETCH_HEAD')
    actual = subprocess.check_output(['git', '-C', str(destination), 'rev-parse', 'HEAD'], text=True).strip()
    if actual != commit:
        raise ValueError('Source commit mismatch')


def validate_runtime(lock):
    expected = tuple(map(int, lock['python_build_version'].split('.')))
    if sys.version_info[:2] != expected:
        raise RuntimeError(
            'Pinned native SDK build requires CPython ' + lock['python_build_version'] +
            ' matching the ROS/rclpy interpreter; current Python is ' + platform.python_version() +
            '. Prepare a compatible Jetson base; do not install a Jammy wheel into Bionic.')
    if platform.machine() not in ('x86_64', 'aarch64'):
        raise RuntimeError('Unsupported native SDK architecture')
    if not (Path(sysconfig.get_path('include')) / 'Python.h').is_file():
        raise RuntimeError('Python headers must match the ROS/SDK CPython interpreter')
    importlib.import_module('rclpy')  # Must load in the SAME interpreter as the SDK.


def install(lock_path, prefix):
    lock = json.loads(lock_path.read_text())
    validate_runtime(lock)
    target = prefix / 'python'
    target.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory(prefix='go1-sdk-build-') as scratch:
        scratch = Path(scratch)
        source, native, venv = scratch / 'source', scratch / 'unitree', scratch / 'venv'
        checkout(lock['repository'], lock['commit'], source)
        checkout(lock['native_unitree_repository'], lock['native_unitree_commit'], native)
        run(sys.executable, '-m', 'venv', venv)
        python = venv / 'bin/python'
        build_packages = [name + '==' + version for name, version in lock['build_packages'].items()]
        run(python, '-m', 'pip', 'install', *build_packages)
        # Only runtime dependencies enter target; build tools stay in the temporary venv.
        run(python, '-m', 'pip', 'install', '--no-build-isolation', '--target', target,
            source, *[name + '==' + version for name, version in lock['runtime_dependencies'].items()])
        env = dict(os.environ, PATH=str(venv / 'bin') + os.pathsep + os.environ.get('PATH', ''))
        run('bash', source / 'tools/build_robot_interface.sh', native, target, env=env)
        (prefix / 'LICENSE.Unitree').write_bytes((native / 'LICENSE').read_bytes())
    env = dict(os.environ, PYTHONPATH=str(target) + os.pathsep + os.environ.get('PYTHONPATH', ''))
    smoke = '''import robot_interface as sdk
from importlib.metadata import version
from ucl.go1 import Go1Client, SendResult
from ucl.unitree_safety import Rejected
assert version("free-dog-unitree-safety") == %r
safety = sdk.Safety(sdk.LeggedType.Go1)
safety.PositionLimit(sdk.LowCmd())
assert callable(safety.PowerProtect)
assert callable(Go1Client.send_safe)
print("Native SDK import/API/PositionLimit smoke passed; no UDP session opened")
''' % lock['source_package_version']
    run(sys.executable, '-c', smoke, env=env)
    (prefix / 'manifest.json').write_text(json.dumps({
        'repository': lock['repository'], 'commit': lock['commit'],
        'native_unitree_commit': lock['native_unitree_commit'],
        'package_version': lock['source_package_version'],
        'python': platform.python_version(), 'architecture': platform.machine(),
        'libc': platform.libc_ver(), 'method': 'source-build-for-ROS-interpreter',
        'hardware_verified': False,
    }, indent=2) + '\n')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--lock', type=Path, required=True)
    parser.add_argument('--prefix', type=Path, required=True)
    args = parser.parse_args()
    install(args.lock, args.prefix)

if __name__ == '__main__':
    main()
