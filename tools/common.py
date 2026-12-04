import json
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parents[1]

def git(*args):
    return subprocess.check_output(['git', '-C', str(ROOT), *args], text=True).strip()

def read_json(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))

def validate_attempt(value):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}', value):
        raise ValueError('attempt must be a short alphanumeric ID, with _ or -')
    return value

def require_domain(env):
    assigned, actual = env.get('TEAM_ROS_DOMAIN_ID', ''), env.get('ROS_DOMAIN_ID', '')
    if not actual.isascii() or not actual.isdigit() or actual != assigned:
        raise ValueError('Set matching numeric TEAM_ROS_DOMAIN_ID and ROS_DOMAIN_ID')
    if env.get('ROS_LOCALHOST_ONLY', '0') != '0':
        raise ValueError('ROS_LOCALHOST_ONLY must be 0 for the robot network')
    return int(actual)

def is_digest(value):
    return isinstance(value, str) and bool(re.fullmatch(r'[^\s]+@sha256:[0-9a-f]{64}', value))
