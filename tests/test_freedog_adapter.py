import json
from enum import Enum
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/go1_driver'))
sys.path.insert(0, str(ROOT / 'docker'))
from go1_driver import protected_low_level as adapter
from install_freedog_sdk import validate_runtime


class Result(Enum):
    SENT = 'sent'
    POWER_TRIPPED = 'power_tripped'


class Rejected(ValueError):
    pass


class Client:
    def __init__(self, **settings):
        self.settings = settings
        self.requests = 0
        self.sent = []
        self.result = Result.SENT
        self.error = None
        self.closed = False

    def read_telemetry(self):
        return 'fresh state'

    def send_safe(self, commands, *, command_at):
        if self.error:
            raise self.error
        self.sent.append((commands, command_at))
        return self.result

    def request_telemetry(self):
        self.requests += 1

    def close(self):
        self.closed = True


class Collision:
    available = True

    def check_path(self, start, target):
        raise AssertionError('The adapter must pass this checker to SDK, not implement native safety')


def targets():
    return adapter.JointTargets(adapter.JOINT_NAMES, tuple(i / 10 for i in range(12)),
        (0.2,) * 12, (0.3,) * 12, (10.,) * 12, (0.5,) * 12)


class AdapterTests(unittest.TestCase):
    def setUp(self):
        modules = {
            'ucl.go1': SimpleNamespace(Go1Client=Client, SendResult=Result),
            'ucl.complex': SimpleNamespace(motorCmd=lambda **fields: SimpleNamespace(**fields)),
            'ucl.unitree_safety': SimpleNamespace(Rejected=Rejected),
        }
        self.importer = patch.object(adapter, 'import_module', side_effect=modules.__getitem__)
        self.mock_import = self.importer.start()
        self.addCleanup(self.importer.stop)
        self.clock = patch.object(adapter, 'monotonic', return_value=10.)
        self.clock.start()
        self.addCleanup(self.clock.stop)

    def session(self, active=True):
        session = adapter.LowLevelSession(local=('127.0.0.1', 0), peer=('127.0.0.1', 8007),
            state_timeout=0.02, command_timeout=0.05, collision=Collision() if active else None,
            enable_motion=active)
        session.connect()
        return session

    def test_motion_requires_collision_checker_before_loading_sdk_or_opening_socket(self):
        for collision in [None, SimpleNamespace(available=False, check_path=lambda a, b: True),
                          SimpleNamespace(available=True)]:
            with self.assertRaises(ValueError):
                adapter.LowLevelSession(local=('127.0.0.1', 0), peer=('127.0.0.1', 8007),
                    state_timeout=0.02, command_timeout=0.05, collision=collision, enable_motion=True)
        self.mock_import.assert_not_called()

    def test_passive_open_read_and_close_never_request_or_send(self):
        session = self.session(active=False)
        client = session._client
        self.assertEqual(session.read_state(), 'fresh state')
        with self.assertRaises(RuntimeError):
            session.send_targets(targets(), command_at=9.99)
        with self.assertRaises(RuntimeError):
            session.request_telemetry(allow_mode_change=True)
        session.close()
        self.assertEqual(client.sent, [])
        self.assertEqual(client.requests, 0)
        self.assertTrue(client.closed)

    def test_original_timestamp_and_joint_fields_reach_only_send_safe(self):
        session = self.session()
        result = session.send_targets(targets(), command_at=9.99)
        self.assertIs(result, Result.SENT)
        commands, stamp = session._client.sent[0]
        self.assertEqual(stamp, 9.99)
        self.assertEqual(len(commands), 12)
        self.assertEqual(commands[3].q, 0.3)
        self.assertEqual((commands[3].mode, commands[3].Kp, commands[3].Kd), (10, 10., 0.5))
        self.assertEqual((commands[3].dq, commands[3].tau), (0.2, 0.3))
        self.assertIs(session._client.settings['collision'], session._collision)
        self.assertEqual(session._client.requests, 0)

    def test_stale_command_blocks_session_without_resetting_timestamp(self):
        session = self.session()
        with self.assertRaises(ValueError):
            session.send_targets(targets(), command_at=9.)
        self.assertTrue(session.motion_blocked)
        self.assertEqual(session._client.sent, [])
        with self.assertRaises(RuntimeError):
            session.send_targets(targets(), command_at=10.)

    def test_sdk_rejection_io_failure_and_power_trip_block_further_sends(self):
        for failure in [Rejected('stale telemetry'), OSError('socket failure'), RuntimeError('checker failed')]:
            session = self.session()
            session._client.error = failure
            with self.assertRaises(type(failure)):
                session.send_targets(targets(), command_at=9.99)
            self.assertTrue(session.motion_blocked)
        session = self.session()
        session._client.result = Result.POWER_TRIPPED
        self.assertIs(session.send_targets(targets(), command_at=9.99), Result.POWER_TRIPPED)
        with self.assertRaises(RuntimeError):
            session.send_targets(targets(), command_at=10.)
        self.assertEqual(len(session._client.sent), 1)

    def test_telemetry_request_is_explicit_mode_change(self):
        session = self.session()
        with self.assertRaises(ValueError):
            session.request_telemetry()
        self.assertEqual(session._client.requests, 0)
        session.request_telemetry(allow_mode_change=True)
        self.assertEqual(session._client.requests, 1)

    def test_joint_order_nonfinite_and_negative_gain_are_rejected(self):
        good = targets()
        for changes in [{'joint_names': tuple(reversed(adapter.JOINT_NAMES))},
                        {'q': (float('nan'),) * 12}, {'kp': (-1.,) * 12}]:
            with self.assertRaises(ValueError):
                adapter.JointTargets(**{**good.__dict__, **changes})

    def test_local_block_and_close_are_not_transmitted_stop_commands(self):
        session = self.session()
        client = session._client
        session.block_motion()
        session.close()
        self.assertEqual(client.sent, [])
        self.assertEqual(client.requests, 0)
        with self.assertRaises(RuntimeError):
            session.connect()


class SDKBuildTests(unittest.TestCase):
    def test_incompatible_ros_python_fails_before_downloads(self):
        lock = json.loads((ROOT / 'config/freedog_sdk.lock.json').read_text())
        with patch('install_freedog_sdk.sys.version_info', (3, 8, 0)), \
             patch('install_freedog_sdk.importlib.import_module') as imports:
            with self.assertRaisesRegex(RuntimeError, 'matching the ROS/rclpy interpreter'):
                validate_runtime(lock)
            imports.assert_not_called()

if __name__ == '__main__':
    unittest.main()
