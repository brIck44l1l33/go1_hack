import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
for package in ['go1_control', 'go1_perception', 'go1_mission']:
    sys.path.insert(0, str(ROOT / 'src' / package))
sys.path.insert(0, str(ROOT / 'tools'))
from go1_control.gate import CommandGate, Velocity
from go1_perception.accumulator import MarkerAccumulator
from go1_mission.goal_latch import GoalLatch, State
from common import require_domain, validate_attempt, is_digest, read_json
from check_repo import check
from record_attempt import command, preflight_topics, required_topics
from freeze_release import validate_inputs

class GateTests(unittest.TestCase):
    def test_default_never_moves(self):
        gate = CommandGate()
        self.assertFalse(gate.accept('manual', 0.4, 0.1, 0))
        self.assertEqual(gate.output(0), Velocity())

    def test_only_selected_source_refreshes_watchdog(self):
        gate = CommandGate('navigation')
        gate.accept('navigation', 0.4, 0.1, 0)
        self.assertFalse(gate.accept('manual', -0.5, 0.6, 0.24))
        self.assertEqual(gate.output(0.26), Velocity())

    def test_timeout_and_clock_regression_clear_cached_motion(self):
        for now in [2, -1, math.nan]:
            gate = CommandGate('manual')
            gate.accept('manual', 0.4, 0.1, 0)
            self.assertEqual(gate.output(now), Velocity())
            self.assertEqual(gate.output(0.1), Velocity())

    def test_nonfinite_active_input_clears_previous_command(self):
        for bad in [math.nan, math.inf, -math.inf]:
            gate = CommandGate('manual')
            gate.accept('manual', 0.4, 0.1, 0)
            self.assertFalse(gate.accept('manual', bad, 0.1, 0.1))
            self.assertEqual(gate.output(0.11), Velocity())

    def test_upper_limits_without_forcing_minimum(self):
        gate = CommandGate('manual')
        gate.accept('manual', 99, -99, 0)
        self.assertEqual(gate.output(0.1), Velocity(0.6, -0.6))
        gate.accept('manual', 0.01, 0.02, 0.2)
        self.assertEqual(gate.output(0.21), Velocity(0.01, 0.02))

    def test_bad_configuration_rejected(self):
        for kwargs in [{'source': 'both'}, {'timeout': 0}, {'max_x': 0.7}, {'max_yaw': math.nan}]:
            with self.assertRaises(ValueError):
                CommandGate(**kwargs)

class MarkerTests(unittest.TestCase):
    def test_three_distinct_frames_and_dedup(self):
        acc = MarkerAccumulator(3)
        self.assertEqual(acc.observe('left', 1, [5, 5]), [])
        self.assertEqual(acc.observe('left', 1, [5]), [])
        self.assertEqual(acc.observe('left', 0, [5]), [])
        self.assertEqual(acc.observe('left', 2, [5]), [])
        self.assertEqual(acc.observe('left', 3, [5]), [5])
        self.assertEqual(acc.observe('right', 4, [5]), [5])

    def test_confirmation_does_not_mix_camera_sources(self):
        acc = MarkerAccumulator(2)
        self.assertEqual(acc.observe('left', 1, [7]), [])
        self.assertEqual(acc.observe('right', 1, [7]), [])
        self.assertEqual(acc.observe('right', 2, [7]), [7])

    def test_new_attempt_has_no_previous_ids(self):
        first = MarkerAccumulator(1)
        first.observe('front', 1, [42])
        self.assertEqual(MarkerAccumulator(1).ids, set())

    def test_unknown_camera_and_invalid_ids_rejected(self):
        for camera, ids in [('unknown', [1]), ('left', [-1]), ('front', [True]), ('front', [1, True])]:
            with self.assertRaises(ValueError):
                MarkerAccumulator().observe(camera, 1, ids)

class MissionTests(unittest.TestCase):
    def test_only_one_final_goal_even_after_finish(self):
        latch = GoalLatch()
        latch.accept_final(1, 2, 0)
        with self.assertRaises(RuntimeError):
            latch.accept_final(3, 4, 1)
        with self.assertRaises(RuntimeError):
            latch.finish(physically_stopped=False)
        latch.finish(physically_stopped=True)
        self.assertIs(latch.state, State.FINISHED)
        with self.assertRaises(RuntimeError):
            latch.accept_final(3, 4, 1)

    def test_bad_goal_does_not_start_attempt(self):
        latch = GoalLatch()
        with self.assertRaises(ValueError):
            latch.accept_final(math.nan, 0, 0)
        self.assertIs(latch.state, State.WAITING)
        latch.abort()
        with self.assertRaises(RuntimeError):
            latch.accept_final(1, 2, 0)

class RepositoryTests(unittest.TestCase):
    def test_contracts_and_specification_integrity(self):
        packages, topics, pending = check(ROOT)
        self.assertGreaterEqual(packages, 8)
        self.assertGreaterEqual(topics, 12)
        self.assertTrue(pending)

    def test_hardware_check_cannot_pass_with_unset_integration(self):
        with self.assertRaises(ValueError):
            check(ROOT, hardware=True)

    def test_domain_and_attempt_validation(self):
        self.assertEqual(require_domain({'ROS_DOMAIN_ID': '111', 'TEAM_ROS_DOMAIN_ID': '111'}), 111)
        for env in [{}, {'ROS_DOMAIN_ID': '11', 'TEAM_ROS_DOMAIN_ID': '12'},
                    {'ROS_DOMAIN_ID': '11', 'TEAM_ROS_DOMAIN_ID': '11', 'ROS_LOCALHOST_ONLY': '1'}]:
            with self.assertRaises(ValueError):
                require_domain(env)
        for bad in ['../trial', '', '/tmp/trial', 'a b', 'x;touch']:
            with self.assertRaises(ValueError):
                validate_attempt(bad)

    def test_recorder_uses_explicit_topics_and_original_twist(self):
        cmd = command(Path('/tmp/nonexistent-output'))
        for side in ['left', 'right', 'front']:
            self.assertIn('/camera/' + side + '/image_raw/compressed', cmd)
        self.assertIn('/cmd_vel', cmd)
        self.assertNotIn('-a', cmd)
        self.assertIn('--qos-profile-overrides-path', cmd)

    def test_recorder_rejects_topics_without_publishers(self):
        listed = '\n'.join(t['name'] + ' [' + t['type'] + ']' for t in required_topics())
        with patch('record_attempt.subprocess.check_output', side_effect=[listed, 'Publisher count: 0']):
            with self.assertRaises(ValueError):
                preflight_topics()

    def test_recorder_accepts_matching_live_graph(self):
        listed = '\n'.join(t['name'] + ' [' + t['type'] + ']' for t in required_topics())
        with patch('record_attempt.subprocess.check_output',
                   side_effect=[listed] + ['Publisher count: 1'] * len(required_topics())):
            preflight_topics()

    def test_release_requires_actual_digests_and_sdk_commits(self):
        self.assertFalse(is_digest('registry/head:latest'))
        with self.assertRaises(ValueError):
            validate_inputs({'head_image': 'registry/head:latest'})
        valid = dict(gait_kind='rl', head_image='registry/head@sha256:' + 'a'*64,
                     camera_image='registry/camera@sha256:' + 'b'*64,
                     freedog_sdk_commit=read_json(ROOT / 'config/freedog_sdk.lock.json')['commit'], camera_sdk_commit='d'*40,
                     policy_sha256='e'*64, map_revision='map-1', calibration_revision='cal-1')
        validate_inputs(valid)
        with self.assertRaises(ValueError):
            validate_inputs({**valid, 'freedog_sdk_commit': 'c' * 40})

if __name__ == '__main__':
    unittest.main()
