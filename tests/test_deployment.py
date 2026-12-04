import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from check_time_sync import evaluate_sources, check_local_time

class ChronyTests(unittest.TestCase):
    def test_selected_local_server_and_residual_correction(self):
        result = evaluate_sources('^* 192.168.88.50 3 6 377 15 +2us',
            'System time : 0.000123 seconds slow of NTP time\nLeap status : Normal\n',
            '192.168.88.50', 0.01)
        self.assertAlmostEqual(result['system_correction_s'], 0.000123)

    def test_other_selected_source_or_unsynchronised_state_is_rejected(self):
        for sources, tracking in [
            ('^* 1.2.3.4', 'System time : 0.0 seconds\nLeap status : Normal'),
            ('^? 192.168.88.50', 'System time : 0.0 seconds\nLeap status : Normal'),
            ('^* 192.168.88.50', 'System time : 0.0 seconds\nLeap status : Not synchronised'),
            ('^* 192.168.88.50', 'Leap status : Normal'),
            ('^* 192.168.88.50', 'System time : 0.02 seconds\nLeap status : Normal'),
        ]:
            with self.assertRaises(ValueError):
                evaluate_sources(sources, tracking, '192.168.88.50', 0.01)

    def test_invalid_threshold_is_rejected(self):
        for value in [math.nan, math.inf, 0, -0.01]:
            with self.assertRaises(ValueError):
                evaluate_sources('', '', '192.168.88.50', value)

    def test_host_check_uses_numeric_read_only_chrony_commands(self):
        with patch('check_time_sync.subprocess.check_output', side_effect=[
            '^* 192.168.88.50',
            'System time : 0.00001 seconds\nLeap status : Normal']) as mocked:
            check_local_time()
            self.assertEqual(mocked.call_args_list[0].args[0], ['chronyc', '-n', 'sources'])
            self.assertEqual(mocked.call_args_list[1].args[0], ['chronyc', '-n', 'tracking'])

if __name__ == '__main__':
    unittest.main()
