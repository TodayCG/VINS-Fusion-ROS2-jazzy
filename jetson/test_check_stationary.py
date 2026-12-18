import io
import unittest
from contextlib import redirect_stdout
from unittest.mock import patch

from check_stationary import check, read_poses


def sample(stamp, x=0):
    return [f'[INFO] [{stamp + 0.02:.6f}] []: solver costs: 5 [ms]',
            f'time: {stamp}, t: {x} 0 0 q: 1 0 0 0']


class StationaryTests(unittest.TestCase):
    def setUp(self):
        self.start = ['[INFO] [99.9] []: Initialization finish!']
        self.lines = self.start + sample(100) + sample(100.1) + sample(100.2)
        self.quiet = redirect_stdout(io.StringIO())
        self.quiet.__enter__()
        self.addCleanup(self.quiet.__exit__, None, None, None)

    def test_scale_hold_invalidates_earlier_poses(self):
        with self.assertRaisesRegex(ValueError, 'track_loss'):
            read_poses(self.lines + ['VINS_SCALE stamp=100.3 state=HOLD reason=track_loss'])

    def test_post_publish_timing_pairs_only_with_its_own_pose(self):
        lines = [line.replace('[]: solver', '[vins_timing]: solver') for line in self.lines]
        self.assertEqual(read_poses(lines), read_poses(self.lines))
        # A fresh last pose cannot hide a slow earlier solve.
        lines[1] = lines[1].replace('100.020000', '100.190000')
        lines[3] = lines[3].replace('100.120000', '100.200000')
        with patch('check_stationary.time.time', return_value=100.25):
            self.assertFalse(check(read_poses(lines), 0.2, 5, 300, age_ms=150))

    def test_live_age(self):
        poses = read_poses(self.lines)
        for now, expected in [(100.25, True), (101, False), (99, False)]:
            with patch('check_stationary.time.time', return_value=now):
                self.assertEqual(check(poses, 0.2, 5, 150, age_ms=150), expected)

    def test_live_age_excludes_time_spent_computing_distances(self):
        poses = read_poses(self.lines)
        with patch('check_stationary.time.time', return_value=100.25) as clock:
            def slow_distance(a, b):
                clock.return_value = 100.5
                return 0.0

            with patch('check_stationary.math.dist', side_effect=slow_distance):
                self.assertTrue(check(poses, 0.2, 5, 150, age_ms=150))
            # A snapshot already stale on entry must still fail.
            self.assertFalse(check(poses, 0.2, 5, 150, age_ms=150))

    def test_replay_uses_only_selected_time(self):
        poses = read_poses(self.lines + sample(100.3, 4))
        self.assertTrue(check(poses, 0.2, 5, 150, end=100.2))

    def test_jump_and_return(self):
        poses = read_poses(self.start + sample(100) + sample(100.1, 1) + sample(100.2))
        self.assertFalse(check(poses, 0.2, 5, 150, end=100.2))

    def test_stable_after_divergence(self):
        poses = read_poses(self.lines + sample(100.3, 4000) + sample(100.4) +
                           sample(100.5) + sample(100.6) + sample(100.7))
        self.assertTrue(check(poses, 0.2, 5, 150, end=100.2, radius_m=2))
        self.assertFalse(check(poses, 0.2, 5, 150, end=100.7, radius_m=2))

    def test_gap_and_missing_solver_log(self):
        poses = read_poses(self.start + sample(100) + sample(100.2))
        self.assertFalse(check(poses, 0.2, 5, 150, end=100.2))
        with self.assertRaises(ValueError):
            check(read_poses(self.lines + sample(100.3)[1:]), 0.2, 5, 150, end=100.3)

    def test_invalid_and_incomplete(self):
        for lines in (self.lines + ['system reboot!'], self.lines[1:], self.start + sample(100),
                      self.lines + sample(100.1), self.lines + sample(100.3, 'nan')):
            with self.subTest(lines=lines), self.assertRaises(ValueError):
                check(read_poses(lines), 0.2, 5, 150, end=100.2)


if __name__ == '__main__':
    unittest.main()
