import unittest

from check_round_trip import measure, passes


WINDOWS = (0, 1, 2, 3, 4, 5)
LIMITS = (50, 5, 2, 20, 200)


def log(distance=0.5, end=0):
    yield 'Initialization finish!'
    for i in range(51):
        y = distance if 15 <= i < 35 else end if i >= 35 else 0
        yield f'time: {100 + i / 10}, t: 0 {y} 0 q: 1 0 0 0'


class RoundTripTest(unittest.TestCase):
    def test_horizontal(self):
        result = measure(log(), 100, WINDOWS)
        self.assertEqual(result[:4], (50, 50, 0, 0))
        self.assertTrue(passes(result, *LIMITS))

    def test_closure_and_both_legs_required(self):
        for lines in (log(0), log(0.54, -0.02), log(end=0.03)):
            self.assertFalse(passes(measure(lines, 100, WINDOWS), *LIMITS))

    def test_gap_during_motion(self):
        lines = list(log())
        del lines[12:17]
        self.assertFalse(passes(measure(lines, 100, WINDOWS), *LIMITS))

    def test_still_includes_vertical(self):
        lines = list(log())
        lines[3] = 'time: 100.2, t: 0 0 0.03 q: 1 0 0 0'
        self.assertFalse(passes(measure(lines, 100, WINDOWS), *LIMITS))

    def test_invalid_run(self):
        lines = list(log())
        for trial in (lines[:-1], lines[1:], lines + lines, lines + ['system reboot!'],
                      lines + ['Linear solver failure'], lines + [lines[-1]],
                      lines + ['time: 106, t: 0 0 q: 1 0 0 0'],
                      lines + ['time: 106, t: nan 0 0 q: 1 0 0 0']):
            with self.assertRaises(ValueError):
                measure(trial, 100, WINDOWS)
        with self.assertRaises(ValueError):
            measure(lines, 100, (0, 1, 3, 2, 4, 5))
