import unittest

from trace_depth_change import measure


def frame(t, *items):
    return f'VINS_DEPTH stamp={t} count={len(items)} ' + ' '.join(items)


def track(key, before, tri, solved, shifted, kept=1):
    return f'{key},4,0,{before},{tri},{solved},0,{kept},{shifted}'


class DepthChangeTests(unittest.TestCase):
    def setUp(self):
        self.still = track(1, 2, 2, 2, 2)
        self.start = frame(1, self.still)

    def test_separate_changes_even_when_total_is_one(self):
        lines = [self.start, frame(1.1, track(1, 2, 4, 6, 3)),
                 frame(1.2, track(1, 3, 3, 2, 2))]
        a, b, frames, n, factors = measure(lines, 1, 1.19)
        self.assertEqual((a, b, frames, n), (1, 1.2, 3, 1))
        for got, want in zip(factors, (1, 2, 1, .5)):
            self.assertAlmostEqual(got, want)

    def test_only_unbroken_tracks_are_counted(self):
        keep = track(2, 5, 5, 5, 5)
        for bad in ([], [track(1, 2, 2, 2, 2, 0)], [track(1, 3, 3, 3, 2)],
                    [track(1, 2, 2, 'nan', 2)], [track(1, 2, 0, 2, 2)]):
            lines = [frame(1, self.still, keep), frame(1.1, keep, *bad),
                     frame(1.2, keep, track(1, 2, 2, 10, 10))]
            self.assertEqual(measure(lines, 1, 1.2)[3:], (1, (1, 1, 1, 1)))

    def test_no_result_from_interrupted_or_incomplete_data(self):
        end = frame(1.1, self.still)
        for lines in ([self.start], [end], [self.start, frame(1.1)],
                      [self.start, self.start, end], [self.start, frame(1.3, self.still)],
                      [self.start, frame(1.1, self.still, self.still)],
                      [self.start, 'VINS_SCALE state=HOLD', end],
                      [self.start, 'system reboot!', end],
                      [self.start, 'Initialization finish!', end]):
            with self.subTest(lines=lines), self.assertRaises(ValueError):
                measure(lines, 1, 1.1)
