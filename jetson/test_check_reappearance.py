import unittest

import numpy as np
from check_reappearance import screen


class ReappearanceTest(unittest.TestCase):
    def setUp(self):
        ref = np.random.default_rng(23).integers(0, 256, (96, 128), dtype=np.uint8)
        self.frames = np.stack([np.roll(ref, i, axis=1) for i in range(4)])
        self.src = np.array([[44., 48.]])
        self.pred = np.array([self.src + [i, 0] for i in (1, 2, 3)])

    def run_check(self, shift=0):
        return screen(self.frames, self.src, self.pred + shift, self.pred[:, :1])

    def test_known_shift(self):
        self.assertEqual(self.run_check()['unique_pairs'], [(0, 0)])

    def test_geometry_and_border(self):
        self.assertEqual(self.run_check([5, 0])['rejected'], {'geometry': 1})
        self.assertEqual(self.run_check([100, 0])['rejected'], {'outside': 1})

    def test_one_occluded_frame_vetoes_pair(self):
        self.frames[2] = 0
        self.assertFalse(self.run_check()['appearance_candidates'])

    def test_repeated_stripes(self):
        self.frames[:] = np.tile([0, 255, 128, 32], 32)
        self.assertFalse(self.run_check()['appearance_candidates'])

    def test_untextured(self):
        self.frames[:] = 100
        self.assertEqual(self.run_check()['rejected'], {'flat': 1})

    def test_multiple_claims_are_not_resolved_by_order(self):
        self.src = self.src.repeat(2, axis=0)
        self.pred = self.pred.repeat(2, axis=1)
        result = self.run_check()
        self.assertEqual(result['duplicate_claims'], 2)
        self.assertFalse(result['unique_pairs'])

    def test_temporal_disagreement(self):
        self.frames[3] = np.roll(self.frames[3], 2, axis=1)
        self.assertEqual(self.run_check()['rejected'], {'inconsistent': 1})

    def test_empty_target_set(self):
        r = screen(self.frames, self.src, self.pred, self.pred[:, :0])
        self.assertFalse(r['unique_pairs'])
        self.assertEqual(r['appearance_candidates'], [0])


if __name__ == '__main__':
    unittest.main()
