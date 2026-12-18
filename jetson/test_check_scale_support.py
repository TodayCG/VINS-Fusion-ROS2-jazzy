import unittest

from check_scale_support import ScaleHold, screen


def run(bias=0.15, replaced=()):
    yield 'Initialization finish!'
    for i in range(61):
        t = i / 10
        yield f'VINS_STATE stamp={t} bax={bias if i < 50 else 0} bay=0 baz=0 d50_m=5'
        start = 20 if i in replaced else 0
        tracks = ' '.join(f'{k},4,0,5,5,5,0,1,5' for k in range(start, start + 12))
        yield f'VINS_DEPTH stamp={t} count=12 {tracks}'


class SupportTests(unittest.TestCase):
    def test_near_five_is_not_a_failure_by_itself(self):
        self.assertEqual(screen(run()), (0.15, 12, None, None))

    def test_early_bias_not_hidden_by_recovery(self):
        self.assertEqual(screen(run(bias=1.2))[0], 1.2)

    def test_changed_ids_even_with_unchanged_total(self):
        self.assertEqual(screen(run(replaced=range(30, 61))), (0.15, 0, 3.0, None))

    def test_single_low_frame(self):
        self.assertEqual(screen(run(replaced=[30])), (0.15, 0, None, None))

    def test_collapsed_depth_despite_healthy_overlap(self):
        lines = [s.replace('d50_m=5', 'd50_m=0.04') for s in run()]
        self.assertEqual(screen(lines), (0.15, 12, None, 0.0))

    def test_online_hold_is_not_overruled_by_offline_screen(self):
        with self.assertRaisesRegex(ScaleHold, 'solver'):
            screen(list(run()) + ['VINS_SCALE stamp=6.1 state=HOLD reason=solver'])

    def test_invalid_logs(self):
        good = list(run())
        for lines in [good[:50], good[1:], good[:-1], good + good,
                      good[:7] + good[13:], good[:3] + good[1:], list(run(float('nan'))),
                      good + ['system reboot!'], good[:-1] + [good[-1].replace('count=12', 'count=11')]]:
            with self.assertRaises(ValueError):
                screen(lines)
