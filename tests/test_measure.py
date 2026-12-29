"""Check the logged measurements and the figures computed from them."""
from array import array
import contextlib
import csv
import io
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'pi'))
import measure


def frame(distance, holes=0, replay=False):
    """64x48 result. The centre patch is at `distance`, everything else is far away."""
    w, h = 64, 48
    x, y, side = measure.centre_patch((w, h))
    z = [9.]*(w*h)
    for row in range(y, y+side):
        gap = min(side, max(0, holes - (row-y)*side))
        z[row*w+x:row*w+x+side] = [math.nan]*gap + [distance]*(side-gap)
    meta = dict(width=w, height=h, skew_ns=2000000, compute_ms=1500., replay=replay,
                stages_ms=dict(upper=400., rectify=300., match=1100., depth=100., detect=200.))
    return meta, bytes(w*h*3), array('f', z).tobytes()


class Measure(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.log = Path(folder.name) / 'sub' / 'depth.csv'

    def run_main(self, results, *args, seconds=2.):
        """Every capture takes `seconds` on a fake clock."""
        now = [0.]

        def capture(*_):
            now[0] += seconds
            result = results.pop(0)
            if isinstance(result, Exception):
                raise result
            return result

        out = io.StringIO()
        with patch.object(measure, 'capture', capture), contextlib.redirect_stdout(out), \
                patch.object(measure.time, 'monotonic', lambda: now[0]), \
                patch.object(sys, 'argv', ['measure.py', '--log', str(self.log), *args]):
            measure.main()
        return out.getvalue()

    def rows(self):
        with self.log.open(newline='') as f:
            return list(csv.DictReader(f))

    def test_shots_are_logged(self):
        self.run_main([frame(1.02, holes=400), frame(1.04)], '--distance', '1', '--shots', '2')
        a, b = self.rows()
        self.assertAlmostEqual(float(a['median_m']), 1.02, places=4)
        self.assertAlmostEqual(float(a['centre_valid']), .75)
        self.assertAlmostEqual(float(b['centre_valid']), 1)
        self.assertEqual(float(a['total_s']), 2)
        self.assertEqual(float(a['compute_ms']), 1500)
        self.assertEqual(float(a['match_ms']), 1100)

    def test_runs_are_appended_and_summarized(self):
        self.run_main([frame(1.02), frame(1.04)], '--distance', '1', '--shots', '2', '--label', 'a')
        self.run_main([frame(1.98), frame(1.96)], '--distance', '2', '--shots', '2', '--label', 'a')
        near, far = measure.accuracy(self.rows())
        self.assertEqual((near['label'], near['distance'], near['shots']), ('a', 1, 2))
        self.assertAlmostEqual(near['mean'], 1.03, places=4)
        self.assertAlmostEqual(near['bias'], .03, places=4)
        self.assertAlmostEqual(near['mae'], .03, places=4)
        self.assertAlmostEqual(near['std'], .02/math.sqrt(2), places=4)
        self.assertAlmostEqual(far['bias'], -.03, places=4)
        self.assertAlmostEqual(far['mae'], .03, places=4)

    def test_errors_do_not_cancel(self):
        self.run_main([frame(.9), frame(1.1)], '--distance', '1', '--shots', '2')
        row, = measure.accuracy(self.rows())
        self.assertAlmostEqual(row['bias'], 0, places=4)
        self.assertAlmostEqual(row['mae'], .1, places=4)

    def test_failed_frame_lowers_the_rate(self):
        out = self.run_main([frame(1.), ValueError('Truncated frame'), frame(1.)],
                            '--distance', '1', '--shots', '3')
        self.assertIn('Truncated frame', out)
        speed, = measure.speed(self.rows())
        self.assertEqual((speed['frames'], speed['failed']), (2, 1))
        self.assertAlmostEqual(speed['fps'], 2/6)
        self.assertAlmostEqual(speed['match'], 1.1)
        row, = measure.accuracy(self.rows())
        self.assertEqual(row['shots'], 2)

    def test_only_failures_are_still_reported(self):
        out = self.run_main([OSError('timed out')]*2, '--distance', '1', '--shots', '2', '--label', 'x')
        speed, = measure.speed(self.rows())
        self.assertEqual((speed['frames'], speed['failed'], speed['fps']), (0, 2, 0))
        self.assertIn('0.000', out)

    def test_empty_centre_is_not_a_distance(self):
        self.run_main([frame(1., holes=1600), frame(1.)], '--distance', '1', '--shots', '2')
        self.assertEqual(self.rows()[0]['median_m'], '')
        row, = measure.accuracy(self.rows())
        self.assertEqual((row['shots'], row['no_depth']), (1, 1))

    def test_speed_only(self):
        self.run_main([frame(1.)], '--shots', '1')
        self.assertEqual(self.rows()[0]['distance_m'], '')
        self.assertEqual(measure.accuracy(self.rows()), [])
        self.assertEqual(len(measure.speed(self.rows())), 1)

    def test_replay_is_not_reported_as_pi_speed(self):
        self.run_main([frame(1., replay=True)], '--distance', '1', '--shots', '1', '--label', 'x')
        self.run_main([frame(1.)], '--distance', '1', '--shots', '1', '--label', 'x')
        self.assertEqual(sorted(s['replay'] for s in measure.speed(self.rows())), [False, True])
        self.assertIn('replay', self.run_main([], '--summary'))


if __name__ == '__main__':
    unittest.main()
