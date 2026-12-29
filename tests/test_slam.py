"""Check the stop-and-go recorder and the comparison of a path with the tape measure."""
from array import array
import contextlib
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'pi'), str(ROOT / 'docker/ros2')]
import record
import trajectory


def frame(n):
    w, h = 8, 6
    meta = dict(width=w, height=h, stamp_ns=n*10**9, skew_ns=0, intrinsics=[5., 5., 4., 3.])
    return meta, bytes([n])*(w*h*3), array('f', [float(n)]*(w*h)).tobytes()


class Record(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.out = Path(folder.name) / 'run'

    def run_main(self, answers, results):
        results = list(results)

        def capture(*_):
            result = results.pop(0)
            if isinstance(result, Exception):
                raise result
            return result

        text = io.StringIO()
        with patch('builtins.input', side_effect=answers), patch.object(record, 'capture', capture), \
                contextlib.redirect_stdout(text), \
                patch.object(sys, 'argv', ['record.py', '--out', str(self.out)]):
            record.main()
        self.assertEqual(results, [])
        return text.getvalue()

    def test_stops_and_positions_are_saved(self):
        self.run_main(['', '0 10', '-5 20', 'q'], [frame(1), frame(2), frame(3)])
        reference, frames = trajectory.load(self.out)
        # fisheye_link: x forward, y left, z up, in metres.
        np.testing.assert_allclose(reference, [[0, 0, 0], [.1, 0, 0], [.2, .05, 0]])
        meta, rgb, depth = frames[2]
        self.assertEqual(meta['stamp_ns'], 3*10**9)
        self.assertEqual((rgb, depth), frame(3)[1:])

    def test_failed_capture_is_repeated(self):
        text = self.run_main(['0', '0 10', '0 10', 'q'], [frame(1), ValueError('Truncated frame'), frame(2)])
        self.assertIn('Truncated frame', text)
        reference, frames = trajectory.load(self.out)
        self.assertEqual((len(reference), len(frames)), (2, 2))

    def test_bad_positions_do_not_trigger_a_capture(self):
        text = self.run_main(['0 10', 'x', '1 2 3', 'nan', '0', 'q'], [frame(1)])
        self.assertIn('Take the first picture at 0', text)
        self.assertEqual(len(trajectory.load(self.out)[1]), 1)

    def test_old_recording_is_not_mixed(self):
        self.run_main(['0', 'q'], [frame(1)])
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
            self.run_main(['0', 'q'], [])
        self.assertEqual(len(trajectory.load(self.out)[1]), 1)


class Compare(unittest.TestCase):
    def setUp(self):
        self.reference = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 0]], float)

    def test_start_direction_does_not_matter(self):
        c, s = np.cos(.7), np.sin(.7)
        turned = self.reference @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]).T + [3, -2, 1]
        r = trajectory.compare(self.reference, dict(enumerate(turned)))
        self.assertAlmostEqual(r['rmse'], 0)
        self.assertAlmostEqual(r['scale'], 1)
        self.assertAlmostEqual(r['end'], 0)

    def test_known_error(self):
        # One corner is off by 10 cm in height. The best fit cannot hide it.
        path = self.reference.copy()
        path[2, 2] = .1
        r = trajectory.compare(self.reference, dict(enumerate(path)))
        self.assertGreater(r['rmse'], .01)
        self.assertLess(r['rmse'], .1/np.sqrt(5))
        self.assertGreater(r['max'], r['rmse'])

    def test_wrong_scale_is_not_corrected(self):
        r = trajectory.compare(self.reference, dict(enumerate(self.reference*1.07)))
        self.assertAlmostEqual(r['scale'], 1.07)
        self.assertGreater(r['rmse'], .03)

    def test_mirrored_path_is_an_error(self):
        path = self.reference*[1, -1, 1]
        path[2, 2] = .5
        reference = self.reference.copy()
        reference[2, 2] = .5
        self.assertGreater(trajectory.compare(reference, dict(enumerate(path)))['rmse'], .05)

    def test_lost_stops_are_counted(self):
        path = dict(enumerate(self.reference))
        del path[1]
        r = trajectory.compare(self.reference, path)
        self.assertEqual((r['stops'], r['of']), (4, 5))
        self.assertAlmostEqual(r['scale'], 1)
        self.assertAlmostEqual(r['rmse'], 0)

    def test_end_error_needs_both_ends(self):
        path = self.reference.copy()
        path[-1] = [.03, .04, 0]
        self.assertAlmostEqual(trajectory.compare(self.reference, dict(enumerate(path)))['end'], .05)
        path = dict(enumerate(path))
        del path[4]
        self.assertTrue(np.isnan(trajectory.compare(self.reference, path)['end']))

    def test_too_few_stops(self):
        with self.assertRaisesRegex(ValueError, 'at least 3'):
            trajectory.compare(self.reference, {0: self.reference[0], 1: self.reference[1]})


if __name__ == '__main__':
    unittest.main()
