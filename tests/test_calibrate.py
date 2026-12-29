"""Refuse calibrations that look fine in the printout but cannot give depth."""
import contextlib
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'experiments'))
import calibrate

SIZE = 640, 480
K = np.array([[290., 0, 319.5], [0, 290., 239.5], [0, 0, 1]])
D = np.array([[-.02], [.003], [0], [0]])
PATTERN = 9, 6


def pairs(shift=0.):
    """Corners of a board in 15 poses. From the middle one on, the lower camera is tilted by `shift` degrees."""
    rng = np.random.default_rng(2)
    board = calibrate.board_points(PATTERN, .025).astype(float)
    board -= board.mean(0)
    upper, lower = [], []
    for i in range(15):
        r = rng.uniform(-.5, .5, 3)
        t = np.array([rng.uniform(-.12, .12), rng.uniform(-.05, .12), rng.uniform(.22, .35)])
        points = board @ cv2.Rodrigues(r)[0].T + t
        tilt = cv2.Rodrigues(np.radians([shift if i > 7 else 0., 0, 0]))[0]
        for found, p in ((upper, points), (lower, (points - [0, .117, 0]) @ tilt.T)):
            uv, _ = cv2.fisheye.projectPoints(p.reshape(1, -1, 3), np.zeros(3), np.zeros(3), K, D)
            found.append((uv.reshape(-1, 1, 2) + rng.normal(0, .1, (54, 1, 2))).astype(np.float32))
    return upper, lower


class Calibrate(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.path = self.folder / 'calibration.yml'

    def run_main(self, points, *args):
        files = []
        for n in range(len(points[0])):
            files.append(str(self.folder / f'cam1_{n:02d}.png'))
        for name in ('cam1_00.png', 'cam2_00.png'):
            cv2.imwrite(str(self.folder / name), np.zeros(SIZE[::-1], np.uint8))
        out = io.StringIO()
        with patch.object(calibrate, 'load_pairs', return_value=(SIZE, files, *points)), \
                contextlib.redirect_stdout(out), \
                patch.object(sys, 'argv', ['calibrate.py', str(self.folder), '--square', '0.025', '--model',
                                           'fisheye', '--no-maps', '--out', str(self.folder), *args]):
            calibrate.main()
        return out.getvalue()

    def read(self, *names):
        fs = cv2.FileStorage(str(self.path), cv2.FILE_STORAGE_READ)
        values = [fs.getNode(n).mat() for n in names]
        fs.release()
        return values

    def test_good_rig(self):
        text = self.run_main(pairs())
        self.assertTrue(self.path.exists())
        self.assertIn('depth field of view', text)
        # OpenCV turns a vertical pair on its side. The picture has to stay upright.
        R2, P2 = self.read('R2', 'P2')
        np.testing.assert_allclose(R2, np.eye(3), atol=.02)
        self.assertGreater(abs(P2[1, 3]), 20)
        self.assertEqual(P2[0, 3], 0)
        self.assertIn('nearest distance', text)

    def test_wider_depth_view(self):
        text = self.run_main(pairs(), '--fov', '120')
        self.assertRegex(text, r'depth field of view  : 120 x \d+ deg')
        P1, P2, T = self.read('P1', 'P2', 'T')
        B = np.linalg.norm(T)
        f = 320/np.tan(np.radians(60))
        self.assertAlmostEqual(P1[0, 0], f, delta=.1)
        # A mismatch between the focal length and the shift would scale every distance.
        self.assertAlmostEqual(abs(P2[1, 3]), P2[1, 1]*B, delta=.01)
        np.testing.assert_allclose(P1[:, :3], P2[:, :3])

    def test_impossible_view(self):
        for args in (('--fov', '180'), ('--fov', '0'), ('--fov', '100', '--model', 'pinhole')):
            with self.subTest(args), self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                self.run_main(pairs(), *args)
        self.assertFalse(self.path.exists())

    def test_moved_camera(self):
        with self.assertRaisesRegex(SystemExit, 'RMS'):
            self.run_main(pairs(shift=3.))
        self.assertFalse(self.path.exists())
        self.run_main(pairs(shift=3.), '--max-rms', '50')
        self.assertTrue(self.path.exists())

    def test_opencv_scale_fails_at_the_image_edge(self):
        # Seen on the real rig: f = 0.0013 px, so every alignment error is printed as 0.000. The lens itself
        # was calibrated well, but OpenCV derives the scale from edge pixels that no board ever reached.
        real = cv2.fisheye.stereoRectify

        def collapsed(*args, **kwargs):
            R1, R2, P1, P2, Q = real(*args, **kwargs)
            for P in (P1, P2):
                P[:2] *= .0013/P[0, 0]
            return R1, R2, P1, P2, Q
        with patch.object(cv2.fisheye, 'stereoRectify', collapsed):
            text = self.run_main(pairs())
        self.assertIn('edges', text)
        P1, P2, T = self.read('P1', 'P2', 'T')
        self.assertAlmostEqual(P1[0, 0], 290, delta=1)
        self.assertAlmostEqual(abs(P2[1, 3]), P2[1, 1]*np.linalg.norm(T), delta=.01)

    def test_unusable_projection_is_not_written(self):
        self.path.write_text('old')
        for bad in (.0013, np.nan):
            broken = np.diag([bad, bad, 1.]) @ np.eye(3, 4)
            with patch.object(calibrate, 'rectify_fisheye', return_value=(np.eye(3), np.eye(3), broken, broken, np.eye(4))):
                with self.assertRaisesRegex(SystemExit, 'focal length'):
                    self.run_main(pairs())
        self.assertEqual(self.path.read_text(), 'old')


if __name__ == '__main__':
    unittest.main()
