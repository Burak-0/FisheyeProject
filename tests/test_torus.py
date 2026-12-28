"""Up/down rig: calibration beyond 90 degrees, both native workers and the point cloud."""
from pathlib import Path
import re
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'pi'), str(ROOT / 'experiments'), str(ROOT / 'tests')]
import calibrate_torus as ct
from rig import Worker
import rig
from test_messages import make_messages, rgbd, transforms
import torus_scene as ts


def corners(rng):
    board = np.zeros((54, 3))
    board[:, :2] = np.mgrid[0:9, 0:6].T.reshape(-1, 2) * .025
    views = []
    for centre, R in ts.poses():
        X = (board - [.1, .0625, 0]) @ R.T + centre
        view = {}
        for cam in (1, 2):
            C, o = ts.POSE[cam]
            P = (X - o) @ C
            t = np.degrees(np.arctan2(np.hypot(P[:, 0], P[:, 1]), P[:, 2]))
            uv = ct.rays_to_pixels(ts.LENS[cam], P)
            if t.max() < ts.FOV/2 and uv.min() > 5 and (uv < np.array(ts.SIZE) - 5).all():
                view[cam] = uv + rng.normal(0, .1, uv.shape)
        views.append(view)
    return board, views


class Torus(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rng = np.random.default_rng(0)
        board, views = corners(rng)
        cls.result = ct.calibrate(views, board, ts.SIZE, .76/3.67*ts.SIZE[0])
        lens, R, T, _, _ = cls.result
        cls.folder = TemporaryDirectory()
        cls.path = Path(cls.folder.name) / 'calibration.yml'
        ct.write(str(cls.path), ts.SIZE, lens[1][0], lens[2][0], R, T, *ct.rig_frame(R, T), ts.FOV/2)
        cls.frames = [ts.picture(cam, ts.scene, rng, sub=1).tobytes() for cam in (1, 2)]

    @classmethod
    def tearDownClass(cls):
        cls.folder.cleanup()

    def run_pair(self, width, disparities, block=9, frames=None):
        frames = frames or self.frames
        workers = []
        try:
            for role in ('top', 'bottom'):
                workers.append(Worker(SimpleNamespace(
                    role=role, calibration=self.path, width=width, disparities=disparities,
                    block=block, min_area=150, max_depth=3.5)))
            _, (upper,) = workers[0].run(frames[0])
            meta, (rgb, depth) = workers[1].run(frames[1], upper)
            return dict(workers[1].info, **meta), rgb, depth
        finally:
            for w in workers:
                w.close()

    def test_calibration(self):
        lens, R, T, stereo, used = self.result
        self.assertEqual(len(used), 12)
        for cam in (1, 2):
            np.testing.assert_allclose(lens[cam][0][:3], ts.LENS[cam][:3], atol=.6)
        self.assertAlmostEqual(np.linalg.norm(T), ts.BASELINE, delta=.0008)
        self.assertLess(stereo, .3)

    def test_rejected_picture_stays_out_of_the_stereo_fit(self):
        for pixels in (3, 6, 10):
            with self.subTest(pixels):
                board, views = corners(np.random.default_rng(0))
                shared = [v for v in views if len(v) == 2]
                bad = shared[3][1] + np.random.default_rng(1).normal(0, pixels, (54, 2))
                shared[3][1] = bad
                lens, _, _, stereo, used = ct.calibrate(views, board, ts.SIZE, .76/3.67*ts.SIZE[0])
                self.assertEqual(lens[1][2], 19)
                self.assertFalse(any(v.get(1) is bad for v in used))
                self.assertLess(stereo, .3)

    def run_tool(self, folder, views):
        """The command line tool, with known corners instead of a picture search."""
        found = []
        for cam in (1, 2):
            for n, view in enumerate(views):
                cv2.imwrite(str(folder / f'cam{cam}_{n:02d}.png'), np.zeros(ts.SIZE[::-1], np.uint8))
                found.append(view.get(cam))
        args = ['calibrate_torus.py', str(folder), '--square', '0.025', '--out', str(folder)]
        with patch.object(ct, 'find_corners', side_effect=found), patch.object(sys, 'argv', args), \
                patch('builtins.print'):
            ct.main()

    def test_moved_rig_is_not_written(self):
        _, views = corners(np.random.default_rng(0))
        with TemporaryDirectory() as folder:
            self.run_tool(Path(folder), views)
            self.assertTrue((Path(folder) / 'calibration.yml').exists())
        # The lower camera turns by 3 degrees after the sixth pair.
        for v in [v for v in views if len(v) == 2][6:]:
            v[2] = ct.rays_to_pixels(ts.LENS[2], ct.pixels_to_rays(ts.LENS[2], v[2]) @ ts.turn((1, 0, 0), 3).T)
        with TemporaryDirectory() as folder:
            with self.assertRaisesRegex(SystemExit, 'RMS'):
                self.run_tool(Path(folder), views)
            self.assertFalse((Path(folder) / 'calibration.yml').exists())

    def test_corner_order(self):
        # The board looks upside down to one lens. Both must list the same corner first.
        centre, R = next(ts.poses())
        board = np.zeros((54, 3))
        board[:, :2] = np.mgrid[0:9, 0:6].T.reshape(-1, 2) * .025
        X = (board - [.1, .0625, 0]) @ R.T + centre
        errors = []
        for cam in (1, 2):
            img = ts.picture(cam, lambda k, d: ts.checkerboard(k, d, centre, R), np.random.default_rng(0))
            uv = ct.find_corners(img[..., 0], (9, 6))
            C, o = ts.POSE[cam]
            known = ct.rays_to_pixels(ts.LENS[cam], (X - o) @ C)
            errors.append([np.abs(uv - k).max() < 1 for k in (known, known[::-1])])
        self.assertIn(errors, ([[True, False]]*2, [[False, True]]*2))
        # OpenCV may also start at the opposite corner. The result must stay the same.
        search = cv2.findChessboardCorners
        with patch.object(ct.cv2, 'findChessboardCorners',
                          side_effect=lambda *a, **k: (True, search(*a, **k)[1][::-1].copy())):
            np.testing.assert_allclose(ct.find_corners(img[..., 0], (9, 6)), uv, atol=.1)

    def test_point_and_lens_directions(self):
        # Row 0 is above the horizon, column 0 is to the left. Red and blue must not be swapped.
        meta = dict(width=3, height=3, stamp_ns=0, skew_ns=0, compute_ms=1., replay=True, objects=[],
                    projection='cylinder', intrinsics=[2., 2., 1., 1.])
        depth = np.full(9, 2., '<f4').tobytes()
        x, y, z = rgbd.cylinder_points(3, 3, 2., 1., 1., depth)[0, 0]
        np.testing.assert_allclose((x, y, z), (2*np.cos(.5), 2*np.sin(.5), 1), rtol=1e-6)
        fields = lambda **k: SimpleNamespace(**k)
        point = type('PointField', (), dict(FLOAT32=7, __init__=lambda self, **k: None))
        if 'sensor_msgs.msg' not in sys.modules:
            with patch.dict(sys.modules, {'sensor_msgs.msg': SimpleNamespace(PointCloud2=fields, PointField=point)}):
                cloud = make_messages(meta, bytes([10, 20, 30]*9), depth, 0)[2]
        else:
            cloud = make_messages(meta, bytes([10, 20, 30]*9), depth, 0)[2]
        self.assertEqual(bytes(cloud.data[12:15]), bytes([30, 20, 10]))
        # The worker reports rig -> lens. TF needs the lens in the rig frame, with its tilt the right way.
        v = cv2.Rodrigues(ts.POSE[2][0].T)[0].ravel()
        angle = np.linalg.norm(v)
        tf, = transforms(cloud.header.stamp, [*(v/angle*np.sin(angle/2)), np.cos(angle/2)], cylinder=True)
        q = tf.transform.rotation
        v = np.array([q.x, q.y, q.z])
        angle = 2*np.arctan2(np.linalg.norm(v), q.w)
        np.testing.assert_allclose(cv2.Rodrigues(v/np.linalg.norm(v)*angle)[0], ts.POSE[2][0], atol=1e-6)

    def test_distances_all_around(self):
        meta, _, depth = self.run_pair(1296, 80, 15)
        self.assertEqual(meta['projection'], 'cylinder')
        w, h = meta['width'], meta['height']
        f, _, cx, cy = meta['intrinsics']
        z = np.frombuffer(depth, '<f4').reshape(h, w)
        self.assertGreater(np.isfinite(z).any(0).mean(), .98)      # every direction
        az = (cx - np.arange(w))/f
        for deg, dist in ts.BOARDS:
            a = np.abs((az - np.radians(deg) + np.pi) % (2*np.pi) - np.pi)
            cols = a < .6*np.arctan(.18/dist)
            rows = slice(int(cy) - 8, int(cy) + 9)
            flat = z[rows][:, cols]*np.cos(a[cols])
            self.assertGreater(np.isfinite(flat).mean(), .8, deg)
            self.assertAlmostEqual(float(np.nanmedian(flat)), dist, delta=.03*dist, msg=str(deg))

    def test_board_closer_than_the_search_range(self):
        # 48 disparities reach 0.34 m at this width. A nearer board must not look like a far one.
        rng = np.random.default_rng(0)
        with patch.object(ts, 'BOARDS', [(0, .3)] + ts.BOARDS[1:]):
            frames = [ts.picture(cam, ts.scene, rng, sub=1).tobytes() for cam in (1, 2)]
        meta, _, _ = self.run_pair(832, 48, frames=frames)
        half = np.arctan(.18/.3)*meta['intrinsics'][0]
        middle = meta['intrinsics'][2]
        # The flat board is 0.30 to 0.35 m from the axis. Its edges are just within reach.
        wrong = [o for o in meta['objects'] if abs(o[0] + o[2]/2 - middle) < half and o[4] > .36]
        self.assertEqual(wrong, [])

    def test_bad_calibration(self):
        good = self.path.read_text()

        def matrix(name, rows, cols, kind, data):
            text = (f'{name}: !!opencv-matrix\n   rows: {rows}\n   cols: {cols}\n'
                    f'   dt: {kind}\n   data: [ {data} ]\n')
            changed, n = re.subn(rf'(?m)^{name}: !!opencv-matrix\n(?:   .*\n)+', lambda m: text, good)
            self.assertEqual(n, 1)
            return changed

        cases = {
            'K2 missing': ('K2', good.replace('K2:', 'unused:')),
            'D1 missing': ('D1', good.replace('D1:', 'unused:')),
            'D2 too short': ('D2', matrix('D2', 2, 1, 'd', '-0.008, 0.0005')),
            'K2 not a number': ('K2', matrix('K2', 3, 3, 'd', '.Nan, 0., 641., 0., 262., 490., 0., 0., 1.')),
            'R2 not a rotation': ('R2', matrix('R2', 3, 3, 'd', ', '.join(['0.']*9))),
            'baseline in mm': ('baseline', re.sub('baseline_m: .*', 'baseline_m: 120.', good))}
        path = Path(self.folder.name) / 'bad.yml'
        program = Path(rig.__file__).parent / 'build' / 'stereo'
        for name, (word, text) in cases.items():
            with self.subTest(name):
                path.write_text(text)
                done = subprocess.run([program, 'bottom', path, '832', '48', '9', '150', '3.5', '1'],
                                      stdin=subprocess.DEVNULL, capture_output=True, text=True)
                self.assertEqual(done.returncode, 1)
                self.assertIn(word, done.stderr)
                self.assertEqual(done.stdout, '')

    def test_cloud(self):
        meta, rgb, depth = self.run_pair(640, 48)
        meta.update(stamp_ns=1700000000123456789, skew_ns=0, compute_ms=1., replay=True)
        message = lambda **fields: SimpleNamespace(**fields)
        field = type('PointField', (), dict(FLOAT32=7, __init__=lambda self, **k: self.__dict__.update(k)))
        real = sys.modules.get('sensor_msgs.msg')
        if real is None:
            sys.modules['sensor_msgs.msg'] = SimpleNamespace(PointCloud2=message, PointField=field)
        try:
            _, _, cloud, _ = make_messages(meta, rgb, depth, 0)
        finally:
            if real is None:
                del sys.modules['sensor_msgs.msg']
        self.assertEqual(cloud.header.frame_id, 'fisheye_link')
        p = np.frombuffer(bytes(cloud.data), '<f4').reshape(-1, 4)[:, :3]
        p = p[np.isfinite(p[:, 0])]
        # The board in front of the rig and the one on its left.
        front = p[(np.abs(p[:, 1]) < .1) & (p[:, 0] > 0) & (np.abs(p[:, 2]) < .1)]
        left = p[(np.abs(p[:, 0]) < .1) & (p[:, 1] > 0) & (np.abs(p[:, 2]) < .1)]
        self.assertAlmostEqual(float(np.median(front[:, 0])), .5, delta=.02)
        self.assertAlmostEqual(float(np.median(left[:, 1])), 1., delta=.04)
        optical, = transforms(cloud.header.stamp, meta['rotation'], cylinder=True)
        self.assertEqual(optical.header.frame_id, 'fisheye_link')
        r = optical.transform.rotation
        # The optical z axis of the lower lens points down in the rig frame.
        self.assertLess(1 - 2*(r.x**2 + r.y**2), -.99)


if __name__ == '__main__':
    unittest.main()
