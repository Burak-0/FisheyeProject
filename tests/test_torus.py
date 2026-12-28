"""Up/down rig: calibration beyond 90 degrees, both native workers and the point cloud."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'pi'), str(ROOT / 'experiments'), str(ROOT / 'tests')]
import calibrate_torus as ct
from rig import Worker
from test_messages import make_messages, transforms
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

    def run_pair(self, width, disparities, block=9):
        workers = []
        try:
            for role in ('top', 'bottom'):
                workers.append(Worker(SimpleNamespace(
                    role=role, calibration=self.path, width=width, disparities=disparities,
                    block=block, min_area=150, max_depth=3.5)))
            _, (upper,) = workers[0].run(self.frames[0])
            meta, (rgb, depth) = workers[1].run(self.frames[1], upper)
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
