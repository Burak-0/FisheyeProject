"""Synthetic 1 m textured plane imaged with an equidistant fisheye lens."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'pi'))
from rig import Worker


def matrix(name, mat):
    rows, cols = mat.shape
    data = ', '.join(map(str, mat.ravel().tolist()))
    return (f'{name}: !!opencv-matrix\n   rows: {rows}\n   cols: {cols}\n'
            f'   dt: d\n   data: [ {data} ]\n')


class Fisheye(unittest.TestCase):
    def test_projection(self):
        with TemporaryDirectory() as folder:
            for axis in (0, 1):
                for sign in (1, -1):
                    with self.subTest(axis=axis, sign=sign):
                        self.check_pair(Path(folder) / 'calibration.yml', axis, sign)

    def check_pair(self, path, axis, sign):
        rng = np.random.default_rng(0)
        texture = rng.integers(0, 256, (600, 600), np.uint8).repeat(2, 0).repeat(2, 1)
        yy, xx = np.indices((240, 320))
        x, y = xx-159.5, yy-119.5
        r = np.hypot(x, y)
        scale = 160*np.tan(r/160)/r
        cal = '%YAML:1.0\n---\nmodel: fisheye\nimage_width: 320\nimage_height: 240\n'
        k = np.array([[160., 0., 159.5], [0., 160., 119.5], [0., 0., 1.]])
        frames = []
        for i in range(2):
            p = np.column_stack((k, np.zeros(3)))
            p[axis, 3] = sign * 16 * i  # 160 px x 0.1 m
            for name, value in [('P', p), ('D', np.zeros((4, 1))), ('K', k), ('R', np.eye(3))]:
                cal += matrix(name+str(i+1), value)
            img = texture[np.round(600+y*scale-p[1, 3]).astype(int),
                          np.round(600+x*scale-p[0, 3]).astype(int)]
            frames.append(np.repeat(img[:, :, None], 3, axis=2).tobytes())
        path.write_text(cal)

        workers = []
        try:
            for split in (False, True):
                for role in ('top', 'bottom'):
                    args = SimpleNamespace(role=role, calibration=path, width=320, disparities=32,
                                           block=9, min_area=250, max_depth=3.5, split=split)
                    workers.append(Worker(args))
            _, (upper,) = workers[0].run(frames[0])
            _, (_, depth) = workers[1].run(frames[1], upper)
            # Both boards share the matching. The result must not change.
            top, bottom = workers[2:]
            _, (upper,) = top.run(frames[0])
            bottom.begin(frames[1])
            half = top.match(bottom.strip())
            _, (_, shared) = bottom.finish(upper, lambda size: half)
            self.assertEqual(shared, depth)
            patch = np.frombuffer(depth, '<f4').reshape(240, 320)[60:180, 80:240]
            self.assertGreater(np.isfinite(patch).mean(), .9)
            self.assertAlmostEqual(float(np.nanmedian(patch)), 1., delta=.01)
        finally:
            for w in workers:
                w.close()


if __name__ == '__main__':
    unittest.main()
