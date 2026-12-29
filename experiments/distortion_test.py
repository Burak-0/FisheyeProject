#!/usr/bin/env python3
"""Bend the Gazebo calibration pictures by a known lens distortion and check that calibrate.py finds it.

  python3 experiments/distortion_test.py                      # prints a table
  python3 experiments/distortion_test.py --picture lens.jpg   # also saves an example

Gazebo Fortress ignores <distortion> with the ogre2 renderer, so it is applied to the saved pairs of
experiments/calib_B (120 degrees, f = 369.50 px, 100 mm apart). Calibration never sees the true values.
"""
import argparse
import contextlib
import io
from pathlib import Path
import sys
import tempfile
from unittest.mock import patch

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import calibrate

F, BASELINE = 640/np.tan(np.radians(60)), 100.
K = np.array([[F, 0, 639.5], [0, F, 479.5], [0, 0, 1]])
LEVELS = [('pinhole', name, k1, k2) for name, k1, k2 in
          (('none', 0., 0.), ('low', -.02, .001), ('medium', -.05, .004), ('high', -.10, .010))]
LEVELS += [('fisheye', name, k1, k2) for name, k1, k2 in
           (('none', 0., 0.), ('low', -.02, .002), ('medium', -.05, .005), ('high', -.10, .010))]


def bending_map(model, k1, k2):
    """Where each pixel of the bent picture comes from in the straight Gazebo picture."""
    y, x = np.indices((960, 1280), dtype=np.float64)
    points = np.stack((x, y), -1).reshape(-1, 1, 2)
    d = np.array([k1, k2, 0., 0.])
    if model == 'fisheye':
        straight = cv2.fisheye.undistortPoints(points, K, d, P=K)
    else:
        stop = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 100, 1e-9)
        straight = cv2.undistortPointsIter(points, K, d, None, K, stop)
    return straight.reshape(960, 1280, 2).astype(np.float32)


def curve(model, f, d, angle):
    """Distance from the image centre in pixels for light arriving at these angles."""
    if model == 'fisheye':
        return f*angle*(1 + sum(k*angle**(2*i+2) for i, k in enumerate(d[:4])))
    r = np.tan(angle)
    return f*r*(1 + d[0]*r**2 + d[1]*r**4 + (d[4]*r**6 if len(d) > 4 else 0))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--picture', type=Path, help='save the straight and the strongest bent picture side by side')
    a = ap.parse_args()
    pictures = sorted((HERE / 'calib_B').glob('cam[12]_*.png'))
    print('model    level   k1 given  k1 found  k2 given  k2 found  f found    baseline   RMS       largest lens error')
    for model, name, k1, k2 in LEVELS:
        grid = bending_map(model, k1, k2)
        with tempfile.TemporaryDirectory() as folder:
            for path in pictures:
                bent = cv2.remap(cv2.imread(str(path)), grid, None, cv2.INTER_CUBIC, borderValue=(178, 178, 178))
                cv2.imwrite(f'{folder}/{path.name}', bent)
                if a.picture and path.name == 'cam1_08.png' and (model, name) == ('pinhole', 'high'):
                    pair = np.hstack((cv2.imread(str(path)), bent))
                    cv2.imwrite(str(a.picture), cv2.resize(pair, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA))
            args = ['calibrate.py', folder, '--square', '0.08', '--model', model, '--no-maps', '--out', folder]
            log = io.StringIO()
            with patch.object(sys, 'argv', args), contextlib.redirect_stdout(log):
                calibrate.main()
            fs = cv2.FileStorage(f'{folder}/calibration.yml', cv2.FILE_STORAGE_READ)
            found_k, found_d = fs.getNode('K1').mat(), fs.getNode('D1').mat().ravel()
            baseline = 1000*fs.getNode('baseline_m').real()
            fs.release()
        rms = next(line.split('stereo')[1].strip() for line in log.getvalue().splitlines() if 'stereo' in line)
        # Single coefficients can trade off against each other. The whole curve is what matters for depth.
        angle = np.radians(np.linspace(0, 55, 200))
        error = abs(curve(model, found_k[0, 0], found_d, angle) - curve(model, F, [k1, k2, 0, 0], angle)).max()
        print(f'{model:<8} {name:<7} {k1:8.3f}  {found_d[0]:8.4f}  {k2:8.3f}  {found_d[1]:8.4f}  '
              f'{found_k[0, 0]:.2f} px  {baseline:6.2f} mm  {rms} px  {error:.2f} px')


if __name__ == '__main__':
    main()
