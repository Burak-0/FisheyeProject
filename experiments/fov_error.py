#!/usr/bin/env python3
"""Depth error of different --fov values of calibrate.py, on synthetic fisheye pictures of a room.

  python3 experiments/fov_error.py --wall 2      # needs pi/build and OpenCV, no Gazebo

The lens is an ideal 160 degree (diagonal) fisheye at 640x480, 11.7 cm apart, with known calibration.
"""
import argparse
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'pi'), str(ROOT / 'experiments')]
from calibrate import rectify_fisheye
from rig import Worker

W, H, BASELINE = 640, 480, .11745
F = math.hypot(W/2, H/2) / math.radians(80)
K = np.array([[F, 0, (W-1)/2], [0, F, (H-1)/2], [0, 0, 1]])
D = np.array([[-.01], [.002], [0], [0]])


def noise(p, cell, seed):
    """Smooth random pattern attached to the 3D surface."""
    i = np.floor(p/cell).astype(np.int64)
    u = p/cell - i
    u = u*u*(3 - 2*u)
    out = np.zeros(len(p))
    for c in range(8):
        o = np.array([c & 1, c >> 1 & 1, c >> 2 & 1])
        j = i + o
        h = (j[:, 0]*73856093 ^ j[:, 1]*19349663 ^ j[:, 2]*83492791 ^ seed*2654435761) & 0x7fffffff
        h = (h*1103515245 + 12345) & 0x7fffffff
        out += np.prod(np.where(o, u, 1-u), 1)*((h >> 8) % 1024)/1023
    return out


def room(origin, d, wall):
    """Distance factor along the rays d (x right, y down, z forward) to the walls."""
    t = np.full(len(d), 1e9)
    for axis, sides in ((2, (wall,)), (0, (-1.6*wall, 1.6*wall)), (1, (-1.3, 1.))):
        for side in sides:
            with np.errstate(all='ignore'):
                s = (side - origin[axis])/d[:, axis]
            t = np.where((s > 1e-6) & (s < t), s, t)
    return t


def picture(origin, wall, seed):
    image = np.zeros((H, W))
    y, x = np.indices((H, W))
    for dx, dy in ((-.25, -.25), (.25, -.25), (-.25, .25), (.25, .25)):
        uv = np.stack((x+dx, y+dy), -1).reshape(-1, 1, 2)
        d = np.column_stack((cv2.fisheye.undistortPoints(uv, K, D).reshape(-1, 2), np.ones(W*H)))
        p = origin + room(origin, d, wall)[:, None]*d
        image += (.15 + .85*(.25*noise(p, .15, 1) + .35*noise(p, .04, 2) + .4*noise(p, .015, 3))).reshape(H, W)/4
    image = 255*image + np.random.default_rng(seed).normal(0, 3, image.shape)
    return np.repeat(np.clip(image, 0, 255).astype(np.uint8)[..., None], 3, 2).tobytes()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--wall', type=float, default=2, help='distance of the front wall in metres')
    wall = ap.parse_args().wall
    pair = picture(np.array([0, -BASELINE, 0]), wall, 1), picture(np.zeros(3), wall, 2)
    print(f'front wall at {wall:g} m, errors are medians\n'
          'view (deg)  nearest  valid  centre  30-45 deg  beyond 45 deg')
    for fov in (None, 100, 110, 120, 130, 140):
        R1, R2, P1, P2, _ = rectify_fisheye(K, D, K, D, (W, H), np.eye(3), np.array([0, -BASELINE, 0]), fov)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'calibration.yml'
            fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_WRITE)
            fs.write('model', 'fisheye')
            fs.write('image_width', W)
            fs.write('image_height', H)
            for name, value in dict(K1=K, D1=D, K2=K, D2=D, R1=R1, R2=R2, P1=P1, P2=P2).items():
                fs.write(name, value)
            fs.release()
            args = dict(calibration=path, width=W, disparities=112, block=9, min_area=500, max_depth=10, split=False)
            upper, lower = (Worker(SimpleNamespace(role=role, **args)) for role in ('top', 'bottom'))
        _, (gray,) = upper.run(pair[0])
        _, (_, depth) = lower.run(pair[1], gray)
        upper.close()
        lower.close()
        z = np.frombuffer(depth, '<f4').reshape(H, W)
        f = P2[0, 0]
        y, x = np.indices((H, W))
        d = np.stack(((x-P2[0, 2])/f, (y-P2[1, 2])/f, np.ones((H, W))), -1) @ R2
        true = room(np.zeros(3), d.reshape(-1, 3), wall).reshape(H, W)
        angle = np.degrees(np.arctan(abs(d[..., 0])))
        front = abs(true - wall) < 1e-6

        def error(area):
            e = abs(z-true)[area & np.isfinite(z)]
            return f'{100*np.median(e):.1f} cm' if len(e) > 300 else '-'
        view = [2*math.degrees(math.atan(n/2/f)) for n in (W, H)]
        print(f'{view[0]:4.0f} x {view[1]:3.0f}  {f*BASELINE/111:5.2f} m  {np.isfinite(z).mean():5.0%}  '
              f'{error(front & (angle < 15)):>6}  {error(front & (angle > 30) & (angle < 45)):>9}  {error(angle > 45):>13}')


if __name__ == '__main__':
    main()
