#!/usr/bin/env python3
"""Calibrate two back-to-back fisheye lenses wider than 180 degrees (one up, one down).

cv2.fisheye projects through z = 1, so it cannot use corners at or beyond 90 degrees
from the lens axis. The torus overlap lies exactly there. This script fits the same
k1..k4 fisheye model with atan2 instead, which stays valid up to the lens edge.

Usage (same folder layout as calibrate.py):
  python3 calibrate_torus.py hardware/pairs --square 0.025 --fov 220 --out hardware/calibration

Input : cam1_XX.png (upper, looks up) and cam2_XX.png (lower, looks down).
        Pairs where only one camera sees the board are used for that lens.
        At least 6 pairs must show the board in BOTH images. Spread them around the rig.
Output: calibration.yml with model: torus, for pi/rig.py on both boards.
"""
import argparse
import glob
import math
import os
import re

import cv2
import numpy as np


def rays_to_pixels(p, X):
    """p = f, cx, cy, k1, k2. X = points in the camera frame."""
    f, cx, cy, k1, k2 = p
    q = np.hypot(X[:, 0], X[:, 1])
    t = np.arctan2(q, X[:, 2])
    td = t * (1 + k1*t**2 + k2*t**4)
    s = f * td / np.maximum(q, 1e-12)
    return np.column_stack((cx + s*X[:, 0], cy + s*X[:, 1]))


def pixels_to_rays(p, uv):
    f, cx, cy, k1, k2 = p
    d = uv - [cx, cy]
    r = np.hypot(d[:, 0], d[:, 1])
    td = r / f
    t = td.copy()
    for _ in range(20):
        t -= (t*(1 + k1*t**2 + k2*t**4) - td) / (1 + 3*k1*t**2 + 5*k2*t**4)
    s = np.sin(t) / np.maximum(r, 1e-12)
    return np.column_stack((d[:, 0]*s, d[:, 1]*s, np.cos(t)))


def find_corners(gray, pattern):
    """Corners in a fixed order. The board looks upside down to one of the lenses."""
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    # Often only one lens sees the board. Without the fast check, OpenCV 4.5 can spend
    # 20 s on a noisy picture that has none.
    ok, c = cv2.findChessboardCorners(gray, pattern, flags=flags | cv2.CALIB_CB_FAST_CHECK)
    if not ok:
        ok, c = cv2.findChessboardCorners(cv2.GaussianBlur(gray, (3, 3), 0), pattern, flags=flags)
    if not ok:
        return None
    g = c.reshape(pattern[1], pattern[0], 2)
    step = min(np.linalg.norm(np.diff(g, axis=0), axis=2).min(),
               np.linalg.norm(np.diff(g, axis=1), axis=2).min())
    # The search window must not reach the neighbouring corners.
    win = int(np.clip(step*0.4, 2, 11))
    c = cv2.cornerSubPix(gray, c, (win, win), (-1, -1),
                         (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.005))
    g = c.reshape(pattern[1], pattern[0], 2)

    def cell(y, x):
        u, v = np.round(g[y:y+2, x:x+2].mean((0, 1))).astype(int)
        return float(gray[v, u])
    # First cell dark. Works because a 9x6 board changes colour when turned around.
    if cell(0, 0) + cell(1, 1) > cell(0, 1) + cell(1, 0):
        g = g[::-1, ::-1]
    return g.reshape(-1, 2).astype(np.float64)


def first_pose(p, uv, board):
    """PnP in a virtual pinhole camera turned towards the board."""
    d = pixels_to_rays(p, uv)
    z = d.mean(0)
    z /= np.linalg.norm(z)
    x = np.cross([0, 1, 0] if abs(z[1]) < .9 else [1, 0, 0], z)
    x /= np.linalg.norm(x)
    turn = np.stack((x, np.cross(z, x), z))
    v = d @ turn.T
    if v[:, 2].min() < .1:
        return None
    ok, r, t = cv2.solvePnP(board, v[:, :2]/v[:, 2:], np.eye(3), None, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None
    return np.r_[cv2.Rodrigues(turn.T @ cv2.Rodrigues(r)[0])[0].ravel(), turn.T @ t.ravel()]


def move(pose, X):
    return X @ cv2.Rodrigues(np.asarray(pose[:3], np.float64))[0].T + pose[3:]


def solve(x, blocks, huber=1.0, rounds=60):
    """Levenberg-Marquardt. blocks = [(residual function, parameter indices)]."""
    def evaluate(x):
        return [fn(x[idx]) for fn, idx in blocks]

    def cost(res):
        a = np.abs(np.concatenate(res))
        return np.where(a < huber, .5*a*a, huber*(a - .5*huber)).sum()

    res, lam = evaluate(x), 1e-3
    best = cost(res)
    for _ in range(rounds):
        H, g = np.zeros((x.size, x.size)), np.zeros(x.size)
        for (fn, idx), r0 in zip(blocks, res):
            J = np.empty((r0.size, len(idx)))
            for j in range(len(idx)):
                h = 1e-6 * max(1., abs(x[idx[j]]))
                q = x[idx].copy()
                q[j] += h
                J[:, j] = (fn(q) - r0) / h
            w = 1 / np.maximum(1, np.abs(r0)/huber)
            H[np.ix_(idx, idx)] += J.T @ (w[:, None]*J)
            g[idx] += J.T @ (w*r0)
        for _ in range(8):
            step = np.linalg.solve(H + lam*np.diag(np.diag(H) + 1e-12), -g)
            trial = evaluate(x + step)
            c = cost(trial)
            if c < best:
                break
            lam *= 10
        else:
            return x
        done = best - c < 1e-9*best
        x, res, best, lam = x + step, trial, c, max(lam/10, 1e-9)
        if done:
            break
    return x


def rms(errors):
    return float(np.sqrt(np.mean(np.sum(np.concatenate(errors)**2, axis=1))))


def calibrate(views, board, size, f0):
    """views = [{1: corners or missing, 2: ...}]. Returns intrinsics, R, T and errors.

    Corners that do not fit their lens are removed from views, so nothing uses them later."""
    w, h = size
    lens = {}
    for cam in (1, 2):
        p = np.array([f0, (w-1)/2, (h-1)/2, 0., 0.])
        for _ in range(2):      # second pass drops views with a wrong corner grid
            seen, poses = [], []
            for v in views:
                q = first_pose(p, v[cam], board) if cam in v else None
                if q is None:
                    v.pop(cam, None)
                else:
                    seen.append(v)
                    poses.append(q)
            if len(seen) < 8:
                raise SystemExit(f'cam{cam}: only {len(seen)} usable views, need at least 8')
            x = np.concatenate([p] + poses)
            blocks = [(lambda q, uv=v[cam]: (rays_to_pixels(q[:5], move(q[5:], board)) - uv).ravel(),
                       np.r_[0:5, 5+6*i:11+6*i]) for i, v in enumerate(seen)]
            x = solve(x, blocks)
            p = x[:5]
            err = [fn(x[idx]).reshape(-1, 2) for fn, idx in blocks]
            each = np.array([rms([e]) for e in err])
            for v, e in zip(seen, each):
                if e >= max(1.5, 4*np.median(each)):
                    del v[cam]
        lens[cam] = p, rms(err), sum(cam in v for v in views)

    shared = [v for v in views if 1 in v and 2 in v]
    p1, p2 = lens[1][0], lens[2][0]
    guess = []
    for v in shared:
        a, b = first_pose(p1, v[1], board), first_pose(p2, v[2], board)
        if a is None or b is None:
            continue
        Ra, Rb = (cv2.Rodrigues(q[:3])[0] for q in (a, b))
        R = Rb @ Ra.T
        guess.append((v, a, R, b[3:] - R @ a[3:]))
    # Start from the relative pose that agrees best with the others.
    angle = lambda A, B: math.acos(np.clip((np.trace(A.T @ B) - 1)/2, -1, 1))
    votes = [np.median([angle(g[2], k[2]) for k in guess]) for g in guess]
    if len(guess) < 6:
        raise SystemExit(f'Only {len(guess)} pairs show the board in both images, need at least 6')
    R, T = guess[int(np.argmin(votes))][2:]
    guess = [g for g in guess if angle(g[2], R) < math.radians(8)]
    if len(guess) < 6:
        raise SystemExit('The shared views disagree about the camera poses. Did the rig move?')

    # Joint fit. Intrinsics stay fixed at the single-lens result.
    x = np.concatenate([cv2.Rodrigues(R)[0].ravel(), T] + [g[1] for g in guess])
    blocks = []
    for i, (v, *_) in enumerate(guess):
        def fn(q, v=v):
            X = move(q[6:], board)
            return np.concatenate((rays_to_pixels(p1, X) - v[1],
                                   rays_to_pixels(p2, move(q[:6], X)) - v[2])).ravel()
        blocks.append((fn, np.r_[0:6, 6+6*i:12+6*i]))
    x = solve(x, blocks)
    stereo = rms([fn(x[idx]).reshape(-1, 2) for fn, idx in blocks])
    return lens, cv2.Rodrigues(x[:3])[0], x[3:6], stereo, [g[0] for g in guess]


def rig_frame(R, T):
    """Rotations camera -> rig. z runs from the lower to the upper lens, x = image up of cam2."""
    z = T / np.linalg.norm(T)
    x = np.array([0., -1., 0.])
    x -= z * (x @ z)
    x /= np.linalg.norm(x)
    R2 = np.stack((x, np.cross(z, x), z))
    return R2 @ R, R2


def matrix(fs, name, value):
    fs.write(name, np.asarray(value, np.float64))


def write(path, size, p1, p2, R, T, R1, R2, theta_max):
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_WRITE)
    fs.write('model', 'torus')
    fs.write('image_width', int(size[0]))
    fs.write('image_height', int(size[1]))
    fs.write('baseline_m', float(np.linalg.norm(T)))
    fs.write('theta_max_deg', float(theta_max))
    for i, p in ((1, p1), (2, p2)):
        matrix(fs, f'K{i}', [[p[0], 0, p[1]], [0, p[0], p[2]], [0, 0, 1]])
        matrix(fs, f'D{i}', [[p[3]], [p[4]], [0], [0]])
    for name, value in (('R', R), ('T', np.reshape(T, (3, 1))), ('R1', R1), ('R2', R2)):
        matrix(fs, name, value)
    fs.release()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('folder')
    ap.add_argument('--cols', type=int, default=9)
    ap.add_argument('--rows', type=int, default=6)
    ap.add_argument('--square', type=float, required=True, help='square size in metres')
    ap.add_argument('--fov', type=float, default=220, help='usable lens field of view in degrees')
    ap.add_argument('--focal-mm', type=float, default=0.76, help='lens focal length, starting value')
    ap.add_argument('--sensor-mm', type=float, default=3.67, help='sensor width, 3.67 for OV5647')
    ap.add_argument('--max-rms', type=float, default=1., help='do not write a stereo fit worse than this, in pixels')
    ap.add_argument('--out', default='.')
    a = ap.parse_args()
    if (a.cols + a.rows) % 2 == 0:
        ap.error('Use a board with one odd and one even side, e.g. 9x6')
    if not 180 < a.fov <= 270:
        ap.error('Torus stereo needs a lens wider than 180 degrees')

    pattern, size, views = (a.cols, a.rows), None, {}
    for path in sorted(glob.glob(os.path.join(a.folder, 'cam[12]_*.png'))):
        cam, number = re.match(r'cam([12])_(\d+)', os.path.basename(path)).groups()
        gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        if gray is None or (size and size != gray.shape[::-1]):
            print(f'skip {os.path.basename(path)}: unreadable or different size')
            continue
        size = gray.shape[::-1]
        c = find_corners(gray, pattern)
        if c is not None:
            views.setdefault(number, {})[int(cam)] = c
    if not views:
        raise SystemExit('No checkerboard found in any image')
    views = list(views.values())
    print(f'{size}: board found in cam1 {sum(1 in v for v in views)}, cam2 '
          f'{sum(2 in v for v in views)}, both {sum(len(v) == 2 for v in views)} images')

    board = np.zeros((a.cols*a.rows, 3))
    board[:, :2] = np.mgrid[0:a.cols, 0:a.rows].T.reshape(-1, 2) * a.square
    lens, R, T, stereo, used = calibrate(views, board, size, a.focal_mm/a.sensor_mm*size[0])
    R1, R2 = rig_frame(R, T)

    for cam in (1, 2):
        p, e, n = lens[cam]
        reach = max(np.degrees(np.arccos(np.clip(pixels_to_rays(p, v[cam])[:, 2], -1, 1))).max()
                    for v in views if cam in v)
        print(f'cam{cam}: f {p[0]:.2f} px  centre {p[1]:.1f}, {p[2]:.1f}  k {p[3]:.4f} {p[4]:.4f}  '
              f'RMS {e:.3f} px  {n} views, corners up to {reach:.0f} deg from the axis')
        if reach < a.fov/2 - 8:
            print(f'  Warning: nothing measured near the lens edge ({a.fov/2:.0f} deg). '
                  'Add views level with the rig, the stereo band is there.')
    tilt = [math.degrees(math.acos(np.clip(s*M[2, 2], -1, 1))) for s, M in ((1, R1), (-1, R2))]
    print(f'stereo RMS {stereo:.3f} px, baseline {np.linalg.norm(T)*1000:.2f} mm')
    print(f'lens tilt from the baseline: cam1 {tilt[0]:.2f} deg, cam2 {tilt[1]:.2f} deg (corrected in software)')
    # Matching corners must share the same azimuth. This is the cross-axis error of the torus.
    diff = []
    for v in used:
        d1, d2 = (pixels_to_rays(lens[c][0], v[c]) @ M.T for c, M in ((1, R1), (2, R2)))
        e = np.arctan2(d1[:, 1], d1[:, 0]) - np.arctan2(d2[:, 1], d2[:, 0])
        diff.append(np.abs((e + np.pi) % (2*np.pi) - np.pi))
    diff = np.degrees(np.concatenate(diff))
    print(f'azimuth mismatch: mean {diff.mean():.3f} deg, max {diff.max():.3f} deg')
    if max(tilt) > 90:
        raise SystemExit('The lenses seem to look at each other. cam1 must look up and cam2 down.')
    if not stereo <= a.max_rms:
        raise SystemExit(f'Stereo RMS {stereo:.3f} px is above {a.max_rms:g} px, calibration.yml was not written. '
                         'Did a lens move between the pairs? Take them again.')
    if stereo > .5:
        print('Warning: stereo RMS above 0.5 px. Distances can be wrong, better take the pairs again.')
    # A swapped rig fits just as well, it only looks upside down.
    print('Check that cam1 is the upper camera. If they are swapped, left and right are swapped too.')

    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, 'calibration.yml')
    write(path, size, lens[1][0], lens[2][0], R, T, R1, R2, a.fov/2)
    print(f'wrote {path}')


if __name__ == '__main__':
    main()
