#!/usr/bin/env python3
"""Stereo calibration for two cameras (works for a vertical or a horizontal baseline).

Usage (Gazebo, distortion off, pinhole model):
  python3 calibrate.py calib_images --cols 9 --rows 6 --square 0.08 \
        --model pinhole --no-dist --hfov 2.7925 --baseline 0.1

Real fisheye lenses (example square size):
  python3 calibrate.py calib_images --cols 9 --rows 6 --square 0.025 --model fisheye

Input : cam1_XX.png (top / reference camera) and cam2_XX.png (bottom camera) pairs.
Output: calibration.yml        K, D, R, T, rectification (R1 R2 P1 P2 Q) for the C++ side
        rectify_maps.yml.gz    rectification maps (unless --no-maps)
        rectified_check.png    rectified pair with guide lines: matching points must sit on them
It also prints a ground-truth comparison table if --hfov / --baseline are given.
"""
import argparse
import glob
import math
import os
import sys

import cv2
import numpy as np

CRIT = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-7)


def find_corners(gray, pattern):
    ok, c = cv2.findChessboardCorners(
        gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    return cv2.cornerSubPix(gray, c, (5, 5), (-1, -1),
                            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))


def load_pairs(folder, pattern):
    files1 = sorted(glob.glob(os.path.join(folder, 'cam1_*.png')))
    size, imgs, p1, p2 = None, [], [], []
    for f1 in files1:
        f2 = f1.replace('cam1_', 'cam2_')
        if not os.path.exists(f2):
            continue
        g1 = cv2.imread(f1, cv2.IMREAD_GRAYSCALE)
        g2 = cv2.imread(f2, cv2.IMREAD_GRAYSCALE)
        if g1 is None or g2 is None or g1.shape != g2.shape:
            print(f'skip {os.path.basename(f1)}: unreadable or sizes differ')
            continue
        if size is None:
            size = (g1.shape[1], g1.shape[0])
        elif size != (g1.shape[1], g1.shape[0]):
            print(f'skip {os.path.basename(f1)}: different image size')
            continue
        c1, c2 = find_corners(g1, pattern), find_corners(g2, pattern)
        if c1 is None or c2 is None:
            print(f'skip {os.path.basename(f1)}: board not found in both images')
            continue
        imgs.append(f1)
        p1.append(c1)
        p2.append(c2)
    return size, imgs, p1, p2


def check(rms, max_rms, K, P):
    """Stop before a calibration that cannot give depth replaces a good one."""
    if not rms <= max_rms:
        raise SystemExit(f'\nStereo RMS {rms:.3f} px is above {max_rms:g} px. calibration.yml was not written, an older '
                         'file may still be there. Did a camera or lens move between the pairs? Fix both cameras '
                         'and take a new set in a new folder.')
    # A collapsed projection maps everything to one point. All alignment errors are 0 then.
    if not .25 < P[0, 0]/K[0, 0] < 4:
        raise SystemExit(f'\nThe rectified focal length is {P[0, 0]:.4f} px, but the lens has {K[0, 0]:.1f} px. '
                         'calibration.yml was not written, an older file may still be there. '
                         'Remove blurred or badly detected pairs and run again.')


def rectify_fisheye(K1, D1, K2, D2, size, R, T, fov=None):
    """`fov` is the horizontal view of the depth image in degrees. None keeps the focal length of OpenCV."""
    R1, R2, P1, P2, _ = cv2.fisheye.stereoRectify(
        K1, D1, K2, D2, size, R, T, cv2.CALIB_ZERO_DISPARITY, newImageSize=size, balance=0.0, fov_scale=1.0)
    f = P1[0, 0] if fov is None else size[0] / 2 / math.tan(math.radians(fov) / 2)
    if fov is None and not .25 < f / K1[0, 0] < 4:
        # OpenCV takes the scale from the middle of the image edges. If no board came near them, the lens
        # model may be undefined there and the scale collapses, although the calibration itself is fine.
        print(f'OpenCV found no usable scale at the image edges ({f:.4f} px). Using the focal length of the lens. '
              'Pairs with the board closer to the edges would improve the calibration there.')
        f = K1[0, 0]
    # OpenCV always turns the baseline onto the image x axis, so a vertical pair ends up on its side.
    # Turn it back: the picture stays upright and its long side covers the horizontal view.
    quarter = np.array([[0., -1, 0], [1, 0, 0], [0, 0, 1]])
    turn = max((np.eye(3), quarter, quarter.T), key=lambda t: np.trace(t @ R2))
    R1, R2 = turn @ R1, turn @ R2
    t = R2 @ np.reshape(T, 3)
    axis = int(abs(t[1]) > abs(t[0]))
    P1 = np.array([[f, 0, (size[0] - 1) / 2, 0], [0, f, (size[1] - 1) / 2, 0], [0, 0, 1, 0]])
    P2 = P1.copy()
    P2[axis, 3] = f * t[axis]
    Q = np.array([[1, 0, 0, -P1[0, 2]], [0, 1, 0, -P1[1, 2]], [0, 0, 0, f], [0, 0, -1 / t[axis], 0]])
    return R1, R2, P1, P2, Q


def board_points(pattern, square):
    objp = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2) * square
    return objp


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('folder')
    ap.add_argument('--cols', type=int, default=9, help='inner corners, long side')
    ap.add_argument('--rows', type=int, default=6, help='inner corners, short side')
    ap.add_argument('--square', type=float, required=True, help='square size in metres')
    ap.add_argument('--model', choices=['pinhole', 'fisheye'], default='pinhole')
    ap.add_argument('--no-dist', action='store_true',
                    help='pinhole only: fix all distortion coefficients to 0 (use for Gazebo without a <distortion> block)')
    ap.add_argument('--hfov', type=float, help='ground truth: horizontal FOV in rad (from the SDF)')
    ap.add_argument('--baseline', type=float, help='ground truth: baseline in metres (from the SDF)')
    ap.add_argument('--no-maps', action='store_true')
    ap.add_argument('--max-rms', type=float, default=1., help='largest accepted stereo RMS in pixels')
    ap.add_argument('--out', default='.')
    ap.add_argument('--fov', type=float, help='fisheye only: horizontal view of the depth image in degrees. '
                                               'Wider views have a lower resolution and larger distance errors')
    a = ap.parse_args()
    if a.fov is not None and (a.model != 'fisheye' or not 20 <= a.fov <= 160):
        ap.error('--fov needs --model fisheye and 20 to 160 degrees')

    pattern = (a.cols, a.rows)
    size, files, pts1, pts2 = load_pairs(a.folder, pattern)
    n = len(files)
    print(f'{n} usable pairs, image size {size}')
    if n < 8:
        print('Need at least ~8 good pairs (15-20 is better).')
        sys.exit(1)

    objp = board_points(pattern, a.square)
    objpoints = [objp] * n
    w, h = size

    if a.model == 'pinhole':
        fl = cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3
        if a.no_dist:
            fl = (cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3)
        rms1, K1, D1, _, _ = cv2.calibrateCamera(objpoints, pts1, size, None, None, flags=fl)
        rms2, K2, D2, _, _ = cv2.calibrateCamera(objpoints, pts2, size, None, None, flags=fl)
        rms_s, K1, D1, K2, D2, R, T, _, _ = cv2.stereoCalibrate(
            objpoints, pts1, pts2, K1, D1, K2, D2, size,
            flags=cv2.CALIB_FIX_INTRINSIC, criteria=CRIT)
        R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(
            K1, D1, K2, D2, size, R, T, flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
        undist = cv2.undistortPoints
        initmap = cv2.initUndistortRectifyMap
    else:
        objf = [o.reshape(1, -1, 3).astype(np.float64) for o in objpoints]
        i1 = [p.reshape(1, -1, 2).astype(np.float64) for p in pts1]
        i2 = [p.reshape(1, -1, 2).astype(np.float64) for p in pts2]
        fl = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
        K1, D1 = np.zeros((3, 3)), np.zeros((4, 1))
        K2, D2 = np.zeros((3, 3)), np.zeros((4, 1))
        try:
            rms1, K1, D1, _, _ = cv2.fisheye.calibrate(objf, i1, size, K1, D1, None, None, fl, CRIT)
            rms2, K2, D2, _, _ = cv2.fisheye.calibrate(objf, i2, size, K2, D2, None, None, fl, CRIT)
        except cv2.error as e:
            print('fisheye calibration failed (usually one bad view makes it ill-conditioned):')
            print(e)
            print('Check the pairs for blurred corners or poor board coverage and run again.')
            sys.exit(1)
        rms_s, K1, D1, K2, D2, R, T = cv2.fisheye.stereoCalibrate(
            objf, i1, i2, K1, D1, K2, D2, size,
            flags=cv2.fisheye.CALIB_FIX_INTRINSIC, criteria=CRIT)
        R1, R2, P1, P2, Q = rectify_fisheye(K1, D1, K2, D2, size, R, T, a.fov)
        undist = cv2.fisheye.undistortPoints
        initmap = cv2.fisheye.initUndistortRectifyMap

    T = T.reshape(3)
    baseline = float(np.linalg.norm(T))
    vertical = abs(T[1]) > abs(T[0])
    # Fisheye rectification may rotate the baseline onto a different image axis.
    rect_vertical = abs(P2[1, 3]) > abs(P2[0, 3])

    # Rectification quality: matching corners must differ only along the baseline axis.
    errs = []
    for c1, c2 in zip(pts1, pts2):
        u1 = undist(c1.reshape(-1, 1, 2).astype(np.float64), K1, D1, R=R1, P=P1).reshape(-1, 2)
        u2 = undist(c2.reshape(-1, 1, 2).astype(np.float64), K2, D2, R=R2, P=P2).reshape(-1, 2)
        d = u1 - u2
        errs.append(np.abs(d[:, 0] if rect_vertical else d[:, 1]))
    errs = np.concatenate(errs)

    print()
    print(f'model                : {a.model}')
    print(f'RMS reprojection (px): cam1 {rms1:.3f}   cam2 {rms2:.3f}   stereo {rms_s:.3f}')
    print(f'fx fy (px)           : cam1 {K1[0,0]:.2f} {K1[1,1]:.2f}   cam2 {K2[0,0]:.2f} {K2[1,1]:.2f}')
    print(f'cx cy (px)           : cam1 {K1[0,2]:.2f} {K1[1,2]:.2f}   cam2 {K2[0,2]:.2f} {K2[1,2]:.2f}')
    print(f'distortion cam1      : {D1.ravel()}')
    print(f'T (m)                : {T}   -> {"vertical" if vertical else "horizontal"} baseline')
    print(f'baseline |T| (m)     : {baseline:.4f}')
    print(f'rectified cross-axis error (px): mean {errs.mean():.3f}  max {errs.max():.3f}')

    check(rms_s, a.max_rms, K1, P1)
    fov = [2*math.degrees(math.atan(n / 2 / P1[i, i])) for i, n in enumerate(size)]
    print(f'depth field of view  : {fov[0]:.0f} x {fov[1]:.0f} deg')
    shift = np.abs(P2[:2, 3]).max() * (640 / w)
    print('nearest distance (m) : ' + ', '.join(f'{shift/(n - 1):.2f} with {n} disparities' for n in (48, 112))
          + ' at width 640')

    if a.hfov or a.baseline:
        print('\nComparison with the simulator (SDF)')
        print(f'{"parameter":<14}{"ground truth":>14}{"calibrated":>14}{"error":>12}')

        def row(name, gt, val):
            print(f'{name:<14}{gt:>14.4f}{val:>14.4f}{100 * (val - gt) / gt:>11.2f}%')
        if a.hfov and a.model == 'pinhole':
            f_gt = (w / 2) / math.tan(a.hfov / 2)
            row('fx cam1 (px)', f_gt, K1[0, 0])
            row('fy cam1 (px)', f_gt, K1[1, 1])
            row('fx cam2 (px)', f_gt, K2[0, 0])
            print(f'{"cx, cy cam1":<14}{w / 2:>8.1f},{h / 2:<5.1f}{K1[0, 2]:>8.2f},{K1[1, 2]:<5.2f}  (OpenCV centre = (W-1)/2, so +-0.5 px is expected)')
        elif a.hfov:
            print('(ground-truth f is only computed for the pinhole model)')
        if a.baseline:
            row('baseline (m)', a.baseline, baseline)

    os.makedirs(a.out, exist_ok=True)
    fs = cv2.FileStorage(os.path.join(a.out, 'calibration.yml'), cv2.FILE_STORAGE_WRITE)
    fs.write('model', a.model)
    fs.write('image_width', w)
    fs.write('image_height', h)
    fs.write('baseline_m', baseline)
    fs.write('vertical_baseline', int(vertical))
    for k, v in (('K1', K1), ('D1', D1), ('K2', K2), ('D2', D2), ('R', R), ('T', T.reshape(3, 1)),
                 ('R1', R1), ('R2', R2), ('P1', P1), ('P2', P2), ('Q', Q)):
        fs.write(k, np.asarray(v, dtype=np.float64))
    fs.release()

    m1 = initmap(K1, D1, R1, P1, size, cv2.CV_16SC2)
    m2 = initmap(K2, D2, R2, P2, size, cv2.CV_16SC2)
    if not a.no_maps:
        fs = cv2.FileStorage(os.path.join(a.out, 'rectify_maps.yml.gz'), cv2.FILE_STORAGE_WRITE)
        for k, v in (('map1_cam1', m1[0]), ('map2_cam1', m1[1]), ('map1_cam2', m2[0]), ('map2_cam2', m2[1])):
            fs.write(k, v)
        fs.release()

    # Visual check on the first pair.
    im1 = cv2.imread(files[0])
    im2 = cv2.imread(files[0].replace('cam1_', 'cam2_'))
    r1 = cv2.remap(im1, m1[0], m1[1], cv2.INTER_LINEAR)
    r2 = cv2.remap(im2, m2[0], m2[1], cv2.INTER_LINEAR)
    vis = cv2.vconcat([r1, r2]) if rect_vertical else cv2.hconcat([r1, r2])
    step = 40
    if rect_vertical:
        for x in range(0, w, step):
            cv2.line(vis, (x, 0), (x, vis.shape[0]), (0, 255, 0), 1)
    else:
        for y in range(0, h, step):
            cv2.line(vis, (0, y), (vis.shape[1], y), (0, 255, 0), 1)
    cv2.imwrite(os.path.join(a.out, 'rectified_check.png'), vis)
    print(f'\nwrote calibration.yml{"" if a.no_maps else ", rectify_maps.yml.gz"}, rectified_check.png in {a.out}')


if __name__ == '__main__':
    main()
