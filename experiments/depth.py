#!/usr/bin/env python3
"""Convert the saved disparities from the 120 deg world to depth in metres.

Usage: python3 depth.py                 # after disparity.py, Gazebo can be closed
       python3 depth.py --folder disparity_B --out depth_B

Output: bm.npy and sgbm.npy (float32 metres, NaN for invalid pixels),
        bm.png and sgbm.png (colour previews), boards.csv (centre measurements).
"""
import argparse
import csv
import os

import cv2
import numpy as np

from disparity import BOARDS, board_median, focal_baseline


def depth_map(d, fb):
    # Z = f * B / d. A missing match has no known depth.
    z = np.full(d.shape, np.nan, dtype=np.float32)
    np.divide(fb, d, out=z, where=np.isfinite(d) & (d > 0))
    return z


def preview(z):
    # Same colour scale for both matchers. Only the preview is clipped.
    valid = np.isfinite(z)
    gray = np.zeros(z.shape, np.uint8)
    gray[valid] = np.clip((3.5 - z[valid]) * 255 / 3.5, 0, 255).astype(np.uint8)
    color = cv2.applyColorMap(gray, cv2.COLORMAP_TURBO)
    color[~valid] = 0
    return color


def check_boards(bm, sgbm, out):
    with open(os.path.join(out, 'boards.csv'), 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['expected_m', 'bm_m', 'sgbm_m', 'bm_abs_error_cm', 'sgbm_abs_error_cm'])
        print('Board      BM (m)   SGBM (m)    BM error (cm)   SGBM error (cm)')
        for x, z in BOARDS:
            a, b = board_median(bm, x), board_median(sgbm, x)
            ea, eb = abs(a - z) * 100, abs(b - z) * 100
            writer.writerow([z, a, b, ea, eb])
            print(f'{z:4.2f} m {a:10.4f} {b:10.4f} {ea:16.2f} {eb:17.2f}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--folder', default='disparity_B')
    ap.add_argument('--no-images', action='store_true', help='skip the colour PNGs')
    ap.add_argument('--out', default='depth_B')
    a = ap.parse_args()
    if os.path.realpath(a.folder) == os.path.realpath(a.out):
        raise SystemExit('Use a separate output directory to keep the disparity files.')
    fb = focal_baseline()
    os.makedirs(a.out, exist_ok=True)

    def convert(name):
        path = os.path.join(a.folder, name + '.npy')
        if not os.path.isfile(path):
            raise SystemExit(f'Missing {path}. Run disparity.py first.')
        d = np.load(path)
        if d.shape != (960, 1280):
            raise SystemExit(f'{path}: expected a 1280x960 disparity map for calibration B.')
        z = depth_map(d, fb)
        np.save(os.path.join(a.out, name + '.npy'), z)
        if not a.no_images and not cv2.imwrite(os.path.join(a.out, name + '.png'), preview(z)):
            raise SystemExit(f'Could not write {name}.png')
        return z

    check_boards(convert('bm'), convert('sgbm'), a.out)
    print(f'\nSaved depth maps and boards.csv in {a.out}/')


if __name__ == '__main__':
    main()
