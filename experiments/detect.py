#!/usr/bin/env python3
"""Find objects in the saved depth maps and measure their median depth.

Usage: python3 detect.py                 # only needs the two depth arrays
       python3 detect.py --no-images     # measurements only
       python3 detect.py --max-depth 4 --min-area 1500

Output: objects_B/objects.csv and optional labelled depth previews.
Box coordinates are in the depth map. Depth is in metres.
"""
import argparse
import csv
import os

import cv2
import numpy as np


def detect(z, max_depth, min_area):
    # Break the region at depth jumps. In a 3x3 window the nearest and
    # farthest pixels should differ by less than 5% of the centre depth.
    d = np.where(np.isfinite(z) & (z > 0) & (z <= max_depth), z, 0)
    k = np.ones((3, 3), np.uint8)
    spread = cv2.dilate(d, k) - cv2.erode(d, k)
    mask = (spread < 0.05 * d).astype(np.uint8)
    del spread, d
    k = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask)

    objects = []
    for i in range(1, n):                 # label 0 is the background
        x, y, w, h, area = stats[i]
        if area < min_area:
            continue
        roi = np.s_[y:y+h, x:x+w]
        region = labels[roi] == i
        depth = float(np.median(z[roi][region]))
        objects.append((x, y, w, h, depth))
    return sorted(objects)


def draw(img, number, x, y, w, h, depth):
    color = (45, 225, 155)
    cv2.rectangle(img, (x, y), (x+w-1, y+h-1), color, 2)
    text = f'#{number}  {depth:.2f} m'
    left = min(x, max(0, img.shape[1] - 145))
    top = max(0, y - 31)
    cv2.rectangle(img, (left, top), (left+142, top+28), (34, 30, 24), -1)
    cv2.putText(img, text, (left+6, top+20), cv2.FONT_HERSHEY_SIMPLEX,
                0.60, (255, 255, 255), 1, cv2.LINE_AA)


def save_preview(z, objects, path):
    from depth import preview
    result = preview(z)
    for number, obj in enumerate(objects, start=1):
        draw(result, number, *obj)
    if not cv2.imwrite(path, result):
        raise SystemExit(f'Could not write {path}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--folder', default='depth_B', help='folder containing bm.npy and sgbm.npy')
    ap.add_argument('--no-images', action='store_true', help='skip previews and write only objects.csv')
    ap.add_argument('--max-depth', type=float, default=3.5, help='furthest depth in metres')
    ap.add_argument('--min-area', type=int, default=1000, help='minimum region size in pixels')
    ap.add_argument('--out', default='objects_B')
    a = ap.parse_args()
    if a.min_area < 1 or not np.isfinite(a.max_depth) or a.max_depth <= 0:
        ap.error('Use positive values for --min-area and --max-depth.')
    if os.path.realpath(a.out) in [os.path.realpath(p) for p in (a.folder, 'depth_B', 'disparity_B')]:
        ap.error('Use a separate output directory to keep the original images.')

    for name in ('bm', 'sgbm'):
        path = os.path.join(a.folder, name + '.npy')
        if not os.path.isfile(path):
            raise SystemExit(f'Missing {path}. Run depth.py first.')
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'objects.csv'), 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['method', 'id', 'x_px', 'y_px', 'width_px', 'height_px', 'depth_m'])
        for name in ('bm', 'sgbm'):
            path = os.path.join(a.folder, name + '.npy')
            z = np.load(path)
            if z.ndim != 2 or not z.size or z.dtype != np.float32:
                raise SystemExit(f'{path}: expected a 2D float32 depth map in metres.')
            objects = detect(z, a.max_depth, a.min_area)
            print(f'\n{name.upper()}: {len(objects)} objects')
            for number, obj in enumerate(objects, start=1):
                writer.writerow([name, number, *obj])
                print(f'  #{number}  {obj[-1]:.4f} m')
            if not a.no_images:
                save_preview(z, objects, os.path.join(a.out, name + '.png'))
    print(f'\nSaved {a.out}/objects.csv')


if __name__ == '__main__':
    main()
