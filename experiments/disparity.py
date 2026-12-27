#!/usr/bin/env python3
"""Check disparity for the six boards in fisheye_depth_120.sdf.

Inside the container, with Gazebo running:
  cd ~/project/experiments
  python3 disparity.py                    # starts a temporary bridge, saves one pair
  python3 disparity.py --offline          # reuse the saved pair
  python3 disparity.py --no-images        # keep only the disparity arrays

Output: disparity_B/cam1.png (top), cam2.png (bottom), bm.png and sgbm.png.
The .npy files hold disparities in pixels. The PNGs are just for viewing.
"""
import argparse
import os
import subprocess
import time

import cv2
import numpy as np

N_DISP = 96                 # search 0..95 pixels
TOPICS = ['/fisheye_1/image', '/fisheye_2/image']
# (centre column, depth in metres) in fisheye_depth_120.sdf
BOARDS = [(197, 0.5), (374, 0.75), (551, 1.0), (729, 1.5), (906, 2.0), (1083, 3.0)]


def capture_pair():
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from capture_pairs import to_bgr

    bridge = os.path.join(get_package_prefix('ros_gz_bridge'),
                          'lib/ros_gz_bridge/parameter_bridge')
    args = [t + '@sensor_msgs/msg/Image[ignition.msgs.Image' for t in TOPICS]
    rclpy.init(args=[])
    node = rclpy.create_node('disparity_capture')
    latest = [None, None]

    def on_img(i, msg):
        latest[i] = msg

    for i, topic in enumerate(TOPICS):
        node.create_subscription(Image, topic, lambda m, i=i: on_img(i, m),
                                 qos_profile_sensor_data)

    print('Waiting for a pair with the same Gazebo timestamp...')
    try:
        with subprocess.Popen([bridge] + args) as proc:
            try:
                end = time.monotonic() + 15
                while time.monotonic() < end:
                    if proc.poll() is not None:
                        raise SystemExit('The Gazebo bridge stopped.')
                    rclpy.spin_once(node, timeout_sec=0.2)
                    top, bottom = latest
                    if top is not None and bottom is not None:
                        if top.header.stamp == bottom.header.stamp:
                            return to_bgr(top), to_bgr(bottom)
                raise SystemExit('No matching pair. Is fisheye_depth_120.sdf playing?')
            finally:
                proc.terminate()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def rectify(img, maps, cam):
    m1 = maps.getNode('map1_' + cam).mat()
    m2 = maps.getNode('map2_' + cam).mat()
    if img is None or img.shape[:2] != m1.shape[:2]:
        raise SystemExit(f'{cam}: expected a 1280x960 image for calibration B.')
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    rect = cv2.remap(gray, m1, m2, cv2.INTER_LINEAR)
    # With the bottom image first, clockwise rotation makes disparity positive.
    return cv2.rotate(rect, cv2.ROTATE_90_CLOCKWISE)


def focal_baseline():
    # For a vertical baseline P2[1,3] gives -f * B after rectification.
    fs = cv2.FileStorage('results_B/calibration.yml', cv2.FILE_STORAGE_READ)
    if not fs.isOpened():
        raise SystemExit('Cannot open results_B/calibration.yml. Run from the project directory.')
    fb = abs(fs.getNode('P2').mat()[1, 3])
    fs.release()
    return float(fb)


def board_median(img, x):
    # All six boards cross row 480. Ignore patches with too few matches.
    patch = img[450:510, x - 30:x + 30]
    valid = patch[np.isfinite(patch) & (patch > 0)]
    return float(np.median(valid)) if valid.size >= patch.size / 2 else np.nan


def check_boards(bm, sgbm):
    fb = focal_baseline()

    def median(d, x):
        value = board_median(d, x)
        return f'{value:.1f}' if np.isfinite(value) else '--'

    print('\nBoard     Expected (px)      BM    SGBM')
    for x, z in BOARDS:
        print(f'{z:4.2f} m {fb / z:15.1f} {median(bm, x):>7} {median(sgbm, x):>7}')
    print('-- = fewer than half the pixels in the centre patch matched')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--offline', action='store_true', help='use cam1.png and cam2.png in --out')
    ap.add_argument('--no-images', action='store_true', help='skip camera and disparity PNGs')
    ap.add_argument('--out', default='disparity_B')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    def save(name, img):
        if not cv2.imwrite(os.path.join(a.out, name + '.png'), img):
            raise SystemExit(f'Could not write {name}.png')

    maps = cv2.FileStorage('results_B/rectify_maps.yml.gz', cv2.FILE_STORAGE_READ)
    if not maps.isOpened():
        raise SystemExit('Cannot open results_B/rectify_maps.yml.gz. Run from the project directory.')
    if a.offline:
        top = cv2.imread(os.path.join(a.out, 'cam1.png'))
        bottom = cv2.imread(os.path.join(a.out, 'cam2.png'))
    else:
        top, bottom = capture_pair()

    upper = rectify(top, maps, 'cam1')
    lower = rectify(bottom, maps, 'cam2')
    maps.release()
    if not a.offline and not a.no_images:
        save('cam1', top)
        save('cam2', bottom)
    del top, bottom

    bm = cv2.StereoBM_create(numDisparities=N_DISP, blockSize=15)
    sgbm = cv2.StereoSGBM_create(
        minDisparity=0, numDisparities=N_DISP, blockSize=5,
        P1=8 * 5**2, P2=32 * 5**2, uniquenessRatio=10, disp12MaxDiff=1)

    def match(name, matcher):
        # Both OpenCV matchers return disparities in units of 1/16 pixel.
        d = matcher.compute(lower, upper).astype(np.float32) / 16
        d = cv2.rotate(d, cv2.ROTATE_90_COUNTERCLOCKWISE)
        d[d <= 0] = 0
        np.save(os.path.join(a.out, name + '.npy'), d)
        if not a.no_images:
            save(name, np.clip(d * 255 / N_DISP, 0, 255).astype(np.uint8))
        return d

    check_boards(match('bm', bm), match('sgbm', sgbm))
    print(f'\nSaved disparity arrays in {a.out}/')


if __name__ == '__main__':
    main()
