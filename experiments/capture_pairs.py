#!/usr/bin/env python3
"""Capture checkerboard image pairs from the two Gazebo cameras (ROS 2, run inside the container).

Needs the bridge running for both topics, e.g.
  ros2 run ros_gz_bridge parameter_bridge \
      /fisheye_1/image@sensor_msgs/msg/Image[ignition.msgs.Image \
      /fisheye_2/image@sensor_msgs/msg/Image[ignition.msgs.Image

Usage:
  python3 capture_pairs.py                 # saves into ./calib_images
  python3 capture_pairs.py --out my_dir --cols 9 --rows 6

Workflow: move/tilt the board in Gazebo, hold still, press ENTER here.
A pair is saved only if the board is found in BOTH images. Type q + ENTER to quit.
Saves lossless PNGs (cam1_XX.png = top/reference, cam2_XX.png = bottom) and
overlay_cam*_XX.jpg with the detected corners drawn (handy for the report figure).
"""
import argparse
import glob
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def to_bgr(msg: Image):
    img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
    if msg.encoding == 'rgb8':
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if msg.encoding == 'bgr8':
        return img.copy()
    if msg.encoding == 'mono8':
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    raise ValueError(f'unsupported encoding {msg.encoding}')


def find_corners(bgr, pattern):
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    ok, c = cv2.findChessboardCorners(
        gray, pattern, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    return cv2.cornerSubPix(
        gray, c, (11, 11), (-1, -1),
        (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))


class Grabber(Node):
    def __init__(self, t1, t2):
        super().__init__('calib_capture')
        self.latest = [None, None]          # (wall_time, bgr)
        for i, t in enumerate((t1, t2)):
            self.create_subscription(
                Image, t, lambda m, i=i: self.on_img(i, m), qos_profile_sensor_data)

    def on_img(self, i, msg):
        self.latest[i] = (time.time(), to_bgr(msg))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='calib_images')
    ap.add_argument('--cols', type=int, default=9, help='inner corners along the long side')
    ap.add_argument('--rows', type=int, default=6, help='inner corners along the short side')
    ap.add_argument('--topic1', default='/fisheye_1/image')
    ap.add_argument('--topic2', default='/fisheye_2/image')
    a = ap.parse_args()
    pattern = (a.cols, a.rows)

    os.makedirs(a.out, exist_ok=True)
    n = len(glob.glob(os.path.join(a.out, 'cam1_*.png')))

    rclpy.init()
    node = Grabber(a.topic1, a.topic2)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    print(f'Saving to {a.out}/  (already {n} pairs). ENTER = capture, q = quit.')
    try:
        while True:
            if input('> ').strip().lower() == 'q':
                break
            l1, l2 = node.latest
            if l1 is None or l2 is None:
                print('  no frames yet from both cameras (bridge running? sim not paused?)')
                continue
            now = time.time()
            if now - l1[0] > 1.0 or now - l2[0] > 1.0:
                print('  frames are stale (sim paused or bridge stopped)')
                continue
            im1, im2 = l1[1], l2[1]
            c1, c2 = find_corners(im1, pattern), find_corners(im2, pattern)
            print(f'  top: {"found" if c1 is not None else "NOT found"}   '
                  f'bottom: {"found" if c2 is not None else "NOT found"}')
            if c1 is None or c2 is None:
                continue
            cv2.imwrite(os.path.join(a.out, f'cam1_{n:02d}.png'), im1)
            cv2.imwrite(os.path.join(a.out, f'cam2_{n:02d}.png'), im2)
            for k, (im, c) in enumerate(((im1, c1), (im2, c2)), start=1):
                vis = im.copy()
                cv2.drawChessboardCorners(vis, pattern, c, True)
                cv2.imwrite(os.path.join(a.out, f'overlay_cam{k}_{n:02d}.jpg'), vis,
                            [cv2.IMWRITE_JPEG_QUALITY, 90])
            n += 1
            print(f'  saved pair {n - 1}  (total {n})')
    except (EOFError, KeyboardInterrupt):
        pass
    rclpy.shutdown()


if __name__ == '__main__':
    main()
