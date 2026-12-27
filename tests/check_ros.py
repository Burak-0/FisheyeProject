#!/usr/bin/env python3
"""Inside ROS 2, verify one time-matched RGBD set. Use --replay for the six boards."""
import argparse
import time

import numpy as np
import rclpy
from sensor_msgs.msg import CameraInfo, Image
from fisheye_msgs.msg import ObjectArray
from tf2_ros import Buffer, TransformListener

TOPICS = {
    'color/image_rect': Image, 'depth/image_rect': Image,
    'color/camera_info': CameraInfo, 'depth/camera_info': CameraInfo,
    'objects': ObjectArray
}


def check(messages, replay):
    rgb = messages['color/image_rect']
    depth = messages['depth/image_rect']
    objects = messages['objects']
    assert objects.replay == replay, 'Check --replay and the source of the frames'
    assert all(m.header == rgb.header for m in messages.values())
    assert rgb.header.frame_id == 'fisheye_bottom_rect_optical_frame'
    for image, encoding, stride in ((rgb, 'rgb8', 3), (depth, '32FC1', 4)):
        assert image.width == rgb.width and image.height == rgb.height
        assert image.encoding == encoding and image.step == image.width*stride
        assert len(image.data) == image.step * image.height and image.is_bigendian == 0
    for key in ('color/camera_info', 'depth/camera_info'):
        info = messages[key]
        assert (info.width, info.height) == (rgb.width, rgb.height)
        assert info.k[0] == info.p[0] > 0 and info.k[4] == info.p[5] > 0
    z = np.frombuffer(depth.data, dtype='<f4')
    valid = np.isfinite(z)
    assert not np.isinf(z).any() and np.all(z[valid] > 0)
    values = [round(o.depth_m, 4) for o in objects.objects]
    if replay:
        np.testing.assert_allclose(values, [.5, .75, 1., 1.5, 2., 3.], atol=.03)
    print(f'{rgb.width}x{rgb.height}, frame {objects.frame_number}, skew {objects.skew_ns/1e6:.1f} ms')
    print(f'{valid.mean():.1%} valid depth, objects (m): {values}')
    if not valid.any():
        raise SystemExit('Received frames, but depth is empty. Check the scene and calibration.')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--replay', action='store_true')
    a = ap.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('check_fisheye')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    pending = {}

    def on_msg(key, msg):
        t = msg.header.stamp
        pending.setdefault((t.sec, t.nanosec), {})[key] = msg
        while len(pending) > 4:
            pending.pop(next(iter(pending)))

    try:
        for key, msg_type in TOPICS.items():
            node.create_subscription(msg_type, '/fisheye/' + key, lambda m, k=key: on_msg(k, m), 1)
        end = time.monotonic() + 30
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.5)
            for messages in pending.values():
                if len(messages) == len(TOPICS) and buffer.can_transform(
                        'fisheye_link', 'fisheye_bottom_rect_optical_frame', rclpy.time.Time()):
                    check(messages, a.replay)
                    print('RGBD, camera info, object messages and TF OK')
                    return
        raise SystemExit('Timed out waiting for synchronized topics and TF. Check publisher logs.')
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
