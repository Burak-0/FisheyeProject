#!/usr/bin/env python3
"""Inside ROS 2, verify one time-matched RGBD set. Use --replay for the six boards.

With an up/down rig (model: torus) add --torus. It checks /fisheye/points instead of CameraInfo.
"""
import argparse
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from fisheye_msgs.msg import ObjectArray
from tf2_ros import Buffer, TransformListener

TOPICS = {
    'color/image_rect': Image, 'depth/image_rect': Image,
    'color/camera_info': CameraInfo, 'depth/camera_info': CameraInfo,
    'objects': ObjectArray
}


TORUS = {
    'color/image_rect': Image, 'depth/image_rect': Image,
    'points': PointCloud2, 'objects': ObjectArray
}


def check_torus(cloud, rgb, depth):
    assert (cloud.width, cloud.height) == (rgb.width, rgb.height)
    assert [f.name for f in cloud.fields] == ['x', 'y', 'z', 'rgb'] and cloud.point_step == 16
    z = np.frombuffer(depth.data, '<f4')
    valid = np.isfinite(z)
    xyz = np.frombuffer(cloud.data, '<f4').reshape(-1, 4)[:, :3]
    # Depth is the horizontal distance from the rig axis.
    np.testing.assert_allclose(np.hypot(xyz[valid, 0], xyz[valid, 1]), z[valid], rtol=1e-4)
    assert np.isnan(xyz[~valid]).all()
    seen = valid.reshape(rgb.height, rgb.width).any(0).mean()
    print(f'{seen*360:.0f} of 360 degrees have depth')


def check_cloud(cloud, rgb, depth, info):
    assert (cloud.width, cloud.height) == (rgb.width, rgb.height)
    assert not cloud.is_bigendian
    fields = {f.name: f.offset for f in cloud.fields}
    shape = (cloud.height, cloud.width)
    strides = (cloud.row_step, cloud.point_step)

    def channel(name):
        return np.ndarray(shape, '<f4', cloud.data, fields[name], strides)

    # Compare the organized cloud to the original Pi pixels, including gaps.
    z = np.frombuffer(depth.data, '<f4').reshape(shape)
    np.testing.assert_array_equal(channel('z'), z)
    v, u = np.nonzero(np.isfinite(z))
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    np.testing.assert_allclose(channel('x')[v, u], (u-cx)*z[v, u]/fx, atol=1e-5, rtol=1e-5)
    np.testing.assert_allclose(channel('y')[v, u], (v-cy)*z[v, u]/fy, atol=1e-5, rtol=1e-5)
    bgr = np.ndarray(shape + (3,), 'u1', cloud.data, fields['rgb'], strides + (1,))
    colors = np.frombuffer(rgb.data, 'u1').reshape(shape + (3,))
    np.testing.assert_array_equal(bgr[v, u, ::-1], colors[v, u])
    print(f'{len(u)} valid 3D points, projection, depth and colour OK')


def check(messages, replay, torus=False):
    rgb = messages['color/image_rect']
    depth = messages['depth/image_rect']
    objects = messages['objects']
    assert objects.replay == replay, 'Check --replay and the source of the frames'
    assert all(m.header == rgb.header for m in messages.values())
    assert rgb.header.frame_id == ('fisheye_link' if torus else 'fisheye_bottom_rect_optical_frame')
    for image, encoding, stride in ((rgb, 'rgb8', 3), (depth, '32FC1', 4)):
        assert image.width == rgb.width and image.height == rgb.height
        assert image.encoding == encoding and image.step == image.width*stride
        assert len(image.data) == image.step * image.height and image.is_bigendian == 0
    for key in () if torus else ('color/camera_info', 'depth/camera_info'):
        info = messages[key]
        assert (info.width, info.height) == (rgb.width, rgb.height)
        assert info.k[0] == info.p[0] > 0 and info.k[4] == info.p[5] > 0
    z = np.frombuffer(depth.data, dtype='<f4')
    valid = np.isfinite(z)
    assert not np.isinf(z).any() and np.all(z[valid] > 0)
    values = [round(o.depth_m, 4) for o in objects.objects]
    if replay and not torus:
        np.testing.assert_allclose(values, [.5, .75, 1., 1.5, 2., 3.], atol=.03)
    print(f'{rgb.width}x{rgb.height}, frame {objects.frame_number}, skew {objects.skew_ns/1e6:.1f} ms')
    print(f'{valid.mean():.1%} valid depth, objects (m): {values}')
    if not valid.any():
        raise SystemExit('Received frames, but depth is empty. Check the scene and calibration.')
    if torus:
        check_torus(messages['points'], rgb, depth)
    elif 'points' in messages:
        check_cloud(messages['points'], rgb, depth, messages['color/camera_info'])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--replay', action='store_true')
    ap.add_argument('--cloud', action='store_true', help='Also check the cloud from ./rviz.sh')
    ap.add_argument('--torus', action='store_true', help='up/down rig')
    a = ap.parse_args()
    topics = TORUS if a.torus else TOPICS.copy()
    child = 'fisheye_bottom_' + ('optical_frame' if a.torus else 'rect_optical_frame')
    if a.cloud:
        topics['points'] = PointCloud2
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
        for key, msg_type in topics.items():
            qos = qos_profile_sensor_data if key == 'points' else 1
            node.create_subscription(msg_type, '/fisheye/' + key, lambda m, k=key: on_msg(k, m), qos)
        end = time.monotonic() + 30
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.5)
            for messages in pending.values():
                if len(messages) == len(topics) and buffer.can_transform(
                        'fisheye_link', child, rclpy.time.Time()):
                    check(messages, a.replay, a.torus)
                    print('RGBD, ' + ('point cloud' if a.torus else 'camera info')
                          + ', object messages and TF OK')
                    return
        if a.cloud and not any('points' in messages for messages in pending.values()):
            raise SystemExit('No /fisheye/points received. Check that ./rviz.sh is running.')
        raise SystemExit('Timed out waiting for synchronized topics and TF. Check publisher logs.')
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
