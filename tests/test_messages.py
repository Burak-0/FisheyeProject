"""Test the publisher conversion. With a sourced workspace, use real ROS types."""
from array import array
import importlib.util
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'dev_ws/src/fisheye_relay'))
modules = {}
if importlib.util.find_spec('rclpy') is None:
    # Exercise the field mapping on laptops without ROS. The on-wire test is check_ros.py.
    def header(**fields):
        return SimpleNamespace(stamp=SimpleNamespace(), **fields)

    def transform():
        return SimpleNamespace(header=header(), transform=SimpleNamespace(rotation=SimpleNamespace()))

    modules = {
        'rclpy': SimpleNamespace(), 'rclpy.node': SimpleNamespace(Node=type('Node', (), {})),
        'geometry_msgs.msg': SimpleNamespace(TransformStamped=transform),
        'sensor_msgs.msg': SimpleNamespace(
            CameraInfo=SimpleNamespace, Image=SimpleNamespace, PointCloud2=SimpleNamespace,
            PointField=type('PointField', (SimpleNamespace,), dict(FLOAT32=7))),
        'std_msgs.msg': SimpleNamespace(Header=header),
        'tf2_ros.static_transform_broadcaster': SimpleNamespace(StaticTransformBroadcaster=object),
        'fisheye_msgs.msg': SimpleNamespace(
            ObjectArray=lambda **fields: SimpleNamespace(objects=[], **fields),
            ObjectDistance=SimpleNamespace)
    }
    with patch.dict(sys.modules, modules):
        from fisheye_relay import rgbd
else:
    from fisheye_relay import rgbd
make_messages, transforms = rgbd.make_messages, rgbd.transforms


class Messages(unittest.TestCase):
    def test_mapping(self):
        meta = dict(width=2, height=1, stamp_ns=1700000000123456789, skew_ns=125000000,
                    intrinsics=[200, 201, 1, 0.5], compute_ms=34.2, replay=True,
                    objects=[[0, 0, 1, 1, 1.25]])
        rgb, depth, info, objects = make_messages(meta, b'abcdef', struct.pack('<ff', 1.25, float('nan')), 7)
        for m in [rgb, depth, info, objects]:
            self.assertEqual(m.header.frame_id, 'fisheye_bottom_rect_optical_frame')
            self.assertEqual((m.header.stamp.sec, m.header.stamp.nanosec), (1700000000, 123456789))
        self.assertEqual((rgb.encoding, rgb.step, rgb.data), ('rgb8', 6, array('B', b'abcdef')))
        self.assertEqual((depth.encoding, depth.step, len(depth.data)), ('32FC1', 8, 8))
        self.assertEqual(list(info.k), [200, 0, 1, 0, 201, 0.5, 0, 0, 1])
        self.assertEqual((objects.frame_number, objects.objects[0].depth_m), (7, 1.25))
        self.assertEqual(objects.skew_ns, meta['skew_ns'])
        base, rect = transforms(info.header.stamp, [0, 0, 0, 1])
        self.assertEqual(base.child_frame_id, rect.header.frame_id)
        self.assertEqual(rect.child_frame_id, depth.header.frame_id)
        self.assertEqual(rect.transform.rotation.w, 1.0)

    def topics(self, **extra):
        """Run one timer tick. Return the advertised topics and those that got a message."""
        meta = dict(width=2, height=1, stamp_ns=1700000000123456789, skew_ns=0,
                    intrinsics=[200, 200, 0.5, 0], rotation=[0, 0, 0, 1], compute_ms=1.,
                    replay=True, objects=[], **extra)
        frame = meta, b'abcdef', struct.pack('<ff', 1.25, float('nan'))
        advertised, published = [], []

        def create_publisher(node, msg_type, topic, qos):
            advertised.append(topic)
            return SimpleNamespace(publish=lambda msg: published.append(topic))

        with patch.dict(sys.modules, modules), \
                patch.object(rgbd, 'capture', return_value=frame), \
                patch.object(rgbd, 'StaticTransformBroadcaster'), \
                patch.multiple(
                    rgbd.Node, create=True, __init__=lambda node, name: None,
                    declare_parameter=lambda node, name, value: SimpleNamespace(value=value),
                    create_publisher=create_publisher, create_timer=Mock(), get_logger=Mock()):
            rgbd.RGBD().tick()
        return sorted(advertised), sorted(published)

    def test_topics(self):
        # A topic that is advertised but never published leaves its subscribers waiting.
        common = ['/fisheye/color/image_rect', '/fisheye/depth/image_rect', '/fisheye/objects']
        info = ['/fisheye/color/camera_info', '/fisheye/depth/camera_info']
        for name, extra, expected in (('pinhole', {}, common + info),
                                      ('torus', dict(projection='cylinder'), common + ['/fisheye/points'])):
            with self.subTest(name):
                advertised, published = self.topics(**extra)
                self.assertEqual(published, sorted(expected))
                self.assertEqual(advertised, published)


if __name__ == '__main__':
    unittest.main()
