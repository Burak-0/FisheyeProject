"""Test the publisher conversion. With a sourced workspace, use real ROS types."""
from array import array
import importlib.util
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'dev_ws/src/fisheye_relay'))
if importlib.util.find_spec('rclpy') is None:
    # Exercise the field mapping on laptops without ROS. The on-wire test is check_ros.py.
    def header(**fields):
        return SimpleNamespace(stamp=SimpleNamespace(), **fields)

    def transform():
        return SimpleNamespace(header=header(), transform=SimpleNamespace(rotation=SimpleNamespace()))

    modules = {
        'rclpy': SimpleNamespace(), 'rclpy.node': SimpleNamespace(Node=object),
        'geometry_msgs.msg': SimpleNamespace(TransformStamped=transform),
        'sensor_msgs.msg': SimpleNamespace(CameraInfo=SimpleNamespace, Image=SimpleNamespace),
        'std_msgs.msg': SimpleNamespace(Header=header),
        'tf2_ros.static_transform_broadcaster': SimpleNamespace(StaticTransformBroadcaster=object),
        'fisheye_msgs.msg': SimpleNamespace(
            ObjectArray=lambda **fields: SimpleNamespace(objects=[], **fields),
            ObjectDistance=SimpleNamespace)
    }
    with patch.dict(sys.modules, modules):
        from fisheye_relay.rgbd import make_messages, transforms
else:
    from fisheye_relay.rgbd import make_messages, transforms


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


if __name__ == '__main__':
    unittest.main()
