"""Test the still-image mapper without a ROS installation."""
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'docker/ros2'))
from voxel_map import VoxelMap, rotation, save_ply, surface, unpack


def load_mapper():
    # Use the same field names as the ROS messages, including the packed RGB bytes.
    class Field(NS):
        FLOAT32 = 7

    modules = {
        'rclpy': NS(), 'rclpy.qos': NS(DurabilityPolicy=NS(TRANSIENT_LOCAL=1),
                                      QoSProfile=NS, qos_profile_sensor_data=object()),
        'geometry_msgs.msg': NS(TransformStamped=NS),
        'sensor_msgs.msg': NS(PointCloud2=lambda: NS(header=NS()), PointField=Field),
        'tf2_ros': NS(Buffer=object, TransformListener=object, TransformBroadcaster=object),
    }
    with patch.dict(sys.modules, modules):
        import mapping
    return mapping


class Mapping(unittest.TestCase):
    def test_two_positions(self):
        # The rig moves 10 cm right and 5 cm forwards. One old point is
        # occluded, one is seen again and one appears for the first time.
        grid = VoxelMap()
        first = np.array([[.505, .005, .005], [.805, -.045, .015]])
        grid.add(first, [[10, 20, 30], [40, 50, 60]], 0, 0)
        second = np.array([[.755, .055, .015], [.955, .105, .005]])
        grid.add(second, [[60, 70, 80], [90, 100, 110]], 10, 5)
        xyz, rgb = grid.points()
        np.testing.assert_allclose(xyz, [*first, [1.005, .005, .005]], atol=1e-6)
        np.testing.assert_array_equal(rgb, [[10, 20, 30], [50, 60, 70], [90, 100, 110]])
        np.testing.assert_array_equal(grid.sums[:, 6], [1, 2, 1])

    def test_equal_view_weights_and_empty_capture(self):
        grid = VoxelMap()
        grid.add(np.full((100, 3), .005), np.zeros((100, 3)), 0, 0)
        grid.add(np.full((1, 3), .015), np.full((1, 3), 100), 0, 0)
        with self.assertRaises(ValueError):
            grid.add(np.empty((0, 3)), np.empty((0, 3)), 0, 0)
        self.assertEqual(grid.frames, 2)
        xyz, rgb = grid.points()
        np.testing.assert_allclose(xyz, .01)
        np.testing.assert_array_equal(rgb, 50)

    def test_surface(self):
        xyz = np.ones((7, 7, 3))
        xyz[0, :, 2] = np.nan
        xyz[1, :, 2] = .1
        xyz[2, :, 2] = 4.
        xyz[4, 4, 2] = 2.
        mask = surface(xyz)
        self.assertFalse(mask[:3].any())
        self.assertFalse(mask[4, 4])
        self.assertTrue(mask[4, 5])
        self.assertTrue(mask[6, 6])

    def test_surface_of_up_down_rig(self):
        # A wall 1 m to the left, seen from the rig frame. Its z is only the height.
        xyz = np.zeros((5, 5, 3))
        xyz[..., 1] = 1.
        xyz[..., 2] = np.linspace(.2, -.2, 5)[:, None]
        self.assertTrue(surface(xyz, up=True).all())
        self.assertFalse(surface(xyz).any())

    def test_optical_to_link(self):
        r = rotation(NS(x=-.5, y=.5, z=-.5, w=.5))
        np.testing.assert_allclose(r @ [.1, .2, .5], [.5, -.1, -.2])

    def test_cloud_and_export(self):
        mapper = load_mapper()
        # Organized input with padding between fields, points and rows.
        rgb = np.array([[25, 100, 210]], 'u1')
        point = struct.pack('<fff4xBBBB12x', 1., .25, .75, 210, 100, 25, 0)
        fields = [NS(name=n, offset=i) for n, i in zip(('x','y','z','rgb'), (0,4,8,16))]
        cloud = NS(height=3, width=3, is_bigendian=False, point_step=32, row_step=100,
                   fields=fields, data=(3*point + bytes(4))*3)
        xyz, colors = unpack(cloud)
        np.testing.assert_array_equal(colors[2, 2], rgb[0])
        grid = VoxelMap()
        grid.add(xyz.reshape(-1, 3), colors.reshape(-1, 3), 0, 0)
        msg = mapper.message(23, *grid.points())
        self.assertEqual((msg.header.frame_id, msg.header.stamp), ('fisheye_map', 23))
        self.assertEqual(msg.data.tobytes(), struct.pack('<fffBBBB', 1., .25, .75, 210, 100, 25, 0))
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / 'map.ply'
            save_ply(path, *grid.points())
            header, data = path.read_bytes().split(b'end_header\n')
            self.assertIn(b'element vertex 1\n', header)
            self.assertEqual(data, struct.pack('<fffBBB', 1., .25, .75, 25, 100, 210))

    def test_positions(self):
        pos = load_mapper().position
        self.assertEqual(pos('', True), (0., 0.))
        self.assertEqual(pos('0 5', False), (0., 5.))
        self.assertEqual(pos('-10', False), (-10., 0.))
        for line in ('10', '5 0', 'nan', '0 0 0', 'inf'):
            with self.assertRaises(ValueError):
                pos(line, True)


if __name__ == '__main__':
    unittest.main()
