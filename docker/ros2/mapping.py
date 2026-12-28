#!/usr/bin/env python3
"""Select stills from the existing ROS cloud and build a coloured surface map."""
from array import array
from datetime import datetime
from pathlib import Path
import select
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from voxel_map import VoxelMap, rotation, save_ply, surface, unpack

HERE = Path(__file__).resolve().parent


def message(stamp, xyz, rgb):
    msg = PointCloud2()
    msg.header.frame_id = 'fisheye_map'
    msg.header.stamp = stamp
    msg.height, msg.width = 1, len(xyz)
    msg.point_step, msg.row_step = 16, 16*len(xyz)
    msg.is_dense = True
    msg.fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(('x', 'y', 'z', 'rgb'))]
    packed = np.zeros((len(xyz), 4), dtype='<f4')
    packed[:, :3] = xyz
    packed.view('u1')[:, 12:15] = rgb[:, ::-1]
    msg.data = array('B', packed.tobytes())
    return msg


def position(line, first):
    if not line.strip():
        return 0., 0.
    coords = [float(x) for x in line.split()]
    if len(coords) == 1:
        coords.append(0.)
    if len(coords) != 2 or not all(abs(x) <= 300 for x in coords):
        raise ValueError('Enter right and forward offsets within 300 cm of the start')
    if first and any(coords):
        raise ValueError('Take the first view at 0')
    return tuple(coords)


def run(node, viewer):
    tf = Buffer()
    listener = TransformListener(tf, node)
    poses = TransformBroadcaster(node)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(PointCloud2, '/fisheye/map', qos)
    grid = VoxelMap()
    folder = HERE.parents[1] / 'hardware' / 'maps' / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    latest = None

    def receive(cloud):
        nonlocal latest
        latest = cloud

    node.create_subscription(PointCloud2, '/fisheye/points', receive, qos_profile_sensor_data)
    print('Keep the scene still and both cameras rigid. Press Enter at the starting position.')
    print('Then type the absolute offset in cm: RIGHT [FORWARD]. Example: 0 5')
    print('Wait for Saved before moving. Type q to finish.')
    while rclpy.ok() and viewer.poll() is None:
        print('Position (cm)> ', end='', flush=True)
        while not select.select([sys.stdin], [], [], .2)[0]:
            if viewer.poll() is not None or not rclpy.ok():
                return
            rclpy.spin_once(node, timeout_sec=0.)
        line = sys.stdin.readline()
        if not line or line.strip().lower() == 'q':
            return
        try:
            right, forward = position(line, grid.frames == 0)
        except ValueError as exc:
            print(exc)
            continue
        # A frame taken while the rig was moving may still be in processing.
        requested = node.get_clock().now().nanoseconds
        latest = None
        print('Hold still. Waiting for a new exposure...', flush=True)
        deadline = time.monotonic() + 45
        while time.monotonic() < deadline:
            if viewer.poll() is not None or not rclpy.ok():
                return
            rclpy.spin_once(node, timeout_sec=.2)
            if latest is None:
                continue
            stamp = latest.header.stamp
            when = stamp.sec*1000000000 + stamp.nanosec
            frame = latest.header.frame_id
            if when >= requested and tf.can_transform('fisheye_link', frame, rclpy.time.Time()):
                break
        else:
            print('No fresh cloud with TF. Check ./ros.sh and retry this position.')
            continue

        transform = tf.lookup_transform('fisheye_link', frame, rclpy.time.Time()).transform
        t = transform.translation
        try:
            xyz, rgb = unpack(latest)
            keep = surface(xyz, up=frame == 'fisheye_link')
            points = xyz[keep] @ rotation(transform.rotation).T + [t.x, t.y, t.z]
            grid.add(points, rgb[keep], right, forward)
        except (ValueError, KeyError) as exc:
            print(f'Skipped view: {exc}')
            continue

        mapped, colors = grid.points()
        folder.mkdir(parents=True, exist_ok=True)
        save_ply(folder / 'map.ply', mapped, colors)
        with (folder / 'views.csv').open('a') as f:
            if grid.frames == 1:
                f.write('stamp_ns,right_cm,forward_cm,points,voxels,shared_voxels\n')
            shared = np.count_nonzero(grid.sums[:, 6] >= 2)
            f.write(f'{when},{right},{forward},{len(points)},{len(mapped)},{shared}\n')
        pose = TransformStamped()
        pose.header.frame_id = 'fisheye_map'
        pose.header.stamp = stamp
        pose.child_frame_id = 'fisheye_link'
        pose.transform.translation.x = forward / 100
        pose.transform.translation.y = -right / 100
        pose.transform.rotation.w = 1.
        poses.sendTransform(pose)
        pub.publish(message(stamp, mapped, colors))
        print(f'Saved view {grid.frames}: {len(points)} points, {len(mapped)} map voxels, '
              f'{shared} seen from multiple captures.\nhardware/maps/{folder.name}/map.ply', flush=True)


def main():
    rclpy.init()
    node = rclpy.create_node('fisheye_mapper')
    viewer = subprocess.Popen(['ros2', 'launch', str(HERE / 'rviz.launch.py'),
                               'config:=' + str(HERE / 'map.rviz')],
                              stdin=subprocess.DEVNULL, start_new_session=True)
    try:
        run(node, viewer)
    except KeyboardInterrupt:
        pass
    finally:
        if viewer.poll() is None:
            viewer.send_signal(signal.SIGINT)
        viewer.wait()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
