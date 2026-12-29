#!/usr/bin/env python3
"""Feed a recording from pi/record.py to RTAB-Map and compare its path with the tape measure.

Run through ./slam.sh. Results stay in the recording folder: rtabmap.db, rtabmap.log, trajectory.csv.
"""
import argparse
import csv
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import time

# Keep the replayed topics and TF away from a publisher that is still running.
os.environ.update(ROS_DOMAIN_ID='77', ROS_LOCALHOST_ONLY='1')

import rclpy
from nav_msgs.msg import Odometry
from rtabmap_msgs.msg import MapGraph
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from fisheye_relay.rgbd import make_messages, transforms
from trajectory import compare, load

TOPICS = [('rgb/image', '/fisheye/color/image_rect', Image),
          ('depth/image', '/fisheye/depth/image_rect', Image),
          ('rgb/camera_info', '/fisheye/color/camera_info', CameraInfo)]


def command(package, executable, params, settings):
    args = ['ros2', 'run', package, executable, '--ros-args']
    for name, topic, _ in TOPICS:
        args += ['-r', f'{name}:={topic}']
    # Reliable delivery. With the default a whole frame is often lost.
    params = dict(frame_id='fisheye_link', approx_sync=False, wait_for_transform=1.,
                  qos=1, qos_image=1, qos_camera_info=1, **params)
    for key, value in params.items():
        args += ['-p', f'{key}:={str(value).lower() if isinstance(value, bool) else value}']
    for key, value in settings.items():
        args += ['-p', f"{key}:='{value}'"]
    return args


def xyz(pose):
    return [pose.position.x, pose.position.y, pose.position.z]


def feed(node, frames, jobs):
    """Send one stop at a time. Return the odometry positions and the last map graph."""
    odometry, graph = {}, [None]
    first = frames[0][0]['stamp_ns']

    def ns(msg):
        return msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec

    def moved(msg):
        # RTAB-Map marks lost odometry, and the very first pose, with a huge covariance.
        lost = msg.pose.covariance[0] >= 9999 and ns(msg) != first
        odometry[ns(msg)] = None if lost else xyz(msg.pose.pose)

    def mapped(msg):
        graph[0] = msg

    def wait(done, seconds):
        end = time.monotonic() + seconds
        while not done() and time.monotonic() < end:
            if any(job.poll() is not None for job in jobs):
                raise SystemExit('RTAB-Map stopped. See rtabmap.log.')
            rclpy.spin_once(node, timeout_sec=.05)
        return done()

    subs = [node.create_subscription(Odometry, 'odom', moved, 10),
            node.create_subscription(MapGraph, 'mapGraph', mapped, 10)]
    pubs = [node.create_publisher(kind, topic, 5) for _, topic, kind in TOPICS]
    tf = StaticTransformBroadcaster(node)
    if not wait(lambda: all(p.get_subscription_count() >= 2 for p in pubs), 60):
        raise SystemExit('RTAB-Map did not start. See rtabmap.log.')
    for n, (meta, rgb, depth) in enumerate(frames):
        color, distance, info, _ = make_messages(meta, rgb, depth, n)
        if n == 0:
            tf.sendTransform(transforms(info.header.stamp, meta['rotation']))
            wait(lambda: False, 1)
        for pub, msg in zip(pubs, (color, distance, info)):
            pub.publish(msg)
        stamp = meta['stamp_ns']
        if not wait(lambda: stamp in odometry, 10):
            raise SystemExit(f'No odometry reply for stop {n+1}. See rtabmap.log.')
        if odometry[stamp] is None:
            print(f'Stop {n+1}: position lost')
        else:
            wait(lambda: graph[0] is not None and ns(graph[0]) >= stamp, 5)
    for sub in subs:
        node.destroy_subscription(sub)
    return odometry, graph[0]


def report(name, reference, path):
    try:
        r = compare(reference, path)
    except ValueError as exc:
        print(f'{name:<9} {exc}')
        return {}
    print(f'{name:<9} {r["stops"]:3}/{r["of"]:<3}  {r["rmse"]*100:8.2f}  {r["mean"]*100:6.2f}  {r["max"]*100:6.2f}  '
          f'{r["end"]*100:12.2f}  {r["scale"]:10.3f}')
    return r['fitted']


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder', type=Path)
    folder = ap.parse_args().folder
    reference, frames = load(folder)
    stamps = [meta['stamp_ns'] for meta, _, _ in frames]
    if len(frames) < 3 or any(b <= a for a, b in zip(stamps, stamps[1:])):
        ap.error('Need at least 3 stops with increasing capture times')
    database = folder / 'rtabmap.db'
    database.unlink(missing_ok=True)
    # Use every stop, also when the rig barely moved.
    every = {'Rtabmap/DetectionRate': 0, 'RGBD/LinearUpdate': 0, 'RGBD/AngularUpdate': 0}
    commands = [command('rtabmap_odom', 'rgbd_odometry', {}, {'Odom/ResetCountdown': 0}),
                command('rtabmap_slam', 'rtabmap', dict(subscribe_depth=True, database_path=database.resolve()), every)]
    rclpy.init()
    node = rclpy.create_node('fisheye_slam')
    jobs = []
    with (folder / 'rtabmap.log').open('w') as log:
        try:
            jobs += [subprocess.Popen(c, stdout=log, stderr=log, start_new_session=True) for c in commands]
            odometry, graph = feed(node, frames, jobs)
        finally:
            # `ros2 run` does not pass the signal on, so address the whole group.
            for job in jobs:
                if job.poll() is None:
                    os.killpg(job.pid, signal.SIGINT)
            for job in jobs:
                try:
                    job.wait(20)
                except subprocess.TimeoutExpired:
                    os.killpg(job.pid, signal.SIGKILL)
                    job.wait()
            node.destroy_node()
            rclpy.shutdown()

    odometry = {i: odometry[s] for i, s in enumerate(stamps) if odometry.get(s)}
    slam = {}
    if graph is not None:
        # The graph has node numbers. The database knows when each node was captured.
        with sqlite3.connect(database) as db:
            taken = dict(db.execute('SELECT id, stamp FROM Node'))
        for number, pose in zip(graph.poses_id, graph.poses):
            if number in taken:
                slam[min(range(len(stamps)), key=lambda i: abs(stamps[i]/1e9 - taken[number]))] = xyz(pose)

    print('Errors in cm, after fitting the start position and direction. Scale 1 = correct path length.')
    print('path      stops    ATE RMSE    mean     max  start to end       scale')
    paths = [report('odometry', reference, odometry), report('SLAM', reference, slam)]
    with (folder / 'trajectory.csv').open('w', newline='') as f:
        out = csv.writer(f)
        out.writerow(['stop'] + [f'{p}_{c}_m' for p in ('reference', 'odometry', 'slam') for c in 'xyz'])
        for i, ref in enumerate(reference):
            out.writerow([i+1, *ref] + [v for p in paths for v in p.get(i, ['']*3)])


if __name__ == '__main__':
    main()
