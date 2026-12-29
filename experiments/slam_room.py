#!/usr/bin/env python3
"""Drive the stereo pair through a simulated room and save a recording for ./slam.sh.

Run in the ros2 container from ~/project, after building pi/build there:
  python3 experiments/slam_room.py --room posters --out hardware/slam/posters
  python3 experiments/slam_room.py --room posters --noise 8 --out hardware/slam/posters8 \
      --pictures hardware/slam/posters/pictures

The rig stops 37 times on a closed 3.2 m tour. Gazebo needs several minutes for it. --pictures skips
Gazebo and uses the pictures of an earlier run. Depth comes from the same program as on the Pis.
Rooms: full = texture everywhere, posters = plain walls with textured sheets and four textured boxes,
boxes = plain walls and only the boxes.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'pi'))
TOPICS = ['/fisheye_1/image', '/fisheye_2/image']
# name, pose, size. The first four are the walls and the floor.
SHAPES = [('front', '2.4 0 1.2 0 0 0', '.05 5 2.4'), ('left', '0 2.2 1.2 0 0 0', '5 .05 2.4'),
          ('right', '0 -2.2 1.2 0 0 0', '5 .05 2.4'), ('floor', '0 0 0 0 0 0', '5 5 .05'),
          ('box1', '1.6 .8 .8 0 0 .4', '.4 .5 .6'), ('box2', '1.9 -.6 1.1 0 0 -.3', '.3 .6 .9'),
          ('box3', '1.2 -1.5 .7 0 0 .8', '.4 .4 .7'), ('box4', '1.5 1.7 1.3 0 0 0', '.4 .3 .9')]


def tour():
    """x forward, y left in metres and the heading in degrees. 8 or 9 cm between stops."""
    corners = [(-.6, -.4, 0), (.2, -.4, 15), (.2, .4, -10), (-.6, .4, -20), (-.6, -.4, 0)]
    stops = [tuple(a[k] + (b[k]-a[k])*i/9 for k in range(3))
             for a, b in zip(corners, corners[1:]) for i in range(9)]
    return stops + corners[-1:]


def textures(folder, room):
    rng = np.random.default_rng(3)
    for name, _, _ in SHAPES:
        img = np.zeros((640, 1024, 1), np.float32)
        for cell, gain in ((4, .25), (16, .35), (64, .4)):
            grid = rng.random((640//cell+2, 1024//cell+2)).astype(np.float32)
            img += gain*cv2.resize(grid, (1024, 640))[..., None]
        img = np.repeat(40 + 170*img, 3, 2)
        for _ in range(18):
            x, y, w, h = *rng.integers(0, (934, 550)), *rng.integers(40, 90, 2)
            img[y:y+h, x:x+w] = .5*img[y:y+h, x:x+w] + .5*rng.integers(0, 256, 3)
        if room != 'full' and not name.startswith('box'):
            plain = np.full_like(img, 175)
            for k in range(5 if room == 'posters' and name != 'floor' else 0):
                x, y = 60 + 195*k, rng.integers(150, 330)
                plain[y:y+150, x:x+110] = img[y:y+150, x:x+110]
            img = plain
        cv2.imwrite(str(folder / f'{name}.png'), img.astype(np.uint8))


def world(folder):
    models = ''.join(f'''<model name="{name}"><static>true</static><pose>{pose}</pose><link name="link">
<visual name="v"><geometry><box><size>{size}</size></box></geometry><material><ambient>1 1 1 1</ambient>
<diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular><pbr><metal><albedo_map>{folder / name}.png</albedo_map>
<metalness>0</metalness><roughness>1</roughness></metal></pbr></material></visual></link></model>'''
                     for name, pose, size in SHAPES)
    # Same cameras as fisheye_depth_120.sdf (results_B), but in one model.
    cameras = ''.join(f'''<sensor name="fisheye_{n}" type="camera"><pose>0 0 {z} 0 0 0</pose>
<topic>fisheye_{n}/image</topic><update_rate>5</update_rate><always_on>1</always_on><camera>
<horizontal_fov>2.0943951</horizontal_fov><image><width>1280</width><height>960</height></image>
<clip><near>0.1</near><far>100</far></clip></camera></sensor>''' for n, z in ((1, .1), (2, 0)))
    system = '<plugin name="ignition::gazebo::systems::{0}" filename="ignition-gazebo-{1}-system"/>'
    return f'''<sdf version="1.8"><world name="room"><physics name="p" type="ignored">
<max_step_size>0.01</max_step_size><real_time_factor>1</real_time_factor></physics>
{system.format('Physics', 'physics')}{system.format('UserCommands', 'user-commands')}
{system.format('SceneBroadcaster', 'scene-broadcaster')}
<plugin name="ignition::gazebo::systems::Sensors" filename="ignition-gazebo-sensors-system">
<render_engine>ogre2</render_engine></plugin>
<scene><ambient>.6 .6 .6 1</ambient><background>.7 .7 .7 1</background><shadows>false</shadows></scene>
<light type="directional" name="sun"><pose>0 0 10 0 0 0</pose><diffuse>.6 .6 .6 1</diffuse>
<specular>0 0 0 1</specular><direction>.5 .2 -.8</direction></light>{models}
<model name="rig"><static>true</static><pose>-.6 -.4 1 0 0 0</pose><link name="link">{cameras}</link></model>
</world></sdf>'''


def photograph(folder, stops):
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    (folder / 'room.sdf').write_text(world(folder))
    rclpy.init(args=[])
    node = rclpy.create_node('slam_room')
    latest = {}
    for i, topic in enumerate(TOPICS):
        node.create_subscription(Image, topic, lambda m, i=i: latest.update({i: m}), qos_profile_sensor_data)

    def seconds(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9

    def pair(after):
        end = time.monotonic() + 120
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.2)
            if len(latest) == 2 and latest[0].header.stamp == latest[1].header.stamp and seconds(latest[0]) > after:
                return latest[0], latest[1]
        raise SystemExit('No matching pair from Gazebo')

    jobs = []
    try:
        jobs.append(subprocess.Popen(['ign', 'gazebo', '-s', '-r', '--headless-rendering', '-v', '1',
                                      str(folder / 'room.sdf')]))
        # Start the program itself. `ros2 run` would leave it behind when it is stopped.
        bridge = Path(get_package_prefix('ros_gz_bridge')) / 'lib/ros_gz_bridge/parameter_bridge'
        jobs.append(subprocess.Popen([str(bridge)] +
                                     [t + '@sensor_msgs/msg/Image[ignition.msgs.Image' for t in TOPICS]))
        now = seconds(pair(0)[0])
        for n, (x, y, heading) in enumerate(stops):
            half = math.radians(heading)/2
            request = (f'name: "rig", position: {{x: {x}, y: {y}, z: 1}}, '
                       f'orientation: {{z: {math.sin(half)}, w: {math.cos(half)}}}')
            reply = subprocess.run(['ign', 'service', '-s', '/world/room/set_pose', '--reqtype', 'ignition.msgs.Pose',
                                    '--reptype', 'ignition.msgs.Boolean', '--timeout', '5000', '--req', request],
                                   capture_output=True, text=True)
            if 'true' not in reply.stdout:
                raise SystemExit(f'Gazebo did not move the rig: {reply.stdout}{reply.stderr}')
            images = pair(now + 1)  # Skip pictures taken before the move.
            now = seconds(images[0])
            for cam, msg in enumerate(images, 1):
                rgb = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, 3)
                cv2.imwrite(str(folder / f'cam{cam}_{n:02d}.png'), rgb[..., ::-1])
            print(f'Picture {n+1}/{len(stops)}', flush=True)
    finally:
        for job in jobs:
            job.terminate()
        for job in jobs:
            job.wait()
        node.destroy_node()
        rclpy.shutdown()


def disturb(img, sigma, gain, rng):
    """Blur, different brightness and sensor noise. With 8 about as few pixels match as on the real rig."""
    img = cv2.GaussianBlur(img, (0, 0), 1.2)*gain + rng.normal(0, sigma, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--room', choices=['full', 'posters', 'boxes'], default='full')
    ap.add_argument('--out', type=Path, required=True, help='new folder for the recording')
    ap.add_argument('--pictures', type=Path, help='picture folder of an earlier run')
    ap.add_argument('--every', type=int, default=1, help='use every Nth stop, for longer steps')
    ap.add_argument('--noise', type=float, default=0, help='sensor noise in grey levels, for example 8 or 15')
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--disparities', type=int, default=48)
    a = ap.parse_args()
    if (a.out / 'positions.csv').exists():
        ap.error(f'{a.out} already has a recording')
    from rig import Worker
    a.out.mkdir(parents=True, exist_ok=True)
    folder = a.pictures or (a.out / 'pictures').resolve()
    if a.pictures is None:
        folder.mkdir(exist_ok=True)
        textures(folder, a.room)
        photograph(folder, tour())

    args = dict(calibration=ROOT / 'experiments/results_B/calibration.yml', width=a.width, block=9,
                disparities=a.disparities, min_area=500, max_depth=3.5, split=False)
    upper, lower = (Worker(SimpleNamespace(role=role, **args)) for role in ('top', 'bottom'))
    stops = tour()
    valid = []
    with (a.out / 'positions.csv').open('w', newline='') as f:
        log = csv.writer(f)
        log.writerow(['file', 'right_cm', 'forward_cm'])
        for n in range(0, len(stops), a.every):
            pair = [cv2.imread(str(folder / f'cam{cam}_{n:02d}.png')) for cam in (1, 2)]
            if any(p is None for p in pair):
                raise SystemExit(f'Pictures of stop {n} are missing in {folder}')
            if a.noise:
                rng = np.random.default_rng(n)
                pair = [disturb(p, a.noise, gain, rng) for p, gain in zip(pair, (.85, 1.))]
            _, (gray,) = upper.run(pair[0].tobytes())
            meta, (rgb, depth) = lower.run(pair[1].tobytes(), gray)
            # Times only have to increase. Eight seconds is typical for the boards.
            meta = dict(lower.info, **meta, stamp_ns=(1798500000 + 8*n)*10**9, skew_ns=0, compute_ms=0., replay=True)
            shape = meta['height'], meta['width']
            depth = np.frombuffer(depth, '<f4').reshape(shape)
            valid.append(np.isfinite(depth).mean())
            np.savez(a.out / f'{n:03d}.npz', meta=json.dumps(meta), depth=depth,
                     rgb=np.frombuffer(rgb, np.uint8).reshape(*shape, 3))
            log.writerow([f'{n:03d}.npz', round(100*(stops[0][1]-stops[n][1]), 3),
                          round(100*(stops[n][0]-stops[0][0]), 3)])
    upper.close()
    lower.close()
    print(f'{len(valid)} stops in {a.out}, valid depth {np.mean(valid):.0%}. Next: ./slam.sh {a.out}')


if __name__ == '__main__':
    main()
