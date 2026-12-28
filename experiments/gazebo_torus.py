#!/usr/bin/env python3
"""Test the up/down 220 degree rig in Gazebo with the same worker that runs on the Pis.

Needs Gazebo Harmonic for its fisheye sensor (wideanglecamera). Fortress, used by the
older worlds, does not have one. Pictures are read straight from Gazebo, without ROS.

With pi/build compiled:
  cd ~/project/experiments
  gz sim -r ../worlds/fisheye_torus.sdf         # in another terminal
  python3 gazebo_torus.py                       # one pair, depth and errors
  python3 gazebo_torus.py --offline             # reuse cam1.png and cam2.png in --out
  python3 gazebo_torus.py --live                # window, move the boards in Gazebo

Output: cam1.png (up), cam2.png (down), calibration.yml, boards.csv and panorama.png.
--write-world creates worlds/fisheye_torus.sdf again after changing BOARDS below.
"""
import argparse
import csv
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'pi'))
from calibrate_torus import rig_frame, write

# azimuth in degrees (0 = forward, positive = left), distance of the front face in metres
BOARDS = [(0, .5), (45, .75), (90, 1.), (135, 1.5), (180, 2.), (-135, .6), (-90, 1.25), (-45, 2.25)]
SIZE = (1296, 972)
FOV = 220
LENS = (.76/3.67*SIZE[0], (SIZE[0]-1)/2, (SIZE[1]-1)/2, 0., 0.)    # f, cx, cy, k1, k2
LOW, HIGH = 1., 1.12                 # lens heights in the world
# Camera -> rig (x forward, y left, z up)
UP = np.array([[0., 1, 0], [-1, 0, 0], [0, 0, 1]])
DOWN = np.array([[0., -1, 0], [-1, 0, 0], [0, 0, -1]])
TOPICS = ['torus_up', 'torus_down']


def world():
    def box(name, pose, size, texture=True):
        look = ('<pbr><metal><albedo_map>/home/dockeruser/project/worlds/depth_pattern.png</albedo_map>'
                '<metalness>0.0</metalness><roughness>1.0</roughness></metal></pbr>') if texture else ''
        shade = '1 1 1 1' if texture else '.4 .4 .4 1'
        return (f'    <model name="{name}"><static>true</static><pose>{pose}</pose><link name="link">'
                f'<visual name="visual"><geometry><box><size>{size}</size></box></geometry><material>'
                f'<ambient>{shade}</ambient><diffuse>{shade}</diffuse><specular>0 0 0 1</specular>{look}'
                '</material></visual></link></model>\n')

    parts = []
    for az, dist in BOARDS:
        a, r = math.radians(az), dist + .005
        parts.append(box(f'board_{az}deg', f'{r*math.cos(a):.5f} {r*math.sin(a):.5f} {(LOW+HIGH)/2} 0 0 {a:.6f}',
                         '0.01 0.36 0.6'))
    # Textured 6 x 5 x 2.5 m room, open at the top to see inside, built from panels so the pattern keeps its scale.
    for i in range(5):
        for k in range(2):
            z = .625 + 1.25*k
            for s in (-1, 1):
                parts.append(box(f'wall_x{s}_{i}{k}', f'{3.005*s} {-2+i} {z} 0 0 0', '0.01 1 1.25'))
                parts.append(box(f'wall_y{s}_{i}{k}', f'{-2.4+1.2*i:.2f} {2.505*s} {z} 0 0 0', '1.2 0.01 1.25'))
    parts.append(box('floor', '0 0 -0.005 0 0 0', '6 5 0.01', False))
    # r = f*theta over the whole width. The picture ends at half the lens angle.
    for topic, z, pitch in ((TOPICS[0], HIGH, -math.pi/2), (TOPICS[1], LOW, math.pi/2)):
        parts.append(f'''    <model name="{topic}"><static>true</static><pose>0 0 {z} 0 {pitch:.8f} 0</pose><link name="link">
      <sensor name="{topic}" type="wideanglecamera"><topic>{topic}</topic><update_rate>2</update_rate><always_on>1</always_on>
        <camera><horizontal_fov>{SIZE[0]/LENS[0]:.8f}</horizontal_fov><image><width>{SIZE[0]}</width><height>{SIZE[1]}</height></image>
          <clip><near>0.03</near><far>20</far></clip>
          <lens><type>equidistant</type><scale_to_hfov>true</scale_to_hfov><cutoff_angle>{math.radians(FOV/2):.8f}</cutoff_angle>
            <env_texture_size>1024</env_texture_size></lens></camera></sensor></link></model>
''')
    # The housing stays behind both lenses, as in Docs/torus.md.
    parts.append(f'''    <model name="housing"><static>true</static><pose>0 0 {(LOW+HIGH)/2} 0 0 0</pose><link name="link">
      <visual name="visual"><geometry><cylinder><radius>0.025</radius><length>0.08</length></cylinder></geometry>
      <material><ambient>.1 .1 .1 1</ambient><diffuse>.1 .1 .1 1</diffuse></material></visual></link></model>
''')
    return f'''<?xml version="1.0" ?>
<!-- Written by experiments/gazebo_torus.py (write-world option). Boards all around an up/down rig. -->
<sdf version="1.8">
  <world name="fisheye_torus">
    <physics name="10ms" type="ignored"><max_step_size>0.01</max_step_size><real_time_factor>1</real_time_factor></physics>
    <plugin name="gz::sim::systems::Physics" filename="gz-sim-physics-system"/>
    <plugin name="gz::sim::systems::UserCommands" filename="gz-sim-user-commands-system"/>
    <plugin name="gz::sim::systems::SceneBroadcaster" filename="gz-sim-scene-broadcaster-system"/>
    <plugin name="gz::sim::systems::Sensors" filename="gz-sim-sensors-system"><render_engine>ogre2</render_engine></plugin>
    <scene><ambient>1 1 1 1</ambient><background>0.7 0.7 0.7 1</background><shadows>false</shadows></scene>
{''.join(parts)}  </world>
</sdf>
'''


class Gazebo:
    """Latest picture of each lens, taken in the same simulation step."""
    def __init__(self):
        from gz.msgs10.image_pb2 import Image
        from gz.transport13 import Node
        self.node = Node()
        self.latest = [{}, {}]
        for topic, seen in zip(TOPICS, self.latest):
            if not self.node.subscribe(Image, topic, lambda m, seen=seen: self.receive(m, seen)):
                raise SystemExit(f'Cannot subscribe to {topic}')

    @staticmethod
    def receive(msg, seen):
        seen[msg.header.stamp.sec, msg.header.stamp.nsec] = msg
        while len(seen) > 4:
            seen.pop(next(iter(seen)))

    def pair(self, after=(-1, 0), timeout=60):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            common = [k for k in set(self.latest[0].copy()) & set(self.latest[1].copy()) if k > after]
            if common:
                stamp = max(common)
                images = []
                for msg in (seen[stamp] for seen in self.latest):
                    if (msg.width, msg.height) != SIZE or len(msg.data) != SIZE[0]*SIZE[1]*3:
                        raise SystemExit('Unexpected picture size. Write the world again.')
                    rgb = np.frombuffer(msg.data, np.uint8).reshape(*SIZE[::-1], 3)
                    images.append(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
                return stamp, images
            time.sleep(.02)
        raise SystemExit('No pictures. Is fisheye_torus.sdf playing in Gazebo Harmonic?')


class Depth:
    """Both Pi workers, fed through pipes like in rig.py."""
    def __init__(self, calibration, a):
        from rig import Worker
        self.workers = [Worker(SimpleNamespace(
            role=role, calibration=calibration, width=a.width, disparities=a.disparities, block=a.block,
            min_area=a.min_area, max_depth=2.4)) for role in ('top', 'bottom')]
        self.info = self.workers[1].info

    def __call__(self, top, bottom):
        _, (upper,) = self.workers[0].run(top.tobytes())
        meta, (rgb, raw) = self.workers[1].run(bottom.tobytes(), upper)
        shape = self.info['height'], self.info['width']
        color = cv2.cvtColor(np.frombuffer(rgb, np.uint8).reshape(*shape, 3), cv2.COLOR_RGB2BGR)
        return color, np.frombuffer(raw, '<f4').reshape(shape), meta['objects']

    def close(self):
        for w in self.workers:
            w.close()


def measure(depth, info):
    """Median distance at each board centre. The boards are flat, so undo the cylinder."""
    f, _, cx, cy = info['intrinsics']
    az = (cx - np.arange(info['width']))/f
    result = []
    for deg, dist in BOARDS:
        diff = (az - math.radians(deg) + math.pi) % (2*math.pi) - math.pi
        cols = np.abs(diff) < .6*math.atan(.18/dist)
        # Board centre is half a baseline above the lower lens.
        row = int(round(cy - f*(HIGH-LOW)/2/dist))
        half = max(3, int(f*.08/dist))
        patch = depth[max(0, row-half):row+half+1][:, cols]*np.cos(diff[cols])
        valid = np.isfinite(patch)
        result.append((deg, dist, float(np.median(patch[valid])) if valid.mean() > .5 else math.nan, valid.mean()))
    return result


def picture(color, depth, objects, info):
    valid = np.isfinite(depth)
    shade = np.where(valid, np.clip(255*(1 - (np.nan_to_num(depth) - .3)/2.9), 0, 255), 0).astype(np.uint8)
    paint = cv2.applyColorMap(shade, cv2.COLORMAP_TURBO)
    paint[~valid] = 0
    k = 2 if info['width'] < 1000 else 1
    color, paint = (cv2.resize(i, None, fx=k, fy=k, interpolation=cv2.INTER_NEAREST) for i in (color, paint))
    for x, y, w, h, z in objects:
        cv2.rectangle(paint, (x*k, y*k), ((x+w)*k-1, (y+h)*k-1), (255, 255, 255), 1)
        cv2.putText(paint, f'{z:.2f}', (x*k+3, (y+h)*k-5), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1, cv2.LINE_AA)
    ruler = np.full((26, color.shape[1], 3), 30, np.uint8)
    f, _, cx, _ = info['intrinsics']
    for deg in range(-180, 181, 45):
        x = int((cx - math.radians(deg)*f)*k)
        cv2.line(ruler, (x, 0), (x, 6), (255, 255, 255), 1)
        cv2.putText(ruler, f'{deg}', (int(np.clip(x-14, 0, ruler.shape[1]-34)), 21), cv2.FONT_HERSHEY_SIMPLEX, .45,
                    (255, 255, 255), 1, cv2.LINE_AA)
    return np.vstack((color, paint, ruler))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--offline', action='store_true')
    ap.add_argument('--live', action='store_true')
    ap.add_argument('--write-world', action='store_true')
    ap.add_argument('--out', type=Path, default=HERE/'torus_gazebo')
    ap.add_argument('--width', type=int, default=1296)
    ap.add_argument('--disparities', type=int, default=80)
    ap.add_argument('--block', type=int, default=15)
    ap.add_argument('--min-area', type=int, default=400)
    a = ap.parse_args()
    if a.write_world:
        path = HERE.parent/'worlds'/'fisheye_torus.sdf'
        path.write_text(world())
        print(f'wrote {path}')
        return
    a.out.mkdir(parents=True, exist_ok=True)
    # The simulated rig is known exactly. Lower camera frame: X2 = R X1 + T.
    R, T = DOWN.T @ UP, DOWN.T @ np.array([0, 0, HIGH-LOW])
    write(str(a.out/'calibration.yml'), SIZE, LENS, LENS, R, T, *rig_frame(R, T), FOV/2)
    depth = Depth(a.out/'calibration.yml', a)
    try:
        if a.live:
            gz, stamp = Gazebo(), (-1, 0)
            while True:
                stamp, pair = gz.pair(stamp)
                color, z, objects = depth(*pair)
                cv2.imshow('Torus', picture(color, z, objects, depth.info))
                print([round(o[-1], 2) for o in objects], flush=True)
                if cv2.waitKey(1) in (27, ord('q')):
                    return
        if a.offline:
            pair = [cv2.imread(str(a.out/f'cam{i}.png')) for i in (1, 2)]
            if any(p is None or p.shape[:2] != SIZE[::-1] for p in pair):
                raise SystemExit(f'Need 1296x972 cam1.png and cam2.png in {a.out}')
        else:
            gz = Gazebo()
            stamp, _ = gz.pair()
            for _ in range(3):      # textures can still be loading in the first pictures
                stamp, pair = gz.pair(stamp)
            for i, img in enumerate(pair, 1):
                cv2.imwrite(str(a.out/f'cam{i}.png'), img)
        color, z, objects = depth(*pair)
        result = measure(z, depth.info)
    finally:
        depth.close()

    cv2.imwrite(str(a.out/'panorama.png'), picture(color, z, objects, depth.info))
    with open(a.out/'boards.csv', 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['azimuth_deg', 'expected_m', 'measured_m', 'error_cm', 'valid'])
        print('Azimuth  Expected   Measured   Error (cm)   Valid')
        for deg, dist, got, valid in result:
            writer.writerow([deg, dist, got, 100*(got-dist), valid])
            print(f'{deg:7d} {dist:7.2f} m {got:8.3f} m {100*(got-dist):+12.2f} {valid:7.0%}')
    errors = [abs(got-dist)*100 for _, dist, got, _ in result if math.isfinite(got)]
    print(f'{len(errors)}/{len(BOARDS)} boards, mean absolute error {np.mean(errors) if errors else math.nan:.2f} cm')
    print(f'{np.isfinite(z).any(0).mean()*360:.0f} of 360 degrees have depth')


if __name__ == '__main__':
    main()
