"""Synthetic pictures from an up/down fisheye rig. Used by test_torus.py, no hardware needed.

Run it to make a demo folder with calibration pairs and one scene:
  python3 tests/torus_scene.py hardware/torus_demo
"""
from pathlib import Path
import sys

import cv2
import numpy as np

SIZE = (1296, 972)
# f, cx, cy, k1, k2. On purpose not the nominal values the calibration starts from.
LENS = {1: (258., 653., 481., -.010, .0008), 2: (262., 641., 490., -.008, .0005)}
FOV = 220
BASELINE = .12
# azimuth in degrees (0 = forward, positive = left) and distance in metres
BOARDS = [(0, .5), (45, .75), (90, 1.), (135, 1.5), (-135, .6), (-90, 1.25), (-45, 2.)]


def turn(axis, degrees):
    return cv2.Rodrigues(np.radians(degrees)*np.array(axis, float))[0]


# Camera -> rig (x forward, y left, z up). Small mounting errors are part of the test.
UP = turn((1, 0, 0), 1.2) @ turn((0, 0, 1), 84)
DOWN = turn((0, 1, 0), -.9) @ np.array([[0., -1, 0], [-1, 0, 0], [0, 0, -1]])
POSE = {1: (UP, np.array([0, 0, BASELINE])), 2: (DOWN, np.zeros(3))}


def rays(cam, sub):
    f, cx, cy, k1, k2 = LENS[cam]
    v, u = np.indices(SIZE[::-1]).astype(float)
    x, y = u + sub[0] - cx, v + sub[1] - cy
    r = np.hypot(x, y)
    td = r/f
    t = td.copy()
    for _ in range(8):
        t -= (t*(1 + k1*t**2 + k2*t**4) - td)/(1 + 3*k1*t**2 + 5*k2*t**4)
    s = np.sin(t)/np.maximum(r, 1e-9)
    d = np.stack((x*s, y*s, np.cos(t)), -1)
    return d @ POSE[cam][0].T, t <= np.radians(FOV/2)


def noise(p, scale, seed):
    q = p/scale
    i = np.floor(q).astype(np.int64)
    u = q - i
    u = u*u*(3 - 2*u)
    out = np.zeros(len(p))
    for c in range(8):
        o = np.array([c & 1, c >> 1 & 1, c >> 2 & 1])
        j = i + o
        h = (j[:, 0]*73856093 ^ j[:, 1]*19349663 ^ j[:, 2]*83492791 ^ seed*2654435761) & 0x7fffffff
        h = (h*1103515245 + 12345) & 0x7fffffff
        out += np.prod(np.where(o, u, 1-u), 1)*((h >> 8) % 1024)/1023
    return out


def plane(origin, d, centre, R):
    """Hit points in board coordinates (board x, y in its first two columns)."""
    n = R[:, 2]
    with np.errstate(divide='ignore', invalid='ignore'):
        s = ((centre - origin) @ n)/(d @ n)
    s = np.where(np.isfinite(s) & (s > 1e-6), s, 1e9)
    p = origin + s[:, None]*d - centre
    return s, p @ R[:, 0], p @ R[:, 1]


def facing(azimuth, tilt=0, lean=0, spin=0):
    """Board looking at the rig: x right as seen from the rig, y down."""
    a = np.radians(azimuth)
    fwd = np.array([np.cos(a), np.sin(a), 0])
    R = np.stack((np.array([np.sin(a), -np.cos(a), 0]), np.array([0, 0, -1.]), fwd), 1)
    return R @ turn((0, 1, 0), tilt) @ turn((1, 0, 0), lean) @ turn((0, 0, 1), spin)


def scene(cam, d):
    o = POSE[cam][1] - [0, 0, BASELINE/2]
    t = np.full(len(d), 1e9)
    for k, (lo, hi) in enumerate(((-2.5, 3.), (-2.8, 2.6), (-1., 1.6))):
        for lim in (lo, hi):
            with np.errstate(divide='ignore', invalid='ignore'):
                s = (lim - o[k])/d[:, k]
            t = np.where((s > 1e-6) & (s < t), s, t)
    hit = np.zeros(len(d), bool)
    for az, dist in BOARDS:
        a = np.radians(az)
        s, x, y = plane(o, d, dist*np.array([np.cos(a), np.sin(a), 0]), facing(az))
        m = (s < t) & (abs(x) < .18) & (abs(y) < .3)
        t[m], hit[m] = s[m], True
    p = o + t[:, None]*d
    g = .25*noise(p, .15, 1) + .35*noise(p, .04, 2) + .4*noise(p, .015, 3)
    return np.where(hit, .15 + .85*g, .35 + .5*g)


def checkerboard(cam, d, centre, R, square=.025):
    _, x, y = plane(POSE[cam][1], d, centre, R)
    x, y = x/square + 5, y/square + 3.5
    white = np.where((x > 0) & (x < 10) & (y > 0) & (y < 7),
                     (np.floor(x) + np.floor(y)) % 2, 1.)
    paper = (x > -.8) & (x < 10.8) & (y > -.8) & (y < 7.8)
    return np.where(paper, .1 + .8*white, .45)


def picture(cam, shade, rng, sub=2):
    total = np.zeros(SIZE[::-1])
    for i in range(sub*sub):
        d, ok = rays(cam, ((i % sub + .5)/sub - .5, (i//sub + .5)/sub - .5))
        total[ok] += shade(cam, d[ok])
    img = total/sub**2*255
    img += (img > 0)*rng.normal(0, 2, img.shape)
    return cv2.cvtColor(np.clip(img, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)


def poses():
    """Board positions as someone would hold them. First the shared band, then each lens."""
    mid = np.array([0, 0, BASELINE/2])
    for i in range(12):
        az, dist = 30*i, (.50, .62)[i % 2]
        a = np.radians(az)
        yield (mid + dist*np.array([np.cos(a), np.sin(a), 0]),
               facing(az, (-20, 0, 20)[i % 3], (12, -12)[i//2 % 2], (0, 5, -5)[i % 3]))
    for s in (1, -1):
        for i in range(8):
            a, el = np.radians(45*i + 10), np.radians((25, 60)[i % 2])
            c = .33*np.array([np.cos(el)*np.cos(a), np.cos(el)*np.sin(a), s*np.sin(el)])
            z = c/np.linalg.norm(c)
            x = np.cross(z, [0, 0, 1.])
            x /= np.linalg.norm(x)
            R = np.stack((x, np.cross(z, x), z), 1) @ turn((0, 1, 0), 15*(-1)**(i//2))
            yield mid + (0, 0, s*BASELINE/2) + c, R


def calibration_pairs(folder, rng):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    for n, (c, R) in enumerate(poses()):
        for cam in (1, 2):
            img = picture(cam, lambda k, d: checkerboard(k, d, c, R), rng)
            cv2.imwrite(str(folder/f'cam{cam}_{n:02d}.png'), img)


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else 'hardware/torus_demo')
    rng = np.random.default_rng(0)
    calibration_pairs(out/'pairs', rng)
    for cam in (1, 2):
        cv2.imwrite(str(out/f'scene_cam{cam}.png'), picture(cam, scene, rng))
    print(f'wrote {out}/pairs and scene_cam1.png, scene_cam2.png')
    print('boards (azimuth deg, distance m):', BOARDS)


if __name__ == '__main__':
    main()
