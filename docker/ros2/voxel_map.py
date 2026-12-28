"""Merge registered RGBD snapshots in the coordinate system of the first pose."""
from pathlib import Path

import numpy as np


def unpack(cloud):
    # depth_image_proc and the torus publisher send organized little-endian XYZ and packed RGB.
    if cloud.is_bigendian or cloud.height < 3 or cloud.width < 3:
        raise ValueError('Expected an organized little-endian cloud')
    fields = {f.name: f.offset for f in cloud.fields}
    shape = (cloud.height, cloud.width)
    strides = (cloud.row_step, cloud.point_step)
    xyz = np.stack([np.ndarray(shape, '<f4', cloud.data, fields[c], strides)
                    for c in 'xyz'], axis=-1)
    bgr = np.ndarray(shape + (3,), 'u1', cloud.data, fields['rgb'], strides + (1,))
    return xyz, bgr[:, :, ::-1]


def rotation(q):
    # TF quaternion from the rectified optical frame to fisheye_link.
    x, y, z, w = q.x, q.y, q.z, q.w
    if not np.isclose(x*x + y*y + z*z + w*w, 1):
        raise ValueError('Invalid camera rotation')
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def surface(xyz, up=False):
    # Suppress isolated matches before they become permanent map points.
    # An up/down rig publishes in fisheye_link, where z is height instead of depth.
    z = np.hypot(xyz[:, :, 0], xyz[:, :, 1]) if up else xyz[:, :, 2]
    valid = np.isfinite(xyz).all(axis=2) & (z >= 0.35) & (z <= 3.)
    padded = np.pad(np.where(valid, z, np.nan), 1, constant_values=np.nan)
    h, w = z.shape
    count = np.zeros(z.shape, dtype=np.uint8)
    for i in range(3):
        for j in range(3):
            if (i, j) != (1, 1):
                count += abs(padded[i:i+h, j:j+w] - z) <= .05*z
    return valid & (count >= 3)


def group(keys, values):
    cells, index = np.unique(keys, axis=0, return_inverse=True)
    index = index.ravel()
    return cells, np.column_stack([np.bincount(index, weights=c) for c in values.T])


class VoxelMap:
    def __init__(self, size=.02):
        self.size = size
        self.cells = np.empty((0, 3), dtype=np.int32)
        self.sums = np.empty((0, 7))  # XYZ, RGB and the number of contributing views
        self.frames = 0

    def add(self, xyz, rgb, right_cm, forward_cm):
        if not np.isfinite([right_cm, forward_cm]).all():
            raise ValueError('Invalid position')
        # fisheye_link has X forward, Y left and Z up. Same height and orientation.
        points = xyz + np.array([forward_cm, -right_cm, 0.]) / 100
        if not len(points):
            raise ValueError('No valid surface points')
        # Give each view one vote per voxel, regardless of the number of pixels.
        keys = np.floor(points / self.size).astype(np.int32)
        cells, view = group(keys, np.column_stack((points, rgb, np.ones(len(points)))))
        view /= view[:, 6:7]
        self.cells, self.sums = group(np.vstack((self.cells, cells)), np.vstack((self.sums, view)))
        self.frames += 1

    def points(self):
        mean = self.sums[:, :6] / self.sums[:, 6:7]
        return mean[:, :3].astype('<f4'), np.rint(mean[:, 3:]).astype('u1')


def save_ply(path, xyz, rgb):
    # A complete map remains available even if the next capture is interrupted.
    path = Path(path)
    tmp = path.with_suffix('.tmp')
    data = np.empty(len(xyz), dtype=[('xyz', '<f4', 3), ('rgb', 'u1', 3)])
    data['xyz'], data['rgb'] = xyz, rgb
    with tmp.open('wb') as f:
        f.write(('ply\nformat binary_little_endian 1.0\n'
                 f'element vertex {len(data)}\n'
                 'property float x\nproperty float y\nproperty float z\n'
                 'property uchar red\nproperty uchar green\nproperty uchar blue\n'
                 'end_header\n').encode())
        data.tofile(f)
    tmp.replace(path)
