"""Laptop publisher. Request one frame from the lower Pi on each timer tick."""
from array import array

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from fisheye_msgs.msg import ObjectArray, ObjectDistance
from .transport import capture

OPTICAL = 'fisheye_bottom_optical_frame'
RECTIFIED = 'fisheye_bottom_rect_optical_frame'
LINK = 'fisheye_link'


def cylinder_points(w, h, f, cx, cy, depth):
    """XYZ in fisheye_link. Depth holds the horizontal distance from the rig axis."""
    rho = np.frombuffer(depth, '<f4').reshape(h, w)
    az = (cx - np.arange(w)) / f
    up = (cy - np.arange(h)) / f
    return np.stack([rho*np.cos(az), rho*np.sin(az), rho*up[:, None]], axis=-1).astype('<f4')


def make_cloud(header, w, h, f, cx, cy, rgb, depth):
    from sensor_msgs.msg import PointCloud2, PointField
    points = np.empty((h, w, 4), '<f4')
    points[..., :3] = cylinder_points(w, h, f, cx, cy, depth)
    c = np.frombuffer(rgb, np.uint8).reshape(h, w, 3).astype('<u4')
    points[..., 3] = (c[..., 0] << 16 | c[..., 1] << 8 | c[..., 2]).view('<f4')
    msg = PointCloud2(header=header, width=w, height=h, is_bigendian=False,
                      point_step=16, row_step=16*w, is_dense=False)
    msg.fields = [PointField(name=n, offset=4*i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate(('x', 'y', 'z', 'rgb'))]
    msg.data = array('B', points.tobytes())
    return msg


def make_messages(meta, rgb, depth, number):
    # A cylinder has no pinhole intrinsics. Its data lives in the rig frame and
    # is published as a point cloud instead of CameraInfo.
    cylinder = meta.get('projection') == 'cylinder'
    header = Header(frame_id=LINK if cylinder else RECTIFIED)
    header.stamp.sec, header.stamp.nanosec = divmod(meta['stamp_ns'], 1000000000)
    w, h = meta['width'], meta['height']

    def image(data, encoding, stride):
        msg = Image(header=header, width=w, height=h, encoding=encoding,
                    is_bigendian=0, step=w*stride)
        msg.data = array('B', data)
        return msg

    # Both planes are already rectified and use the lower camera as their origin.
    fx, fy, cx, cy = map(float, meta['intrinsics'])
    if cylinder:
        info = make_cloud(header, w, h, fx, cx, cy, rgb, depth)
    else:
        info = CameraInfo(header=header, width=w, height=h, distortion_model='plumb_bob')
        info.d = [0.] * 5
        info.k = [fx, 0., cx, 0., fy, cy, 0., 0., 1.]
        info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        info.p = [fx, 0., cx, 0., 0., fy, cy, 0., 0., 0., 1., 0.]

    regions = ObjectArray(header=header, frame_number=number, skew_ns=meta['skew_ns'],
                          compute_ms=float(meta['compute_ms']), replay=meta['replay'])
    for i, (x, y, width, height, z) in enumerate(meta['objects'], 1):
        regions.objects.append(ObjectDistance(id=i, x=x, y=y, width=width, height=height,
                                              depth_m=float(z)))
    return image(rgb, 'rgb8', 3), image(depth, '32FC1', 4), info, regions


def transforms(stamp, rotation, cylinder=False):
    def transform(parent, child, q):
        msg = TransformStamped()
        msg.header.frame_id = parent
        msg.header.stamp = stamp
        msg.child_frame_id = child
        r = msg.transform.rotation
        r.x, r.y, r.z, r.w = map(float, q)
        return msg

    # fisheye_link is at the lower lens, x forward, y left, z up.
    if cylinder:
        # The lower lens looks down. Rotation is the rig seen from the lens, so invert it.
        x, y, z, w = rotation
        return [transform(LINK, OPTICAL, [-x, -y, -z, w])]
    return [transform(LINK, OPTICAL, [-0.5, 0.5, -0.5, 0.5]),
            transform(OPTICAL, RECTIFIED, rotation)]


class RGBD(Node):
    def __init__(self):
        super().__init__('fisheye_rgbd')
        self.host = self.declare_parameter('host', '127.0.0.1').value
        self.port = self.declare_parameter('port', 5602).value
        self.lead = self.declare_parameter('lead_ms', 300).value
        period = self.declare_parameter('period_ms', 1000).value
        if not (0 < self.lead < 5000 and period > 0):
            raise ValueError('Check lead_ms and period_ms')
        self.rgb = self.create_publisher(Image, '/fisheye/color/image_rect', 1)
        self.depth = self.create_publisher(Image, '/fisheye/depth/image_rect', 1)
        # The first frame tells which of these the rig needs.
        self.infos = []
        self.cloud = None
        self.objects = self.create_publisher(ObjectArray, '/fisheye/objects', 1)
        self.tf = StaticTransformBroadcaster(self)
        self.rotation = None
        self.number = 0
        self.create_timer(period / 1000, self.tick)
        self.get_logger().info(f'Requesting frames from {self.host}:{self.port}')

    def tick(self):
        try:
            meta, rgb, depth = capture(self.host, self.port, 'rgbd', self.lead)
            color, distance, info, objects = make_messages(meta, rgb, depth, self.number)
        except (OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
            self.get_logger().warn(f'Frame skipped: {exc}', throttle_duration_sec=5.0)
            return
        cylinder = meta.get('projection') == 'cylinder'
        if self.rotation != meta['rotation']:
            self.rotation = meta['rotation']
            self.tf.sendTransform(transforms(info.header.stamp, self.rotation, cylinder))
            self.get_logger().info(f'{info.width}x{info.height}, replay={meta["replay"]}')
        if cylinder:
            if self.cloud is None:
                self.cloud = self.create_publisher(type(info), '/fisheye/points', 1)
            self.cloud.publish(info)
        else:
            if not self.infos:
                self.infos = [self.create_publisher(CameraInfo, f'/fisheye/{name}/camera_info', 1)
                              for name in ('color', 'depth')]
            for publisher in self.infos:
                publisher.publish(info)
        self.rgb.publish(color)
        self.depth.publish(distance)
        self.objects.publish(objects)
        self.number += 1


def main():
    rclpy.init()
    node = RGBD()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
