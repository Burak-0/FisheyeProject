import struct
import time

import cv2
import numpy as np
import rclpy
import zmq
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

CAMS = {
    '/fisheye_1/image': 0,
    '/fisheye_2/image': 1,
}


class Relay(Node):
    def __init__(self):
        super().__init__('fisheye_relay')
        self.declare_parameter('port', 5555)
        self.declare_parameter('jpeg_quality', 95)
        port = self.get_parameter('port').value
        self.quality = self.get_parameter('jpeg_quality').value

        self.sock = zmq.Context().socket(zmq.PUB)
        self.sock.setsockopt(zmq.SNDHWM, 4)   # room for both cameras
        self.sock.bind(f'tcp://*:{port}')

        for topic, cam_id in CAMS.items():
            self.create_subscription(
                Image, topic,
                lambda m, c=cam_id: self.on_image(m, c),
                qos_profile_sensor_data)
        self.get_logger().info(f'Relaying {list(CAMS)} on tcp://*:{port}')

    def on_image(self, msg: Image, cam_id: int):
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
        if msg.encoding == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)

        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return

        header = struct.pack('<ddIII',
            msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            time.time(),
            msg.width, msg.height, cam_id)
        self.sock.send_multipart([header, jpg.tobytes()], flags=zmq.NOBLOCK)


def main():
    rclpy.init()
    rclpy.spin(Relay())
