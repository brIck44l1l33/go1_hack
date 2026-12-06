import math
import os
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import LaserScan

from .connection import Connection, discover
from .protocol import MIN_RANGE, MAX_RANGE


class Lidar(Node):
    def __init__(self):
        super().__init__('go1_lidar')
        self.frame = self.declare_parameter('frame_id', os.getenv('LIDAR_FRAME', 'base_laser')).value
        bins = self.declare_parameter('bins', 360).value
        if not self.frame or self.frame.startswith('/') or not 90 <= bins <= 2000:
            raise ValueError('Require a relative frame_id and 90..2000 bins')
        root = Path(os.getenv('LIDAR_DEV_ROOT', '/dev'))
        usb_id = os.getenv('LIDAR_USB_ID', '')
        serial = os.getenv('LIDAR_SERIAL', '')
        location = os.getenv('LIDAR_LOCATION', '')
        self.publisher = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.reader = Connection(lambda: discover(root, usb_id, serial, location), self.report, bins)
        self.timer = self.create_timer(0.005, self.tick)

    def report(self, message):
        if message.startswith('Connected'):
            self.get_logger().info(message)
        else:
            self.get_logger().warning(message, throttle_duration_sec=5.0)

    def tick(self):
        for scan in self.reader.poll(self.get_clock().now().nanoseconds):
            if scan.stamp_ns <= 0:
                continue
            msg = LaserScan()
            msg.header.stamp = Time(nanoseconds=scan.stamp_ns).to_msg()
            msg.header.frame_id = self.frame
            msg.angle_min = 0.0
            msg.angle_increment = math.tau / len(scan.ranges)
            msg.angle_max = (len(scan.ranges) - 1) * msg.angle_increment
            msg.range_min = MIN_RANGE
            msg.range_max = MAX_RANGE
            msg.scan_time = scan.period
            # Re-binned in reverse acquisition order. Do not claim forward timing.
            msg.time_increment = 0.0
            msg.ranges = scan.ranges
            msg.intensities = scan.intensities
            self.publisher.publish(msg)


def main():
    rclpy.init()
    node = Lidar()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.reader.close()
        node.destroy_node()
        rclpy.try_shutdown()
