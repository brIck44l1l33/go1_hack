import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from .synthetic_world import pose_at, ranges_at


class SyntheticScan(Node):
    def __init__(self):
        super().__init__('synthetic_d500_TEST_ONLY')
        self.pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.started = time.monotonic()
        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().warning('SYNTHETIC SCANS: use an isolated ROS domain only')

    def tick(self):
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_laser'
        msg.angle_min = 0.0
        msg.angle_increment = math.tau / 360
        msg.angle_max = 359 * msg.angle_increment
        msg.range_min, msg.range_max = 0.03, 12.0
        msg.scan_time = 0.1
        msg.ranges = ranges_at(*pose_at(time.monotonic() - self.started))
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SyntheticScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
