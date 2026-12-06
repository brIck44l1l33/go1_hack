import argparse
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.utilities import remove_ros_args
from nav_msgs.msg import OccupancyGrid
from .map_io import save_grid


def main(args=None):
    parser = argparse.ArgumentParser(description='Save /map into a NEW output directory')
    parser.add_argument('--output', required=True, help='New directory, e.g. /data/maps/polygon_01')
    parser.add_argument('--topic', default='/map')
    parser.add_argument('--timeout', type=float, default=15.0)
    parsed = parser.parse_args(remove_ros_args(args=args)[1:])
    if not math.isfinite(parsed.timeout) or parsed.timeout <= 0:
        parser.error('--timeout must be positive')
    rclpy.init(args=args)
    node = Node('go1_map_export')
    received = []
    sub = node.create_subscription(OccupancyGrid, parsed.topic, received.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        deadline = time.monotonic() + parsed.timeout
        while rclpy.ok() and not received and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not received:
            raise RuntimeError('No map received: check SLAM, TF, domain and topic')
        msg = received[-1]
        q = msg.info.origin.orientation
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if abs(norm - 1.0) > 1e-3 or abs(q.x) > 1e-6 or abs(q.y) > 1e-6:
            raise ValueError('Invalid/non-planar map origin quaternion')
        yaw = math.atan2(2*q.w*q.z, 1-2*q.z*q.z)
        out = save_grid(parsed.output, width=msg.info.width, height=msg.info.height,
            resolution=msg.info.resolution,
            origin=(msg.info.origin.position.x, msg.info.origin.position.y, yaw),
            data=msg.data, frame=msg.header.frame_id,
            stamp={'sec': msg.header.stamp.sec, 'nanosec': msg.header.stamp.nanosec})
        print('Saved: ' + str(out / 'map.yaml'))
        print('Image: ' + str(out / 'map.pgm'))
    finally:
        node.destroy_subscription(sub)
        node.destroy_node()
        rclpy.try_shutdown()
