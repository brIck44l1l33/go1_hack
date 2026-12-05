#!/usr/bin/env python3
"""Check both primary topics without OpenCV/cv_bridge ABI dependencies."""
import argparse
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--seconds', type=float, default=5.0)
    p.add_argument('--min-hz', type=float, default=5.0)
    args = p.parse_args()
    rclpy.init()
    node = Node('go1_camera_smoke_test')
    counts = dict(left=0, right=0)
    errors = []
    last_stamp = {}
    def callback(side, msg):
        counts[side] += 1
        data = bytes(msg.data)
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if not (data.startswith(b'\xff\xd8') and data.endswith(b'\xff\xd9')):
            errors.append(f'{side}: invalid JPEG boundary')
        if not msg.header.frame_id.startswith(side + '_') or stamp <= 0:
            errors.append(f'{side}: invalid header')
        if side in last_stamp and stamp <= last_stamp[side]:
            errors.append(f'{side}: non-increasing timestamp')
        last_stamp[side] = stamp
    subscriptions = [node.create_subscription(CompressedImage, f'/camera/{side}/image_raw/compressed', lambda m, s=side: callback(s, m), qos_profile_sensor_data) for side in counts]
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    for side in counts: counts[side] = 0
    errors.clear()
    last_stamp.clear()
    start = time.monotonic()
    while time.monotonic() - start < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
    elapsed = time.monotonic() - start
    for side, n in counts.items():
        hz = n / elapsed
        print(f'{side}: {n} frames, {hz:.2f} Hz')
        if hz < args.min_hz: errors.append(f'{side}: insufficient frame rate')
    node.destroy_node()
    rclpy.shutdown()
    if errors:
        print('FAIL:', '; '.join(sorted(set(errors))))
        return 1
    print('PASS: both compressed topics, headers and JPEG markers')
    return 0

if __name__ == '__main__':
    raise SystemExit(main())
