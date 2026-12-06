#!/usr/bin/env python3
"""REAL ROS integration test. Run after building/sourcing install/setup.bash.
Uses synthetic scans, actual RF2O/SLAM and actual map export. No hardware needed.
"""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--domain', type=int, default=134)
    p.add_argument('--output', required=True, help='NEW test output directory')
    args = p.parse_args()
    if args.domain == 34 or not 0 <= args.domain <= 200:
        p.error('Choose an unused domain 0..200 other than working domain 34')
    output = Path(args.output).expanduser().absolute()
    if output.exists():
        p.error('Output directory must not exist')
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from nav_msgs.msg import Odometry, OccupancyGrid
    from std_msgs.msg import String
    rclpy.init()
    node = Node('mapping_integration_check')
    odom, maps, states = [], [], []
    node.create_subscription(Odometry, '/odom_lidar', odom.append, 10)
    node.create_subscription(OccupancyGrid, '/map', maps.append, QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(String, '/mapping/status', lambda m: states.append(m.data),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    processes = []
    log_path = output.parent / (output.name + '.log')
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log = log_path.open('w')
    def start(command):
        child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                 start_new_session=True)
        processes.append(child)
        return child
    def pump(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if any(child.poll() is not None for child in processes):
                raise RuntimeError('Child exited; inspect ' + str(log_path))
    try:
        start(['ros2', 'launch', 'go1_mapping', 'mapping.launch.py', 'use_lidar:=false'])
        pump(3.)
        source = start(['ros2', 'run', 'go1_mapping', 'synthetic_scan'])
        pump(80.)
        assert len(odom) > 100, 'Missing odometry stream'
        assert len(maps) > 2, 'Missing map updates'
        assert not any(s.startswith('HALTED') for s in states), states
        points = [(m.pose.pose.position.x, m.pose.pose.position.y) for m in odom]
        assert all(math.isfinite(x) and math.isfinite(y) for x,y in points)
        assert max(x for x,y in points)-min(x for x,y in points) > .6, 'Odometry is stationary'
        assert math.hypot(*points[-1]) < .5, 'Excessive closed-path drift'
        grid = maps[-1]
        assert grid.info.width > 50 and grid.info.height > 50, 'Map too small'
        assert sum(v >= 65 for v in grid.data) > 50, 'No walls'
        assert sum(0 <= v <= 25 for v in grid.data) > 1000, 'No free space'
        subprocess.run(['ros2', 'run', 'go1_mapping', 'save_map', '--output', str(output)],
                       check=True, timeout=30)
        assert (output/'map.pgm').stat().st_size > 1000
        # Stop scans and verify latched interruption while SLAM stays alive for saving.
        os.killpg(source.pid, signal.SIGINT)
        source.wait(timeout=10)
        processes.remove(source)
        pump(3.)
        assert any(s.startswith('HALTED') for s in states), 'Scan loss was not detected'
        print('PASS: moving scans -> odometry -> map -> PGM/YAML; gap detected')
        print('SYNTHETIC TEST ONLY: ' + str(output))
    finally:
        for child in reversed(processes):
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
        log.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
