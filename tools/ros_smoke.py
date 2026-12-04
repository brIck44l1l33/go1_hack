#!/usr/bin/env python3
"""CI integration: launch the zero-only dev profile and observe a real Twist."""
import signal
import subprocess
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

def main():
    process = subprocess.Popen(['ros2', 'launch', 'go1_bringup', 'dev.launch.py'])
    rclpy.init()
    node = Node('go1_ci_observer')
    received = []
    subscription = node.create_subscription(Twist, '/cmd_vel', received.append, 1)
    try:
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and not received:
            if process.poll() is not None:
                raise RuntimeError('Dev launch exited unexpectedly')
            rclpy.spin_once(node, timeout_sec=0.2)
        if not received:
            raise RuntimeError('No /cmd_vel received from dev profile')
        for msg in received:
            if any(v != 0.0 for v in [msg.linear.x, msg.linear.y, msg.linear.z,
                                      msg.angular.x, msg.angular.y, msg.angular.z]):
                raise RuntimeError('Dev profile unexpectedly emitted nonzero velocity')
        print('ROS smoke passed: real zero Twist received from dev launch')
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()

if __name__ == '__main__':
    main()
