import math
import time
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import Twist
from .gate import CommandGate

class GateNode(Node):
    def __init__(self):
        super().__init__('command_gate')
        def fixed(name, value):
            return self.declare_parameter(name, value,
                ParameterDescriptor(read_only=True)).value
        self.gate = CommandGate(fixed('source', 'disabled'),
                                fixed('timeout_s', 0.25),
                                fixed('max_x', 0.6), fixed('max_yaw', 0.6))
        self.pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.subs = []
        for source, topic in [('manual', '/control/manual_cmd_vel'),
                              ('navigation', '/control/nav_cmd_vel')]:
            self.subs.append(self.create_subscription(Twist, topic,
                lambda msg, s=source: self.receive(s, msg), 1))
        self.create_timer(0.02, self.tick)
        self.get_logger().info('Command source: ' + self.gate.source)

    def receive(self, source, msg):
        if source != self.gate.source:
            return
        unsupported = (msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y)
        if any(not math.isfinite(v) or abs(v) > 1e-9 for v in unsupported):
            self.gate.invalidate()
            return
        self.gate.accept(source, msg.linear.x, msg.angular.z, time.monotonic())

    def tick(self):
        value = self.gate.output(time.monotonic())
        msg = Twist()
        msg.linear.x, msg.angular.z = value.x, value.yaw
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = GateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Best effort software zero; driver MUST enforce its own watchdog.
        if rclpy.ok():
            node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
