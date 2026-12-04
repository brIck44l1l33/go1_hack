import json
from pathlib import Path
import re
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor
from go1_interfaces.msg import MarkerDetections
from .accumulator import MarkerAccumulator

class Collector(Node):
    def __init__(self):
        super().__init__('marker_collector')
        def fixed(name, default):
            return self.declare_parameter(name, default,
                ParameterDescriptor(read_only=True)).value
        self.attempt = fixed('attempt_id', '')
        if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}', self.attempt):
            raise ValueError('Set a new explicit attempt_id')
        self.acc = MarkerAccumulator(fixed('confirmations', 3))
        root = Path(fixed('output_dir', ''))
        if not str(root) or str(root) == '.':
            raise ValueError('Set output_dir for this attempt')
        # Do not overwrite any prior attempt, including an empty pre-existing folder.
        root.mkdir(parents=True, exist_ok=False)
        self.output = root / 'markers.json'
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerDetections,
            '/perception/aruco/unique_ids', qos)
        self.sub = self.create_subscription(MarkerDetections,
            '/perception/aruco/detections', self.receive, 10)
        self.persist()
        self.publish()

    def persist(self):
        temp = self.output.with_suffix('.tmp')
        temp.write_text(json.dumps({'attempt_id': self.attempt,
            'unique_ids': sorted(self.acc.ids),
            'confirmations_per_camera': self.acc.confirmations}, indent=2) + '\n')
        temp.replace(self.output)

    def publish(self):
        out = MarkerDetections()
        out.header.stamp = self.get_clock().now().to_msg()
        out.camera = 'aggregate'
        out.ids = sorted(self.acc.ids)
        self.pub.publish(out)

    def receive(self, msg):
        before = set(self.acc.ids)
        try:
            self.acc.observe(msg.camera,
                msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec,
                list(msg.ids))
        except ValueError as exc:
            self.get_logger().warning(str(exc))
            return
        if before != self.acc.ids:
            self.persist()
            self.publish()

def main(args=None):
    rclpy.init(args=args)
    node = Collector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
