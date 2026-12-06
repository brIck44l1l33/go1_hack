import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from .scan_math import normalize, StreamGuard


class ScanAdapter(Node):
    def __init__(self):
        super().__init__('mapping_scan_adapter')
        self.frame = self.declare_parameter('laser_frame', 'base_laser').value
        timeout = float(self.declare_parameter('scan_timeout', 1.5).value)
        # true (картография): после разрыва поток защёлкивается, SLAM нельзя продолжать.
        # false (навигация): разрыв -> предупреждение и продолжение; AMCL и карты стоимости
        # не должны остаться без лидара посреди попытки.
        self.latch = bool(self.declare_parameter('latch_on_fault', True).value)
        self.timeout = timeout
        self.min_valid = int(self.declare_parameter('min_valid_returns', 30).value)
        if self.min_valid < 10:
            raise ValueError('min_valid_returns must be >= 10')
        self.guard = StreamGuard(timeout)
        self.pub = self.create_publisher(LaserScan, '/mapping/scan', 5)
        self.status = self.create_publisher(String, '/mapping/status', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.sub = self.create_subscription(LaserScan, '/scan', self.callback,
                                            qos_profile_sensor_data)
        self.timer = self.create_timer(0.25, self.check)
        self.reported_fault = ''
        self.announce('WAITING: waiting for /scan')

    def announce(self, text):
        self.status.publish(String(data=text))
        self.get_logger().info(text)

    def recover(self, fault):
        self.get_logger().warning(fault + '; navigation mode: stream restarted',
                                  throttle_duration_sec=2.0)
        self.status.publish(String(data='RECOVERED: ' + fault))
        self.guard = StreamGuard(self.timeout)

    def check(self):
        fault = self.guard.check_timeout(time.monotonic())
        if fault and not self.latch:
            self.recover(fault)
            return
        if fault and fault != self.reported_fault:
            self.reported_fault = fault
            self.status.publish(String(data='HALTED: ' + fault))
            self.get_logger().error(fault + '; stream latched. Save /map, then restart mapping.')

    def callback(self, msg):
        if self.guard.fault and not self.latch:
            self.recover(self.guard.fault)
        if self.guard.fault:
            return
        if msg.header.frame_id != self.frame:
            self.guard.fault = 'Unexpected laser frame: ' + msg.header.frame_id
            self.check()
            return
        try:
            ranges, levels, lo, hi, step = normalize(
                msg.ranges, msg.intensities, msg.angle_min, msg.angle_max,
                msg.angle_increment, msg.range_min, msg.range_max, self.min_valid)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=5.0)
            return
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        geometry = (msg.header.frame_id, len(msg.ranges), msg.angle_min,
                    msg.angle_max, msg.angle_increment, msg.range_min, msg.range_max)
        first = self.guard.last_stamp is None
        if not self.guard.accept(stamp, time.monotonic(), geometry):
            if not self.latch:
                self.recover(self.guard.fault)   # этот скан отбрасываем, следующий — новый старт
            else:
                self.check()
            return
        result = LaserScan()
        result.header = msg.header
        result.angle_min, result.angle_max, result.angle_increment = lo, hi, step
        result.range_min, result.range_max = msg.range_min, msg.range_max
        result.scan_time = msg.scan_time
        result.time_increment = 0.0  # Reordered bins have no per-ray acquisition time.
        result.ranges, result.intensities = ranges, levels
        self.pub.publish(result)
        if first:
            self.announce('STREAMING: scans accepted; check /odom_lidar and /map separately')


def main(args=None):
    rclpy.init(args=args)
    node = ScanAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
