#!/usr/bin/env python3
"""Exclusive high-level FreeDog writer. No UDP output until explicitly armed."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool
from ucl.highCmd import highCmd
from ucl.enums import MotorModeHigh, GaitType
from ucl.unitreeConnection import unitreeConnection

PEER = ('192.168.123.161', 8082)


class StockDriver(Node):
    def __init__(self):
        super().__init__('stock_driver')
        local = self.declare_parameter('local_ip', '192.168.123.250').value
        self.transport = unitreeConnection((0, *PEER, local))
        self.transport.sock.bind((local, 0))
        self.transport.sock.setblocking(False)
        self.phase = 'idle'
        self.since = 0.
        self.last = {}
        self.speed = (0., 0., 0.)
        self.cmd = highCmd()
        self.create_service(SetBool, '/go1/walk', self.arm)
        self.create_subscription(Twist, '/go1_field/stock_velocity', self.velocity, 1)
        self.create_subscription(Odometry, '/odom', lambda m:self.note('odom', m), qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/mapping/scan', lambda m:self.note('scan', m), qos_profile_sensor_data)
        self.create_timer(.002, self.tick)

    def note(self, key, msg):
        stamp = msg.header.stamp
        age = self.get_clock().now().nanoseconds/1e9 - stamp.sec - stamp.nanosec/1e9
        if -.05 <= age <= .4:
            self.last[key] = time.monotonic()

    def velocity(self, msg):
        values = (msg.linear.x, msg.linear.y, msg.angular.z)
        if all(math.isfinite(v) and abs(v)<=lim+1e-6 for v,lim in zip(values,(.2,.1,.3))) and (
                msg.linear.z,msg.angular.x,msg.angular.y)==(0.,0.,0.):
            self.speed = values
            self.last['velocity'] = time.monotonic()
        else:
            self.last.pop('velocity',None)

    def arm(self, req, res):
        if req.data and self.phase == 'idle':
            self.last.clear()
            self.cmd = highCmd()
            self.transport.send(self.cmd.buildCmd())
            self.phase = 'stand'
            self.since = time.monotonic()
        elif not req.data and self.phase != 'idle':
            if self.phase != 'stopping':
                self.since = time.monotonic() - (2. if self.phase=='stand' else 0.)
                self.phase = 'stopping'
        res.success = True
        res.message = self.phase
        return res

    def tick(self):
        if self.phase == 'idle':
            return
        now = time.monotonic()
        for _ in range(16):
            try:
                packet, addr = self.transport.sock.recvfrom(2048)
            except BlockingIOError:
                break
            if addr[0] == PEER[0] and len(packet)==1087 and packet.startswith(b'\xfe\xef'):
                self.last['state'] = now
        if self.phase=='stand' and now-self.since>=3.:
            self.phase = 'walk' if now-self.last.get('state',-math.inf)<.4 else 'stopping'
            self.last.pop('velocity',None)
            self.since = now if self.phase=='walk' else now-2.
            self.get_logger().info(self.phase)
        if self.phase=='walk' and now-self.last.get('state',-math.inf)>.4:
            self.phase='stopping'
            self.since=now
        if self.phase=='stopping' and now-self.since>=4.:
            self.phase='idle'
            return
        walking = self.phase=='walk' or (self.phase=='stopping' and now-self.since<2.)
        self.cmd.mode = MotorModeHigh.VEL_WALK if walking else MotorModeHigh.FORCE_STAND
        self.cmd.gaitType = GaitType.TROT if walking else GaitType.IDLE
        fresh = all(now-self.last.get(k,-math.inf)<limit for k,limit in
                    [('velocity',.25),('scan',.4),('odom',.4),('state',.4)])
        vx,vy,w = self.speed if self.phase=='walk' and fresh else (0.,0.,0.)
        self.cmd.velocity=[vx,vy]
        self.cmd.yawSpeed=w
        self.transport.send(self.cmd.buildCmd())


def main():
    rclpy.init()
    driver = StockDriver()
    try:
        rclpy.spin(driver)
    finally:
        driver.transport.sock.close()
        driver.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
