"""Synthetic planar robot, no SDK and no UDP writer. Run inside the isolated container."""
import math
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Path, Odometry, OccupancyGrid
from tf2_ros import Buffer, TransformListener
from go1_mapping.synthetic_world import ranges_at


def main():
    rclpy.init()
    n = Node('synthetic_field_check')
    tf = Buffer()
    listener = TransformListener(tf, n)
    x = y = yaw = 0.
    speed = (0.,0.,0.)
    received = 0.
    previous = time.monotonic()
    seen = set()
    scan_pub = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    initial = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    client = ActionClient(n, NavigateToPose, '/navigate_to_pose')
    def velocity(m):
        nonlocal speed, received
        speed = (m.linear.x,m.linear.y,m.angular.z)
        assert all(math.isfinite(v) and abs(v)<=lim+.001 for v,lim in zip(speed,(.2,.1,.3))),speed
        received=time.monotonic()
        if any(abs(v)>.001 for v in speed):seen.add('/go1_field/stock_velocity')
    n.create_subscription(Twist,'/go1_field/stock_velocity',velocity,10)
    n.create_subscription(Twist,'/go1_field/nav_velocity',
        lambda m: seen.add('/go1_field/nav_velocity') if any(abs(v)>.001 for v in (m.linear.x,m.linear.y,m.angular.z)) else None,10)
    for topic,kind,field in [('/mapping/scan', LaserScan,'ranges'),('/odom',Odometry,'child_frame_id'),
                              ('/plan',Path,'poses'),('/amcl_pose',PoseWithCovarianceStamped,'header')]:
        n.create_subscription(kind,topic,lambda m,t=topic,k=field: seen.add(t) if getattr(m,k) else None,qos_profile_sensor_data)
    latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for topic in ['/map','/global_costmap/costmap','/local_costmap/costmap']:
        n.create_subscription(OccupancyGrid,topic,lambda m,t=topic: seen.add(t) if len(m.data)>0 else None,latched)
    def step():
        nonlocal x,y,yaw,previous
        now=time.monotonic(); dt=min(now-previous,.2);previous=now
        if now-received<.3:
            vx,vy,w=speed
            x+=(math.cos(yaw)*vx-math.sin(yaw)*vy)*dt
            y+=(math.sin(yaw)*vx+math.cos(yaw)*vy)*dt
            yaw+=w*dt
        m=LaserScan();m.header.stamp=n.get_clock().now().to_msg();m.header.frame_id='base_laser'
        m.angle_increment=math.tau/360;m.angle_max=359*m.angle_increment
        m.range_min=.03;m.range_max=12.;m.scan_time=.1;m.ranges=ranges_at(x,y,yaw)
        scan_pub.publish(m)
    n.create_timer(.1,step)
    def wait(predicate,seconds,label):
        end=time.monotonic()+seconds
        while not predicate():
            if time.monotonic()>end:raise RuntimeError('Timeout: '+label+'; received '+str(sorted(seen)))
            rclpy.spin_once(n,timeout_sec=.1)
    last_pose=0.
    def localized():
        nonlocal last_pose
        if '/amcl_pose' not in seen and time.monotonic()-last_pose>1:
            m=PoseWithCovarianceStamped();m.header.frame_id='map';m.header.stamp=n.get_clock().now().to_msg()
            m.pose.pose.orientation.w=1.;m.pose.covariance[0]=m.pose.covariance[7]=.015;m.pose.covariance[35]=.008
            initial.publish(m);last_pose=time.monotonic()
        return tf.can_transform('map','base_link',rclpy.time.Time()) and client.server_is_ready() and '/amcl_pose' in seen
    wait(localized,180,'AMCL / TF / action')
    goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=n.get_clock().now().to_msg()
    goal.pose.pose.position.x=1.;goal.pose.pose.orientation.w=1.
    # Сервер действия появляется на configure, а цели принимает только после activate: повторяем.
    for _ in range(30):
        pending=client.send_goal_async(goal);wait(pending.done,30,'goal response')
        handle=pending.result()
        if handle.accepted:break
        end=time.monotonic()+1.
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
    assert handle.accepted,'goal was rejected'
    result=handle.get_result_async();wait(result.done,180,'navigation result')
    assert result.result().status==GoalStatus.STATUS_SUCCEEDED,result.result().status
    expected={'/mapping/scan','/odom','/map','/plan','/amcl_pose','/local_costmap/costmap','/global_costmap/costmap','/go1_field/nav_velocity'}
    expected.add('/go1_field/stock_velocity')
    assert expected<=seen,expected-seen
    wait(lambda: speed==(0.,0.,0.), 4, 'zero velocity after goal')
    assert math.hypot(x-1.,y)<.5, (x,y)
    print('PASS: NavigateToPose succeeded, synthetic endpoint',x,y,'received',sorted(seen),flush=True)
    n.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
