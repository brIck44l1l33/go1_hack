#!/usr/bin/env python3
"""Синтетическая проверка задания 2 без робота: карта -> Nav2 (наш конфиг) -> mission_runner.

Имитирует: лидар (synthetic_world), «собаку», которая едет по /cmd_vel только в режиме
навигации (как go1_control с nav_enabled), и /go1_control/stats. Проверяет:
  * mission_runner ждёт режима навигации и не стартует раньше;
  * проходит точки обследования из YAML и доезжает до цели из /mission/final_goal;
  * Nav2 не просит vy и не превышает 0.3 м/с (wz ограничивает go1_control, max_wz 0.8).
Запуск (после сборки и source install/setup.bash):
    python3 tests/task2_mission.py --map /out/testmap/map.yaml
"""
import argparse
import json
import math
import os
import signal
import subprocess
import tempfile
import time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True)
    ap.add_argument('--domain', type=int, default=135)
    ap.add_argument('--log', default='/tmp/task2_mission.log')
    args = ap.parse_args()
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1')

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from geometry_msgs.msg import Twist, PoseStamped
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from go1_mapping.synthetic_world import ranges_at
    from go1_field_mission.waypoints import save

    # Точки только в изученной части синтетической карты (за диагональной стенкой — unknown).
    waypoints = [{'name': 'south_wall', 'x': 1.5, 'y': -1.2, 'yaw': 0.0, 'dwell': 1.0},
                 {'name': 'east_box', 'x': 3.6, 'y': 0.2, 'yaw': math.pi / 2}]
    final = (-2.0, -1.0, math.pi)
    wp_file = os.path.join(tempfile.mkdtemp(), 'waypoints.yaml')
    save(wp_file, waypoints)

    rclpy.init()
    n = Node('task2_mission_check')
    state = {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'cmd': (0.0, 0.0, 0.0), 'cmd_t': 0.0,
             'nav': False, 'max': [0.0, 0.0, 0.0], 'moved_before_nav': 0.0}
    statuses = []
    closest = {w['name']: math.inf for w in waypoints}
    scan_pub = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    stats_pub = n.create_publisher(String, '/go1_control/stats', 10)
    goal_pub = n.create_publisher(PoseStamped, '/mission/final_goal', 10)

    def on_cmd(m):
        state['cmd'] = (m.linear.x, m.linear.y, m.angular.z)
        state['cmd_t'] = time.monotonic()
        for i, v in enumerate(state['cmd']):
            state['max'][i] = max(state['max'][i], abs(v))
    n.create_subscription(Twist, '/cmd_vel', on_cmd, 10)
    n.create_subscription(String, '/mission/status', lambda m: statuses.append(m.data),
                          QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    prev = [time.monotonic()]

    def step():
        now = time.monotonic()
        dt = min(now - prev[0], 0.2)
        prev[0] = now
        vx, vy, wz = state['cmd']
        fresh = now - state['cmd_t'] < 0.5
        if fresh and not state['nav'] and (abs(vx) > 1e-3 or abs(wz) > 1e-3):
            state['moved_before_nav'] += dt
        if fresh and state['nav']:          # go1_control: скорости Nav2 только в режиме n
            state['x'] += (math.cos(state['yaw']) * vx - math.sin(state['yaw']) * vy) * dt
            state['y'] += (math.sin(state['yaw']) * vx + math.cos(state['yaw']) * vy) * dt
            state['yaw'] += wz * dt
        for w in waypoints:
            closest[w['name']] = min(closest[w['name']],
                                     math.hypot(state['x'] - w['x'], state['y'] - w['y']))
        m = LaserScan()
        m.header.stamp = n.get_clock().now().to_msg()
        m.header.frame_id = 'base_laser'
        m.angle_increment = math.tau / 360
        m.angle_max = 359 * m.angle_increment
        m.range_min, m.range_max, m.scan_time = 0.03, 12.0, 0.1
        m.ranges = ranges_at(state['x'], state['y'], state['yaw'])
        scan_pub.publish(m)
        stats_pub.publish(String(data=json.dumps({'nav_enabled': state['nav']})))
    n.create_timer(0.1, step)
    from geometry_msgs.msg import PoseWithCovarianceStamped
    amcl = {'x': math.nan, 'y': math.nan}
    n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: amcl.update(
        x=m.pose.pose.position.x, y=m.pose.pose.position.y),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    if os.environ.get('TASK2_TRACE'):
        n.create_timer(2.0, lambda: print(
            f"trace x={state['x']:.2f} y={state['y']:.2f} amcl=({amcl['x']:.2f},{amcl['y']:.2f}) yaw={math.degrees(state['yaw']):.0f} "
            f"cmd={tuple(round(v, 2) for v in state['cmd'])} st={statuses[-1] if statuses else ''}",
            flush=True))

    log = open(args.log, 'w')
    launch = subprocess.Popen(
        ['ros2', 'launch', 'go1_field_navigation', 'navigation.launch.py', f'map:={args.map}',
         'laser_mount:=0,0,0,0,0,0', 'initial_pose:=0,0,0', f'waypoints:={wp_file}'],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def spin(sec, until=None):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.05)
            if launch.poll() is not None:
                raise RuntimeError('launch exited; see ' + args.log)
            if until and until():
                return True
        return False

    try:
        assert spin(90, lambda: any('ready' in s for s in statuses)), 'mission_runner not ready'
        spin(15)                                   # Nav2 активируется, AMCL берёт initial_pose
        g = PoseStamped()
        g.header.frame_id = 'map'
        g.pose.position.x, g.pose.position.y = final[0], final[1]
        g.pose.orientation.z, g.pose.orientation.w = math.sin(final[2] / 2), math.cos(final[2] / 2)
        goal_pub.publish(g)
        assert spin(20, lambda: any('waiting for go1_control navigation mode' in s
                                    for s in statuses)), statuses[-5:]
        spin(3)
        assert state['moved_before_nav'] == 0.0
        state['nav'] = True                        # оператор нажал n
        ok = spin(400, lambda: any(s.startswith(('DONE', 'FAILED')) for s in statuses))
        print('\n'.join(statuses), flush=True)
        assert ok, 'mission did not finish'
        assert statuses[-1].startswith('DONE'), statuses[-1]
        assert all(d < 0.4 for d in closest.values()), closest
        err = math.hypot(state['x'] - final[0], state['y'] - final[1])
        assert err < 0.4, (state['x'], state['y'])
        assert state['max'][1] < 1e-6, 'Nav2 commanded vy'
        # vx <= desired_linear_vel 0.3; wz: разворот 0.5, на кривых RPP может больше — go1_control режет по max_wz 0.8
        assert state['max'][0] <= 0.301 and state['max'][2] <= 0.81, state['max']
        print(f"PASS: waypoints {closest}, final error {err:.2f} m, max |vx|,|vy|,|wz| = "
              f"{[round(v, 3) for v in state['max']]}", flush=True)
    finally:
        os.killpg(launch.pid, signal.SIGINT)
        try:
            launch.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
        log.close()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
