"""Исполнитель задания 2: одна цель из RViz -> обход точек обследования -> финальная поза.

Порядок (ТЗ п. 4.2): судья видит, как оператор ставит конечную позу инструментом RViz
«2D Goal Pose», который в нашем RViz публикует /mission/final_goal (а не /goal_pose, чтобы
bt_navigator не поехал сразу к финишу). Узел защёлкивает первую цель, остальные
игнорирует до конца попытки, затем:
  1. ждёт, пока go1_control перейдёт в режим навигации (телеуправление, клавиша n),
     если require_nav_mode=true — иначе Nav2 «ехал» бы, а собака стояла;
  2. по очереди отправляет NavigateToPose на точки из waypoints_file (поза боком к стене,
     чтобы метка попала в боковую камеру), в каждой стоит dwell секунд;
     точку, до которой не доехал за waypoint_timeout или которую Nav2 отклонил, пропускает;
  3. едет на финальную позу (до final_attempts попыток).
Статус: /mission/status (std_msgs/String, latched), точки для RViz: /mission/waypoints
(PoseArray, latched). Прервать: ros2 service call /mission_runner/abort std_srvs/srv/Trigger;
новая тренировочная попытка без перезапуска: ... /mission_runner/reset std_srvs/srv/Trigger.
"""
import json
import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .waypoints import load

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


def quat_from_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class Aborted(Exception):
    pass


class MissionRunner(Node):
    def __init__(self):
        super().__init__('mission_runner')
        p = self.declare_parameter
        self.waypoints_file = p('waypoints_file', '').value
        self.goal_topic = p('goal_topic', '/mission/final_goal').value
        self.stats_topic = p('stats_topic', '/go1_control/stats').value
        self.require_nav_mode = p('require_nav_mode', True).value
        self.default_dwell = float(p('default_dwell', 2.0).value)
        self.waypoint_timeout = float(p('waypoint_timeout', 120.0).value)
        self.final_timeout = float(p('final_timeout', 300.0).value)
        self.final_attempts = int(p('final_attempts', 3).value)
        self.server_wait = float(p('server_wait', 60.0).value)

        self.status_pub = self.create_publisher(String, '/mission/status', LATCHED)
        self.points_pub = self.create_publisher(PoseArray, '/mission/waypoints', LATCHED)
        self.create_subscription(PoseStamped, self.goal_topic, self.on_goal, 10)
        self.create_subscription(String, self.stats_topic, self.on_stats, 10)
        self.create_service(Trigger, '~/abort', self.on_abort)
        self.create_service(Trigger, '~/reset', self.on_reset)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.lock = threading.Lock()
        self.final_goal = None
        self.nav_mode = False
        self.nav_mode_seen = 0.0
        self.abort = threading.Event()
        self.active_handle = None
        self.worker = None

        try:
            points = load(self.waypoints_file)
        except ValueError as exc:
            self.get_logger().error(str(exc))
            points = []
        self.publish_points(points)
        self.status(f'ready: {len(points)} survey waypoints from '
                    f'{self.waypoints_file or "(none)"}; waiting for goal on {self.goal_topic}')

    # ---------- входы ----------
    def on_stats(self, msg):
        try:
            nav = bool(json.loads(msg.data).get('nav_enabled', False))
        except (ValueError, AttributeError):
            return
        with self.lock:
            self.nav_mode = nav
            self.nav_mode_seen = time.monotonic()

    def on_goal(self, msg):
        with self.lock:
            if self.final_goal is not None:
                self.get_logger().warn('goal ignored: mission already latched (one goal per attempt)')
                return
            if msg.header.frame_id not in ('', 'map'):
                self.get_logger().warn(f'goal frame {msg.header.frame_id!r}; expected map')
            if not msg.header.frame_id:
                msg.header.frame_id = 'map'
            self.final_goal = msg
        g = msg.pose
        self.status(f'goal latched: x={g.position.x:.2f} y={g.position.y:.2f}')
        self.worker = threading.Thread(target=self.run_safe, daemon=True)
        self.worker.start()

    def on_abort(self, _req, res):
        self.abort.set()
        handle = self.active_handle
        if handle is not None:
            handle.cancel_goal_async()
        res.success = True
        res.message = 'mission abort requested'
        self.status('abort requested')
        return res

    def on_reset(self, _req, res):
        # Новая тренировочная попытка без перезапуска навигации.
        if self.worker is not None and self.worker.is_alive():
            res.success = False
            res.message = 'mission is running: abort first'
            return res
        with self.lock:
            self.final_goal = None
        self.abort.clear()
        res.success = True
        res.message = 'ready for a new goal'
        self.status('reset: waiting for goal on ' + self.goal_topic)
        return res

    # ---------- вывод ----------
    def status(self, text):
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def publish_points(self, points):
        arr = PoseArray()
        arr.header.frame_id = 'map'
        arr.header.stamp = self.get_clock().now().to_msg()
        for w in points:
            pose = Pose()
            pose.position.x, pose.position.y = w['x'], w['y']
            q = quat_from_yaw(w['yaw'])
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
            arr.poses.append(pose)
        self.points_pub.publish(arr)

    # ---------- миссия ----------
    def wait(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.abort.is_set():
                raise Aborted()
            if predicate():
                return True
            time.sleep(0.05)
        return predicate()

    def nav_mode_ok(self):
        with self.lock:
            return self.nav_mode and time.monotonic() - self.nav_mode_seen < 2.0

    def go(self, pose_stamped, label, timeout):
        """True — Nav2 сообщил SUCCEEDED; False — отклонено/неудача/таймаут (цель отменена)."""
        goal = NavigateToPose.Goal()
        goal.pose = pose_stamped
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        fut = self.nav.send_goal_async(goal)
        if not self.wait(fut.done, 10.0) or fut.result() is None or not fut.result().accepted:
            self.status(f'{label}: goal rejected by Nav2')
            return False
        handle = fut.result()
        self.active_handle = handle
        res = handle.get_result_async()
        try:
            finished = self.wait(res.done, timeout)
        except Aborted:
            handle.cancel_goal_async()
            raise
        finally:
            self.active_handle = None
        if not finished:
            handle.cancel_goal_async()
            self.wait(res.done, 5.0)
            self.status(f'{label}: timeout {timeout:.0f}s, cancelled')
            return False
        code = res.result().status
        if code == GoalStatus.STATUS_SUCCEEDED:
            return True
        names = {GoalStatus.STATUS_ABORTED: 'aborted', GoalStatus.STATUS_CANCELED: 'canceled'}
        self.status(f'{label}: Nav2 {names.get(code, code)}')
        return False

    def pose_of(self, w):
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.pose.position.x, ps.pose.position.y = w['x'], w['y']
        q = quat_from_yaw(w['yaw'])
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
        return ps

    def run_safe(self):
        try:
            self.run()
        except Aborted:
            self.status('mission aborted')
        except Exception as exc:  # noqa: BLE001 — сообщаем любую ошибку, а не молча умираем
            self.status(f'mission error: {exc!r}')

    def run(self):
        try:
            points = load(self.waypoints_file)
        except ValueError as exc:
            self.status(f'waypoints not loaded ({exc}); going straight to the final goal')
            points = []
        self.publish_points(points)

        self.status('waiting for Nav2 action server /navigate_to_pose')
        if not self.wait(lambda: self.nav.wait_for_server(timeout_sec=0.0), self.server_wait):
            self.status('Nav2 action server not available: mission stopped')
            return
        if self.require_nav_mode and not self.nav_mode_ok():
            self.status('waiting for go1_control navigation mode (teleop key n)')
            self.wait(self.nav_mode_ok, float('inf'))
        self.status(f'start: {len(points)} survey waypoints, then final goal')

        visited = 0
        for i, w in enumerate(points):
            label = f"waypoint {i + 1}/{len(points)} {w['name']}"
            self.status(f'{label}: going')
            if self.go(self.pose_of(w), label, self.waypoint_timeout):
                visited += 1
                dwell = w.get('dwell', self.default_dwell)
                self.status(f'{label}: reached, looking {dwell:.1f}s')
                self.wait(lambda: False, dwell)
            else:
                self.status(f'{label}: skipped')

        goal = self.final_goal
        for attempt in range(1, self.final_attempts + 1):
            label = f'final goal (attempt {attempt}/{self.final_attempts})'
            self.status(f'{label}: going')
            if self.go(goal, label, self.final_timeout):
                self.status(f'DONE: final goal reached; survey {visited}/{len(points)} waypoints')
                return
        self.status(f'FAILED: final goal not reached; survey {visited}/{len(points)} waypoints')


def main(args=None):
    rclpy.init(args=args)
    node = MissionRunner()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.abort.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
