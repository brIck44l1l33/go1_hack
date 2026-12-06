"""Точки обследования полигона (задание 2): файл YAML и инструмент записи.

Формат файла (кадр map, углы в радианах):

    frame_id: map
    waypoints:
      - {name: wall_1, x: 1.20, y: -0.40, yaw: 1.571, dwell: 3.0}
      - {name: wall_2, x: 2.10, y: 0.80, yaw: 0.0}

dwell — сколько секунд стоять в точке, чтобы боковые камеры успели подтвердить метку
(без dwell берётся default_dwell узла mission_runner).

Инструмент (в контейнере навигации, при запущенной навигации):

    ros2 run go1_field_mission waypoint_tool add    --file /maps/maze_01/waypoints.yaml --name wall_1
        текущая поза робота из /amcl_pose (подвести собаку телеуправлением и поставить боком к стене)
    ros2 run go1_field_mission waypoint_tool listen --file /maps/maze_01/waypoints.yaml
        каждая стрелка инструмента RViz «Waypoint» (топик /mission/waypoint) добавляет точку
    ros2 run go1_field_mission waypoint_tool list   --file ...
    ros2 run go1_field_mission waypoint_tool pop    --file ...     удалить последнюю
"""
import argparse
import math
import os
import sys
import tempfile

import yaml


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def load(path):
    """Список точек [{name, x, y, yaw, dwell?}]; пустой список, если файла нет или путь пуст."""
    if not path or not os.path.isfile(path):
        return []
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    frame = data.get('frame_id', 'map')
    if frame != 'map':
        raise ValueError(f'{path}: frame_id must be map, got {frame!r}')
    points = []
    for i, w in enumerate(data.get('waypoints') or []):
        try:
            p = {'name': str(w.get('name', f'wp{i + 1}')), 'x': float(w['x']),
                 'y': float(w['y']), 'yaw': float(w.get('yaw', 0.0))}
            if 'dwell' in w:
                p['dwell'] = float(w['dwell'])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f'{path}: waypoint #{i + 1} is invalid: {exc}') from exc
        values = [p['x'], p['y'], p['yaw']] + ([p['dwell']] if 'dwell' in p else [])
        if not all(math.isfinite(v) for v in values):
            raise ValueError(f'{path}: waypoint #{i + 1} has non-finite numbers')
        points.append(p)
    return points


def save(path, points):
    """Атомарная запись, чтобы обрыв не оставил полфайла."""
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    body = {'frame_id': 'map', 'waypoints': [
        {k: (round(v, 3) if isinstance(v, float) else v) for k, v in p.items()} for p in points]}
    fd, tmp = tempfile.mkstemp(dir=os.path.dirname(os.path.abspath(path)), suffix='.tmp')
    with os.fdopen(fd, 'w') as f:
        f.write('# Точки обследования (кадр map, yaw в радианах). Порядок = порядок обхода.\n')
        yaml.safe_dump(body, f, sort_keys=False, allow_unicode=True, default_flow_style=None)
    os.replace(tmp, path)


def describe(points):
    if not points:
        return '  (точек нет)'
    return '\n'.join(
        f"  {i + 1:2d}. {p['name']:<12} x={p['x']:7.2f} y={p['y']:7.2f} "
        f"yaw={math.degrees(p['yaw']):6.1f}°" + (f" dwell={p['dwell']:.1f}s" if 'dwell' in p else '')
        for i, p in enumerate(points))


def _append(args, x, y, yaw, name=None):
    points = load(args.file)
    p = {'name': name or args.name or f'wp{len(points) + 1}', 'x': x, 'y': y, 'yaw': yaw}
    if args.dwell is not None:
        p['dwell'] = args.dwell
    points.append(p)
    save(args.file, points)
    print(f"+ {p['name']}: x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.1f}°  (всего {len(points)})",
          flush=True)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('command', choices=['add', 'listen', 'list', 'pop', 'clear'])
    ap.add_argument('--file', required=True)
    ap.add_argument('--name')
    ap.add_argument('--dwell', type=float)
    ap.add_argument('--topic', default='/mission/waypoint')
    ap.add_argument('--timeout', type=float, default=5.0)
    args = ap.parse_args(argv if argv is not None else sys.argv[1:])

    if args.command == 'list':
        print(describe(load(args.file)))
        return 0
    if args.command == 'pop':
        points = load(args.file)
        if points:
            gone = points.pop()
            save(args.file, points)
            print(f"- {gone['name']}")
        print(describe(points))
        return 0
    if args.command == 'clear':
        save(args.file, [])
        print('очищено')
        return 0

    import rclpy
    import rclpy.executors
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped

    rclpy.init()
    node = rclpy.create_node('waypoint_tool')
    try:
        if args.command == 'add':
            got = []
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
            node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                     lambda m: got.append(m), qos)
            end = node.get_clock().now().nanoseconds + int(args.timeout * 1e9)
            while not got and node.get_clock().now().nanoseconds < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            if not got:
                print('нет /amcl_pose: запущена ли навигация и задана ли начальная поза?',
                      file=sys.stderr)
                return 1
            pose = got[-1].pose.pose
            _append(args, pose.position.x, pose.position.y, yaw_from_quat(pose.orientation))
            return 0

        def on_pose(m):
            if m.header.frame_id not in ('', 'map'):
                print(f'пропуск: кадр {m.header.frame_id}, нужен map', file=sys.stderr)
                return
            _append(args, m.pose.position.x, m.pose.position.y, yaw_from_quat(m.pose.orientation))

        node.create_subscription(PoseStamped, args.topic, on_pose, 10)
        print(f'Слушаю {args.topic}: ставьте стрелки инструментом «Waypoint» в RViz. Ctrl+C — выход.',
              flush=True)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        print(describe(load(args.file)))
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
