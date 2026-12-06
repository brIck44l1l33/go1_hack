#!/usr/bin/env python3
"""Проверка датчиков и связи go1_control перед ходьбой. Собака лежит на полу, ничего не двигается.

Запуск рядом с работающим узлом go1_control (тот же ROS_DOMAIN_ID):
    ros2 run go1_control go1_sensor_check.py              # проверка (узел с любым enable_motion)
    ros2 run go1_control go1_sensor_check.py --watch      # + живая таблица суставов и IMU
    ros2 run go1_control go1_sensor_check.py --dry-run    # + сухой прогон (узел с enable_motion=false)

Проверяется:
  1. узел найден, PowerProtect не срабатывал, узел в покое;
  2. /joint_states и /imu/data идут 40-50 Гц, суставы в пределах, углы «живые»,
     гравитация вниз, акселерометр ~9.8, гироскоп спокоен;
  3. (--dry-run) start -> стойка -> политика 50 Гц -> stop, цели плавные; моторам ничего
     не отправляется.
--watch: таблица q / dq / tau по суставам и IMU 5 Гц - пошевелите лапу рукой и посмотрите,
что меняется именно нужный сустав. Отчёт: ~/go1_sensor_check_<время>.json.
"""

import argparse
import json
import math
import os
import sys
import threading
import time
from collections import deque

import rclpy
from rclpy.signals import SignalHandlerOptions
import yaml
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Int16MultiArray, String
from std_srvs.srv import Trigger

SDK = ['FR_hip', 'FR_thigh', 'FR_calf', 'FL_hip', 'FL_thigh', 'FL_calf',
       'RR_hip', 'RR_thigh', 'RR_calf', 'RL_hip', 'RL_thigh', 'RL_calf']
STEP_LIMIT = math.radians(5.0) + 1e-4  # ограничитель шага цели за такт политики

GREEN, RED, YELLOW, BOLD, END = '\033[32m', '\033[31m', '\033[33m', '\033[1m', '\033[0m'


class Checks:
    def __init__(self):
        self.items = []

    def add(self, name, ok, detail='', warn=False):
        status = 'PASS' if ok else ('WARN' if warn else 'FAIL')
        color = GREEN if ok else (YELLOW if warn else RED)
        print(f'  [{color}{status}{END}] {name}' + (f': {detail}' if detail else ''), flush=True)
        self.items.append({'check': name, 'status': status, 'detail': detail})
        return ok

    @property
    def failed(self):
        return [c for c in self.items if c['status'] == 'FAIL']


class Probe(Node):
    def __init__(self, ns):
        super().__init__('go1_sensor_check')
        self.ns = ns
        self.lock = threading.Lock()
        self.joints = deque(maxlen=5000)   # (t, q[12], dq[12], tau[12])
        self.targets = deque(maxlen=5000)  # (t, q[12], kp[12], kd[12])
        self.imu = deque(maxlen=5000)      # (t, quat wxyz, gyro, acc)
        self.phase = None
        self.phase_log = []                # (t, phase)
        self.stats = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 50)
        self.create_subscription(JointState, f'{ns}/target', self.on_target, 50)
        self.create_subscription(Imu, 'imu/data', self.on_imu, 50)
        self.create_subscription(Int16MultiArray, f'{ns}/foot_force', self.on_foot, 10)
        self.foot = None
        self.create_subscription(String, f'{ns}/phase', self.on_phase, latched)
        self.create_subscription(String, f'{ns}/stats', self.on_stats, 10)
        self.cmd_pub = self.create_publisher(Twist, '/teleop/cmd_vel', 10)
        self.start_cli = self.create_client(Trigger, f'{ns}/start')
        self.stop_cli = self.create_client(Trigger, f'{ns}/stop')
        self.set_cli = self.create_client(SetParameters, f'{ns}/set_parameters')
        self.get_cli = self.create_client(GetParameters, f'{ns}/get_parameters')

    # --- подписки
    def on_joints(self, m):
        order = [m.name.index(f'{j}_joint') if f'{j}_joint' in m.name else i
                 for i, j in enumerate(SDK)]
        with self.lock:
            self.joints.append((time.monotonic(), [m.position[i] for i in order],
                                [m.velocity[i] for i in order],
                                [m.effort[i] for i in order] if m.effort else [0.0] * 12))

    def on_target(self, m):
        stamp = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec  # время публикации в узле
        with self.lock:
            self.targets.append((time.monotonic(), list(m.position), list(m.velocity),
                                 list(m.effort), stamp))

    def on_imu(self, m):
        o, g, a = m.orientation, m.angular_velocity, m.linear_acceleration
        with self.lock:
            self.imu.append((time.monotonic(), (o.w, o.x, o.y, o.z), (g.x, g.y, g.z),
                             (a.x, a.y, a.z)))

    def on_foot(self, m):
        self.foot = list(m.data)

    def on_phase(self, m):
        with self.lock:
            self.phase = m.data
            self.phase_log.append((time.monotonic(), m.data))

    def on_stats(self, m):
        try:
            self.stats = json.loads(m.data)
        except ValueError:
            pass

    # --- вызовы
    def call(self, cli, req, timeout=3.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'сервис {cli.srv_name} недоступен')
        fut = cli.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done():
            if time.monotonic() > end:
                raise RuntimeError(f'тайм-аут {cli.srv_name}')
            time.sleep(0.01)
        return fut.result()

    def start(self):
        return self.call(self.start_cli, Trigger.Request())

    def stop(self):
        return self.call(self.stop_cli, Trigger.Request())

    def set_bool(self, name, value):
        p = Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_BOOL,
                                                      bool_value=value))
        res = self.call(self.set_cli, SetParameters.Request(parameters=[p]))
        if not res.results[0].successful:
            raise RuntimeError(f'не удалось задать {name}: {res.results[0].reason}')

    def get_param(self, name):
        res = self.call(self.get_cli, GetParameters.Request(names=[name]))
        v = res.values[0]
        return {ParameterType.PARAMETER_BOOL: v.bool_value,
                ParameterType.PARAMETER_DOUBLE: v.double_value,
                ParameterType.PARAMETER_INTEGER: v.integer_value,
                ParameterType.PARAMETER_STRING: v.string_value}.get(v.type)

    def send(self, vx, vy, wz):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz)
        self.cmd_pub.publish(t)

    def window(self, buf, t0, t1=None):
        with self.lock:
            return [s for s in buf if s[0] >= t0 and (t1 is None or s[0] <= t1)]


def projected_gravity(q):
    w, x, y, z = q
    return (-2 * (x * z - w * y), -2 * (y * z + w * x), -(1 - 2 * (x * x + y * y)))


def ask(prompt, auto):
    if auto:
        print(f'{prompt} [--yes]')
        return True
    try:
        return input(f'{BOLD}{prompt}{END} [Enter - да, n - нет] ').strip().lower() not in ('n', 'н', 'no')
    except EOFError:
        return False


def load_deploy(path):
    with open(path) as f:
        d = yaml.safe_load(f)
    ids = d['joint_ids_map']
    default = [0.0] * 12
    for i, sdk in enumerate(ids):
        default[sdk] = d['default_joint_pos'][i]
    act = d['actions']['JointPositionAction']
    return default, act['min_target'], act['max_target'], d['stiffness'], d['damping']


def wait_phase(probe, want, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if probe.phase == want:
            return True
        time.sleep(0.01)
    return False


def drive(probe, segments, rate=20.0):
    """Публикует /teleop/cmd_vel по отрезкам [(сек, vx, vy, wz, подпись)]."""
    marks = []
    for T, vx, vy, wz, label in segments:
        print(f'      {label}: vx={vx:.2f} wz={wz:.2f}, {T:.0f} с', flush=True)
        t0 = time.monotonic()
        marks.append((t0, label, (vx, vy, wz)))
        while time.monotonic() - t0 < T:
            probe.send(vx, vy, wz)
            time.sleep(1.0 / rate)
    probe.send(0, 0, 0)
    return marks


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--node', default='/go1_control')
    ap.add_argument('--deploy', default='', help='deploy.yaml (по умолчанию - параметр узла)')
    ap.add_argument('--dry-run', action='store_true',
                    help='сухой прогон start/stop (узел должен быть с enable_motion=false)')
    ap.add_argument('--watch', action='store_true', help='после проверки - живая таблица датчиков')
    ap.add_argument('--yes', action='store_true', help='не спрашивать подтверждение сухого прогона')
    a = ap.parse_args()

    # Ctrl+C обрабатываем сами: сначала команда 0 / stop, потом закрытие ROS
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    probe = Probe(a.node)
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(probe)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()
    c = Checks()
    report = {'time': time.strftime('%Y-%m-%d %H:%M:%S')}
    moved = False
    live = False
    try:
        # ---------------------------------------------------------------- 1. узел
        print(f'\n{BOLD}1. Узел {a.node}{END}')
        end = time.monotonic() + 5.0
        while probe.stats is None and time.monotonic() < end:
            time.sleep(0.05)
        if not c.add('узел публикует ~/stats', probe.stats is not None,
                     '' if probe.stats is not None else 'запущен ли go1_control? тот же ROS_DOMAIN_ID?'):
            raise SystemExit(1)
        st = probe.stats
        report['node_stats_start'] = st
        live = bool(st['enable_motion'])
        print(f"      enable_motion={live}" + (' (моторы включены: тест ничего не двигает)' if live else ' (сухой прогон)'))
        c.add('PowerProtect не срабатывал', not st['tripped'])
        c.add('узел в покое (idle/damping)', st['phase'] in ('idle', 'damping'), st['phase'], warn=True)
        deploy = a.deploy or probe.get_param('deploy_config')
        default, qmin, qmax, kp_dep, kd_dep = load_deploy(deploy)
        report['deploy'] = deploy
        print(f'      deploy.yaml: {deploy}')

        # ---------------------------------------------------------------- 2. телеметрия
        print(f'\n{BOLD}2. Телеметрия (3 с){END}')
        t0 = time.monotonic()
        time.sleep(3.0)
        js, imu = probe.window(probe.joints, t0), probe.window(probe.imu, t0)
        rate_j, rate_i = len(js) / 3.0, len(imu) / 3.0
        c.add('/joint_states идёт', rate_j > 30, f'{rate_j:.0f} Гц (ожидается 40-50)')
        c.add('/imu/data идёт', rate_i > 30, f'{rate_i:.0f} Гц')
        if not js or not imu:
            raise SystemExit(1)
        q = js[-1][1]
        out = [f'{SDK[i]}={q[i]:.2f}' for i in range(12) if not qmin[i] - 0.05 <= q[i] <= qmax[i] + 0.05]
        c.add('суставы в пределах T2', not out, ', '.join(out) or 'все')
        frozen = [SDK[i] for i in range(12) if max(s[1][i] for s in js) == min(s[1][i] for s in js)]
        c.add('углы суставов «живые» (меняются хоть немного)', len(frozen) < 12,
              'все замерли: телеметрия не обновляется?' if len(frozen) == 12 else '', warn=True)
        quat, gyro, acc = imu[-1][1], imu[-1][2], imu[-1][3]
        g = projected_gravity(quat)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, -g[2]))))
        c.add('гравитация направлена вниз (наклон корпуса < 20°)', tilt < 20,
              f'наклон {tilt:.1f}°, g_proj=({g[0]:+.2f},{g[1]:+.2f},{g[2]:+.2f})')
        an = math.sqrt(sum(v * v for v in acc))
        c.add('акселерометр ~9.8 м/с²', 8.0 < an < 11.5, f'{an:.2f}', warn=True)
        gn = max(abs(v) for v in gyro)
        c.add('гироскоп спокоен (< 0.3 рад/с)', gn < 0.3, f'{gn:.3f} рад/с', warn=True)
        report['initial_q'] = q

        if a.dry_run and live:
            print(f'\n{YELLOW}3. Сухой прогон пропущен: узел запущен с enable_motion=true{END}')
        elif a.dry_run:
            # ------------------------------------------------------------ 3. сухой прогон
            print(f'\n{BOLD}3. Сухой прогон: start -> стойка -> политика -> stop (ничего не отправляется){END}')
            if not ask('Запустить сухой прогон?', a.yes):
                raise SystemExit(0)
            t0 = time.monotonic()
            probe.start()
            moved = True
            ok = wait_phase(probe, 'standing', 1.0)
            c.add('фаза standing после start', ok, probe.phase or '-')
            stand = probe.get_param('stand_duration') + probe.get_param('settle_duration')
            ok = wait_phase(probe, 'policy', stand + 1.5)
            c.add('фаза policy после подъёма', ok, f'через {time.monotonic() - t0:.1f} с')
            drive(probe, [(2, 0.0, 0, 0.0, 'стоять'), (2, 0.3, 0, 0.0, 'вперёд'),
                          (2, 0.0, 0, 0.5, 'разворот')])
            tg = probe.window(probe.targets, t0)
            # цель обновляется 50 Гц, публикуется ~50 Гц без синхронизации: между двумя
            # публикациями через dt могло пройти до floor(dt / 20 мс) + 1 тактов политики
            jumps = [max(abs(b[1][i] - a_[1][i]) for i in range(12)) /
                     (math.floor((b[4] - a_[4] + 0.003) / 0.02) + 1) for a_, b in zip(tg, tg[1:])]
            c.add('цели меняются плавно (≤ 5° за такт 20 мс)', bool(jumps) and max(jumps) <= STEP_LIMIT,
                  f'макс. {math.degrees(max(jumps or [0])):.2f}° за такт')
            first = tg[0][1] if tg else None
            report['dry_first_target'] = first
            st0 = probe.stats
            time.sleep(1.0)
            st1 = probe.stats
            rate = (st1['inferences'] - st0['inferences']) / 1.0
            c.add('политика считает ~50 Гц', 40 <= rate <= 60, f'{rate:.0f} Гц')
            print(f'      (отказы по моменту в сухом прогоне нормальны: суставы не двигаются; '
                  f"torque_rejects={st1['torque_rejects']})")
            t1 = time.monotonic()
            probe.stop()
            ok = wait_phase(probe, 'damping', 0.5)
            c.add('stop -> damping', ok, f'{(time.monotonic() - t1) * 1e3:.0f} мс')
            moved = False

        if a.watch:
            # --------------------------------------------------------------- живой просмотр
            print(f'\n{BOLD}Живые показания (Ctrl+C - выход). Пошевелите лапу рукой (собака в покое) '
                  f'или наклоните корпус - смотрите, какой сустав / ось меняется.{END}')
            time.sleep(1.0)
            q0 = probe.window(probe.joints, time.monotonic() - 0.5)[-1][1]
            while True:
                js = probe.window(probe.joints, time.monotonic() - 0.3)
                imu = probe.window(probe.imu, time.monotonic() - 0.3)
                if not js or not imu:
                    print(f'{RED}нет данных{END}')
                    time.sleep(0.5)
                    continue
                q, dq, tau = js[-1][1], js[-1][2], js[-1][3]
                quat, gyro, acc = imu[-1][1], imu[-1][2], imu[-1][3]
                g = projected_gravity(quat)
                out = ['\033[H\033[2J' + f'{BOLD}{"сустав":<10}{"q, рад":>9}{"Δ от старта":>13}{"dq":>8}{"tau":>8}{END}']
                for i in range(12):
                    d = q[i] - q0[i]
                    mark = f'  {YELLOW}<<{END}' if abs(d) > 0.05 else ''
                    out.append(f'{SDK[i]:<10}{q[i]:9.3f}{d:+13.3f}{dq[i]:8.2f}{tau[i]:8.2f}{mark}')
                rpy = (math.degrees(math.atan2(-g[1], -g[2])), math.degrees(math.asin(max(-1, min(1, g[0])))))
                out.append(f'\nIMU: крен {rpy[0]:+6.1f}°  тангаж {rpy[1]:+6.1f}°   '
                           f'гироскоп ({gyro[0]:+.2f},{gyro[1]:+.2f},{gyro[2]:+.2f}) рад/с   '
                           f'|acc| {math.sqrt(sum(v * v for v in acc)):.2f}')
                ff = probe.foot
                if ff is not None:
                    out.append(f'стопы (FR FL RR RL): {ff}')
                out.append(f'фаза узла: {probe.phase}')
                print('\n'.join(out), flush=True)
                time.sleep(0.2)
    except SystemExit as e:
        if e.code not in (0, None) and not c.failed:
            c.add('прервано', False)
    except KeyboardInterrupt:
        if not a.watch:
            print(f'\n{RED}Ctrl+C{END}')
            c.add('прервано пользователем', False)
    except Exception as e:  # noqa: BLE001
        c.add('ошибка', False, str(e))
    finally:
        try:
            probe.send(0, 0, 0)
        except Exception:  # noqa: BLE001
            pass
        if moved:
            try:
                probe.stop()
                print(f'{YELLOW}отправлен ~/stop (демпфирование){END}')
            except Exception as e:  # noqa: BLE001
                print(f'{RED}не удалось отправить stop: {e} - жмите L2+B на пульте!{END}')
        report['checks'] = c.items
        report['node_stats_end'] = probe.stats
        path = os.path.expanduser(f'~/go1_sensor_check_{time.strftime("%Y%m%d_%H%M%S")}.json')
        try:
            with open(path, 'w') as f:
                json.dump(report, f, indent=1, ensure_ascii=False)
        except OSError:
            path = '(не сохранён)'
        bad = c.failed
        print(f'\n{BOLD}ИТОГ:{END} ' + (f'{GREEN}всё в порядке{END}' if not bad else
                                        f'{RED}проблем: {len(bad)}{END} - ' + '; '.join(x['check'] for x in bad)))
        print(f'отчёт: {path}')
        ex.shutdown(timeout_sec=1.0)
        spin_thread.join(timeout=1.0)
        probe.destroy_node()
        rclpy.try_shutdown()
    return 1 if c.failed else 0


if __name__ == '__main__':
    sys.exit(main())
