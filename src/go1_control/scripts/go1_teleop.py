#!/usr/bin/env python3
"""Телеуправление Go1 для задания 1 с клавиатуры, через SSH-терминал.

Запускается НА СОБАКЕ (в контейнере/окружении, где работает go1_control), из SSH-сессии:
    ros2 run go1_control go1_teleop.py
Публикует /teleop/cmd_vel 20 Гц (--topic), вызывает /go1_control/start и /go1_control/stop.
/cmd_vel занят Nav2: в режиме n узел берёт скорости оттуда.

Режимы (команда отправляется, пока режим активен; значения можно менять на ходу):
  1  ПРЯМАЯ   vx              (wz = 0; при включённом удержании курса узел держит курс)
  2  РАЗВОРОТ wz              (vx = 0)
  3  ДУГА     vx + wz         (радиус R = vx / wz показан на экране)
  Пробел / 0  СТОЯТЬ          (команда 0, политика работает, собака стоит на месте)
  n  НАВИГАЦИЯ  скорости даёт Nav2 (/cmd_vel, nav_cmd_topic узла). Телеуправление шлёт нули как
     «пульс оператора»: обрыв SSH или выход -> узел через 0.5 с ставит 0. Любая другая
     клавиша режима (1/2/3/пробел/x) сразу возвращает управление оператору.

Клавиши:
  t        подъём: встать и включить политику (~/start)
  x        ДЕМПФИРОВАНИЕ: собака мягко ложится (~/stop). Аварийно - L2+B на пульте
  w / s    vx текущего режима +/- шаг       a / d   wz текущего режима +/- шаг (a - влево)
  :        ввод значения: ":vx 0.35", ":wz -0.5", ":r 3.5" (радиус дуги), ":step 0.02",
           ":trim 0.05" (добавка узла к wz при ходьбе вперёд, + влево; 0 - выключить),
           ":ykp 2.0" (жёсткость удержания курса, по умолчанию 1.5)
  h        удержание курса на прямой (yaw_hold) вкл/выкл
  [ / ]    поправка wz при ходьбе вперёд (wz_trim) -0.01 / +0.01 рад/с (+ влево)
  r        обнулить счётчик угла поворота
  q        выход (команда 0; собака продолжит стоять под политикой)

Защита: при выходе программы или обрыве SSH публикация прекращается, и через cmd_timeout
(0.5 с) узел ставит команду 0 - собака встаёт на месте. НЕ запускайте телеуправление
в tmux/screen/nohup: тогда обрыв связи не остановит собаку.
Плавность: команда меняется не быстрее --acc-v м/с² и --acc-w рад/с².
"""

import argparse
import json
import math
import os
import select
import signal
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger

MODES = {'stop': 'СТОЯТЬ', 'straight': 'ПРЯМАЯ', 'turn': 'РАЗВОРОТ', 'arc': 'ДУГА',
         'nav': 'НАВИГАЦИЯ'}
B, R, G, Y, C, E = '\033[1m', '\033[31m', '\033[32m', '\033[33m', '\033[36m', '\033[0m'


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class Teleop(Node):
    def __init__(self, a):
        super().__init__('go1_teleop')
        ns = a.node
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Twist, a.topic, 10)
        self.create_subscription(String, f'{ns}/phase', self.on_phase, latched)
        self.create_subscription(String, f'{ns}/stats', self.on_stats, 10)
        self.create_subscription(Twist, f'{ns}/cmd_applied', self.on_applied, 10)
        self.create_subscription(Imu, 'imu/data', self.on_imu, 50)
        self.start_cli = self.create_client(Trigger, f'{ns}/start')
        self.stop_cli = self.create_client(Trigger, f'{ns}/stop')
        self.param_cli = self.create_client(SetParameters, f'{ns}/set_parameters')
        self.phase, self.stats, self.applied = '?', {}, (0.0, 0.0, 0.0)
        self.gyro_z, self.yaw, self.imu_t = 0.0, None, 0.0
        self.turned = 0.0          # накопленный угол поворота, рад
        self.lock = threading.Lock()

    def on_phase(self, m):
        self.phase = m.data

    def on_stats(self, m):
        try:
            self.stats = json.loads(m.data)
        except ValueError:
            pass

    def on_applied(self, m):
        self.applied = (m.linear.x, m.linear.y, m.angular.z)

    def on_imu(self, m):
        o = m.orientation
        yaw = yaw_of((o.w, o.x, o.y, o.z))
        with self.lock:
            if self.yaw is not None:
                self.turned += math.remainder(yaw - self.yaw, 2 * math.pi)
            self.yaw = yaw
            self.gyro_z = 0.8 * self.gyro_z + 0.2 * m.angular_velocity.z
            self.imu_t = time.monotonic()

    def trigger(self, cli):
        if not cli.wait_for_service(timeout_sec=2.0):
            return f'{cli.srv_name} недоступен - запущен ли go1_control?'
        fut = cli.call_async(Trigger.Request())
        end = time.monotonic() + 1.0
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.01)
        return fut.result().message if fut.done() and fut.result() else 'нет ответа'

    def set_bool(self, name, value):
        p = Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_BOOL,
                                                      bool_value=value))
        if self.param_cli.wait_for_service(timeout_sec=2.0):
            self.param_cli.call_async(SetParameters.Request(parameters=[p]))
            return True
        return False

    def set_double(self, name, value):
        p = Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                                      double_value=float(value)))
        if self.param_cli.wait_for_service(timeout_sec=2.0):
            self.param_cli.call_async(SetParameters.Request(parameters=[p]))
            return True
        return False

    def send(self, vx, wz):
        t = Twist()
        t.linear.x, t.angular.z = float(vx), float(wz)
        self.pub.publish(t)


def approach(cur, goal, step):
    return goal if abs(goal - cur) <= step else cur + math.copysign(step, goal - cur)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--node', default='/go1_control')
    ap.add_argument('--topic', default='/teleop/cmd_vel',
                    help='куда публиковать скорости (teleop_cmd_topic узла)')
    ap.add_argument('--vx', type=float, default=0.35, help='начальная vx прямой и дуги, м/с')
    ap.add_argument('--wz', type=float, default=0.5, help='начальная wz разворота, рад/с (+ влево)')
    ap.add_argument('--radius', type=float, default=3.5, help='начальный радиус дуги, м (+ влево)')
    ap.add_argument('--step', type=float, default=0.05, help='шаг клавиш w/s/a/d')
    ap.add_argument('--max-vx', type=float, default=0.6)
    ap.add_argument('--max-wz', type=float, default=0.8)
    ap.add_argument('--acc-v', type=float, default=0.5, help='м/с²')
    ap.add_argument('--acc-w', type=float, default=1.5, help='рад/с²')
    ap.add_argument('--rate', type=float, default=20.0)
    a = ap.parse_args()
    if not sys.stdin.isatty():
        print('нужен интерактивный терминал (ssh -t ...)')
        return 2

    # Ctrl+C обрабатываем сами: сначала команда 0 / stop, потом закрытие ROS
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Teleop(a)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()

    clamp_v = lambda v: max(-a.max_vx, min(a.max_vx, round(v, 4)))  # noqa: E731
    clamp_w = lambda w: max(-a.max_wz, min(a.max_wz, round(w, 4)))  # noqa: E731
    sp = {'straight': [clamp_v(a.vx), 0.0], 'turn': [0.0, clamp_w(a.wz)],
          'arc': [clamp_v(a.vx), clamp_w(a.vx / a.radius)]}
    mode, mode_t = 'stop', time.monotonic()
    out_v = out_w = 0.0
    yaw_hold, msg, msg_t = False, 't - встать, 1/2/3 - режим, x - лечь', time.monotonic()
    step = a.step
    log = []

    # Обрыв SSH / закрытие терминала -> выход (публикация прекращается, узел ставит 0).
    def on_hup(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGHUP, on_hup)
    signal.signal(signal.SIGTERM, on_hup)

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    period = 1.0 / a.rate
    nxt = time.monotonic()

    def note(text):
        nonlocal msg, msg_t
        msg, msg_t = text, time.monotonic()
        log.append((time.strftime('%H:%M:%S'), text))

    def set_mode(m):
        nonlocal mode, mode_t
        if m != mode:
            if m == 'nav' or mode == 'nav':
                ok = node.set_bool('nav_enabled', m == 'nav')
                if not ok:
                    note(f'{R}узел недоступен: навигация не переключена{E}')
                    if m == 'nav':
                        return
            mode, mode_t = m, time.monotonic()
            with node.lock:
                node.turned = 0.0
            note(f'режим: {MODES[m]}')

    def read_line(prompt):
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        try:
            sys.stdout.write(f'\033[2K\r{B}{prompt}{E}')
            sys.stdout.flush()
            r, _, _ = select.select([sys.stdin], [], [], 15.0)
            return sys.stdin.readline().strip() if r else ''
        finally:
            tty.setcbreak(fd)

    try:
        while True:
            # ---- клавиши
            while select.select([sys.stdin], [], [], 0)[0]:
                k = sys.stdin.read(1)
                if k == '':  # терминал закрыт (EOF) - связь потеряна
                    raise KeyboardInterrupt
                if k == 'q':
                    raise KeyboardInterrupt
                elif k == 't':
                    note('start: ' + node.trigger(node.start_cli))
                elif k == 'x':
                    set_mode('stop')
                    out_v = out_w = 0.0
                    note(f'{R}STOP: {node.trigger(node.stop_cli)}{E}')
                elif k in (' ', '0'):
                    set_mode('stop')
                elif k == '1':
                    set_mode('straight')
                elif k == '2':
                    set_mode('turn')
                elif k == '3':
                    set_mode('arc')
                elif k == 'n':
                    set_mode('nav')
                elif k == 'h':
                    yaw_hold = not node.stats.get('yaw_hold', yaw_hold)
                    ok = node.set_bool('yaw_hold.enabled', yaw_hold)
                    note(f'удержание курса: {"ВКЛ" if yaw_hold else "выкл"}' + ('' if ok else ' (узел недоступен)'))
                elif k in '[]':
                    cur = float(node.stats.get('wz_trim', 0.0))
                    new = max(-0.2, min(0.2, round(cur + (0.01 if k == ']' else -0.01), 3)))
                    ok = node.set_double('wz_trim', new)
                    note(f'trim wz: {new:+.2f}' + ('' if ok else ' (узел недоступен)'))
                elif k == 'r':
                    with node.lock:
                        node.turned = 0.0
                elif k in 'wsad' and mode not in ('stop', 'nav'):
                    v, w = sp[mode]
                    if k in 'ws' and mode != 'turn':
                        v = clamp_v(v + (step if k == 'w' else -step))
                    if k in 'ad' and mode != 'straight':
                        w = clamp_w(w + (step if k == 'a' else -step))
                    sp[mode] = [v, w]
                elif k == ':':
                    line = read_line(':').split()
                    try:
                        key, val = line[0], float(line[1])
                        if key == 'vx':
                            targets = [mode] if mode in ('straight', 'arc') else ['straight', 'arc']
                            for m in targets:
                                sp[m][0] = clamp_v(val)
                        elif key == 'wz':
                            sp[mode if mode in ('turn', 'arc') else 'turn'][1] = clamp_w(val)
                        elif key == 'r':
                            if abs(val) < 0.3:
                                raise ValueError
                            sp['arc'][1] = clamp_w(sp['arc'][0] / val)
                        elif key == 'trim':
                            if abs(val) > 0.2:
                                raise ValueError
                            if not node.set_double('wz_trim', val):
                                raise ValueError
                        elif key == 'ykp':
                            if not 0.0 <= val <= 5.0 or not node.set_double('yaw_hold.kp', val):
                                raise ValueError
                        elif key == 'step':
                            step = max(0.005, min(0.2, val))
                        else:
                            raise ValueError
                        note(f'задано {key} = {val}')
                    except (IndexError, ValueError):
                        note(f'{Y}не понял: {" ".join(line)} (пример :vx 0.35){E}')

            # ---- команда с ограничением ускорения
            gv, gw = (0.0, 0.0) if mode in ('stop', 'nav') else sp[mode]
            out_v = approach(out_v, gv, a.acc_v * period)
            out_w = approach(out_w, gw, a.acc_w * period)
            node.send(out_v, out_w)

            # ---- экран
            st = node.stats
            age = time.monotonic() - node.imu_t if node.imu_t else float('inf')
            ph = node.phase
            phc = G if ph == 'policy' else (Y if ph == 'standing' else R)
            arc_v, arc_w = sp['arc']
            radius = f'{arc_v / arc_w:+.2f} м' if abs(arc_w) > 1e-3 else '∞'
            lines = [
                f'{B}Go1 телеуправление{E}   фаза: {phc}{B}{ph}{E}   '
                f'motion: {"ВКЛ" if st.get("enable_motion") else Y + "сухой прогон" + E}   '
                f'курс: {"держим" if st.get("yaw_hold", yaw_hold) else "-"}   '
                f'trim wz: {st.get("wz_trim", 0.0):+.2f} ([ ])   ykp: {st.get("yaw_kp", 1.5):.1f}',
                '',
                f'  РЕЖИМ: {C}{B}{MODES[mode]:<9}{E} {time.monotonic() - mode_t:5.1f} с',
                f'  {"1 ПРЯМАЯ":<12} vx {sp["straight"][0]:+.2f} м/с',
                f'  {"2 РАЗВОРОТ":<12} wz {sp["turn"][1]:+.2f} рад/с',
                f'  {"3 ДУГА":<12} vx {arc_v:+.2f} м/с, wz {arc_w:+.3f} рад/с, R {radius}',
                '',
                f'  отправлено: vx {out_v:+.2f}  wz {out_w:+.2f}    '
                f'применено узлом: vx {node.applied[0]:+.2f}  wz {node.applied[2]:+.2f}',
                f'  факт (IMU): wz {node.gyro_z:+.2f} рад/с   повёрнуто {math.degrees(node.turned):+7.1f}°   '
                f'(r - сброс)',
                f'  узел: отказы {st.get("torque_rejects", "-")} / форк {st.get("rejects", "-")}'
                f'   телеметрия {age * 1e3:5.0f} мс' + (f'  {R}НЕТ ТЕЛЕМЕТРИИ{E}' if age > 0.5 else '')
                + (f'  {R}POWERPROTECT{E}' if st.get('tripped') else ''),
                '',
                f'  t встать | 1 2 3 режим | n Nav2 | пробел стоять | x ЛЕЧЬ | w/s vx | a/d wz | [ ] trim | : ввод | h курс | q выход',
            ]
            if mode == 'nav':
                lines.append(f'  {C}НАВИГАЦИЯ: скорости от Nav2, оператор - пульс 20 Гц. '
                             f'Любая клавиша режима - взять управление{E}'
                             + ('' if st.get('nav_enabled') else f'  {Y}(узел ещё не подтвердил){E}'))
            if mode != 'stop' and ph != 'policy':
                lines.append(f'  {Y}фаза {ph}: команда не исполняется, сначала t{E}')
            if time.monotonic() - msg_t < 6:
                lines.append(f'  > {msg}')
            try:
                sys.stdout.write('\033[H\033[2J' + '\n'.join(lines) + '\n')
                sys.stdout.flush()
            except OSError:  # терминал пропал
                raise KeyboardInterrupt
            if not os.isatty(fd):
                raise KeyboardInterrupt

            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
            if time.monotonic() - nxt > 0.5:
                nxt = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        except termios.error:
            pass
        if mode == 'nav':
            node.set_bool('nav_enabled', False)
        for _ in range(5):
            node.send(0.0, 0.0)
            time.sleep(0.02)
        try:
            print('\nкоманда 0 отправлена; собака стоит под политикой. Лечь: x в телеуправлении '
              'или ros2 service call /go1_control/stop std_srvs/srv/Trigger')
        except OSError:
            pass
        path = os.path.expanduser(f'~/go1_teleop_{time.strftime("%Y%m%d_%H%M%S")}.log')
        try:
            with open(path, 'w') as f:
                f.writelines(f'{t} {m}\n' for t, m in log)
        except OSError:
            pass
        ex.shutdown(timeout_sec=1.0)
        spin_thread.join(timeout=1.0)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
