#!/usr/bin/env python3
"""Sim2sim: политика go1_control (обучена в Isaac Lab) в MuJoCo.

Два режима.

  policy — политика внутри этого скрипта (эталон go1_rl_controller/policy.py,
           совпадение с C++ проверено tools/policy_parity.py). Быстрее реального
           времени, прогоняет набор вариантов рандомизации и печатает таблицу.

      python3 sim2sim_mujoco.py policy --mjcf <go1-simulator-public>/models/mujoco/unitree_go1/scene.xml \
          --models <go1_control>/models --py-src <hack_sol>/src/go1_rl_controller --suite

  udp    — MuJoCo изображает низкоуровневый MCU Go1 по UDP (кадры FreeDog), а
           РЕАЛЬНЫЙ узел go1_control (C++ + форк FreeDog) управляет им, как роботом.
           Скрипт сам публикует /teleop/cmd_vel по сценарию и меряет результат.

      ros2 launch go1_control go1_control.launch.py enable_motion:=true local_ip:=127.0.0.1 \
          params:=<yaml с peer_ip: 127.0.0.1, autostart: true>
      python3 sim2sim_mujoco.py udp --mjcf .../scene.xml --models <go1_control>/models --scenarios task1 --viewer

      Один сценарий за запуск; между запусками перезапускайте go1_control.

Привод в обоих режимах — как на роботе: tau = kp (q* - q) - kd dq, ограничение
23.7 / 35.55 Н·м. kp/kd берутся из deploy.yaml (режим policy) или из LowCmd (udp).
Вязкое трение суставов MJCF (1/2/2 Н·м·с/рад) заменяется на --joint-damping:
у реального привода его почти нет.

Сценарии — как в задании 1 (скорости в пределах ТЗ):
  stand     — 4 с стойки, команда 0
  straight  — 0.35 м/с на 3 м
  turn      — разворот на месте 0.5 рад/с на 180°
  arc       — дуга v = 0.35, wz = 0.10 (R = 3.5 м)
  task1     — прямо 3 м, разворот 180°, дуга до уровня старта
"""
import argparse
import collections
import json
import math
import socket
import struct
import sys
import time
from pathlib import Path

import numpy as np

try:
    import mujoco
except ImportError:  # pragma: no cover
    sys.exit('pip install mujoco')

SDK_JOINTS = [f'{leg}_{j}_joint' for leg in ('FR', 'FL', 'RR', 'RL') for j in ('hip', 'thigh', 'calf')]
TORQUE_LIMITS = np.array([23.7, 23.7, 35.55] * 4)


# --------------------------------------------------------------------------- модель
class Go1Sim:
    """MuJoCo-модель Go1 с PD-приводом, как в LowCmd (mode 10, dq*=0, tau_ff=0)."""

    def __init__(self, mjcf, joint_damping=0.1, payload=0.0, com_shift=(0, 0, 0),
                 friction_scale=1.0, delay_steps=0, kp_scale=1.0, kd_scale=1.0, seed=0):
        self.model = mujoco.MjModel.from_xml_path(str(mjcf))
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.dt = m.opt.timestep
        self.qadr, self.vadr, self.act = [], [], []
        for name in SDK_JOINTS:
            j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)
            if j < 0:
                raise ValueError(f'joint {name} not in {mjcf}')
            self.qadr.append(m.jnt_qposadr[j])
            self.vadr.append(m.jnt_dofadr[j])
            a = next(i for i in range(m.nu) if m.actuator_trnid[i, 0] == j)
            self.act.append(a)
            m.dof_damping[m.jnt_dofadr[j]] = joint_damping
        self.qadr, self.vadr, self.act = map(np.array, (self.qadr, self.vadr, self.act))
        # Привод: force = gain*ctrl + b1*q + b2*dq  ->  kp*(ctrl - q) - kd*dq
        m.actuator_gaintype[self.act] = mujoco.mjtGain.mjGAIN_FIXED
        m.actuator_biastype[self.act] = mujoco.mjtBias.mjBIAS_AFFINE
        m.actuator_forcelimited[self.act] = 1
        m.actuator_forcerange[self.act] = np.stack([-TORQUE_LIMITS, TORQUE_LIMITS], 1)
        trunk = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'trunk')
        self.trunk = trunk
        m.body_mass[trunk] += payload
        m.body_ipos[trunk] += np.asarray(com_shift, dtype=float)
        if friction_scale != 1.0:
            m.geom_friction[:, 0] *= friction_scale
        self.kp_scale, self.kd_scale = kp_scale, kd_scale
        self.delay = collections.deque(maxlen=delay_steps + 1)
        self.rng = np.random.default_rng(seed)
        self.reset()

    def reset(self):
        k = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, 'home')
        if k >= 0:
            mujoco.mj_resetDataKeyframe(self.model, self.data, k)
        else:
            mujoco.mj_resetData(self.model, self.data)
        self.set_gains(np.full(12, 0.0), np.full(12, 0.0))
        self.data.ctrl[self.act] = self.data.qpos[self.qadr]
        self.delay.clear()
        mujoco.mj_forward(self.model, self.data)

    def set_gains(self, kp, kd):
        m = self.model
        kp = np.asarray(kp) * self.kp_scale
        kd = np.asarray(kd) * self.kd_scale
        m.actuator_gainprm[self.act, 0] = kp
        m.actuator_biasprm[self.act, 0] = 0.0
        m.actuator_biasprm[self.act, 1] = -kp
        m.actuator_biasprm[self.act, 2] = -kd

    def command(self, q, kp, kd):
        """Цель с учётом задержки (в шагах физики)."""
        self.delay.append((np.asarray(q, float), np.asarray(kp, float), np.asarray(kd, float)))
        q, kp, kd = self.delay[0]
        self.set_gains(kp, kd)
        self.data.ctrl[self.act] = q

    def step(self):
        mujoco.mj_step(self.model, self.data)

    def push(self, vx, vy):
        self.data.qvel[0] += vx
        self.data.qvel[1] += vy

    # --- состояние в формате LowState
    @property
    def q(self):
        return self.data.qpos[self.qadr].copy()

    @property
    def dq(self):
        return self.data.qvel[self.vadr].copy()

    @property
    def tau(self):
        return self.data.actuator_force[self.act].copy()

    @property
    def quat(self):
        return self.data.qpos[3:7].copy()  # w, x, y, z (мир)

    @property
    def gyro(self):
        return self.data.qvel[3:6].copy()  # свободный сустав: угловая скорость в системе корпуса

    @property
    def pos(self):
        return self.data.qpos[0:3].copy()

    def yaw(self):
        w, x, y, z = self.quat
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def tilt(self):
        w, x, y, z = self.quat
        up_z = 1 - 2 * (x * x + y * y)  # z-компонента оси Z корпуса в мире
        return math.acos(max(-1.0, min(1.0, up_z)))

    def accel_body(self):
        w, x, y, z = self.quat
        rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
        return rot.T @ np.array([0.0, 0.0, 9.81])


# --------------------------------------------------------------------------- сценарии
def scenario(name):
    """Список отрезков (длительность, vx, vy, wz)."""
    stand = [(2.0, 0, 0, 0)]
    if name == 'stand':
        return stand + [(4.0, 0, 0, 0)]
    if name == 'straight':
        return stand + [(3.0 / 0.35, 0.35, 0, 0), (1.5, 0, 0, 0)]
    if name == 'turn':
        return stand + [(math.pi / 0.5, 0, 0, 0.5), (1.5, 0, 0, 0)]
    if name == 'arc':
        return stand + [(10.0, 0.35, 0, 0.10), (1.5, 0, 0, 0)]
    if name == 'task1':
        return stand + [(3.0 / 0.35, 0.35, 0, 0), (1.0, 0, 0, 0), (math.pi / 0.5, 0, 0, 0.5),
                        (1.0, 0, 0, 0), (3.6 / 0.35, 0.35, 0, 0.10), (1.5, 0, 0, 0)]
    raise ValueError(name)


class Recorder:
    """Траектория корпуса и проверка критериев."""

    def __init__(self):
        self.rows = []

    def add(self, t, sim, cmd):
        p = sim.pos
        self.rows.append((t, p[0], p[1], p[2], sim.yaw(), sim.tilt(), *cmd))

    def evaluate(self, name, segments):
        a = np.array(self.rows)
        t, x, y, z, yaw, tilt, vx_c, _, wz_c = a.T
        yaw_u = np.unwrap(yaw)
        res = {'scenario': name, 'fell': bool((z < 0.15).any() or (tilt > 0.8).any()),
               'min_height_m': round(float(z.min()), 3), 'max_tilt_deg': round(math.degrees(tilt.max()), 1)}
        t0 = segments[0][0]
        move = t >= t0
        if name == 'stand':
            res['drift_m'] = round(float(np.hypot(x[move] - x[move][0], y[move] - y[move][0])[-1]), 3)
            res['ok'] = not res['fell'] and res['drift_m'] < 0.15
        elif name == 'straight':
            seg = (t >= t0) & (t < t0 + segments[1][0])
            dx, dy = x[seg] - x[seg][0], y[seg] - y[seg][0]
            h0 = yaw_u[seg][0]
            along = dx * math.cos(h0) + dy * math.sin(h0)
            lateral = -dx * math.sin(h0) + dy * math.cos(h0)
            res.update(distance_m=round(float(along[-1]), 2),
                       speed_mps=round(float(along[-1] / segments[1][0]), 3),
                       max_lateral_m=round(float(np.abs(lateral).max()), 3),
                       heading_drift_deg=round(math.degrees(yaw_u[seg][-1] - h0), 1))
            res['ok'] = not res['fell'] and res['max_lateral_m'] < 0.3
        elif name == 'turn':
            seg = (t >= t0) & (t < t0 + segments[1][0] + segments[2][0])
            turned = math.degrees(yaw_u[seg][-1] - yaw_u[seg][0])
            pos_shift = float(np.hypot(x[seg][-1] - x[seg][0], y[seg][-1] - y[seg][0]))
            res.update(turned_deg=round(turned, 1), position_shift_m=round(pos_shift, 3))
            res['ok'] = not res['fell'] and abs(turned - 180) < 25
        elif name == 'arc':
            seg = (t >= t0 + 2.0) & (t < t0 + segments[1][0])  # без разгона
            ds = np.hypot(np.diff(x[seg]), np.diff(y[seg])).sum()
            dpsi = yaw_u[seg][-1] - yaw_u[seg][0]
            radius = ds / abs(dpsi) if abs(dpsi) > 1e-3 else float('inf')
            res.update(radius_m=round(float(radius), 2), path_m=round(float(ds), 2))
            res['ok'] = not res['fell'] and 3.0 <= radius <= 4.0
        else:  # task1
            res['ok'] = not res['fell']
            res['end_xy_m'] = [round(float(x[-1] - x[0]), 2), round(float(y[-1] - y[0]), 2)]
        res['ok'] = bool(res['ok'])
        return res


# --------------------------------------------------------------------------- режим policy
def load_python_policy(py_src, models, stand, settle):
    sys.path.insert(0, str(py_src))
    from go1_rl_controller.policy import (OnnxPolicy, PolicyConfig, PolicyController,  # noqa: E402
                                          RobotState)
    cfg = PolicyConfig(Path(models) / 'deploy.yaml')
    ctrl = PolicyController(cfg, OnnxPolicy(Path(models) / 'policy.onnx', cfg.observation_size),
                            stand, settle)
    return cfg, ctrl, RobotState


def run_policy(args, variant, name):
    cfg, ctrl, RobotState = load_python_policy(args.py_src, args.models, 1.0, 1.0)
    kp = cfg.kp.astype(float)
    kd = cfg.kd.astype(float) if args.kd is None else np.array(args.kd * 4 if len(args.kd) == 3 else args.kd)
    sim = Go1Sim(args.mjcf, **variant)
    segs = scenario(name)
    total = sum(s[0] for s in segs)
    rec = Recorder()
    viewer = mujoco.viewer.launch_passive(sim.model, sim.data) if args.viewer else None
    decim = int(round(cfg.step_dt / sim.dt))
    t, k, target = 0.0, 0, sim.q
    bounds = np.cumsum([s[0] for s in segs])
    yaw_ref, push_at = None, variant_push_times(args, total)
    while t < total:
        seg = segs[int(np.searchsorted(bounds, t, side='right'))] if t < bounds[-1] else segs[-1]
        cmd = np.array(seg[1:], dtype=np.float32)
        if args.yaw_hold and abs(cmd[2]) < 1e-3 and abs(cmd[0]) > 0.02:
            yaw_ref = sim.yaw() if yaw_ref is None else yaw_ref
            err = math.atan2(math.sin(yaw_ref - sim.yaw()), math.cos(yaw_ref - sim.yaw()))
            cmd[2] = max(-0.3, min(0.3, 1.5 * err))
        else:
            yaw_ref = None
        if k % decim == 0:
            state = RobotState(sim.q.astype(np.float32), sim.dq.astype(np.float32),
                               sim.quat.astype(np.float32), sim.gyro.astype(np.float32))
            if ctrl.accepted_target is not None:
                ctrl.confirm_target(ctrl.target)
            target = ctrl.update(t, state, cmd)
            rec.add(t, sim, cmd)
        sim.command(target, kp, kd)
        for when, vel in push_at:
            if k == int(round(when / sim.dt)):
                sim.push(*vel)
                rec.pushes = getattr(rec, 'pushes', 0) + 1
        sim.step()
        if viewer is not None:
            viewer.sync()
            time.sleep(max(0.0, sim.dt - 1e-4))
        t += sim.dt
        k += 1
    if viewer is not None:
        viewer.close()
    res = rec.evaluate(name, segs)
    res['torque_rejects'] = int(ctrl.torque_reject_count)
    if push_at:
        res['pushes'] = getattr(rec, 'pushes', 0)
    return res


def variant_push_times(args, total):
    if not args.push:
        return []
    return [(3.0 + i * 4.0, (0.4 * (-1) ** i, 0.3)) for i in range(int((total - 3.0) // 4.0))]


VARIANTS = {
    'nominal': {},
    'payload+1.5kg': {'payload': 1.5, 'com_shift': (0.03, 0.0, 0.02)},
    'low_friction': {'friction_scale': 0.6},
    'delay_10ms': {'delay_steps': 5},
    'joint_damping_0.3': {'joint_damping': 0.3},
    'kp_x0.8': {'kp_scale': 0.8},
    'worst': {'payload': 1.5, 'com_shift': (0.03, 0.0, 0.02), 'friction_scale': 0.7,
              'delay_steps': 5, 'kp_scale': 0.85},
}


# --------------------------------------------------------------------------- режим udp
MOTOR_WIRE = struct.Struct('<BffhHHIII')


def lowstate_frame(sim, tick, crc):
    pkt = bytearray(807)
    pkt[:3] = b'\xfe\xef\xff'
    struct.pack_into('<4f3f3f', pkt, 22, *sim.quat, *sim.gyro, *sim.accel_body())
    q, dq, tau = sim.q, sim.dq, sim.tau
    for i in range(12):
        struct.pack_into('<Bffhh', pkt, 75 + i * 32, 10, q[i], dq[i], 0,
                         int(max(-32768, min(32767, round(tau[i] * 256)))))
    struct.pack_into('<4h', pkt, 739, 100, 100, 100, 100)
    struct.pack_into('<I', pkt, 755, tick & 0xFFFFFFFF)
    pkt[-4:] = crc(pkt[:800])
    return bytes(pkt)


def decode_lowcmd(wire):
    q, kp, kd, modes = np.zeros(12), np.zeros(12), np.zeros(12), []
    for i in range(12):
        mode, qi, _, _, kpi, kdi, *_ = MOTOR_WIRE.unpack_from(wire, 22 + i * MOTOR_WIRE.size)
        modes.append(mode)
        q[i], kp[i], kd[i] = qi, kpi / 32.0, kdi / 16.0
    if any(m != 10 for m in modes):  # mode 0 после PowerProtect: приводы выключены
        kp[:], kd[:] = 0.0, 0.0
    return q, kp, kd


def run_udp(args, name):
    from ucl.common import genCrc  # кадры с той же CRC, что у робота
    import rclpy
    from geometry_msgs.msg import Twist
    rclpy.init()
    node = rclpy.create_node('sim2sim_scenario')
    pub = node.create_publisher(Twist, '/teleop/cmd_vel', 10)
    sim = Go1Sim(args.mjcf, joint_damping=args.joint_damping)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', args.mcu_port))
    sock.setblocking(False)
    node_addr = ('127.0.0.1', args.node_port)
    viewer = mujoco.viewer.launch_passive(sim.model, sim.data) if args.viewer else None
    segs = [(args.warmup, 0, 0, 0)] + scenario(name)
    bounds = np.cumsum([s[0] for s in segs])
    rec, tick, t, started = Recorder(), 0, 0.0, None
    q_cmd, kp, kd = sim.q, np.zeros(12), np.zeros(12)
    wall0 = time.monotonic()
    print(f'MCU on 127.0.0.1:{args.mcu_port} -> go1_control 127.0.0.1:{args.node_port}; '
          f'waiting for commands (autostart:=true)...')
    while t < bounds[-1]:
        tick += 1
        sock.sendto(lowstate_frame(sim, tick, genCrc), node_addr)
        while True:
            try:
                wire, _ = sock.recvfrom(2048)
            except BlockingIOError:
                break
            if len(wire) == 614:
                q_cmd, kp, kd = decode_lowcmd(wire)
                if started is None and kp.max() > 0:
                    started = t
                    print(f'first command at t={t:.2f}s; scenario {name} starts after warmup')
        if started is None:  # до первой команды робот «висит» в стойке home
            sim.reset()
            if time.monotonic() - wall0 > args.wait:
                raise SystemExit(f'no active LowCmd from go1_control within {args.wait:.0f} s: '
                                 'is it running with enable_motion:=true autostart:=true, '
                                 f'local_ip/peer_ip 127.0.0.1 and ports {args.node_port}/{args.mcu_port}?')
        else:
            sim.command(q_cmd, kp, kd)
            sim.step()
        tt = t - (started or 0.0) if started is not None else -1
        seg = segs[min(int(np.searchsorted(bounds, max(tt, 0), side='right')), len(segs) - 1)]
        if tick % 10 == 0:
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = float(seg[1]), float(seg[2]), float(seg[3])
            if started is not None:
                pub.publish(msg)
                rec.add(tt - args.warmup, sim, seg[1:])
        if viewer is not None and tick % 10 == 0:
            viewer.sync()
        if started is not None:
            t += sim.dt
        time.sleep(max(0.0, wall0 + tick * sim.dt - time.monotonic()))
    if viewer is not None:
        viewer.close()
    node.destroy_node()
    rclpy.shutdown()
    rec.rows = [r for r in rec.rows if r[0] >= 0]
    return rec.evaluate(name, scenario(name))


def run_mcu(args):
    """Свободный эмулятор MCU: без сценария, команды /teleop/cmd_vel даёт кто угодно (телеуправление,
    go1_hang_test.py). --hang: корпус закреплён в воздухе, лапы свободны (как на подвесе)."""
    from ucl.common import genCrc
    sim = Go1Sim(args.mjcf, joint_damping=args.joint_damping)
    hang_q = sim.data.qpos[:7].copy()
    if args.hang:
        hang_q[2] = 0.6
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', args.mcu_port))
    sock.setblocking(False)
    node_addr = ('127.0.0.1', args.node_port)
    viewer = mujoco.viewer.launch_passive(sim.model, sim.data) if args.viewer else None
    q_cmd, kp, kd = sim.q, np.zeros(12), np.zeros(12)
    sim.set_gains(kp, kd)
    tick, wall0 = 0, time.monotonic()
    print(f'MCU on 127.0.0.1:{args.mcu_port} -> go1_control 127.0.0.1:{args.node_port}; '
          f'{"на подвесе" if args.hang else "на полу"}; Ctrl+C - выход', flush=True)
    try:
        while args.duration <= 0 or tick * sim.dt < args.duration:
            tick += 1
            sock.sendto(lowstate_frame(sim, tick, genCrc), node_addr)
            while True:
                try:
                    wire, _ = sock.recvfrom(2048)
                except BlockingIOError:
                    break
                if len(wire) == 614:
                    q_cmd, kp, kd = decode_lowcmd(wire)
            sim.command(q_cmd, kp, kd)
            sim.step()
            if args.hang:
                sim.data.qpos[:7] = hang_q
                sim.data.qvel[:6] = 0.0
            if viewer is not None and tick % 10 == 0:
                if not viewer.is_running():
                    break
                viewer.sync()
            if tick % 1000 == 0:
                print(f't={tick * sim.dt:6.1f}s  pos=({sim.pos[0]:+.2f},{sim.pos[1]:+.2f},{sim.pos[2]:.2f}) '
                      f'yaw={math.degrees(sim.yaw()):+6.1f}°  kp={kp.max():.0f}', flush=True)
            time.sleep(max(0.0, wall0 + tick * sim.dt - time.monotonic()))
    except KeyboardInterrupt:
        pass
    if viewer is not None:
        viewer.close()


# --------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=('policy', 'udp', 'mcu'))
    ap.add_argument('--mjcf', required=True, help='scene.xml модели unitree_go1 (go1-simulator-public/models/mujoco)')
    ap.add_argument('--models', required=True, help='каталог с deploy.yaml и policy.onnx')
    ap.add_argument('--py-src', help='каталог пакета go1_rl_controller (режим policy)')
    ap.add_argument('--scenarios', default='stand,straight,turn,arc,task1',
                    help='через запятую; в режиме udp — ровно один')
    ap.add_argument('--suite', action='store_true', help='все варианты рандомизации (режим policy)')
    ap.add_argument('--joint-damping', type=float, default=0.1)
    ap.add_argument('--kd', type=float, nargs='+', help='переопределить kd (3 или 12 чисел)')
    ap.add_argument('--yaw-hold', action='store_true', help='удержание курса, как yaw_hold в go1_control')
    ap.add_argument('--push', action='store_true', help='толчки 0.5 м/с каждые 4 с')
    ap.add_argument('--viewer', action='store_true')
    ap.add_argument('--warmup', type=float, default=5.0, help='udp: подъём + выдержка узла, с')
    ap.add_argument('--wait', type=float, default=30.0, help='udp: ждать первую команду узла, с')
    ap.add_argument('--mcu-port', type=int, default=8007)
    ap.add_argument('--node-port', type=int, default=8090)
    ap.add_argument('--hang', action='store_true', help='mcu: корпус закреплён в воздухе (подвес)')
    ap.add_argument('--duration', type=float, default=0.0, help='mcu: длительность, с (0 - до Ctrl+C)')
    ap.add_argument('--out', default='', help='JSON с результатами')
    args = ap.parse_args()

    names = args.scenarios.split(',')
    results = []
    if args.mode == 'policy':
        if not args.py_src:
            ap.error('--py-src required in policy mode')
        variants = VARIANTS if args.suite else {'nominal': {'joint_damping': args.joint_damping}}
        for vname, v in variants.items():
            v = {'joint_damping': args.joint_damping, **v}
            for name in names:
                r = run_policy(args, v, name)
                r['variant'] = vname
                results.append(r)
                print(json.dumps(r, ensure_ascii=False))
    elif args.mode == 'mcu':
        run_mcu(args)
        return
    else:
        # Один сценарий за запуск: между сценариями узел ушёл бы в демпфирование
        # по потере телеметрии. Для следующего сценария перезапустите go1_control.
        if len(names) != 1:
            ap.error('udp: one scenario per run (e.g. --scenarios task1); restart go1_control between runs')
        r = run_udp(args, names[0])
        r['variant'] = 'udp_go1_control'
        results.append(r)
        print(json.dumps(r, ensure_ascii=False), flush=True)

    print('\n%-18s %-9s %-5s %s' % ('variant', 'scenario', 'ok', 'metrics'))
    for r in results:
        keys = [k for k in r if k not in ('variant', 'scenario', 'ok')]
        print('%-18s %-9s %-5s %s' % (r['variant'], r['scenario'], 'OK' if r['ok'] else 'FAIL',
                                      ', '.join(f'{k}={r[k]}' for k in keys)))
    if args.out:
        Path(args.out).write_text(json.dumps(results, indent=1, ensure_ascii=False))
    return 0 if all(r['ok'] for r in results) else 1


if __name__ == '__main__':
    if '--viewer' in sys.argv:
        import mujoco.viewer  # noqa: F401
    sys.exit(main())
