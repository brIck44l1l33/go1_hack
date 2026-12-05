#!/usr/bin/env python3
"""Имитатор низкоуровневого MCU Go1 по UDP — проверка go1_control без робота.

    python3 fake_mcu.py --listen 127.0.0.1:8007 --node 127.0.0.1:8090 --seconds 10

Шлёт LowState (807 байт, CRC как у Go1) с частотой --rate, принимает LowCmd
(614 байт) от узла и двигает «суставы» к присланным целям пропорционально Kp.
Это НЕ физика: проверяются формат кадров, частоты, фазы и пределы целей.
В конце печатает сводку и пишет её в --summary (JSON).
"""
import argparse
import json
import math
import socket
import struct
import time

from ucl.common import genCrc

MOTOR_WIRE = struct.Struct('<BffhHHIII')
LYING = [0.0, 1.1, -2.6] * 4


def telemetry(tick, q, dq, buttons=0):
    packet = bytearray(807)
    packet[:3] = b'\xfe\xef\xff'
    struct.pack_into('<4f', packet, 22, 1.0, 0.0, 0.0, 0.0)   # кватернион w, x, y, z
    for i in range(12):
        struct.pack_into('<Bffhh', packet, 75 + i * 32, 10, q[i], dq[i], 0, 0)
    struct.pack_into('<4h', packet, 739, 60, 60, 60, 60)
    struct.pack_into('<I', packet, 755, tick)
    struct.pack_into('<H', packet, 759 + 2, buttons)          # wirelessRemote.btn
    packet[-4:] = genCrc(packet[:800])
    return bytes(packet)


def decode_cmd(wire):
    motors = []
    for i in range(12):
        mode, q, dq, tau, kp, kd, *_ = MOTOR_WIRE.unpack_from(wire, 22 + i * MOTOR_WIRE.size)
        motors.append((mode, q, kp / 32.0, kd / 16.0))
    return motors


def addr(text):
    host, port = text.rsplit(':', 1)
    return host, int(port)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--listen', type=addr, default=('127.0.0.1', 8007))
    ap.add_argument('--node', type=addr, default=('127.0.0.1', 8090))
    ap.add_argument('--rate', type=float, default=500.0)
    ap.add_argument('--seconds', type=float, default=10.0)
    ap.add_argument('--press', default='', help='"t:mask,..." — нажать кнопки пульта в момент t, с')
    ap.add_argument('--summary', default='')
    args = ap.parse_args()

    presses = []
    for item in filter(None, args.press.split(',')):
        t, mask = item.split(':')
        presses.append((float(t), int(mask, 0)))

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(args.listen)
    sock.setblocking(False)
    q = list(LYING)
    dq = [0.0] * 12
    tick = 0
    start = time.monotonic()
    period = 1.0 / args.rate
    next_t = start
    stats = {'frames_sent': 0, 'cmds': 0, 'bad_cmds': 0, 'modes': {}, 'kp_seen': set(),
             'max_step_rad': 0.0, 'q_min': [9.0] * 12, 'q_max': [-9.0] * 12, 'last_q': None}
    last_target = None
    while time.monotonic() - start < args.seconds:
        now = time.monotonic() - start
        buttons = 0
        for t, mask in presses:
            if t <= now < t + 0.1:
                buttons = mask
        tick += 1
        sock.sendto(telemetry(tick, q, dq, buttons), args.node)
        stats['frames_sent'] += 1
        # Принять все команды, пришедшие за такт.
        while True:
            try:
                wire, _ = sock.recvfrom(2048)
            except BlockingIOError:
                break
            if len(wire) != 614:
                stats['bad_cmds'] += 1
                continue
            stats['cmds'] += 1
            motors = decode_cmd(wire)
            mode = motors[0][0]
            stats['modes'][mode] = stats['modes'].get(mode, 0) + 1
            target = [m[1] for m in motors]
            stats['kp_seen'].add(round(motors[1][2], 2))
            if last_target is not None and mode == 10 and motors[1][2] > 0:
                stats['max_step_rad'] = max(stats['max_step_rad'],
                                            max(abs(a - b) for a, b in zip(target, last_target)))
            last_target = target
            for i, (m, qt, kp, kd) in enumerate(motors):
                if m == 10 and kp > 0:
                    new = q[i] + min(1.0, kp / 100.0) * 0.5 * (qt - q[i])
                elif m == 10:
                    new = q[i] + 0.02 * (LYING[i] - q[i])       # демпфирование: оседает
                else:
                    new = q[i]
                dq[i] = (new - q[i]) * args.rate
                q[i] = new
                stats['q_min'][i] = min(stats['q_min'][i], qt)
                stats['q_max'][i] = max(stats['q_max'][i], qt)
        next_t += period
        time.sleep(max(0.0, next_t - time.monotonic()))
    stats['kp_seen'] = sorted(stats['kp_seen'])
    stats['last_q'] = [round(x, 3) for x in q]
    stats['cmd_rate_hz'] = round(stats['cmds'] / args.seconds, 1)
    print(json.dumps(stats, indent=1))
    if args.summary:
        with open(args.summary, 'w') as f:
            json.dump(stats, f)


if __name__ == '__main__':
    main()
