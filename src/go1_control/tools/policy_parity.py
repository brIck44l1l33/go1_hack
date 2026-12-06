#!/usr/bin/env python3
"""Сверка C++ go1_control с Python go1_rl_controller на одной и той же траектории.

    python3 policy_parity.py --replay <путь к go1_policy_replay> \
        --py-src <hack_sol>/src/go1_rl_controller --models <models_dir>

Генерирует синтетическую траекторию (подъём + политика с меняющимися командами),
прогоняет её через PolicyController (Python, onnxruntime) и go1_policy_replay (C++),
сравнивает цели суставов и сырые действия. Код возврата 0 — совпадение.
"""
import argparse
import subprocess
import sys
from pathlib import Path

import numpy as np


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--replay', required=True)
    ap.add_argument('--py-src', required=True, help='каталог пакета go1_rl_controller')
    ap.add_argument('--models', required=True, help='каталог с deploy.yaml и policy.onnx')
    ap.add_argument('--seconds', type=float, default=6.0)
    ap.add_argument('--rate', type=float, default=200.0)
    ap.add_argument('--tol', type=float, default=1e-4)
    ap.add_argument('--seed', type=int, default=1)
    args = ap.parse_args()

    sys.path.insert(0, args.py_src)
    from go1_rl_controller.policy import (OnnxPolicy, PolicyConfig, PolicyController,
                                          RobotState)

    models = Path(args.models)
    cfg = PolicyConfig(models / 'deploy.yaml')
    stand, settle = 1.0, 0.5
    py = PolicyController(cfg, OnnxPolicy(models / 'policy.onnx', cfg.observation_size),
                          stand, settle)

    rng = np.random.default_rng(args.seed)
    n = int(args.seconds * args.rate)
    t0 = 100.0
    lying = np.array([0.0, 1.1, -2.6] * 4, dtype=np.float32)
    q = lying.copy()
    rows, ref = [], []
    for k in range(n):
        t = t0 + k / args.rate
        # Имитация: сустав догоняет цель + шум; ориентация слегка качается.
        target = py.target if py.target is not None else q
        q = (q + 0.3 * (target - q) + rng.normal(0, 0.003, 12)).astype(np.float32)
        dq = rng.normal(0, 0.3, 12).astype(np.float32)
        roll, pitch = 0.05 * np.sin(t), 0.04 * np.cos(1.3 * t)
        quat = np.array([np.cos(roll / 2) * np.cos(pitch / 2), np.sin(roll / 2) * np.cos(pitch / 2),
                         np.cos(roll / 2) * np.sin(pitch / 2), 0.01], dtype=np.float32)
        gyro = rng.normal(0, 0.2, 3).astype(np.float32)
        cmd = np.array([0.4 * np.sin(0.7 * t), 0.1 * np.cos(0.5 * t), 0.5 * np.sin(0.3 * t)],
                       dtype=np.float32)
        state = RobotState(q, dq, quat, gyro)
        if py.accepted_target is not None:
            py.confirm_target(py.target)
        out = py.update(t, state, cmd)
        rows.append([t, *q, *dq, *quat, *gyro, *cmd])
        ref.append(np.concatenate([out, py.last_action]))

    text = '\n'.join(','.join(f'{x:.9g}' for x in r) for r in rows) + '\n'
    proc = subprocess.run([args.replay, str(models / 'deploy.yaml'), str(models / 'policy.onnx'),
                           str(stand), str(settle)], input=text, capture_output=True, text=True)
    if proc.returncode != 0:
        print(proc.stderr)
        return 1
    cpp = np.array([[float(x) for x in line.split(',')[2:]] for line in proc.stdout.splitlines()])
    phases = [line.split(',')[1] for line in proc.stdout.splitlines()]
    ref = np.array(ref)
    diff = np.abs(cpp - ref)
    print(f'rows {len(ref)}, policy rows {phases.count("policy")}, '
          f'inferences py {py.inference_count}')
    print(f'max |target diff| = {diff[:, :12].max():.3e} rad, '
          f'max |action diff| = {diff[:, 12:].max():.3e}')
    ok = diff.max() <= args.tol and phases.count('policy') > 0
    print('PARITY OK' if ok else 'PARITY FAILED')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
