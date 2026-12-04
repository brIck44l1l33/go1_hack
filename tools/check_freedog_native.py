#!/usr/bin/env python3
"""Offline native SDK/adapter regression. All UDP endpoints are hardcoded loopback.

Synthetic state layout follows the pinned SDK tests/test_go1_client.py (MIT).
TestGeometry is a TEST DOUBLE, not collision geometry for the robot.
"""
from pathlib import Path
import socket
import struct
import sys
from time import monotonic

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/go1_driver'))


def synthetic_state(tick):
    from ucl.common import genCrc
    packet = bytearray(807)
    packet[:3] = b'\xfe\xef\xff'
    struct.pack_into('<f', packet, 22, 1.)
    for i in range(12):
        struct.pack_into('<Bffhh', packet, 75 + i * 32, 10, (0., .8, -1.6)[i % 3], 0., 0, 0)
    struct.pack_into('<I', packet, 755, tick)
    packet[-4:] = genCrc(packet[:800])
    return bytes(packet)


class TestGeometry:
    available = True

    def __init__(self):
        self.target, self.clear = None, True

    def check_path(self, start, target):
        self.target = target
        return self.clear


def main():
    from go1_driver.protected_low_level import LowLevelSession, JointTargets, JOINT_NAMES
    from ucl.go1 import SendResult
    from ucl.unitree_safety import Rejected
    checker = TestGeometry()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as peer:
        peer.bind(('127.0.0.1', 0))
        peer.settimeout(.5)
        session = LowLevelSession(local=('127.0.0.1', 0), peer=peer.getsockname(),
            state_timeout=.5, command_timeout=.5, collision=checker, enable_motion=True)
        session.connect()
        try:
            # Access the SDK's public local_address through the adapter only in this test.
            destination = session._client.local_address
            peer.sendto(synthetic_state(1), destination)
            targets = JointTargets(JOINT_NAMES, (100., .8, -1.6) * 4,
                                   (0.,) * 12, (0.,) * 12, (5.,) * 12, (.5,) * 12)
            result = session.send_targets(targets, command_at=monotonic())
            if result is not SendResult.SENT:
                raise RuntimeError('Expected native SDK SENT result')
            packet = peer.recv(1024)
            if len(packet) != 614 or packet[2] != 255 or checker.target[0] >= 100.:
                raise RuntimeError('Native wire/PositionLimit regression')
            checker.clear = False
            peer.sendto(synthetic_state(2), destination)
            try:
                session.send_targets(targets, command_at=monotonic())
            except Rejected:
                pass
            else:
                raise RuntimeError('Expected collision refusal')
            if not session.motion_blocked:
                raise RuntimeError('Adapter did not latch rejection')
            peer.setblocking(False)
            try:
                peer.recv(1024)
            except BlockingIOError:
                pass
            else:
                raise RuntimeError('Unexpected packet after rejection')
        finally:
            session.close()
    print('PASS: native SDK + adapter, PositionLimit, test hook and rejection latch; loopback only')

if __name__ == '__main__':
    main()
