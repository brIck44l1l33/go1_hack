"""Application adapter for the pinned Urika000 Go1Client; no ROS/socket on import.

This module does not implement a ROS driver, collision geometry or physical stop.
"""
from dataclasses import dataclass
from importlib import import_module
from ipaddress import IPv4Address
from math import isfinite
from threading import RLock
from time import monotonic

JOINT_NAMES = tuple(f'{leg}_{joint}' for leg in ('FR', 'FL', 'RR', 'RL')
                    for joint in ('hip', 'thigh', 'calf'))


@dataclass(frozen=True)
class JointTargets:
    joint_names: tuple
    q: tuple
    dq: tuple
    tau: tuple
    kp: tuple
    kd: tuple

    def __post_init__(self):
        object.__setattr__(self, 'joint_names', tuple(self.joint_names))
        if self.joint_names != JOINT_NAMES:
            raise ValueError('Expected SDK joint order FR/FL/RR/RL: hip/thigh/calf')
        for field in ('q', 'dq', 'tau', 'kp', 'kd'):
            values = tuple(getattr(self, field))
            if len(values) != 12 or any(
                    isinstance(v, bool) or not isinstance(v, (int, float)) or not isfinite(v)
                    for v in values):
                raise ValueError(field + ' must contain 12 finite values')
            if field in ('kp', 'kd') and any(v < 0 for v in values):
                raise ValueError('Gains must be nonnegative')
            object.__setattr__(self, field, values)


def require_collision_checker(checker):
    if (checker is None or not getattr(checker, 'available', False)
            or not callable(getattr(checker, 'check_path', None))):
        raise ValueError('Active low-level control requires a working collision.check_path')


class LowLevelSession:
    """One low-level session. Passive by default; never requests telemetry on open.

    All active targets go through Go1Client.send_safe; no raw UDP fallback.
    Caller owns scheduling and command_at in the LOCAL monotonic clock domain.
    A fault blocks further active calls; close/block_motion do not stop the robot.
    """
    def __init__(self, *, local, peer, state_timeout, command_timeout,
                 power_factor=9, collision=None, enable_motion=False):
        self._local = self._endpoint(local, allow_zero_port=True)
        self._peer = self._endpoint(peer, allow_zero_port=False)
        for timeout in (state_timeout, command_timeout):
            if isinstance(timeout, bool) or not isfinite(timeout) or timeout <= 0:
                raise ValueError('Timeouts must be finite and positive')
        if type(power_factor) is not int or not 1 <= power_factor <= 10:
            raise ValueError('power_factor must be an integer from 1 to 10')
        if type(enable_motion) is not bool:
            raise ValueError('enable_motion must be boolean')
        if enable_motion:
            require_collision_checker(collision)
        self._collision, self._enabled = collision, enable_motion
        self._settings = dict(local=self._local, peer=self._peer,
                              state_timeout=state_timeout, command_timeout=command_timeout,
                              power_factor=power_factor, collision=collision)
        self._command_timeout = command_timeout
        self._client = None
        self._blocked = False
        self._lock = RLock()

    @staticmethod
    def _endpoint(value, *, allow_zero_port):
        host, port = value
        IPv4Address(host)  # Reject UNSET / guessed hostnames before opening sockets.
        if type(port) is not int or not (0 if allow_zero_port else 1) <= port <= 65535:
            raise ValueError('Invalid UDP port')
        return host, port

    @property
    def motion_blocked(self):
        return self._blocked

    def connect(self):
        with self._lock:
            if self._client is not None or self._blocked:
                raise RuntimeError('Session already opened or blocked; no automatic reconnect')
            if self._enabled:
                require_collision_checker(self._collision)
            # Missing native binding makes Go1Client fail before creating its socket.
            self._go1 = import_module('ucl.go1')
            self._motor_cmd = import_module('ucl.complex').motorCmd
            self._client = self._go1.Go1Client(**self._settings)

    def _connected(self):
        if self._client is None:
            raise RuntimeError('Connect the session first')

    def _active(self):
        self._connected()
        if not self._enabled or self._blocked:
            raise RuntimeError('Active sending is disabled or fault-latched')
        require_collision_checker(self._collision)

    def read_state(self):
        with self._lock:
            self._connected()
            return self._client.read_telemetry()

    def send_targets(self, targets, *, command_at):
        with self._lock:
            self._active()
            if not isinstance(targets, JointTargets):
                raise TypeError('Expected validated JointTargets')
            now = monotonic()
            if (isinstance(command_at, bool) or not isinstance(command_at, (int, float))
                    or not isfinite(command_at) or not 0 <= now - command_at <= self._command_timeout):
                self._blocked = True
                raise ValueError('Stale/future/invalid local monotonic command_at')
            commands = [self._motor_cmd(mode=10, q=targets.q[i], dq=targets.dq[i],
                        tau=targets.tau[i], Kp=targets.kp[i], Kd=targets.kd[i]) for i in range(12)]
            try:
                result = self._client.send_safe(commands, command_at=command_at)
            except Exception:
                self._blocked = True
                raise
            if result is self._go1.SendResult.POWER_TRIPPED:
                self._blocked = True
            elif result is not self._go1.SendResult.SENT:
                self._blocked = True
                raise RuntimeError('Unexpected SDK send result')
            return result

    def request_telemetry(self, *, allow_mode_change=False):
        """Explicit startup only: the SDK mode-0 packet can change drive state."""
        with self._lock:
            self._active()
            if allow_mode_change is not True:
                raise ValueError('Explicit allow_mode_change=True is required')
            try:
                self._client.request_telemetry()
            except Exception:
                self._blocked = True
                raise

    def block_motion(self):
        """Local latch only. This is NOT a physical stop command."""
        with self._lock:
            self._blocked = True

    def close(self):
        """Close transport without sending. No claim about physical safe stop."""
        with self._lock:
            self._blocked = True
            if self._client is not None:
                self._client.close()
                self._client = None
