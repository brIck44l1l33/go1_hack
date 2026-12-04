"""ROS-independent command selection. This is not SDK/hardware safety."""
from dataclasses import dataclass
import math

@dataclass(frozen=True)
class Velocity:
    x: float = 0.0
    yaw: float = 0.0

class CommandGate:
    SOURCES = {'disabled', 'manual', 'navigation'}

    def __init__(self, source='disabled', timeout=0.25, max_x=0.6, max_yaw=0.6):
        if source not in self.SOURCES:
            raise ValueError('Unknown command source')
        if any(not math.isfinite(v) or v <= 0 for v in (timeout, max_x, max_yaw)):
            raise ValueError('Limits and timeout must be finite and positive')
        if max_x > 0.6 or max_yaw > 0.6:
            raise ValueError('Onsite upper velocity bounds are 0.6')
        self.source = source
        self.timeout, self.max_x, self.max_yaw = timeout, max_x, max_yaw
        self._value, self._stamp = Velocity(), None

    def accept(self, source, x, yaw, now):
        # Inactive input never refreshes the active source's watchdog.
        if self.source == 'disabled' or source != self.source:
            return False
        if not all(math.isfinite(v) for v in (x, yaw, now)):
            self.invalidate()
            return False
        self._value = Velocity(max(-self.max_x, min(self.max_x, x)),
                               max(-self.max_yaw, min(self.max_yaw, yaw)))
        self._stamp = now
        return True

    def invalidate(self):
        self._value, self._stamp = Velocity(), None

    def output(self, now):
        if (self.source == 'disabled' or self._stamp is None or
                not math.isfinite(now) or not 0 <= now - self._stamp <= self.timeout):
            self.invalidate()
            return Velocity()
        return self._value
