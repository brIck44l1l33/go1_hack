"""Pure conversion of go1_lidar's full revolution to RF2O's symmetric FOV."""
import math


def normalize(ranges, intensities, angle_min, angle_max, increment,
              range_min, range_max, min_valid=30):
    n = len(ranges)
    if n < 90 or n > 2000 or n % 2:
        raise ValueError('Expected an even number of 90..2000 D500 bins')
    if not all(math.isfinite(x) for x in
               (angle_min, angle_max, increment, range_min, range_max)):
        raise ValueError('Non-finite scan metadata')
    step = math.tau / n
    if (abs(angle_min) > 1e-5 or abs(increment - step) > 1e-5 or
            abs(angle_max - (n - 1) * step) > 1e-4):
        raise ValueError('Expected go1_lidar angles: 0 .. 2*pi-step, CCW')
    if not 0 < range_min < range_max:
        raise ValueError('Invalid range limits')
    if intensities and len(intensities) != n:
        raise ValueError('Intensity size differs from range size')
    cleaned = [float(r) if math.isfinite(r) and range_min <= r <= range_max
               else math.inf for r in ranges]
    if sum(math.isfinite(r) for r in cleaned) < min_valid:
        raise ValueError('Too few valid returns; move away from empty/degenerate views')
    # The last ray repeats the first at +pi. Both angle endpoints are exact,
    # so RF2O's implicit -FOV/2 origin agrees with the LaserScan geometry.
    indices = list(range(n // 2, n)) + list(range(n // 2 + 1))
    out = [cleaned[i] for i in indices]
    levels = [float(intensities[i]) for i in indices] if intensities else []
    return out, levels, -math.pi, math.pi, step


class StreamGuard:
    """Latch on gaps/backwards time/geometry changes. Restart the full session."""
    def __init__(self, timeout):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('scan_timeout must be positive')
        self.timeout = timeout
        self.last_stamp = None
        self.last_wall = None
        self.geometry = None
        self.fault = ''

    def accept(self, stamp_ns, wall, geometry):
        if self.fault:
            return False
        if stamp_ns <= 0:
            self.fault = 'Non-positive scan timestamp'
        elif self.last_stamp is not None:
            dt = (stamp_ns - self.last_stamp) * 1e-9
            if dt <= 0:
                self.fault = 'Repeated/backwards scan timestamp'
            elif dt > self.timeout or wall - self.last_wall > self.timeout:
                self.fault = 'Scan gap; motion during the gap is unknown'
            elif geometry != self.geometry:
                self.fault = 'Scan geometry or frame changed'
        if self.fault:
            return False
        self.last_stamp, self.last_wall, self.geometry = stamp_ns, wall, geometry
        return True

    def check_timeout(self, wall):
        if (not self.fault and self.last_wall is not None and
                wall - self.last_wall > self.timeout):
            self.fault = 'Scan timeout; save map and restart the full mapping session'
        return self.fault
