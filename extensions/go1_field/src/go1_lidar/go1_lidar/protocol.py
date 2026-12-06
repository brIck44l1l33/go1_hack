"""STL-19P. Wire layout and interpolation adapted from LDROBOT LiPkg (MIT)."""
import math
import struct
from typing import NamedTuple

from .crc import crc8

HEADER = b'\x54\x2c'
FRAME_SIZE = 47
POINTS = 12
MIN_RANGE = 0.03
MAX_RANGE = 12.0


class Scan(NamedTuple):
    stamp_ns: int
    period: float
    ranges: list
    intensities: list


class Decoder:
    def __init__(self, bins=360):
        self.bins = bins
        self.buffer = bytearray()
        self.previous = None
        self.crc_errors = 0
        self.valid_packets = 0
        self.reset_turn()

    def reset_turn(self):
        self.started = False
        self.count = 0
        self.speed_sum = 0
        self.ranges = [math.inf] * self.bins
        self.intensities = [0.0] * self.bins

    def feed(self, data, now_ns):
        self.buffer.extend(data)
        while len(self.buffer) >= FRAME_SIZE:
            start = self.buffer.find(HEADER)
            if start < 0:
                del self.buffer[:-1]
                break
            del self.buffer[:start]
            if len(self.buffer) < FRAME_SIZE:
                break
            packet = self.buffer[:FRAME_SIZE]
            if crc8(packet[:-1]) != packet[-1]:
                self.crc_errors += 1
                del self.buffer[0]
                continue
            del self.buffer[:FRAME_SIZE]
            speed, first = struct.unpack_from('<HH', packet, 2)
            last = struct.unpack_from('<H', packet, 42)[0]
            span = (last - first) % 36000
            if not (first < 36000 and last < 36000 and 720 <= speed <= 7200
                    and 0 < span <= 2000):
                continue
            self.valid_packets += 1
            # Approximate USB queue delay from bytes remaining in this read.
            end_ns = now_ns - round((len(self.buffer) + FRAME_SIZE) * 10e9 / 230400)
            for i in range(POINTS):
                angle = ((first + i * span / (POINTS - 1)) % 36000) / 100
                distance, intensity = struct.unpack_from('<HB', packet, 6 + 3 * i)
                if self.previous is not None:
                    gap = (angle - self.previous) % 360
                    if gap > 15:
                        self.reset_turn()
                    elif angle < self.previous:
                        if self.started and self.count >= 100:
                            period = 360 * self.count / self.speed_sum
                            stamp = end_ns - round((POINTS - 1 - i) * 1e9 / 5000)
                            yield Scan(stamp, period, self.ranges, self.intensities)
                        self.reset_turn()
                        self.started = True
                self.previous = angle
                if not self.started:
                    continue
                self.count += 1
                self.speed_sum += speed
                if self.count > 3000:
                    self.reset_turn()
                    continue
                # Hardware angles increase clockwise. Keep nearest hit per ROS bin.
                index = (-round(angle * self.bins / 360)) % self.bins
                meters = distance * 0.001
                if MIN_RANGE <= meters <= MAX_RANGE and meters < self.ranges[index]:
                    self.ranges[index] = meters
                    self.intensities[index] = float(intensity)
