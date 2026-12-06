import math
import os
from pathlib import Path
import pty
import struct
import sys
import tempfile
import termios
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from go1_lidar.connection import Connection, Device, discover
from go1_lidar.protocol import Decoder


def packet(start, distance=1200, strength=53):
    # Independent bit-by-bit implementation of the sensor's CRC-8.
    data = struct.pack('<BBHH', 0x54, 0x2c, 3600, start % 36000)
    data += struct.pack('<HB', distance, strength) * 12
    data += struct.pack('<HH', (start + 792) % 36000, 0)
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (0x4d if crc & 128 else 0)) & 255
    return data + bytes([crc])


def stream(count=100):
    return b''.join(packet(i * 864, 1000 + i, i % 256) for i in range(count))


class ProtocolTest(unittest.TestCase):
    def test_split_crc_and_resync(self):
        decoder = Decoder()
        broken = bytearray(packet(0))
        broken[12] ^= 1
        raw = b'noise\x54' + broken + stream()
        output = []
        for i in range(0, len(raw), 17):
            output.extend(decoder.feed(raw[i:i+17], 2_000_000_000 + i * 50000))
        self.assertEqual(decoder.crc_errors, 1)
        self.assertEqual(decoder.valid_packets, 100)
        self.assertEqual(len(output), 1)
        scan = output[0]
        self.assertEqual(len(scan.ranges), 360)
        self.assertAlmostEqual(scan.period, 0.1)
        self.assertTrue(all(math.isfinite(x) for x in scan.ranges))
        self.assertAlmostEqual(scan.ranges[270], 1.052)
        self.assertEqual(scan.intensities[270], 52.0)
        self.assertGreater(scan.ranges[90], scan.ranges[270])

    def test_gap_discards_incomplete_turn(self):
        data = b''.join(packet(i * 864) for i in range(100) if i not in (51, 52, 53))
        self.assertEqual(list(Decoder().feed(data, 1_000_000_000)), [])

    def test_invalid_distance_and_fixed_bins(self):
        raw = b''.join(packet(i * 864, 0 if i < 60 else 13000) for i in range(100))
        scan, = Decoder(400).feed(raw, 1_000_000_000)
        self.assertEqual(scan.ranges, [math.inf] * 400)
        self.assertEqual(scan.intensities, [0.0] * 400)

    def test_partial_stream_stays_bounded(self):
        decoder = Decoder()
        self.assertFalse(list(decoder.feed(b'X' * 100000 + b'\x54', 0)))
        self.assertEqual(len(decoder.buffer), 1)
        self.assertFalse(list(decoder.feed(packet(0)[1:], 0)))
        self.assertEqual(decoder.valid_packets, 1)


class UsbTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.sys = self.root / 'sys'
        self.dev = self.root / 'dev'
        self.dev.mkdir()
        self.sys.mkdir()
        self.now = 10.0
        self.messages = []
        self.reader = Connection(self.devices, self.messages.append, clock=lambda: self.now)
        self.addCleanup(self.reader.close)

    def devices(self):
        return list(discover(self.dev, sys_root=self.sys))

    def attach(self, name, identifier='10c4:ea60', serial='ABC'):
        master, slave = pty.openpty()
        self.addCleanup(os.close, slave)
        self.addCleanup(self.close_master, master, os.ttyname(slave))
        (self.dev / name).symlink_to(os.ttyname(slave))
        usb = self.root / ('usb-' + name)
        interface = usb / 'interface'
        interface.mkdir(parents=True)
        tty = self.sys / name
        tty.mkdir()
        (tty / 'device').symlink_to(interface)
        vendor, product = identifier.split(':')
        (usb / 'idVendor').write_text(vendor)
        (usb / 'idProduct').write_text(product)
        (usb / 'serial').write_text(serial)
        return master, slave

    @staticmethod
    def close_master(master, slave_name):
        try:
            if os.path.exists(slave_name):
                os.close(master)
        except OSError:
            pass

    def advance(self, dt=0.005):
        self.now += dt
        return self.reader.poll(round(self.now * 1e9))

    def send(self, *masters):
        data = stream(126)
        scans = []
        for i in range(0, len(data), 470):
            for master in masters:
                os.write(master, data[i:i+470])
            scans.extend(self.advance(0.025))
        return scans

    def connect(self, *masters):
        self.advance(1.1)
        self.advance(0.55)
        self.send(*masters)
        self.advance(0.15)

    def test_realsense_and_selectors(self):
        self.attach('ttyACM0', '8086:0b07')
        self.attach('ttyUSB4', '10c4:ea60')
        self.attach('ttyUSB7', '1a86:7523', 'DEF')
        self.attach('video0')
        self.assertEqual(len(self.devices()), 2)
        selected = list(discover(self.dev, serial='DEF', sys_root=self.sys))
        self.assertEqual(selected, [Device(self.dev / 'ttyUSB7', '1a86:7523', 'DEF', 'usb-ttyUSB7')])
        self.assertFalse(list(discover(self.dev, location='wrong', sys_root=self.sys)))

    def test_late_usb_hotplug_and_new_number(self):
        self.advance()
        self.assertIsNone(self.reader.active)
        master, _ = self.attach('ttyUSB0')
        _, unrelated = self.attach('ttyUSB1', serial='silent')
        saved = termios.tcgetattr(unrelated)
        self.connect(master)
        self.assertEqual(self.reader.active.device.path.name, 'ttyUSB0')
        self.assertEqual(termios.tcgetattr(unrelated), saved)
        self.assertTrue(self.send(master))
        os.close(master)
        (self.dev / 'ttyUSB0').unlink()
        self.advance()
        self.assertIsNone(self.reader.active)
        new_master, _ = self.attach('ttyUSB3')
        self.connect(new_master)
        self.assertEqual(self.reader.active.device.path.name, 'ttyUSB3')
        self.assertTrue(self.send(new_master))

    def test_timeout(self):
        master, _ = self.attach('ttyUSB0')
        self.connect(master)
        self.assertIsNotNone(self.reader.active)
        self.advance(1.1)
        self.assertIsNone(self.reader.active)

    def test_ambiguous_lidars(self):
        a, _ = self.attach('ttyUSB1')
        b, _ = self.attach('ttyUSB2')
        self.connect(a, b)
        self.assertIsNone(self.reader.active)
        self.assertIn('Multiple compatible', self.messages[-1])

    def test_read_only_and_busy(self):
        a, _ = self.attach('ttyUSB0')
        self.connect(a)
        other = Connection(self.devices, self.messages.append)
        self.addCleanup(other.close)
        other.poll(1)
        self.assertFalse(other.probes)
        os.set_blocking(a, False)
        with self.assertRaises(BlockingIOError):
            os.read(a, 100)
