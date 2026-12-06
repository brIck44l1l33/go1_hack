"""Linux USB discovery, passive protocol detection and reconnect state machine."""
import fcntl
import os
from pathlib import Path
import re
import select
import termios
import time
from typing import NamedTuple

from .protocol import Decoder

# CP210x from the supplied udev rule, plus common USB-UART bridges.
BRIDGES = {'10c4:ea60', '1a86:7523', '1a86:5523', '1a86:55d4',
           '1a86:55d3', '0403:6001', '067b:2303'}


class Device(NamedTuple):
    path: Path
    usb_id: str
    serial: str
    location: str


def discover(dev_root, usb_id='', serial='', location='', sys_root=Path('/sys/class/tty')):
    for tty in sorted(sys_root.glob('tty*')):
        if not re.fullmatch(r'tty(USB|ACM)\d+', tty.name):
            continue
        try:
            interface = (tty / 'device').resolve(strict=True)
            for usb in (interface, *interface.parents):
                if (usb / 'idVendor').is_file() and (usb / 'idProduct').is_file():
                    break
            else:
                continue
            vid = (usb / 'idVendor').read_text().strip().lower()
            pid = (usb / 'idProduct').read_text().strip().lower()
            identity = vid + ':' + pid
            sn = (usb / 'serial').read_text().strip() if (usb / 'serial').exists() else ''
            if vid == '8086' or (usb_id and identity != usb_id.lower()):
                continue
            if not usb_id and identity not in BRIDGES:
                continue
            if (serial and sn != serial) or (location and usb.name != location):
                continue
            path = dev_root / tty.name
            if path.is_char_device():
                yield Device(path, identity, sn, usb.name)
        except OSError:
            continue  # unplugged during discovery


class Port:
    def __init__(self, device, bins):
        self.device = device
        self.decoder = Decoder(bins)
        self.fd = os.open(device.path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        self.saved = None
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.saved = termios.tcgetattr(self.fd)
            config = termios.tcgetattr(self.fd)
            config[:6] = [0, 0, termios.CLOCAL | termios.CREAD | termios.CS8,
                          0, termios.B230400, termios.B230400]
            config[6][termios.VMIN] = 1
            config[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, config)
            termios.tcflush(self.fd, termios.TCIFLUSH)
        except Exception:
            self.close()
            raise

    def read(self, now_ns):
        if not select.select([self.fd], [], [], 0)[0]:
            return []
        try:
            data = os.read(self.fd, 8192)
        except BlockingIOError:
            return []
        if not data:
            raise OSError('USB disconnected')
        return list(self.decoder.feed(data, now_ns))

    def close(self):
        if self.fd is None:
            return
        try:
            if self.saved is not None:
                termios.tcsetattr(self.fd, termios.TCSANOW, self.saved)
        except (OSError, termios.error):
            pass
        finally:
            os.close(self.fd)
            self.fd = None


class Connection:
    """Observe all eligible ports together. Only lock on complete revolutions."""
    def __init__(self, candidates, report, bins=360, clock=time.monotonic):
        self.candidates = candidates
        self.report = report
        self.clock = clock
        self.bins = bins
        self.active = None
        self.probes = {}
        self.deadline = 0.0

    def close(self):
        if self.active:
            self.active.close()
            self.active = None
        for port in self.probes:
            port.close()
        self.probes.clear()
        self.deadline = self.clock() + 1.0

    def poll(self, now_ns):
        now = self.clock()
        if self.active:
            try:
                scans = self.active.read(now_ns)
                if scans:
                    self.deadline = now + 1.0
                    return scans
                if now >= self.deadline:
                    raise OSError('no complete scan for 1 second')
            except OSError as error:
                self.report('Lost ' + str(self.active.device.path) + ': ' + str(error))
                self.close()
            return []
        if not self.probes:
            if now < self.deadline:
                return []
            self.deadline = now + 1.0
            devices = list(self.candidates())
            if not devices:
                self.report('Waiting for USB-UART. Check USB ID, host driver and device mount.')
            for device in devices:
                try:
                    self.probes[Port(device, self.bins)] = 0
                except (OSError, termios.error) as error:
                    self.report(f'Cannot open {device.path}: {error}')
            return []
        for port in list(self.probes):
            try:
                if port.read(now_ns):
                    self.probes[port] = now
            except OSError:
                port.close()
                del self.probes[port]
        if now >= self.deadline:
            matches = [p for p, stamp in self.probes.items() if stamp and now - stamp < 0.6]
            if len(matches) == 1:
                self.active = matches[0]
                del self.probes[self.active]
                for port in self.probes:
                    port.close()
                self.probes.clear()
                self.deadline = now + 1.0
                self.report(f'Connected: {self.active.device}')
            else:
                if matches:
                    self.report('Multiple compatible lidars. Set LIDAR_SERIAL or LIDAR_LOCATION: '
                                + str([p.device for p in matches]))
                else:
                    self.report('No complete LDROBOT scans at 230400 baud')
                self.close()
        return []
