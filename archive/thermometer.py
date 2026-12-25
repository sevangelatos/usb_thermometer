#!/usr/bin/env python3
"""
thermometer.py - read the "HT07" / TEMPer-style USB thermometer on Linux.

The device is a WCH CH341 USB-serial bridge (USB ID 4348:5523) with an
LM75-compatible temperature sensor (I2C 0x4F) and a 24xx02 EEPROM (I2C 0x50).
It sends nothing on the serial data lines. Instead, the modem control lines
work as a bit-banged I2C bus:

    RTS -> SDA (out)    DTR -> SCL (out)    CTS <- SDA (in)

Only the Python standard library is used. The user must have read/write
access to the tty (for example, membership in the "dialout" group).
"""

import argparse
import csv
import datetime as _dt
import errno
import fcntl
import glob
import json
import os
import statistics
import struct
import sys
import termios
import time

__version__ = "1.1.0"

# USB IDs of CH341 bridges used by TEMPer/HT07-style sticks. Only these are
# probed automatically: probing toggles DTR/RTS, which resets boards such as
# Arduino/ESP clones that use the generic CH340 (1a86:7523).
KNOWN_USB_IDS = frozenset({
    ("4348", "5523"),  # WinChipHead CH341 (original TEMPer / HT07)
    ("1a86", "5523"),  # QinHeng CH341 (same chip, newer vendor ID)
})

LM75_ADDR = 0x4F
EEPROM_ADDR = 0x50
REG_TEMP, REG_CONF, REG_THYST, REG_TOS = 0, 1, 2, 3
# TMP75/DS75-style resolution bits (R1:R0 in config bits 6:5).
RESOLUTION_BITS = {9: 0b00, 10: 0b01, 11: 0b10, 12: 0b11}
# Worst-case conversion times (s) for each resolution, rounded up.
CONVERSION_TIME = {9: 0.05, 10: 0.1, 11: 0.2, 12: 0.4}
# Bit-banging timing (s): settle time after each line change, and the wait
# before sampling CTS (the ch341 driver updates it from a 1 ms interrupt EP).
DEFAULT_BIT_DELAY = 0.001
DEFAULT_READ_DELAY = 0.003


class DeviceError(Exception):
    """Communication failure with the thermometer."""


# --------------------------------------------------------------------------
# Device discovery
# --------------------------------------------------------------------------

def _read_sysfs(path):
    """Return the stripped contents of a sysfs attribute, or None."""
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


def _usb_info_for_tty(tty_name):
    """
    Describe the USB device behind a tty.

    :param tty_name: tty name without /dev, e.g. "ttyUSB0".
    :return: dict with keys tty, vid, pid, product, busnum, devnum, usb_path,
             driver; or None if the tty is not backed by a USB device.
    """
    dev = os.path.realpath(f"/sys/class/tty/{tty_name}/device")
    driver_link = os.path.join(dev, "driver")
    driver = None
    if os.path.exists(driver_link):
        driver = os.path.basename(os.path.realpath(driver_link))
    node = dev
    while node and node != "/":
        vid = _read_sysfs(os.path.join(node, "idVendor"))
        pid = _read_sysfs(os.path.join(node, "idProduct"))
        if vid and pid:
            return {
                "tty": f"/dev/{tty_name}",
                "vid": vid.lower(),
                "pid": pid.lower(),
                "product": _read_sysfs(os.path.join(node, "product")),
                "busnum": _read_sysfs(os.path.join(node, "busnum")),
                "devnum": _read_sysfs(os.path.join(node, "devnum")),
                "usb_path": os.path.basename(node),
                "driver": driver,
            }
        node = os.path.dirname(node)
    return None


def list_candidates(usb_ids=KNOWN_USB_IDS, any_id=False):
    """
    List USB serial ports by USB ID. Does not open the ports.

    :param usb_ids: set of (vid, pid) lowercase hex string tuples to match.
    :param any_id: if True, return every ttyUSB device regardless of ID.
    :return: list of dicts as returned by _usb_info_for_tty(), sorted by tty.
    """
    out = []
    for path in sorted(glob.glob("/sys/class/tty/ttyUSB*")):
        info = _usb_info_for_tty(os.path.basename(path))
        if info is None:
            continue
        if any_id or (info["vid"], info["pid"]) in usb_ids:
            out.append(info)
    return out


def probe(port, addr=LM75_ADDR, bit_delay=DEFAULT_BIT_DELAY,
          read_delay=DEFAULT_READ_DELAY):
    """
    Check whether a temperature sensor answers on a port.

    :param port: serial device path.
    :param addr: I2C address of the sensor.
    :param bit_delay: delay after each line change, in seconds.
    :param read_delay: delay before sampling CTS, in seconds.
    :return: True if the sensor ACKs its address, otherwise False.
    """
    try:
        with Thermometer(port, addr, bit_delay, read_delay, lock=False) as t:
            return t.bus.ping(addr)
    except (OSError, DeviceError):
        return False


def detect(addr=LM75_ADDR, usb_ids=KNOWN_USB_IDS, bit_delay=DEFAULT_BIT_DELAY,
           read_delay=DEFAULT_READ_DELAY):
    """
    Find the first port with a matching USB ID and a responding sensor.

    :param addr: I2C address of the sensor.
    :param usb_ids: set of (vid, pid) tuples allowed to be probed.
    :param bit_delay: delay after each line change, in seconds.
    :param read_delay: delay before sampling CTS, in seconds.
    :return: tty path, or None if nothing was found.
    """
    for info in list_candidates(usb_ids):
        if probe(info["tty"], addr, bit_delay, read_delay):
            return info["tty"]
    return None


def wait_for_device(timeout=None, poll=1.0, addr=LM75_ADDR,
                    usb_ids=KNOWN_USB_IDS, log=None,
                    bit_delay=DEFAULT_BIT_DELAY, read_delay=DEFAULT_READ_DELAY):
    """
    Block until a thermometer is plugged in.

    :param timeout: maximum wait in seconds, or None to wait forever.
    :param poll: seconds between detection attempts.
    :param addr: I2C address of the sensor.
    :param usb_ids: set of (vid, pid) tuples allowed to be probed.
    :param log: optional callable(str) for a one-time "waiting" message.
    :param bit_delay: delay after each line change, in seconds.
    :param read_delay: delay before sampling CTS, in seconds.
    :return: tty path, or None on timeout.
    """
    deadline = None if timeout is None else time.monotonic() + timeout
    announced = False
    while True:
        port = detect(addr, usb_ids, bit_delay, read_delay)
        if port:
            return port
        if log and not announced:
            log("Waiting for thermometer to be plugged in...")
            announced = True
        if deadline is not None and time.monotonic() >= deadline:
            return None
        time.sleep(poll)


# --------------------------------------------------------------------------
# Bit-banged I2C over modem control lines
# --------------------------------------------------------------------------

class ModemI2C:
    """Minimal I2C master on RTS (SDA), DTR (SCL), and CTS (SDA readback)."""

    def __init__(self, fd, bit_delay=DEFAULT_BIT_DELAY,
                 read_delay=DEFAULT_READ_DELAY):
        """
        :param fd: open file descriptor of the tty.
        :param bit_delay: delay after each line change, in seconds.
        :param read_delay: delay before sampling CTS, in seconds.
        """
        self.fd = fd
        self.bit_delay = bit_delay
        self.read_delay = read_delay
        self._scl = 1
        self._sda = 1
        self._apply()

    # Low-level line control -------------------------------------------
    def _apply(self):
        v = (termios.TIOCM_DTR if self._scl else 0) | \
            (termios.TIOCM_RTS if self._sda else 0)
        fcntl.ioctl(self.fd, termios.TIOCMSET, struct.pack("I", v))
        if self.bit_delay:
            time.sleep(self.bit_delay)

    def scl(self, b):
        """Drive SCL (DTR) high or low."""
        self._scl = 1 if b else 0
        self._apply()

    def sda(self, b):
        """Drive SDA (RTS) high (released) or low."""
        self._sda = 1 if b else 0
        self._apply()

    def read_sda(self):
        """Sample SDA via CTS. :return: 0 or 1."""
        if self.read_delay:
            time.sleep(self.read_delay)
        raw = fcntl.ioctl(self.fd, termios.TIOCMGET, struct.pack("I", 0))
        return 1 if struct.unpack("I", raw)[0] & termios.TIOCM_CTS else 0

    # I2C primitives ----------------------------------------------------
    def start(self):
        """Issue an I2C START (or repeated START) condition."""
        self.sda(1); self.scl(1); self.sda(0); self.scl(0)

    def stop(self):
        """Issue an I2C STOP condition."""
        self.sda(0); self.scl(1); self.sda(1)

    def write_byte(self, byte):
        """
        Clock out one byte, MSB first.

        :param byte: value 0-255.
        :return: True if the slave ACKed.
        """
        for i in range(7, -1, -1):
            self.sda((byte >> i) & 1)
            self.scl(1)
            self.scl(0)
        self.sda(1)
        self.scl(1)
        ack = self.read_sda() == 0
        self.scl(0)
        return ack

    def read_byte(self, ack):
        """
        Clock in one byte, MSB first.

        :param ack: True to ACK (more bytes follow), False to NACK the last.
        :return: value 0-255.
        """
        val = 0
        self.sda(1)
        for _ in range(8):
            self.scl(1)
            val = (val << 1) | self.read_sda()
            self.scl(0)
        self.sda(0 if ack else 1)
        self.scl(1)
        self.scl(0)
        self.sda(1)
        return val

    # Transactions ------------------------------------------------------
    def recover(self):
        """Clock out a stuck slave and issue STOP."""
        self.sda(1)
        for _ in range(9):
            self.scl(1)
            self.scl(0)
        self.stop()

    def ping(self, addr):
        """
        :param addr: 7-bit I2C address.
        :return: True if a device ACKs the address.
        """
        self.start()
        ok = self.write_byte(addr << 1)
        self.stop()
        return ok

    def write(self, addr, data):
        """
        Write bytes to a device.

        :param addr: 7-bit I2C address.
        :param data: iterable of byte values (usually register, then payload).
        :raises DeviceError: if any byte is not ACKed.
        """
        self.start()
        try:
            if not self.write_byte(addr << 1):
                raise DeviceError(f"no ACK from 0x{addr:02x} (write address)")
            for i, b in enumerate(data):
                if not self.write_byte(b):
                    raise DeviceError(f"no ACK from 0x{addr:02x} on byte {i}")
        finally:
            self.stop()

    def read_reg(self, addr, reg, n):
        """
        Read bytes starting at a register (write pointer, repeated START, read).

        :param addr: 7-bit I2C address.
        :param reg: register / memory address byte.
        :param n: number of bytes to read (>= 1).
        :return: bytes of length n.
        :raises DeviceError: if the address or register is not ACKed.
        """
        self.start()
        try:
            if not self.write_byte(addr << 1):
                raise DeviceError(f"no ACK from 0x{addr:02x} (write address)")
            if not self.write_byte(reg):
                raise DeviceError(f"no ACK from 0x{addr:02x} (register 0x{reg:02x})")
            self.start()  # repeated start
            if not self.write_byte((addr << 1) | 1):
                raise DeviceError(f"no ACK from 0x{addr:02x} (read address)")
            return bytes(self.read_byte(i < n - 1) for i in range(n))
        finally:
            self.stop()

    def scan(self, first=0x08, last=0x77):
        """
        :param first: first 7-bit address to try.
        :param last: last 7-bit address to try (inclusive).
        :return: list of addresses that ACKed.
        """
        found = []
        for a in range(first, last + 1):
            if self.ping(a):
                found.append(a)
        return found


# --------------------------------------------------------------------------
# Thermometer
# --------------------------------------------------------------------------

def _lm75_decode(hi, lo):
    """Convert an LM75 two-byte register to °C (12-bit, two's complement)."""
    raw = ((hi << 8) | lo) >> 4
    if raw & 0x800:
        raw -= 0x1000
    return raw * 0.0625


class Thermometer:
    """An open HT07/TEMPer device: LM75-type sensor plus EEPROM over ModemI2C."""

    def __init__(self, port, addr=LM75_ADDR, bit_delay=DEFAULT_BIT_DELAY,
                 read_delay=DEFAULT_READ_DELAY, lock=True):
        """
        Open the port and release the bus.

        :param port: serial device path, e.g. /dev/ttyUSB0.
        :param addr: I2C address of the temperature sensor.
        :param bit_delay: delay after each line change, in seconds.
        :param read_delay: delay before sampling CTS, in seconds.
        :param lock: take an exclusive non-blocking flock on the port.
        :raises DeviceError: if the port is locked by another process.
        :raises OSError: if the port cannot be opened or configured.
        """
        self.addr = addr
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            if lock:
                try:
                    fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except OSError as e:
                    if e.errno in (errno.EWOULDBLOCK, errno.EAGAIN):
                        raise DeviceError(f"{port} is in use by another process")
                    raise
            attrs = termios.tcgetattr(self.fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0
            attrs[4] = attrs[5] = termios.B9600
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            self.bus = ModemI2C(self.fd, bit_delay, read_delay)
            self.bus.stop()
        except Exception:
            os.close(self.fd)
            raise

    def close(self):
        """Close the port. Safe to call more than once."""
        if self.fd is not None:
            try:
                os.close(self.fd)
            finally:
                self.fd = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # LM75 helpers ------------------------------------------------------
    def read_config(self):
        """:return: the sensor configuration register (0-255)."""
        return self.bus.read_reg(self.addr, REG_CONF, 1)[0]

    def set_resolution(self, bits):
        """
        Set the conversion resolution and wait for one conversion.

        :param bits: 9, 10, 11, or 12.
        """
        cfg = self.read_config()
        cfg = (cfg & ~0x60) | (RESOLUTION_BITS[bits] << 5)
        self.bus.write(self.addr, [REG_CONF, cfg])
        time.sleep(CONVERSION_TIME[bits])

    def resolution(self):
        """:return: the configured resolution in bits (9-12)."""
        r = (self.read_config() >> 5) & 0b11
        return {v: k for k, v in RESOLUTION_BITS.items()}[r]

    def read_celsius_once(self):
        """
        Read the temperature register once, without retries.

        :return: temperature in °C.
        :raises DeviceError: on bus errors.
        """
        hi, lo = self.bus.read_reg(self.addr, REG_TEMP, 2)
        if (hi, lo) == (0xFF, 0xFF):
            raise DeviceError("bus returned 0xFFFF (sensor not responding)")
        return _lm75_decode(hi, lo)

    def read_celsius(self, samples=1, retries=3):
        """
        Read the temperature, with bus recovery and retries.

        :param samples: number of reads; the median is returned.
        :param retries: extra attempts per sample after a bus error.
        :return: temperature in °C.
        :raises DeviceError: if a sample still fails after all retries.
        """
        values = []
        for i in range(samples):
            for attempt in range(retries + 1):
                try:
                    values.append(self.read_celsius_once())
                    break
                except DeviceError:
                    if attempt == retries:
                        raise
                    self.bus.recover()
                    time.sleep(0.05)
            if i < samples - 1:
                time.sleep(0.1)
        return statistics.median(values)

    def read_limits(self):
        """:return: (T_hyst, T_os) thermostat thresholds in °C."""
        th = self.bus.read_reg(self.addr, REG_THYST, 2)
        to = self.bus.read_reg(self.addr, REG_TOS, 2)
        return _lm75_decode(*th), _lm75_decode(*to)

    def read_eeprom(self, length=256):
        """
        Read the 24xx02 EEPROM from offset 0, in 16-byte transactions.

        :param length: number of bytes (at most 256).
        :return: bytes read.
        """
        data = b""
        for off in range(0, length, 16):
            data += self.bus.read_reg(EEPROM_ADDR, off, min(16, length - off))
        return data


# --------------------------------------------------------------------------
# Output
# --------------------------------------------------------------------------

UNIT_SYMBOL = {"C": "°C", "F": "°F", "K": "K"}


def convert(celsius, unit):
    """
    :param celsius: temperature in °C.
    :param unit: "C", "F", or "K".
    :return: temperature in the requested unit.
    """
    if unit == "F":
        return celsius * 9 / 5 + 32
    if unit == "K":
        return celsius + 273.15
    return celsius


class Emitter:
    """Formats readings to stdout according to the parsed CLI options."""

    def __init__(self, args):
        """:param args: argparse namespace from parse_args()."""
        self.args = args
        self.csv_writer = None
        self.header_done = False

    def emit(self, port, celsius):
        """
        Print one reading.

        :param port: device path (included in JSON output).
        :param celsius: calibrated temperature in °C.
        """
        a = self.args
        value = round(convert(celsius, a.unit), a.precision)
        ts = _dt.datetime.now().astimezone()
        ts_str = ts.isoformat(timespec="seconds") if not a.unix_time else f"{ts.timestamp():.3f}"
        if a.format == "json":
            rec = {"time": ts_str, "temperature": value, "unit": a.unit, "port": port}
            print(json.dumps(rec), flush=True)
        elif a.format == "csv":
            if self.csv_writer is None:
                self.csv_writer = csv.writer(sys.stdout, lineterminator="\n")
            if not self.header_done and not a.no_header:
                self.csv_writer.writerow(["time", "temperature", "unit"])
            self.header_done = True
            self.csv_writer.writerow([ts_str, f"{value:.{a.precision}f}", a.unit])
            sys.stdout.flush()
        elif a.format == "raw":
            print(f"{value:.{a.precision}f}", flush=True)
        else:
            prefix = f"{ts_str}  " if a.timestamp else ""
            print(f"{prefix}{value:.{a.precision}f} {UNIT_SYMBOL[a.unit]}", flush=True)


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------

def _usb_id(text):
    """argparse type for VID:PID, e.g. "1a86:7523". :return: (vid, pid)."""
    try:
        vid, pid = text.lower().split(":")
        if len(vid) != 4 or len(pid) != 4:
            raise ValueError
        int(vid, 16), int(pid, 16)
    except ValueError:
        raise argparse.ArgumentTypeError(f"expected VID:PID in hex, got {text!r}")
    return vid, pid


def parse_args(argv=None):
    """
    :param argv: argument list, or None for sys.argv[1:].
    :return: argparse namespace with an added usb_ids set.
    """
    p = argparse.ArgumentParser(
        description="Read the HT07 / TEMPer-style CH341 USB thermometer "
                    "(LM75 over bit-banged I2C on RTS/DTR/CTS).",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)

    g = p.add_argument_group("device selection")
    g.add_argument("-p", "--port", help="serial device (default: auto-detect)")
    g.add_argument("-w", "--wait", action="store_true",
                   help="wait for the device to be plugged in if not found")
    g.add_argument("--wait-timeout", type=float, metavar="SEC",
                   help="give up waiting after SEC seconds (default: forever)")
    g.add_argument("--address", type=lambda s: int(s, 0), default=LM75_ADDR,
                   help="I2C address of the temperature sensor")
    g.add_argument("--usb-id", type=_usb_id, action="append", default=[],
                   metavar="VID:PID",
                   help="also auto-detect this USB ID (repeatable). Probing "
                   "toggles DTR/RTS, which resets Arduino/ESP boards, so only "
                   "add IDs that no such board uses (e.g. not 1a86:7523 if "
                   "one is plugged in)")

    g = p.add_argument_group("reading")
    g.add_argument("-n", "--count", type=int, default=1,
                   help="number of readings (0 = forever)")
    g.add_argument("-f", "--follow", action="store_true",
                   help="read continuously (same as --count 0)")
    g.add_argument("-i", "--interval", type=float, default=1.0,
                   help="seconds between readings")
    g.add_argument("-s", "--samples", type=int, default=1,
                   help="samples per reading (median is reported)")
    g.add_argument("-r", "--resolution", type=int, choices=(9, 10, 11, 12),
                   default=12, help="sensor resolution in bits "
                   "(9=0.5, 10=0.25, 11=0.125, 12=0.0625 °C)")
    g.add_argument("--keep-resolution", action="store_true",
                   help="do not change the sensor's resolution setting")
    g.add_argument("-o", "--offset", type=float, default=0.0,
                   help="calibration offset in °C, added to every reading")
    g.add_argument("--reconnect", action="store_true",
                   help="in continuous mode, wait for the device again if it is unplugged")

    g = p.add_argument_group("output")
    g.add_argument("-u", "--unit", type=str.upper, choices=("C", "F", "K"),
                   default="C", help="temperature unit")
    g.add_argument("-F", "--format", choices=("text", "raw", "json", "csv"),
                   default="text", help="output format")
    g.add_argument("-t", "--timestamp", action="store_true",
                   help="prefix text output with an ISO timestamp")
    g.add_argument("--unix-time", action="store_true",
                   help="use Unix epoch seconds for timestamps")
    g.add_argument("--precision", type=int, default=2,
                   help="decimal places")
    g.add_argument("--no-header", action="store_true",
                   help="omit the CSV header line")
    g.add_argument("-v", "--verbose", action="store_true",
                   help="print diagnostic messages to stderr")

    g = p.add_argument_group("diagnostics (each runs and exits)")
    g.add_argument("-l", "--list", action="store_true",
                   help="list candidate USB serial devices and exit")
    g.add_argument("--list-all", action="store_true",
                   help="list every ttyUSB device with its USB ID and exit "
                   "(only known IDs are probed)")
    g.add_argument("--scan", action="store_true",
                   help="scan the I2C bus and exit")
    g.add_argument("--info", action="store_true",
                   help="show sensor registers and exit")
    g.add_argument("--dump-eeprom", action="store_true",
                   help="hex-dump the 24xx02 EEPROM and exit")

    g = p.add_argument_group("timing (tune if readings are unreliable)")
    g.add_argument("--bit-delay", type=float, default=DEFAULT_BIT_DELAY,
                   metavar="SEC", help="delay after each line change")
    g.add_argument("--read-delay", type=float, default=DEFAULT_READ_DELAY,
                   metavar="SEC", help="delay before sampling CTS")

    p.add_argument("-V", "--version", action="version",
                   version=f"%(prog)s {__version__}")
    a = p.parse_args(argv)
    if a.follow:
        a.count = 0
    if a.count < 0:
        p.error("--count must be >= 0")
    if a.samples < 1:
        p.error("--samples must be >= 1")
    if a.interval < 0:
        p.error("--interval must be >= 0")
    a.usb_ids = KNOWN_USB_IDS | set(a.usb_id)
    return a


def main(argv=None):
    """
    CLI entry point.

    :param argv: argument list, or None for sys.argv[1:].
    :return: exit code (0 ok, 1 error / nothing listed, 2 device not found).
    """
    a = parse_args(argv)

    def log(msg):
        if a.verbose:
            print(msg, file=sys.stderr, flush=True)

    def info(msg):  # always shown on stderr
        print(msg, file=sys.stderr, flush=True)

    # ---- listing ---------------------------------------------------------
    if a.list or a.list_all:
        devs = list_candidates(a.usb_ids, any_id=a.list_all)
        if not devs:
            info("No matching USB serial devices found.")
            return 1
        for d in devs:
            if (d["vid"], d["pid"]) not in a.usb_ids:
                tag = "not probed: unknown USB ID"
            elif probe(d["tty"], a.address, a.bit_delay, a.read_delay):
                tag = "thermometer OK"
            else:
                tag = "no sensor response"
            print(f"{d['tty']}  {d['vid']}:{d['pid']}  bus {d['busnum']} dev {d['devnum']}  "
                  f"usb {d['usb_path']}  driver={d['driver']}  "
                  f"{d['product'] or ''}  [{tag}]")
        return 0

    # ---- locate the device ----------------------------------------------
    def locate(wait):
        if a.port:
            if wait and not os.path.exists(a.port):
                info(f"Waiting for {a.port} ...")
                deadline = None if a.wait_timeout is None else time.monotonic() + a.wait_timeout
                while not os.path.exists(a.port):
                    if deadline is not None and time.monotonic() >= deadline:
                        return None
                    time.sleep(1)
                time.sleep(0.5)  # let udev set permissions
            return a.port
        port = detect(a.address, a.usb_ids, a.bit_delay, a.read_delay)
        if port or not wait:
            return port
        return wait_for_device(a.wait_timeout, 1.0, a.address, a.usb_ids,
                               info, a.bit_delay, a.read_delay)

    port = locate(a.wait)
    if not port:
        info("Thermometer not found (try --wait, --list-all, or --port).")
        return 2
    log(f"Using {port}")

    # ---- diagnostics -----------------------------------------------------
    try:
        if a.scan or a.info or a.dump_eeprom:
            with Thermometer(port, a.address, a.bit_delay, a.read_delay) as t:
                if a.scan:
                    found = t.bus.scan()
                    names = {LM75_ADDR: "LM75-type temperature sensor",
                             EEPROM_ADDR: "24xx02 EEPROM"}
                    for addr in found:
                        print(f"0x{addr:02x}  {names.get(addr, '')}")
                    if not found:
                        print("no I2C devices responded")
                if a.info:
                    cfg = t.read_config()
                    thyst, tos = t.read_limits()
                    print(f"port        {port}")
                    print(f"address     0x{a.address:02x}")
                    print(f"config      0x{cfg:02x}  (resolution {t.resolution()} bit, "
                          f"shutdown={'yes' if cfg & 1 else 'no'})")
                    print(f"T_hyst      {thyst:.2f} °C")
                    print(f"T_os        {tos:.2f} °C")
                    print(f"temperature {t.read_celsius():.4f} °C (uncalibrated)")
                if a.dump_eeprom:
                    data = t.read_eeprom()
                    for off in range(0, len(data), 16):
                        chunk = data[off:off + 16]
                        hx = " ".join(f"{b:02x}" for b in chunk)
                        asc = "".join(chr(b) if 32 <= b < 127 else "." for b in chunk)
                        print(f"{off:04x}  {hx:<47}  {asc}")
            return 0
    except (OSError, DeviceError) as e:
        info(f"Error: {e}")
        return 1

    # ---- reading loop ----------------------------------------------------
    emitter = Emitter(a)
    done = 0
    t = None
    try:
        while a.count == 0 or done < a.count:
            try:
                if t is None:
                    t = Thermometer(port, a.address, a.bit_delay, a.read_delay)
                    if not a.keep_resolution:
                        t.set_resolution(a.resolution)
                        log(f"Resolution set to {a.resolution} bit")
                start = time.monotonic()
                c = t.read_celsius(a.samples) + a.offset
                emitter.emit(port, c)
                done += 1
            except (OSError, DeviceError) as e:
                if t is not None:
                    t.close()
                    t = None
                if a.count == 0 and a.reconnect:
                    info(f"Lost device ({e}); waiting for it to come back...")
                    time.sleep(1)
                    port = locate(True)
                    if not port:
                        info("Thermometer not found.")
                        return 2
                    log(f"Reconnected on {port}")
                    continue
                info(f"Error: {e}")
                return 1
            if a.count == 0 or done < a.count:
                time.sleep(max(0.0, a.interval - (time.monotonic() - start)))
    except KeyboardInterrupt:
        pass
    finally:
        if t is not None:
            t.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
