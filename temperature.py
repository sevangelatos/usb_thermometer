# /// script
# requires-python = ">=3.10"
# dependencies = ["pyserial>=3.5", "matplotlib>=3.8"]
# ///
"""Read the CH341/LM75 TEMPer and apply the provisional L1 calibration.

By default the LM75 is configured for 11-bit resolution before the first
reading. Pass --no-configure to use the sensor's existing resolution without
writing to it. --graph shows a rolling window of recent samples; --svg saves
the full session history.
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
import re
import sys
import time
from collections.abc import Iterable, Sequence

import serial
from serial.tools import list_ports

SLOPE = 1.2489580712962627
INTERCEPT = -0.546610587268006
LM75_ADDRESS = 0x4F
WRITE_COMMAND = LM75_ADDRESS << 1
READ_COMMAND = (LM75_ADDRESS << 1) | 1
TEMPERATURE_REGISTER = 0x00
CONFIG_REGISTER = 0x01
DEFAULT_RESOLUTION = 11
RESOLUTION_BITS = {9: 0b00, 10: 0b01, 11: 0b10, 12: 0b11}
CONVERSION_TIME = {9: 0.05, 10: 0.1, 11: 0.2, 12: 0.4}
# CH341 bridges used by TEMPer/HT07-style devices; 1A86:5523 is the newer ID.
TARGET_USB_IDS = (
    (0x4348, 0x5523),  # USB\VID_4348&PID_5523
    (0x1A86, 0x5523),  # same CH341 chip under the newer QinHeng vendor ID
)
MAX_HISTORY_POINTS = 1000  # rolling live-graph window; --svg retains all samples


class SensorError(RuntimeError):
    """The sensor did not return a usable reading."""


class SensorNoResponse(SensorError):
    """The sensor did not acknowledge an I2C transaction."""


def byte_bits(value: int) -> tuple[int, ...]:
    return tuple((value >> shift) & 1 for shift in range(7, -1, -1))


WRITE_COMMAND_BITS = byte_bits(WRITE_COMMAND)
READ_COMMAND_BITS = byte_bits(READ_COMMAND)
TEMPERATURE_REGISTER_BITS = byte_bits(TEMPERATURE_REGISTER)


def decode_temperature(bits: Sequence[int] | str, resolution: int = DEFAULT_RESOLUTION) -> float:
    """Decode the top ``resolution`` bits of the LM75 register as signed Celsius."""
    if resolution not in RESOLUTION_BITS:
        raise ValueError("resolution must be 9, 10, 11, or 12 bits")
    values = tuple(int(bit) for bit in bits)
    if len(values) != 16 or any(bit not in (0, 1) for bit in values):
        raise ValueError("expected 16 binary temperature bits")
    raw = 0
    for bit in values[:resolution]:
        raw = (raw << 1) | bit
    sign_bit = 1 << (resolution - 1)
    if raw & sign_bit:
        raw -= 1 << resolution
    return raw * (0.0625 * (2 ** (12 - resolution)))


def calibrate(raw_c: float, slope: float = SLOPE, intercept: float = INTERCEPT) -> float:
    return slope * raw_c + intercept


class SerialModemTransport:
    """Bit-bang SD/SCLK through RTS/DTR and read SD through CTS."""

    def __init__(
        self,
        port: str | None = None,
        polarity: str = "T",
        *,
        baudrate: int = 9600,
        line_delay: float = 0.0005,
        serial_instance=None,
    ) -> None:
        polarity = polarity.upper()
        if polarity not in ("T", "R"):
            raise ValueError("polarity must be T or R")
        self.polarity = polarity
        self.line_delay = line_delay
        if serial_instance is None:
            if port is None:
                raise ValueError("a serial port is required")
            serial_instance = serial.Serial(
                port=port,
                baudrate=baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.1,
                write_timeout=0.1,
                rtscts=False,
                xonxoff=False,
                dsrdtr=False,
            )
        try:
            self.serial = serial_instance
            self.serial.dtr = False
            self.serial.rts = False
        except BaseException:
            try:
                serial_instance.close()
            except Exception:
                pass
            raise

    def _output_level(self, logical_high: bool) -> bool:
        return not logical_high if self.polarity == "T" else bool(logical_high)

    def set_sclk(self, high: bool) -> None:
        self.serial.dtr = self._output_level(high)

    def set_sdata(self, high: bool) -> None:
        self.serial.rts = self._output_level(high)

    def read_sdata(self) -> int:
        # Release SD before reading CTS; this release is part of the wire protocol.
        self.set_sdata(True)
        if self.line_delay:
            time.sleep(self.line_delay)
        cts = bool(self.serial.cts)
        return int(not cts) if self.polarity == "T" else int(cts)

    def close(self) -> None:
        self.serial.close()


class LM75I2C:
    """Ordinary I2C transactions used for the LM75 configuration register."""

    def __init__(self, transport, *, bit_delay: float = 0.001, read_delay: float = 0.003) -> None:
        self.transport = transport
        self.bit_delay = bit_delay
        self.read_delay = read_delay
        self._scl = 1
        self._sda = 1
        self._apply()

    def _apply(self) -> None:
        self.transport.set_sclk(bool(self._scl))
        self.transport.set_sdata(bool(self._sda))
        if self.bit_delay:
            time.sleep(self.bit_delay)

    def scl(self, value: int | bool) -> None:
        self._scl = int(bool(value))
        self._apply()

    def sda(self, value: int | bool) -> None:
        self._sda = int(bool(value))
        self._apply()

    def read_sda(self) -> int:
        if self.read_delay:
            time.sleep(self.read_delay)
        return self.transport.read_sdata()

    def start(self) -> None:
        self.sda(1)
        self.scl(1)
        self.sda(0)
        self.scl(0)

    def stop(self) -> None:
        self.sda(0)
        self.scl(1)
        self.sda(1)

    def write_byte(self, byte: int) -> bool:
        for bit in range(7, -1, -1):
            self.sda((byte >> bit) & 1)
            self.scl(1)
            self.scl(0)
        self.sda(1)
        self.scl(1)
        acknowledged = self.read_sda() == 0
        self.scl(0)
        return acknowledged

    def read_byte(self, acknowledge: bool) -> int:
        value = 0
        self.sda(1)
        for _ in range(8):
            self.scl(1)
            value = (value << 1) | self.read_sda()
            self.scl(0)
        self.sda(0 if acknowledge else 1)
        self.scl(1)
        self.scl(0)
        self.sda(1)
        return value

    def write(self, data: Sequence[int]) -> None:
        self.start()
        try:
            if not self.write_byte(WRITE_COMMAND):
                raise SensorNoResponse("no ACK from LM75 write address")
            for index, byte in enumerate(data):
                if not self.write_byte(byte):
                    raise SensorNoResponse(f"no ACK from LM75 on byte {index}")
        finally:
            self.stop()

    def read_reg(self, register: int, count: int) -> bytes:
        self.start()
        try:
            if not self.write_byte(WRITE_COMMAND):
                raise SensorNoResponse("no ACK from LM75 write address")
            if not self.write_byte(register):
                raise SensorNoResponse(f"no ACK from LM75 register 0x{register:02x}")
            self.start()
            if not self.write_byte(READ_COMMAND):
                raise SensorNoResponse("no ACK from LM75 read address")
            return bytes(self.read_byte(index < count - 1) for index in range(count))
        finally:
            self.stop()


def resolution_from_config(config: int) -> int:
    """Return the LM75 resolution encoded in configuration bits 6:5."""
    return {value: bits for bits, value in RESOLUTION_BITS.items()}[(config >> 5) & 0b11]


def config_with_resolution(config: int, resolution: int) -> int:
    """Change only the two LM75 resolution bits."""
    if resolution not in RESOLUTION_BITS:
        raise ValueError("resolution must be 9, 10, 11, or 12 bits")
    return (config & 0x9F) | (RESOLUTION_BITS[resolution] << 5)


class TEMPerSensor:
    """Read the LM75 temperature register and configure its resolution.

    When ``auto_flip`` is enabled, a no-ACK retries once using the opposite
    polarity.
    """

    def __init__(self, transport, *, delay_scale: float = 0.00001,
                 resolution: int = DEFAULT_RESOLUTION, auto_flip: bool = True) -> None:
        if resolution not in RESOLUTION_BITS:
            raise ValueError("resolution must be 9, 10, 11, or 12 bits")
        self.transport = transport
        self.delay_scale = delay_scale
        self.resolution = resolution
        self.auto_flip = auto_flip
        transport_polarity = getattr(transport, "polarity", "T")
        self.polarity = transport_polarity.upper() if isinstance(transport_polarity, str) else "T"
        if self.polarity not in ("T", "R"):
            raise ValueError("transport polarity must be T or R")

    def _delay(self, ticks: int) -> None:
        if self.delay_scale:
            time.sleep(ticks * self.delay_scale)

    def _sclk(self, high: bool) -> None:
        self.transport.set_sclk(high)

    def _sdout(self, bit: int) -> None:
        self.transport.set_sdata(bool(bit))

    def _sdin(self) -> int:
        return self.transport.read_sdata()

    def _flip_polarity(self) -> None:
        self.polarity = "R" if self.polarity == "T" else "T"
        self.transport.polarity = self.polarity

    def _clock(self) -> None:
        self._delay(10)
        self._sclk(True)
        self._delay(20)
        self._sclk(False)
        self._delay(20)

    def _start(self) -> None:
        self._sdout(1)
        self._delay(50)
        self._sclk(True)
        self._delay(50)
        self._sdout(0)
        self._delay(50)
        self._sclk(False)
        self._delay(50)

    def _stop(self) -> None:
        self._sdout(0)
        self._delay(50)
        self._sclk(True)
        self._delay(50)
        self._sdout(1)
        self._delay(50)

    def _initialize(self) -> None:
        self._delay(50)
        self._sclk(True)
        self._sdout(1)
        self._sdout(1)
        self._sdout(0)
        self._sdout(1)
        self._sclk(True)
        self._sclk(False)
        self._sclk(True)
        self._delay(10)

    def _send(self, bits: Sequence[int]) -> None:
        for bit in bits:
            self._sdout(bit)
            self._clock()

    def _ack(self) -> None:
        status = self._sdin()
        self._clock()
        if status:
            if self.auto_flip:
                self._flip_polarity()
            raise SensorNoResponse("sensor did not acknowledge")

    def read_bits(self) -> tuple[int, ...]:
        self._initialize()
        self._sdout(1)
        self._sdin()  # discarded initialization sample
        self._sdout(0)
        self._sdin()  # discarded initialization sample
        self._start()
        try:
            self._send(WRITE_COMMAND_BITS)
            self._ack()
            self._send(TEMPERATURE_REGISTER_BITS)
            self._ack()
            self._start()
            self._send(READ_COMMAND_BITS)
            self._ack()
            bits: list[int] = []
            for index in range(16):
                bits.append(self._sdin())
                self._clock()
                if index == 7:
                    # Preserve the original extra discarded sample and clock.
                    self._sdin()
                    self._delay(100)
                    self._clock()
            return tuple(bits)
        finally:
            self._sclk(False)
            self._delay(1)
            self._sdout(0)
            self._clock()
            self._stop()

    def read_raw_bits(self) -> tuple[int, ...]:
        """Read once, or retry once with flipped polarity if ``auto_flip`` is set."""
        if not self.auto_flip:
            return self.read_bits()
        try:
            return self.read_bits()
        except SensorNoResponse:
            # _ack() has already flipped the transport polarity.
            return self.read_bits()

    def read_temperature(self) -> float:
        return decode_temperature(self.read_raw_bits(), self.resolution)

    def read_resolution(self) -> int:
        """Read and adopt the current resolution without writing the config register."""
        attempts = 2 if self.auto_flip else 1
        for attempt in range(attempts):
            try:
                bus = LM75I2C(self.transport)
                bus.stop()
                config = bus.read_reg(CONFIG_REGISTER, 1)[0]
                self.resolution = resolution_from_config(config)
                return self.resolution
            except SensorNoResponse:
                if attempt == 0 and self.auto_flip:
                    self._flip_polarity()
                    continue
                raise

    def set_resolution(self, resolution: int = DEFAULT_RESOLUTION) -> int:
        """Write and verify resolution, preserving other config bits; return the config."""
        if resolution not in RESOLUTION_BITS:
            raise ValueError("resolution must be 9, 10, 11, or 12 bits")
        attempts = 2 if self.auto_flip else 1
        for attempt in range(attempts):
            try:
                bus = LM75I2C(self.transport)
                bus.stop()
                current = bus.read_reg(CONFIG_REGISTER, 1)[0]
                new_config = config_with_resolution(current, resolution)
                if new_config != current:
                    bus.write((CONFIG_REGISTER, new_config))
                    time.sleep(CONVERSION_TIME[resolution])
                readback = bus.read_reg(CONFIG_REGISTER, 1)[0]
                if readback != new_config:
                    raise SensorError(
                        f"configuration readback 0x{readback:02X} does not match "
                        f"0x{new_config:02X}"
                    )
                self.resolution = resolution
                return readback
            except SensorNoResponse:
                if attempt == 0 and self.auto_flip:
                    self._flip_polarity()
                    continue
                raise

    def close(self) -> None:
        self.transport.close()


def is_candidate_port(device: str) -> bool:
    """Match Windows COM ports and Linux USB serial/ACM tty devices."""
    name = device.replace("\\", "/").rsplit("/", 1)[-1]
    return bool(
        re.fullmatch(r"COM\d+", name, re.IGNORECASE)
        or re.fullmatch(r"tty(?:USB|ACM)\d+", name, re.IGNORECASE)
    )


_USB_ID_PATTERN = re.compile(
    r"(?:VID:PID=|VID_)([0-9A-F]{4})(?::|&PID_)([0-9A-F]{4})",
    re.IGNORECASE,
)


def port_usb_id(port) -> tuple[int, int] | None:
    """Return a port's USB VID/PID, including pyserial's text fallback."""
    vid = getattr(port, "vid", None)
    pid = getattr(port, "pid", None)
    if vid is not None and pid is not None:
        return int(vid), int(pid)
    match = _USB_ID_PATTERN.search(getattr(port, "hwid", "") or "")
    if match:
        return tuple(int(value, 16) for value in match.groups())
    return None


def candidate_ports(ports: Iterable) -> list[str]:
    """Return candidate serial ports whose USB ID matches a known TEMPer device."""
    devices = []
    for port in ports:
        device = port.device if hasattr(port, "device") else str(port)
        if is_candidate_port(device) and port_usb_id(port) in TARGET_USB_IDS:
            devices.append(device)
    return devices


def find_sensor(port: str | None = None, polarity: str = "auto", *,
                resolution: int | None = DEFAULT_RESOLUTION,
                read_current: bool = False):
    """Probe candidates and return an open ``(sensor, device, polarity, raw_c)``.

    By default the selected sensor is configured for 11-bit resolution before
    its first reading; a candidate that fails after configuration is left at
    the requested resolution. Pass ``resolution=None`` with
    ``read_current=True`` to adopt the sensor's existing resolution without
    writing the configuration register. Explicit T/R polarity is tried without
    flipping; ``auto`` probes both and may retry with the opposite polarity.
    """
    if resolution is not None and resolution not in RESOLUTION_BITS:
        raise ValueError("resolution must be 9, 10, 11, or 12 bits")
    devices = [port] if port else candidate_ports(list_ports.comports())
    auto_probe = polarity == "auto"
    polarities = ("T", "R") if auto_probe else (polarity,)
    if not devices:
        known = " or ".join(f"{vid:04X}:{pid:04X}" for vid, pid in TARGET_USB_IDS)
        raise SensorError(f"no TEMPer sensor with USB ID {known} found")
    failures = []
    for device in devices:
        for current_polarity in polarities:
            transport = None
            keep_open = False
            try:
                transport = SerialModemTransport(device, current_polarity)
                sensor = TEMPerSensor(transport, auto_flip=auto_probe)
                if resolution is not None:
                    sensor.set_resolution(resolution)
                elif read_current:
                    sensor.read_resolution()
                raw_c = sensor.read_temperature()
                actual_polarity = getattr(sensor, "polarity", current_polarity)
                if actual_polarity not in ("T", "R"):
                    actual_polarity = current_polarity
                keep_open = True
            except (OSError, RuntimeError, ValueError) as exc:
                failures.append(f"{device} ({current_polarity}): {exc}")
            finally:
                if transport is not None and not keep_open:
                    try:
                        transport.close()
                    except Exception:
                        pass
            if keep_open:
                return sensor, device, actual_polarity, raw_c
    raise SensorError("no responsive sensor; " + "; ".join(failures))


def open_csv(path: Path):
    path.parent.mkdir(parents=True, exist_ok=True)
    needs_header = not path.exists() or path.stat().st_size == 0
    needs_separator = False
    if not needs_header:
        # Append must not join a new row to an unterminated final CSV row.
        with path.open("rb") as existing:
            existing.seek(-1, 2)
            needs_separator = existing.read(1) not in (b"\r", b"\n")
    stream = path.open("a", encoding="utf-8", newline="")
    try:
        if needs_separator:
            stream.write("\n")
            stream.flush()
        writer = csv.writer(stream)
        if needs_header:
            writer.writerow(("epoch_s", "calibrated_c"))
            stream.flush()
        return stream, writer
    except BaseException:
        try:
            stream.close()
        except Exception:
            pass
        raise


def draw_plot(axis, epochs: Sequence[float], values: Sequence[float]) -> None:
    axis.clear()
    # A line with one point has no visible stroke; retain a marker for that case.
    if len(epochs) == 1:
        axis.plot(epochs, values, marker="o")
    else:
        axis.plot(epochs, values)
    axis.set_xlabel("Epoch seconds")
    axis.set_ylabel("Calibrated °C")
    axis.grid(True)


class LiveGraph:
    def __init__(self) -> None:
        import matplotlib.pyplot as plt

        self.plt = plt
        plt.ion()
        self.figure, self.axis = plt.subplots()

    def update(self, epochs: Sequence[float], values: Sequence[float]) -> None:
        draw_plot(self.axis, epochs, values)
        self.figure.canvas.draw_idle()
        self.plt.pause(0.001)

    def close(self) -> None:
        self.plt.close(self.figure)


def save_svg(path: Path, epochs: Sequence[float], values: Sequence[float]) -> None:
    """Save through Agg/FigureCanvas so SVG output needs no display backend."""
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    figure = Figure()
    FigureCanvasAgg(figure)
    draw_plot(figure.add_subplot(111), epochs, values)
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, format="svg")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="use this COM/tty device directly, bypassing USB ID detection")
    parser.add_argument("--interval", type=float, default=1.0,
                        help="seconds between readings (default: 1.0)")
    parser.add_argument("--csv", type=Path, help="append epoch_s,calibrated_c rows")
    parser.add_argument("--graph", action="store_true", help="show a live rolling graph")
    parser.add_argument("--svg", type=Path, default=None,
                        help="save an SVG of all collected readings on exit")
    parser.add_argument("--slope", type=float, default=SLOPE, help="calibration slope")
    parser.add_argument("--intercept", type=float, default=INTERCEPT,
                        help="calibration intercept")
    parser.add_argument("--polarity", choices=("T", "R", "auto"), default="auto",
                        help="probe T, R, or both; explicit T/R does not flip (default: auto)")
    parser.add_argument("--resolution", type=int, choices=tuple(RESOLUTION_BITS),
                        default=DEFAULT_RESOLUTION,
                        help="LM75 resolution in bits to configure (default: 11)")
    parser.add_argument("--no-configure", action="store_true",
                        help="do not write resolution; use the sensor's current setting")
    parser.add_argument("--count", type=int, help="stop after this many readings")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if not math.isfinite(args.interval) or args.interval < 0:
        parser.error("--interval must be a finite non-negative number")
    for option in ("slope", "intercept"):
        if not math.isfinite(getattr(args, option)):
            parser.error(f"--{option} must be finite")
    if args.count is not None and args.count < 1:
        parser.error("--count must be at least 1")

    sensor = None
    csv_stream = None
    writer = None
    live_graph = None
    graph_epochs: list[float] = []
    graph_values: list[float] = []
    svg_epochs: list[float] = []
    svg_values: list[float] = []
    sample_count = 0
    status = 0
    try:
        sensor, port, polarity, first_raw = find_sensor(
            args.port,
            args.polarity,
            resolution=None if args.no_configure else args.resolution,
            read_current=args.no_configure,
        )
        print(f"Using {port}, polarity {polarity}", file=sys.stderr)
        if args.csv:
            csv_stream, writer = open_csv(args.csv)
        if args.graph:
            try:
                live_graph = LiveGraph()
            except Exception as exc:
                raise RuntimeError(f"cannot start graph: {exc}") from exc
        next_raw = first_raw
        while args.count is None or sample_count < args.count:
            raw_c = next_raw if next_raw is not None else sensor.read_temperature()
            next_raw = None
            value = calibrate(raw_c, args.slope, args.intercept)
            if not math.isfinite(value):
                raise ValueError("calibrated temperature is not finite")
            epoch = time.time()
            graph_epochs.append(epoch)
            graph_values.append(value)
            if args.svg:
                svg_epochs.append(epoch)
                svg_values.append(value)
            sample_count += 1
            if len(graph_values) > MAX_HISTORY_POINTS:
                # Bound the live graph; the SVG history above stays complete.
                del graph_epochs[0]
                del graph_values[0]
            print(f"{value:.3f} C", flush=True)
            if writer is not None:
                writer.writerow((f"{epoch:.6f}", f"{value:.6f}"))
                csv_stream.flush()
            if live_graph is not None:
                live_graph.update(graph_epochs, graph_values)
            if args.count is None or sample_count < args.count:
                time.sleep(args.interval)
    except KeyboardInterrupt:
        print("\nstopped", file=sys.stderr)
    except (OSError, RuntimeError, ValueError, OverflowError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        status = 1
    finally:
        if sensor is not None:
            try:
                sensor.close()
            except Exception as exc:
                print(f"error closing sensor: {exc}", file=sys.stderr)
                status = 1
        if csv_stream is not None:
            try:
                csv_stream.close()
            except Exception as exc:
                print(f"error closing CSV: {exc}", file=sys.stderr)
                status = 1
        if live_graph is not None:
            try:
                live_graph.close()
            except Exception as exc:
                print(f"error closing graph: {exc}", file=sys.stderr)
                status = 1
        if args.svg:
            try:
                save_svg(args.svg, svg_epochs, svg_values)
            except Exception as exc:
                print(f"error saving SVG: {exc}", file=sys.stderr)
                status = 1
    return status


if __name__ == "__main__":
    raise SystemExit(main())
