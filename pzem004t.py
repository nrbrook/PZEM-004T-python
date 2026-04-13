#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5"]
# ///
"""PZEM-004T v3.0 Modbus RTU command-line tool.

Read, poll, and configure a PZEM-004T v3.0 power meter over USB serial.

Supports all documented registers:
  - Input registers  (0x04): voltage, current, power, energy, frequency, pf, alarm
  - Holding registers (0x03/0x06): alarm threshold, slave address
  - Special commands:  reset energy (0x42)

Usage examples:

    # Single reading (auto-detect port on macOS/Linux)
    uv run pzem004t.py read

    # Poll every 2 seconds on a specific port
    uv run pzem004t.py poll --interval 2 --port /dev/ttyUSB2

    # JSON output for scripting
    uv run pzem004t.py read --json

    # Change slave address from default (0xF8) to 1
    uv run pzem004t.py set-address 1

    # Set power alarm threshold to 2000W
    uv run pzem004t.py set-alarm 2000

    # Reset the accumulated energy counter
    uv run pzem004t.py reset-energy

    # Read the address stored in the device
    uv run pzem004t.py read-address

Reference: https://github.com/mandulaj/PZEM-004T-v30
"""

from __future__ import annotations

import argparse
import glob
import json
import signal
import struct
import sys
import time
from dataclasses import asdict, dataclass

import serial

# ---------------------------------------------------------------------------
# Protocol constants
# ---------------------------------------------------------------------------

PZEM_DEFAULT_ADDR = 0xF8
PZEM_BAUD_RATE = 9600

# Modbus function codes
FUNC_READ_HOLDING = 0x03
FUNC_READ_INPUT = 0x04
FUNC_WRITE_SINGLE = 0x06
FUNC_RESET_ENERGY = 0x42

# Input register map (function 0x04)
INPUT_REG_START = 0x0000
INPUT_REG_COUNT = 10

# Holding register addresses (function 0x03 / 0x06)
HREG_ALARM_THRESHOLD = 0x0001
HREG_SLAVE_ADDR = 0x0002

MIN_SLAVE_ADDR = 0x01
MAX_SLAVE_ADDR = 0xF7

RESPONSE_TIMEOUT_S = 1.5


# ---------------------------------------------------------------------------
# CRC-16/Modbus
# ---------------------------------------------------------------------------

_CRC_TABLE = [
    0x0000, 0xC0C1, 0xC181, 0x0140, 0xC301, 0x03C0, 0x0280, 0xC241,
    0xC601, 0x06C0, 0x0780, 0xC741, 0x0500, 0xC5C1, 0xC481, 0x0440,
    0xCC01, 0x0CC0, 0x0D80, 0xCD41, 0x0F00, 0xCFC1, 0xCE81, 0x0E40,
    0x0A00, 0xCAC1, 0xCB81, 0x0B40, 0xC901, 0x09C0, 0x0880, 0xC841,
    0xD801, 0x18C0, 0x1980, 0xD941, 0x1B00, 0xDBC1, 0xDA81, 0x1A40,
    0x1E00, 0xDEC1, 0xDF81, 0x1F40, 0xDD01, 0x1DC0, 0x1C80, 0xDC41,
    0x1400, 0xD4C1, 0xD581, 0x1540, 0xD701, 0x17C0, 0x1680, 0xD641,
    0xD201, 0x12C0, 0x1380, 0xD341, 0x1100, 0xD1C1, 0xD081, 0x1040,
    0xF001, 0x30C0, 0x3180, 0xF141, 0x3300, 0xF3C1, 0xF281, 0x3240,
    0x3600, 0xF6C1, 0xF781, 0x3740, 0xF501, 0x35C0, 0x3480, 0xF441,
    0x3C00, 0xFCC1, 0xFD81, 0x3D40, 0xFF01, 0x3FC0, 0x3E80, 0xFE41,
    0xFA01, 0x3AC0, 0x3B80, 0xFB41, 0x3900, 0xF9C1, 0xF881, 0x3840,
    0x2800, 0xE8C1, 0xE981, 0x2940, 0xEB01, 0x2BC0, 0x2A80, 0xEA41,
    0xEE01, 0x2EC0, 0x2F80, 0xEF41, 0x2D00, 0xEDC1, 0xEC81, 0x2C40,
    0xE401, 0x24C0, 0x2580, 0xE541, 0x2700, 0xE7C1, 0xE681, 0x2640,
    0x2200, 0xE2C1, 0xE381, 0x2340, 0xE101, 0x21C0, 0x2080, 0xE041,
    0xA001, 0x60C0, 0x6180, 0xA141, 0x6300, 0xA3C1, 0xA281, 0x6240,
    0x6600, 0xA6C1, 0xA781, 0x6740, 0xA501, 0x65C0, 0x6480, 0xA441,
    0x6C00, 0xACC1, 0xAD81, 0x6D40, 0xAF01, 0x6FC0, 0x6E80, 0xAE41,
    0xAA01, 0x6AC0, 0x6B80, 0xAB41, 0x6900, 0xA9C1, 0xA881, 0x6840,
    0x7800, 0xB8C1, 0xB981, 0x7940, 0xBB01, 0x7BC0, 0x7A80, 0xBA41,
    0xBE01, 0x7EC0, 0x7F80, 0xBF41, 0x7D00, 0xBDC1, 0xBC81, 0x7C40,
    0xB401, 0x74C0, 0x7580, 0xB541, 0x7700, 0xB7C1, 0xB681, 0x7640,
    0x7200, 0xB2C1, 0xB381, 0x7340, 0xB101, 0x71C0, 0x7080, 0xB041,
    0x5000, 0x90C1, 0x9181, 0x5140, 0x9301, 0x53C0, 0x5280, 0x9241,
    0x9601, 0x56C0, 0x5780, 0x9741, 0x5500, 0x95C1, 0x9481, 0x5440,
    0x9C01, 0x5CC0, 0x5D80, 0x9D41, 0x5F00, 0x9FC1, 0x9E81, 0x5E40,
    0x5A00, 0x9AC1, 0x9B81, 0x5B40, 0x9901, 0x59C0, 0x5880, 0x9841,
    0x8801, 0x48C0, 0x4980, 0x8941, 0x4B00, 0x8BC1, 0x8A81, 0x4A40,
    0x4E00, 0x8EC1, 0x8F81, 0x4F40, 0x8D01, 0x4DC0, 0x4C80, 0x8C41,
    0x4400, 0x84C1, 0x8581, 0x4540, 0x8701, 0x47C0, 0x4680, 0x8641,
    0x8201, 0x42C0, 0x4380, 0x8341, 0x4100, 0x81C1, 0x8081, 0x4040,
]


def crc16_modbus(data: bytes) -> int:
    """Calculate CRC-16/Modbus checksum.

    Args:
        data: Raw bytes to checksum.

    Returns:
        16-bit CRC value.
    """
    crc = 0xFFFF
    for byte in data:
        crc = (crc >> 8) ^ _CRC_TABLE[(crc ^ byte) & 0xFF]
    return crc


def _append_crc(frame: bytes) -> bytes:
    """Append CRC-16/Modbus to a frame (little-endian)."""
    return frame + struct.pack("<H", crc16_modbus(frame))


def _verify_crc(data: bytes) -> bool:
    """Verify CRC of a received Modbus frame."""
    if len(data) < 3:
        return False
    payload, received = data[:-2], struct.unpack("<H", data[-2:])[0]
    return crc16_modbus(payload) == received


# ---------------------------------------------------------------------------
# Data model
# ---------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class PowerReading:
    """Decoded measurement from the PZEM-004T.

    Attributes:
        voltage_v: Line voltage in volts.
        current_a: Line current in amps.
        power_w: Active power in watts.
        energy_kwh: Accumulated energy in kilowatt-hours.
        frequency_hz: Line frequency in hertz.
        power_factor: Power factor (0.00–1.00).
        alarm_active: Whether the power alarm is triggered.
    """

    voltage_v: float
    current_a: float
    power_w: float
    energy_kwh: float
    frequency_hz: float
    power_factor: float
    alarm_active: bool

    def __str__(self) -> str:
        alarm = "YES" if self.alarm_active else "no"
        return (
            f"Voltage:      {self.voltage_v:>8.1f} V\n"
            f"Current:      {self.current_a:>8.3f} A\n"
            f"Power:        {self.power_w:>8.1f} W\n"
            f"Energy:       {self.energy_kwh:>8.3f} kWh\n"
            f"Frequency:    {self.frequency_hz:>8.1f} Hz\n"
            f"Power Factor: {self.power_factor:>8.2f}\n"
            f"Alarm:        {alarm:>8s}"
        )


def decode_input_registers(regs: list[int]) -> PowerReading:
    """Decode 10 raw input registers into a PowerReading.

    Args:
        regs: List of 10 unsigned 16-bit register values.

    Returns:
        Decoded power reading.

    Raises:
        ValueError: If register list is not exactly 10 elements.
    """
    if len(regs) != 10:
        msg = f"Expected 10 registers, got {len(regs)}"
        raise ValueError(msg)

    voltage = regs[0] / 10.0
    current = (regs[2] * 65536 + regs[1]) / 1000.0
    power = (regs[4] * 65536 + regs[3]) / 10.0
    energy = (regs[6] * 65536 + regs[5]) / 1000.0
    frequency = regs[7] / 10.0
    pf = regs[8] / 100.0
    alarm = regs[9] != 0

    return PowerReading(
        voltage_v=voltage,
        current_a=current,
        power_w=power,
        energy_kwh=energy,
        frequency_hz=frequency,
        power_factor=pf,
        alarm_active=alarm,
    )


# ---------------------------------------------------------------------------
# Low-level Modbus RTU transport
# ---------------------------------------------------------------------------


class PZEM004T:
    """Driver for the PZEM-004T v3.0 power meter over Modbus RTU.

    Args:
        port: Serial port path (e.g. ``/dev/ttyUSB0``).
        address: Modbus slave address (1–247, or 0xF8 for default broadcast).
        timeout: Serial read timeout in seconds.

    See Also:
        https://github.com/mandulaj/PZEM-004T-v30
    """

    def __init__(
        self,
        port: str,
        address: int = PZEM_DEFAULT_ADDR,
        timeout: float = RESPONSE_TIMEOUT_S,
    ) -> None:
        self._address = address
        self._ser = serial.Serial(
            port=port,
            baudrate=PZEM_BAUD_RATE,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout,
            rtscts=False,
            dsrdtr=False,
        )
        self._ser.dtr = False
        self._ser.rts = False
        time.sleep(0.1)
        self._ser.reset_input_buffer()

    def close(self) -> None:
        """Close the serial port."""
        self._ser.close()

    def __enter__(self) -> PZEM004T:
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    @property
    def address(self) -> int:
        """Current slave address used for communication."""
        return self._address

    # -- raw transport -----------------------------------------------------

    def _send(self, frame: bytes) -> None:
        """Send a raw frame with CRC appended."""
        self._ser.reset_input_buffer()
        self._ser.write(_append_crc(frame))
        self._ser.flush()

    def _receive(self, expected_len: int) -> bytes:
        """Read ``expected_len`` bytes and validate CRC.

        Args:
            expected_len: Number of bytes to read including CRC.

        Returns:
            Full response frame (with CRC).

        Raises:
            IOError: On timeout or CRC mismatch.
        """
        data = self._ser.read(expected_len)
        if len(data) == 0:
            msg = "No response from device (timeout)"
            raise IOError(msg)
        if len(data) < expected_len:
            msg = f"Short response: expected {expected_len} bytes, got {len(data)}"
            raise IOError(msg)
        if not _verify_crc(data):
            msg = f"CRC mismatch in response: {data.hex(' ')}"
            raise IOError(msg)
        return data

    def _send_cmd8(
        self,
        func: int,
        reg_addr: int,
        value: int,
        *,
        slave_addr: int | None = None,
    ) -> bytes:
        """Send an 8-byte Modbus command and return the 8-byte echo response.

        Args:
            func: Modbus function code.
            reg_addr: Register address.
            value: Register value / count.
            slave_addr: Override slave address (defaults to self._address).

        Returns:
            8-byte response frame.
        """
        addr = slave_addr if slave_addr is not None else self._address
        frame = struct.pack(">BBHH", addr, func, reg_addr, value)
        self._send(frame)
        return self._receive(8)

    # -- measurement reading -----------------------------------------------

    def read(self) -> PowerReading:
        """Read all measurement registers from the meter.

        Returns:
            Decoded power reading with voltage, current, power, energy,
            frequency, power factor, and alarm status.

        Raises:
            IOError: On communication failure.
        """
        frame = struct.pack(
            ">BBHH",
            self._address,
            FUNC_READ_INPUT,
            INPUT_REG_START,
            INPUT_REG_COUNT,
        )
        self._send(frame)
        # Response: addr(1) + func(1) + byte_count(1) + data(20) + crc(2) = 25
        resp = self._receive(25)

        byte_count = resp[2]
        if byte_count != 20:
            msg = f"Unexpected byte count: {byte_count}"
            raise IOError(msg)

        regs = list(struct.unpack(">10H", resp[3:23]))
        return decode_input_registers(regs)

    # -- holding register access -------------------------------------------

    def read_alarm_threshold(self) -> int:
        """Read the power alarm threshold in watts.

        Returns:
            Alarm threshold in watts (0–25000).
        """
        resp = self._send_cmd8(
            FUNC_READ_HOLDING, HREG_ALARM_THRESHOLD, 0x0001
        )
        return (resp[3] << 8) | resp[4]

    def set_alarm_threshold(self, watts: int) -> None:
        """Set the power alarm threshold.

        Args:
            watts: Threshold in watts (0–25000).

        Raises:
            ValueError: If watts is out of range.
            IOError: On communication failure.
        """
        if not 0 <= watts <= 25000:
            msg = f"Alarm threshold must be 0–25000 W, got {watts}"
            raise ValueError(msg)

        resp = self._send_cmd8(FUNC_WRITE_SINGLE, HREG_ALARM_THRESHOLD, watts)
        written = (resp[4] << 8) | resp[5]
        if written != watts:
            msg = f"Alarm write verification failed: sent {watts}, got {written}"
            raise IOError(msg)

    def read_address(self) -> int:
        """Read the slave address stored in the device.

        Returns:
            Current Modbus slave address (1–247).
        """
        resp = self._send_cmd8(FUNC_READ_HOLDING, HREG_SLAVE_ADDR, 0x0001)
        return (resp[3] << 8) | resp[4]

    def set_address(self, new_addr: int) -> None:
        """Change the device's Modbus slave address.

        The new address takes effect immediately. Subsequent communication
        must use the new address.

        Args:
            new_addr: New slave address (1–247 / 0x01–0xF7).

        Raises:
            ValueError: If address is out of range.
            IOError: On communication failure.
        """
        if not MIN_SLAVE_ADDR <= new_addr <= MAX_SLAVE_ADDR:
            msg = (
                f"Address must be 0x01–0xF7 ({MIN_SLAVE_ADDR}–{MAX_SLAVE_ADDR}), "
                f"got 0x{new_addr:02X} ({new_addr})"
            )
            raise ValueError(msg)

        resp = self._send_cmd8(FUNC_WRITE_SINGLE, HREG_SLAVE_ADDR, new_addr)
        written = (resp[4] << 8) | resp[5]
        if written != new_addr:
            msg = f"Address write verification failed: sent {new_addr}, got {written}"
            raise IOError(msg)
        self._address = new_addr

    def reset_energy(self) -> None:
        """Reset the accumulated energy counter to zero.

        Raises:
            IOError: On communication failure.
        """
        frame = bytes([self._address, FUNC_RESET_ENERGY])
        self._send(frame)
        self._receive(4)

    # -- scan --------------------------------------------------------------

    @classmethod
    def scan(
        cls,
        port: str,
        start: int = MIN_SLAVE_ADDR,
        end: int = PZEM_DEFAULT_ADDR,
        timeout: float = 0.3,
    ) -> list[int]:
        """Scan for devices on the bus by trying each address.

        Args:
            port: Serial port path.
            start: First address to probe (inclusive).
            end: Last address to probe (inclusive).
            timeout: Per-address timeout in seconds.

        Returns:
            List of addresses that responded.
        """
        found: list[int] = []
        ser = serial.Serial(
            port=port,
            baudrate=PZEM_BAUD_RATE,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout,
            rtscts=False,
            dsrdtr=False,
        )
        ser.dtr = False
        ser.rts = False
        time.sleep(0.1)

        for addr in range(start, end + 1):
            frame = struct.pack(">BBHH", addr, FUNC_READ_INPUT, 0x0000, 0x0001)
            ser.reset_input_buffer()
            ser.write(_append_crc(frame))
            ser.flush()
            resp = ser.read(7)
            if len(resp) == 7 and _verify_crc(resp):
                found.append(addr)
                print(f"  Found device at address 0x{addr:02X} ({addr})")

        ser.close()
        return found


# ---------------------------------------------------------------------------
# Port auto-detection
# ---------------------------------------------------------------------------


def detect_port() -> str | None:
    """Attempt to find a USB serial port.

    Searches common glob patterns for macOS and Linux. Returns the first
    match, or None if nothing is found.

    Returns:
        Serial port path, or None.
    """
    patterns = [
        "/dev/ttyUSB*",
        "/dev/tty.usbserial-*",
        "/dev/ttyACM*",
        "/dev/tty.usbmodem*",
        "/dev/cu.usbserial-*",
    ]
    for pattern in patterns:
        matches = sorted(glob.glob(pattern))
        if matches:
            return matches[0]
    return None


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def _add_common_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "-p", "--port",
        default=None,
        help="Serial port (auto-detected if omitted)",
    )
    parser.add_argument(
        "-a", "--address",
        type=lambda x: int(x, 0),
        default=PZEM_DEFAULT_ADDR,
        help=f"Slave address in decimal or hex (default: 0x{PZEM_DEFAULT_ADDR:02X})",
    )


def _resolve_port(args: argparse.Namespace) -> str:
    if args.port:
        return args.port
    detected = detect_port()
    if detected is None:
        print("Error: no USB serial port found. Specify one with --port.", file=sys.stderr)
        sys.exit(1)
    print(f"Auto-detected port: {detected}", file=sys.stderr)
    return detected


def cmd_read(args: argparse.Namespace) -> None:
    """Execute the 'read' subcommand."""
    port = _resolve_port(args)
    with PZEM004T(port, address=args.address) as meter:
        reading = meter.read()
        if args.json:
            print(json.dumps(asdict(reading), indent=2))
        else:
            print(reading)


def cmd_poll(args: argparse.Namespace) -> None:
    """Execute the 'poll' subcommand."""
    port = _resolve_port(args)
    stop = False

    def _handle_signal(_sig: int, _frame: object) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    count = 0
    with PZEM004T(port, address=args.address) as meter:
        while not stop and (args.count == 0 or count < args.count):
            try:
                reading = meter.read()
                count += 1
                ts = time.strftime("%H:%M:%S")
                if args.json:
                    obj = asdict(reading)
                    obj["timestamp"] = time.time()
                    print(json.dumps(obj))
                elif args.csv:
                    if count == 1:
                        print("time,voltage_v,current_a,power_w,energy_kwh,frequency_hz,power_factor,alarm")
                    print(
                        f"{ts},{reading.voltage_v:.1f},{reading.current_a:.3f},"
                        f"{reading.power_w:.1f},{reading.energy_kwh:.3f},"
                        f"{reading.frequency_hz:.1f},{reading.power_factor:.2f},"
                        f"{int(reading.alarm_active)}"
                    )
                else:
                    if count > 1:
                        print()
                    print(f"[{ts}] Reading #{count}")
                    print(reading)
            except IOError as e:
                print(f"[{time.strftime('%H:%M:%S')}] Read error: {e}", file=sys.stderr)

            if not stop and (args.count == 0 or count < args.count):
                time.sleep(args.interval)

    if not args.json and not args.csv:
        print(f"\n{count} readings taken.")


def cmd_set_address(args: argparse.Namespace) -> None:
    """Execute the 'set-address' subcommand."""
    port = _resolve_port(args)
    new = args.new_address
    with PZEM004T(port, address=args.address) as meter:
        old = args.address
        meter.set_address(new)
        print(f"Address changed: 0x{old:02X} ({old}) -> 0x{new:02X} ({new})")


def cmd_read_address(args: argparse.Namespace) -> None:
    """Execute the 'read-address' subcommand."""
    port = _resolve_port(args)
    with PZEM004T(port, address=args.address) as meter:
        addr = meter.read_address()
        print(f"Device address: 0x{addr:02X} ({addr})")


def cmd_set_alarm(args: argparse.Namespace) -> None:
    """Execute the 'set-alarm' subcommand."""
    port = _resolve_port(args)
    with PZEM004T(port, address=args.address) as meter:
        meter.set_alarm_threshold(args.watts)
        print(f"Alarm threshold set to {args.watts} W")


def cmd_read_alarm(args: argparse.Namespace) -> None:
    """Execute the 'read-alarm' subcommand."""
    port = _resolve_port(args)
    with PZEM004T(port, address=args.address) as meter:
        watts = meter.read_alarm_threshold()
        print(f"Alarm threshold: {watts} W")


def cmd_reset_energy(args: argparse.Namespace) -> None:
    """Execute the 'reset-energy' subcommand."""
    port = _resolve_port(args)
    with PZEM004T(port, address=args.address) as meter:
        meter.reset_energy()
        print("Energy counter reset to 0.")


def cmd_scan(args: argparse.Namespace) -> None:
    """Execute the 'scan' subcommand."""
    port = _resolve_port(args)
    print(f"Scanning addresses 0x{args.start:02X}–0x{args.end:02X} on {port}...")
    found = PZEM004T.scan(port, start=args.start, end=args.end)
    if found:
        print(f"\nFound {len(found)} device(s): {', '.join(f'0x{a:02X}' for a in found)}")
    else:
        print("\nNo devices found.")


def build_parser() -> argparse.ArgumentParser:
    """Build the argument parser with all subcommands.

    Returns:
        Configured argument parser.
    """
    parser = argparse.ArgumentParser(
        prog="pzem004t",
        description="PZEM-004T v3.0 Modbus RTU tool — read, poll, and configure.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    # -- read --
    p = sub.add_parser("read", help="Read all measurements once")
    _add_common_args(p)
    p.add_argument("--json", action="store_true", help="Output as JSON")

    # -- poll --
    p = sub.add_parser("poll", help="Continuously read measurements")
    _add_common_args(p)
    p.add_argument(
        "-i", "--interval",
        type=float, default=1.0,
        help="Seconds between readings (default: 1.0)",
    )
    p.add_argument(
        "-n", "--count",
        type=int, default=0,
        help="Number of readings (0 = unlimited, default: 0)",
    )
    p.add_argument("--json", action="store_true", help="Output as JSONL (one object per line)")
    p.add_argument("--csv", action="store_true", help="Output as CSV with header")

    # -- set-address --
    p = sub.add_parser("set-address", help="Change the device slave address")
    _add_common_args(p)
    p.add_argument(
        "new_address",
        type=lambda x: int(x, 0),
        help=f"New address ({MIN_SLAVE_ADDR}–{MAX_SLAVE_ADDR} / 0x01–0xF7)",
    )

    # -- read-address --
    p = sub.add_parser("read-address", help="Read the stored slave address")
    _add_common_args(p)

    # -- set-alarm --
    p = sub.add_parser("set-alarm", help="Set the power alarm threshold (watts)")
    _add_common_args(p)
    p.add_argument("watts", type=int, help="Threshold in watts (0–25000)")

    # -- read-alarm --
    p = sub.add_parser("read-alarm", help="Read the power alarm threshold")
    _add_common_args(p)

    # -- reset-energy --
    p = sub.add_parser("reset-energy", help="Reset the energy counter to zero")
    _add_common_args(p)

    # -- scan --
    p = sub.add_parser("scan", help="Scan for devices on the bus")
    p.add_argument("-p", "--port", default=None, help="Serial port")
    p.add_argument(
        "--start", type=lambda x: int(x, 0), default=0x01,
        help="First address to scan (default: 0x01)",
    )
    p.add_argument(
        "--end", type=lambda x: int(x, 0), default=0xF8,
        help="Last address to scan (default: 0xF8)",
    )

    return parser


def main() -> None:
    """Entry point for the PZEM-004T CLI tool."""
    parser = build_parser()
    args = parser.parse_args()

    dispatch = {
        "read": cmd_read,
        "poll": cmd_poll,
        "set-address": cmd_set_address,
        "read-address": cmd_read_address,
        "set-alarm": cmd_set_alarm,
        "read-alarm": cmd_read_alarm,
        "reset-energy": cmd_reset_energy,
        "scan": cmd_scan,
    }

    try:
        dispatch[args.command](args)
    except serial.SerialException as e:
        print(f"Serial error: {e}", file=sys.stderr)
        sys.exit(1)
    except IOError as e:
        print(f"Communication error: {e}", file=sys.stderr)
        sys.exit(1)
    except ValueError as e:
        print(f"Invalid value: {e}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
