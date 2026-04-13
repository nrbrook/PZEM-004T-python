# PZEM-004T v3.0 Python CLI

A zero-dependency (beyond `pyserial`) command-line tool for reading, polling, and configuring the [PZEM-004T v3.0](https://innovatorsguru.com/pzem-004t-v3/) power meter over USB serial using Modbus RTU.

Single-file script with [PEP 723](https://peps.python.org/pep-0723/) inline metadata — just run it with [uv](https://docs.astral.sh/uv/).

## Features

- **Read** voltage, current, power, energy, frequency, power factor, and alarm status
- **Poll** continuously with configurable interval and count
- **Configure** slave address and power alarm threshold
- **Reset** the accumulated energy counter
- **Scan** the bus to discover connected devices
- **Output** as human-readable text, JSON, JSONL, or CSV
- **Auto-detect** serial port on macOS and Linux
- Pure Python — no compiled extensions, no `pymodbus` dependency

## Requirements

- Python 3.11+
- [uv](https://docs.astral.sh/uv/) (recommended) or `pip install pyserial`

## Hardware

The [PZEM-004T v3.0](https://github.com/mandulaj/PZEM-004T-v30) communicates over a TTL serial interface using Modbus RTU at 9600 baud (8N1). You need a USB-to-TTL adapter to connect it to a computer.

### Wiring

| PZEM TTL Pin | USB-TTL Adapter Pin |
|:-------------|:--------------------|
| 5V           | 3.3V or 5V          |
| GND          | GND                 |
| TX           | RX                  |
| RX           | TX                  |

The TTL interface accepts 3.3–5V, so both 3.3V and 5V adapters work.

> **Important:** The meter must also be connected to AC mains power. The TTL supply only powers the optocoupler interface — the internal measurement chip runs off AC.

## Quick start

```bash
# Single reading (auto-detects port)
uv run pzem004t.py read

# Specify port explicitly
uv run pzem004t.py read --port /dev/ttyUSB0
```

If you don't use `uv`, install `pyserial` manually and run directly:

```bash
pip install pyserial
python pzem004t.py read --port /dev/ttyUSB0
```

## Commands

### `read`

Read all measurements once.

```bash
uv run pzem004t.py read
uv run pzem004t.py read --json
uv run pzem004t.py read --port /dev/ttyUSB0 --address 0x01
```

Example output:

```
Voltage:       240.5 V
Current:       4.231 A
Power:        1016.7 W
Energy:        1.423 kWh
Frequency:      50.0 Hz
Power Factor:   1.00
Alarm:            no
```

### `poll`

Continuously read measurements at a given interval.

```bash
# Poll every second (default)
uv run pzem004t.py poll

# Poll every 5 seconds
uv run pzem004t.py poll --interval 5

# Take exactly 10 readings
uv run pzem004t.py poll --count 10

# Output as CSV (pipe to file)
uv run pzem004t.py poll --csv > power_log.csv

# Output as JSONL for processing
uv run pzem004t.py poll --json --interval 2
```

Stop polling with `Ctrl+C`.

### `read-address`

Read the Modbus slave address stored in the device.

```bash
uv run pzem004t.py read-address
# Device address: 0xF8 (248)
```

### `set-address`

Change the device's Modbus slave address (1–247 / 0x01–0xF7). Takes effect immediately.

```bash
# Set address to 1
uv run pzem004t.py set-address 1

# Set address using hex
uv run pzem004t.py set-address 0x0A
```

> **Note:** The default address is `0xF8` (248). This is a broadcast-like address that works when only one device is on the bus. If you have multiple devices, assign unique addresses to each.

### `read-alarm`

Read the current power alarm threshold.

```bash
uv run pzem004t.py read-alarm
# Alarm threshold: 0 W
```

### `set-alarm`

Set the power alarm threshold in watts (0–25000). When active power exceeds this value, the alarm flag is set in readings.

```bash
uv run pzem004t.py set-alarm 2000
```

### `reset-energy`

Reset the accumulated energy counter (kWh) to zero.

```bash
uv run pzem004t.py reset-energy
```

### `scan`

Scan the bus for connected devices by probing each address.

```bash
# Scan all addresses (0x01–0xF8)
uv run pzem004t.py scan

# Scan a specific range
uv run pzem004t.py scan --start 1 --end 10
```

## Common options

All commands (except `scan`) accept these options:

| Option | Description | Default |
|:-------|:-----------|:--------|
| `-p`, `--port` | Serial port path | Auto-detected |
| `-a`, `--address` | Slave address (decimal or hex) | `0xF8` |

The `poll` command additionally accepts:

| Option | Description | Default |
|:-------|:-----------|:--------|
| `-i`, `--interval` | Seconds between readings | `1.0` |
| `-n`, `--count` | Number of readings (0 = unlimited) | `0` |
| `--json` | Output as JSONL (one JSON object per line) | off |
| `--csv` | Output as CSV with header row | off |

## Register map

For reference, the PZEM-004T v3.0 register layout:

### Input registers (function code 0x04)

| Register | Description | Unit | Resolution |
|:---------|:-----------|:-----|:-----------|
| 0x0000 | Voltage | V | 0.1 |
| 0x0001 | Current (low word) | A | 0.001 |
| 0x0002 | Current (high word) | A | 0.001 |
| 0x0003 | Power (low word) | W | 0.1 |
| 0x0004 | Power (high word) | W | 0.1 |
| 0x0005 | Energy (low word) | Wh | 1 |
| 0x0006 | Energy (high word) | Wh | 1 |
| 0x0007 | Frequency | Hz | 0.1 |
| 0x0008 | Power factor | — | 0.01 |
| 0x0009 | Alarm status | — | 0/1 |

### Holding registers (function codes 0x03 / 0x06)

| Register | Description | Range |
|:---------|:-----------|:------|
| 0x0001 | Alarm threshold | 0–25000 W |
| 0x0002 | Slave address | 0x01–0xF7 |

### Special commands

| Function code | Description |
|:-------------|:-----------|
| 0x42 | Reset energy counter |

## Measurement ranges

| Parameter | Range | Resolution |
|:----------|:------|:-----------|
| Voltage | 80–260 V | 0.1 V |
| Current | 0–100 A | 0.001 A |
| Power | 0–23 kW | 0.1 W |
| Energy | 0–9999.999 kWh | 1 Wh |
| Frequency | 45–65 Hz | 0.1 Hz |
| Power factor | 0.00–1.00 | 0.01 |

## Troubleshooting

### No response from device

1. **Check AC power** — the meter needs mains voltage to operate, not just the TTL supply from USB
2. **Check wiring** — TX/RX must be crossed (meter TX → adapter RX, meter RX → adapter TX)
3. **Check all 4 wires** — VCC (3.3–5V) and GND are required alongside TX/RX
4. **Try the default address** — use `-a 0xF8` (the default) or run `scan` to find the device
5. **Try a different adapter** — PL2303 clones are known to have broken receive paths

### Permission denied

On Linux, add your user to the `dialout` group:

```bash
sudo usermod -aG dialout $USER
# Log out and back in for the change to take effect
```

## License

MIT

## Acknowledgements

- [PZEM-004T-v30 Arduino library](https://github.com/mandulaj/PZEM-004T-v30) by Jakub Mandula — protocol reference and register documentation
