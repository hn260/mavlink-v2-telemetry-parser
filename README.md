# MAVLink v2 Telemetry Parser

A lightweight Python parser for MAVLink v2 binary telemetry with CRC-16/MCRF4XX integrity validation and 2D flight-path visualization.

## Features

- Parses MAVLink v2 frames containing `ATTITUDE`, `GLOBAL_POSITION_INT`, and `SYS_STATUS` messages.
- Validates frames using the MAVLink CRC-16/MCRF4XX checksum and `CRC_EXTRA` values.
- Generates synthetic circular-climb telemetry for local testing.
- Produces a JSON telemetry summary and a 2D flight-path PNG.
- Includes pytest coverage for valid and corrupted frames.

## MAVLink v2 Frame Structure

| Byte index | Field | Size | Notes |
|---|---|---|---|
| `0` | Magic | 1 byte | `0xFD` start-of-frame marker |
| `1` | Payload length | 1 byte | 0–255 bytes |
| `2` | Incompat flags | 1 byte | Feature flags |
| `3` | Compat flags | 1 byte | Optional compatibility flags |
| `4` | Sequence | 1 byte | Packet sequence, wraps at 255 |
| `5` | System ID | 1 byte | Sender vehicle or GCS |
| `6` | Component ID | 1 byte | Sender subsystem |
| `7–9` | Message ID | 3 bytes | Little-endian message ID |
| `10..(n+9)` | Payload | `n` bytes | Little-endian fields |
| `(n+10)..(n+11)` | Checksum | 2 bytes | MAVLink CRC-16 with `CRC_EXTRA` |

## Installation

Create a virtual environment and install the dependencies:

```powershell
python -m venv .venv
& .\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

## Usage

Generate the sample telemetry log and produce the JSON and plot outputs:

```powershell
& .\.venv\Scripts\python.exe parser.py --generate-sample
```

Parse an existing telemetry log:

```powershell
& .\.venv\Scripts\python.exe parser.py --input sample_flight.tlog --json-out telemetry_summary.json --plot-out flight_path.png
```

Run the tests:

```powershell
& .\.venv\Scripts\python.exe -m pytest -v
```

## Generated Outputs

The repository includes example output files produced by the sample generator:

- [`sample_flight.tlog`](sample_flight.tlog) — synthetic MAVLink v2 binary telemetry log.
- [`telemetry_summary.json`](telemetry_summary.json) — decoded frame statistics and telemetry samples.
- [`flight_path.png`](flight_path.png) — visualization of the synthetic flight path.

![Example flight path](flight_path.png)