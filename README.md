# mavlink-telemetry-parser

Lightweight, dependency-minimal **MAVLink v2** binary telemetry parser in Python with **CRC-16/MCRF4XX (X.25)** integrity checking and 2D flight-path visualization.

## MAVLink v2 Frame Structure
| Byte Index | Field | Size | Notes |
|---|---|---|---|
| `0` | Magic | 1 byte | `0xFD` start-of-frame marker |
| `1` | Payload Length (`n`) | 1 byte | 0–255 bytes |
| `2` | Incompat Flags | 1 byte | Feature flags |
| `3` | Compat Flags | 1 byte | Optional compatibility flags |
| `4` | Sequence | 1 byte | Wraps 0–255 for packet-loss tracking |
| `5` | System ID | 1 byte | Sender vehicle/GCS ID |
| `6` | Component ID | 1 byte | Sender subsystem ID |
| `7–9` | Message ID | 3 bytes | Little-endian (`ATTITUDE=30`, `GLOBAL_POSITION_INT=33`, `SYS_STATUS=1`) |
| `10..(n+9)` | Payload | `n` bytes | Little-endian fields |
| `(n+10)..(n+11)` | Checksum | 2 bytes | CRC-16/MCRF4XX over header + payload + `CRC_EXTRA` |

## Usage
```bash
pip install -r requirements.txt
python parser.py --generate-sample
pytest -v