import argparse
import json
import math
import struct
from pathlib import Path
from typing import Dict, List, Tuple

import matplotlib.pyplot as plt

MAGIC_V2 = 0xFD
CRC_INIT = 0xFFFF

# MAVLink v2 common message definitions (id: (name, struct_fmt, crc_extra, fields))
# Note: MAVLink reorders fields on the wire by descending byte size.
MSG_SPECS: Dict[int, Tuple[str, str, int, Tuple[str, ...]]] = {
    1: (
        "SYS_STATUS",
        "<IIIHHHHHHh",
        124,
        (
            "onboard_control_sensors_present",
            "onboard_control_sensors_enabled",
            "onboard_control_sensors_health",
            "load",
            "voltage_battery",
            "current_battery",
            "drop_rate_comm",
            "errors_comm",
            "errors_count1",
            "battery_remaining",
        ),
    ),
    30: (
        "ATTITUDE",
        "<Iffffff",
        39,
        ("time_boot_ms", "roll", "pitch", "yaw", "rollspeed", "pitchspeed", "yawspeed"),
    ),
    33: (
        "GLOBAL_POSITION_INT",
        "<IiiiihhhH",
        104,
        ("time_boot_ms", "lat", "lon", "alt", "relative_alt", "vx", "vy", "vz", "hdg"),
    ),
}


def crc_accumulate(byte: int, crc: int) -> int:
    """MAVLink X.25 / MCRF4XX CRC-16 byte accumulation."""
    tmp = byte ^ (crc & 0xFF)
    tmp = (tmp ^ ((tmp << 4) & 0xFF)) & 0xFF
    return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF


def mavlink_crc(frame_without_magic_or_crc: bytes, crc_extra: int) -> int:
    crc = CRC_INIT
    for b in frame_without_magic_or_crc:
        crc = crc_accumulate(b, crc)
    return crc_accumulate(crc_extra, crc)


def encode_v2_frame(msg_id: int, seq: int, payload: bytes, sys_id: int = 1, comp_id: int = 1) -> bytes:
    """Pack a single MAVLink v2 frame with CRC-16/MCRF4XX."""
    _, _, crc_extra, _ = MSG_SPECS[msg_id]
    msg_id_bytes = msg_id.to_bytes(3, "little")
    header_body = bytes([len(payload), 0, 0, seq & 0xFF, sys_id, comp_id]) + msg_id_bytes
    crc = mavlink_crc(header_body + payload, crc_extra)
    return bytes([MAGIC_V2]) + header_body + payload + struct.pack("<H", crc)


def generate_sample_tlog(output_path: Path, num_steps: int = 60) -> None:
    """Generate a synthetic circular-climb flight log with 1 corrupted frame."""
    base_lat = 18.5987  # deg
    base_lon = 73.9241  # deg
    radius_deg = 0.0025

    frames = bytearray()
    seq = 0

    for i in range(num_steps):
        t_ms = i * 500
        angle = 2 * math.pi * (i / num_steps)

        # ATTITUDE (30)
        att_payload = struct.pack(
            MSG_SPECS[30][1],
            t_ms,
            0.12 * math.sin(angle),
            0.05 * math.cos(angle),
            angle % (2 * math.pi),
            0.01,
            -0.01,
            0.2,
        )
        frames += encode_v2_frame(30, seq, att_payload)
        seq += 1

        # GLOBAL_POSITION_INT (33)
        lat_e7 = int((base_lat + radius_deg * math.sin(angle)) * 1e7)
        lon_e7 = int((base_lon + radius_deg * math.cos(angle)) * 1e7)
        rel_alt_mm = int((15.0 + 35.0 * (i / num_steps)) * 1000)
        pos_payload = struct.pack(
            MSG_SPECS[33][1],
            t_ms,
            lat_e7,
            lon_e7,
            rel_alt_mm + 560000,
            rel_alt_mm,
            int(500 * math.cos(angle)),
            int(-500 * math.sin(angle)),
            -50,
            int((math.degrees(angle) % 360) * 100),
        )
        frame = bytearray(encode_v2_frame(33, seq, pos_payload))
        if i == num_steps // 2:
            # Flip one payload byte to simulate RF bit error
            frame[12] ^= 0xFF
        frames += frame
        seq += 1

        # SYS_STATUS (1) every 5 steps
        if i % 5 == 0:
            voltage_mv = int(12400 - 1500 * (i / num_steps))
            batt_pct = max(0, int(100 - 35 * (i / num_steps)))
            sys_payload = struct.pack(
                MSG_SPECS[1][1], 0, 0, 0, 320, voltage_mv, 850, 0, 0, 0, batt_pct
            )
            frames += encode_v2_frame(1, seq, sys_payload)
            seq += 1

    output_path.write_bytes(frames)


def parse_tlog(data: bytes) -> Dict:
    """Parse raw MAVLink v2 bytes, validate CRC-16, and return structured summary."""
    idx = 0
    n = len(data)
    stats = {"valid_frames": 0, "bad_crc_frames": 0, "unknown_msg_frames": 0}
    attitude: List[Dict] = []
    positions: List[Dict] = []
    battery: List[Dict] = []

    while idx < n:
        if data[idx] != MAGIC_V2:
            idx += 1
            continue
        if idx + 12 > n:
            break

        payload_len = data[idx + 1]
        frame_len = 1 + 9 + payload_len + 2  # magic + header + payload + crc
        if idx + frame_len > n:
            break

        body = data[idx + 1 : idx + 10 + payload_len]
        msg_id = int.from_bytes(body[6:9], "little")
        payload = body[9:]
        recv_crc = struct.unpack("<H", data[idx + 10 + payload_len : idx + frame_len])[0]

        if msg_id not in MSG_SPECS:
            stats["unknown_msg_frames"] += 1
            idx += frame_len
            continue

        name, fmt, crc_extra, fields = MSG_SPECS[msg_id]
        expected_crc = mavlink_crc(body, crc_extra)

        if recv_crc != expected_crc:
            stats["bad_crc_frames"] += 1
            idx += frame_len
            continue

        expected_size = struct.calcsize(fmt)
        # MAVLink v2 truncates trailing zero bytes on the wire
        padded_payload = payload.ljust(expected_size, b"\x00")
        values = struct.unpack(fmt, padded_payload[:expected_size])
        record = dict(zip(fields, values))
        stats["valid_frames"] += 1

        if name == "ATTITUDE":
            attitude.append(
                {
                    "time_boot_ms": record["time_boot_ms"],
                    "roll_deg": round(math.degrees(record["roll"]), 2),
                    "pitch_deg": round(math.degrees(record["pitch"]), 2),
                    "yaw_deg": round(math.degrees(record["yaw"]), 2),
                }
            )
        elif name == "GLOBAL_POSITION_INT":
            positions.append(
                {
                    "time_boot_ms": record["time_boot_ms"],
                    "lat": record["lat"] / 1e7,
                    "lon": record["lon"] / 1e7,
                    "rel_alt_m": record["relative_alt"] / 1000.0,
                }
            )
        elif name == "SYS_STATUS":
            battery.append(
                {
                    "voltage_v": round(record["voltage_battery"] / 1000.0, 2),
                    "remaining_pct": record["battery_remaining"],
                }
            )

        idx += frame_len

    return {
        "stats": stats,
        "summary": {
            "max_rel_alt_m": max((p["rel_alt_m"] for p in positions), default=0.0),
            "min_battery_v": min((b["voltage_v"] for b in battery), default=0.0),
            "samples_attitude": len(attitude),
            "samples_position": len(positions),
            "samples_battery": len(battery),
        },
        "positions": positions,
        "attitude": attitude,
        "battery": battery,
    }


def save_flight_plot(positions: List[Dict], out_png: Path) -> None:
    if not positions:
        return
    lons = [p["lon"] for p in positions]
    lats = [p["lat"] for p in positions]
    alts = [p["rel_alt_m"] for p in positions]

    fig, ax = plt.subplots(figsize=(7, 5))
    sc = ax.scatter(lons, lats, c=alts, cmap="viridis", s=36, zorder=3)
    ax.plot(lons, lats, color="#555555", linewidth=1.0, alpha=0.6, zorder=2)
    ax.scatter([lons[0]], [lats[0]], color="green", s=80, label="Start", zorder=4)
    ax.scatter([lons[-1]], [lats[-1]], color="red", s=80, label="End", zorder=4)
    fig.colorbar(sc, ax=ax, label="Relative Altitude (m)")
    ax.set_title("MAVLink v2 Decoded 2D Flight Path")
    ax.set_xlabel("Longitude (deg)")
    ax.set_ylabel("Latitude (deg)")
    ax.grid(True, linestyle="--", alpha=0.4)
    ax.legend()
    plt.tight_layout()
    plt.savefig(out_png, dpi=150)
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description="Lightweight MAVLink v2 binary telemetry parser.")
    ap.add_argument("--generate-sample", action="store_true", help="Create sample_flight.tlog first.")
    ap.add_argument("--input", type=Path, default=Path("sample_flight.tlog"))
    ap.add_argument("--json-out", type=Path, default=Path("telemetry_summary.json"))
    ap.add_argument("--plot-out", type=Path, default=Path("flight_path.png"))
    args = ap.parse_args()

    if args.generate_sample or not args.input.exists():
        generate_sample_tlog(args.input)

    parsed = parse_tlog(args.input.read_bytes())
    args.json_out.write_text(json.dumps(parsed, indent=2), encoding="utf-8")
    save_flight_plot(parsed["positions"], args.plot_out)

    print("Stats:", parsed["stats"])
    print("Summary:", parsed["summary"])


if __name__ == "__main__":
    main()