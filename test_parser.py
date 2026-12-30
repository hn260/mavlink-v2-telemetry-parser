import struct
from parser import MSG_SPECS, encode_v2_frame, parse_tlog


def test_valid_attitude_and_position():
    att = struct.pack(MSG_SPECS[30][1], 1000, 0.0, 0.0, 1.5708, 0.0, 0.0, 0.0)
    pos = struct.pack(MSG_SPECS[33][1], 1000, 185987000, 739241000, 580000, 20000, 0, 0, 0, 9000)
    stream = encode_v2_frame(30, 0, att) + encode_v2_frame(33, 1, pos)

    result = parse_tlog(stream)
    assert result["stats"]["valid_frames"] == 2
    assert result["stats"]["bad_crc_frames"] == 0
    assert result["summary"]["max_rel_alt_m"] == 20.0
    assert round(result["attitude"][0]["yaw_deg"], 1) == 90.0


def test_corrupt_crc_is_rejected():
    att = struct.pack(MSG_SPECS[30][1], 2000, 0.1, -0.1, 0.5, 0.0, 0.0, 0.0)
    frame = bytearray(encode_v2_frame(30, 0, att))
    frame[11] ^= 0x01  # flip bit inside payload

    result = parse_tlog(bytes(frame))
    assert result["stats"]["valid_frames"] == 0
    assert result["stats"]["bad_crc_frames"] == 1