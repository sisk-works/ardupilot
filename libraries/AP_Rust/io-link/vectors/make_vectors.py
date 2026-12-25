#!/usr/bin/env python3
"""Writes the shared test vectors to_io.csv and from_io.csv.

This is a second, independent implementation of section 6 of docs/SPEC.md
(struct + zlib), so an error in the Rust codec does not hide in the vectors.
Usage: make_vectors.py [--check]
"""
import random
import struct
import sys
import zlib
from pathlib import Path

TO_IO = "<BBHHBBf16H4H4f24x"
FROM_IO = "<BBHHHBBf16HBbHHHHI3h3hfhI10x"
TO_FIELDS = (
    ["sequence", "flags", "config_op", "param_index", "param_value"]
    + [f"servo{i}" for i in range(1, 17)]
    + [f"rate{i}" for i in range(1, 5)]
    + ["qw", "qx", "qy", "qz"]
)
FROM_FIELDS = (
    ["sequence", "last_good_sequence", "flags", "bad_frames", "param_index", "param_value"]
    + [f"rc{i}" for i in range(1, 17)]
    + ["rc_link_quality", "imu_temperature_c", "main_input_10mv", "backup_input_10mv"]
    + ["rail_5v_mv", "servo_rail_mv", "imu_time_us", "gyro_x", "gyro_y", "gyro_z"]
    + ["accel_x", "accel_y", "accel_z", "baro_pa", "baro_temperature_cc", "uptime_ms"]
)
assert struct.calcsize(TO_IO) == 92
assert struct.calcsize(FROM_IO) == 92


def seal(body):
    return body + struct.pack("<I", zlib.crc32(body))


def f32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def text(value):
    return repr(value)


def row(name, result, frame, fields):
    return ",".join([name, result, frame.hex()] + [text(v) for v in fields])


def bad_rows(frame, fields, body_format, magic):
    zero = [0] * len(fields)
    rows = []
    flipped = bytearray(frame)
    flipped[20] ^= 0x04
    rows.append(row("one_bit_flipped", "crc", bytes(flipped), zero))
    flipped = bytearray(frame)
    flipped[95] ^= 0x80
    rows.append(row("crc_bit_flipped", "crc", bytes(flipped), zero))
    other = seal(struct.pack(body_format, magic ^ 0xFF, 1, *fields))
    rows.append(row("magic_of_other_direction", "magic", other, zero))
    rows.append(row("version_2", "version", seal(struct.pack(body_format, magic, 2, *fields)), zero))
    rows.append(row("all_zero", "magic", bytes(96), zero))
    rows.append(row("all_one", "magic", b"\xff" * 96, zero))
    rows.append(row("one_byte_short", "length", frame[:95], zero))
    rows.append(row("one_byte_long", "length", frame + b"\0", zero))
    rows.append(row("empty", "length", b"", zero))
    big_endian_crc = frame[:92] + frame[92:][::-1]
    rows.append(row("crc_big_endian", "crc", big_endian_crc, zero))
    shifted = frame[1:] + frame[:1]
    rows.append(row("shifted_by_one_byte", "magic", shifted, zero))
    return rows


def to_io():
    rnd = random.Random(1)
    cases = {
        "zero": [0] * 5 + [0] * 16 + [0] * 4 + [0.0] * 4,
        "level_flight": [1234, 0b001111, 0, 0, 0.0]
        + [1500, 1500, 1200, 1500] + [1000 + 10 * i for i in range(12)]
        + [50, 50, 333, 400] + [1.0, 0.0, 0.0, 0.0],
        "write_parameter": [65535, 0, 1, 66, 1487.0] + [0] * 16 + [50] * 4
        + [f32(0.7071067), f32(0.7071067), 0.0, 0.0],
        "all_high": [65535, 65535, 255, 255, f32(3.4e38)] + [65535] * 16 + [65535] * 4 + [-1.0] * 4,
    }
    for i in range(20):
        cases[f"random_{i}"] = (
            [rnd.randrange(65536), rnd.randrange(64), rnd.randrange(3), rnd.randrange(256)]
            + [f32(rnd.uniform(-1000, 1000))]
            + [rnd.randrange(800, 2200) for _ in range(16)]
            + [rnd.randrange(50, 401) for _ in range(4)]
            + [f32(rnd.uniform(-1, 1)) for _ in range(4)]
        )
    rows = [",".join(["name", "result", "frame"] + TO_FIELDS)]
    for name, fields in cases.items():
        rows.append(row(name, "ok", seal(struct.pack(TO_IO, 0xA5, 1, *fields)), fields))
    fields = cases["level_flight"]
    rows += bad_rows(seal(struct.pack(TO_IO, 0xA5, 1, *fields)), fields, TO_IO, 0xA5)
    return rows


def from_io():
    rnd = random.Random(2)
    cases = {
        "zero": [0] * 5 + [0.0] + [0] * 16 + [0] * 6 + [0] + [0] * 6 + [0.0, 0, 0],
        "level_flight": [4321, 1234, 0b000110101, 3, 255, 0.0]
        + [1500, 1500, 1200, 1500] + [988] * 12
        + [98, 45, 5600, 4800, 5350, 6000, 123456789, -5, 3, 0, 0, 12, -2048]
        + [f32(101325.25), 2512, 3600000],
        "limits": [65535, 65535, 65535, 255, 251, 1.0] + [65535] * 16
        + [255, -128, 65535, 65535, 65535, 65535, 0xFFFFFFFF]
        + [-32768, 32767, -1, 32767, -32768, 1] + [f32(30000.0), -4000, 0xFFFFFFFF],
    }
    for i in range(20):
        cases[f"random_{i}"] = (
            [rnd.randrange(65536), rnd.randrange(65536), rnd.randrange(512)]
            + [rnd.randrange(256), rnd.randrange(256), f32(rnd.uniform(-1000, 1000))]
            + [rnd.randrange(880, 2160) for _ in range(16)]
            + [rnd.randrange(101), rnd.randrange(-40, 86)]
            + [rnd.randrange(65536) for _ in range(4)] + [rnd.randrange(1 << 32)]
            + [rnd.randrange(-32768, 32768) for _ in range(6)]
            + [f32(rnd.uniform(30000, 110000)), rnd.randrange(-4000, 8501), rnd.randrange(1 << 32)]
        )
    rows = [",".join(["name", "result", "frame"] + FROM_FIELDS)]
    for name, fields in cases.items():
        rows.append(row(name, "ok", seal(struct.pack(FROM_IO, 0x5A, 1, *fields)), fields))
    fields = cases["level_flight"]
    rows += bad_rows(seal(struct.pack(FROM_IO, 0x5A, 1, *fields)), fields, FROM_IO, 0x5A)
    return rows


def main():
    folder = Path(__file__).resolve().parent
    status = 0
    for name, rows in (("to_io.csv", to_io()), ("from_io.csv", from_io())):
        content = "\n".join(rows) + "\n"
        path = folder / name
        if "--check" in sys.argv:
            if not path.exists() or path.read_text() != content:
                print(f"{name} is not equal to the output of this script")
                status = 1
        else:
            path.write_text(content)
    return status


sys.exit(main())
