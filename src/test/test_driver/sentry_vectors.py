#!/usr/bin/env python3
"""Independent golden-vector checker for the 2027 sentry v5 serial protocol.

The script constructs the 77-byte downlink and 243-byte uplink frames directly
from the documented field layout, computes the DJI CRC8 table with the
reflected 0x8C polynomial, and compares every byte against the C++ protocol
implementation (via ``test_sentry_protocol --emit-vectors``).
"""
from __future__ import annotations

import argparse
import pathlib
import struct
import subprocess
import sys


def make_crc_table() -> bytes:
    table = bytearray(256)
    for index in range(256):
        crc = index
        for _ in range(8):
            if crc & 0x01:
                crc = (crc >> 1) ^ 0x8C
            else:
                crc >>= 1
        table[index] = crc
    return bytes(table)


CRC_TABLE = make_crc_table()


def crc8(data: bytes) -> int:
    crc = 0xFF
    for byte in data:
        crc = CRC_TABLE[crc ^ byte]
    return crc


def downlink_vector() -> bytes:
    payload = bytearray()
    payload += bytes([0x42, 0x52, 0x05, 72])
    payload += struct.pack("<4B", 1, 1, 2, 2)
    payload += struct.pack("<3f", 0.75, -0.25, 1.5)
    payload += struct.pack("<Bdff", 2, 1.234567890123, -0.5, 0.125)
    payload += struct.pack("<Bfff", 2, 0.1, -0.2, 0.3)
    payload += struct.pack("<Bfff", 2, -0.4, 0.5, -0.6)
    payload += struct.pack("<Bfff", 2, 0.7, -0.8, 0.9)
    assert len(payload) == 76, len(payload)
    payload.append(crc8(bytes(payload)))
    return bytes(payload)


def uplink_vector() -> bytes:
    payload = bytearray()
    payload += bytes([0x42, 0x52, 0x05, 238])
    payload += struct.pack("<f", 27.5)
    payload += struct.pack("<dffB", 12.345678901234, -1.25, 0.25, 42)
    payload += struct.pack("<fffB", 0.125, -0.5, -0.75, 33)
    payload += struct.pack("<fffB", -0.25, 0.75, 0.5, 27)
    payload += struct.pack("<fffB", 0.375, -0.625, -0.125, 31)
    payload += struct.pack(
        "<9f", 0.5, 1.25, 0.1, -0.2, 0.3, 0.5, 0.5, 0.5, 0.5)
    payload += struct.pack("<4B", 17, 1, 1, 2)
    payload += bytes(((index * 3 + 1) & 0xFF) for index in range(138))
    assert len(payload) == 242, len(payload)
    payload.append(crc8(bytes(payload)))
    return bytes(payload)


def find_binary(explicit: str | None) -> pathlib.Path:
    if explicit:
        return pathlib.Path(explicit).resolve()
    root = pathlib.Path(__file__).resolve().parents[3]
    candidates = [
        root / "bin/test/test_sentry_protocol",
        root / "build/test/test_sentry_protocol",
        root / "bin/test_sentry_protocol",
    ]
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(
        "test_sentry_protocol binary not found; build tests first or pass "
        "--binary")


def emit_from_cpp(binary: pathlib.Path) -> dict[str, bytes]:
    result = subprocess.run(
        [str(binary), "--emit-vectors"], check=True, capture_output=True,
        text=True, timeout=30)
    values: dict[str, bytes] = {}
    for line in result.stdout.splitlines():
        name, _, value = line.partition("=")
        if not _:
            continue
        values[name.strip()] = bytes.fromhex(value.strip())
    return values


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true",
                        help="verify C++ protocol output byte-for-byte")
    parser.add_argument("--binary", help="path to test_sentry_protocol")
    args = parser.parse_args()
    if not args.check:
        parser.error("only --check mode is supported")

    expected_downlink = downlink_vector()
    expected_uplink = uplink_vector()
    if len(expected_downlink) != 77 or len(expected_uplink) != 243:
        raise SystemExit("vector length mismatch")
    if crc8(expected_downlink[:-1]) != expected_downlink[-1]:
        raise SystemExit("python downlink CRC self-check failed")
    if crc8(expected_uplink[:-1]) != expected_uplink[-1]:
        raise SystemExit("python uplink CRC self-check failed")

    binary = find_binary(args.binary)
    emitted = emit_from_cpp(binary)
    checks = {
        "crc_table": CRC_TABLE,
        "downlink": expected_downlink,
        "uplink": expected_uplink,
    }
    for name, expected in checks.items():
        if name not in emitted:
            raise SystemExit(f"C++ output missing {name}")
        if emitted[name] != expected:
            actual = emitted[name].hex()
            want = expected.hex()
            for index, (a, b) in enumerate(zip(actual, want)):
                if a != b:
                    break
            raise SystemExit(
                f"{name} mismatch at hex char {index}: c++={actual} "
                f"python={want}")
    print(
        "sentry vectors OK: downlink=77B uplink=243B crc_table=256 "
        f"binary={binary}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
