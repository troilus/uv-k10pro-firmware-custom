#!/usr/bin/env python3
"""Pack a raw RailRadio image into the Quansheng official CPS container.

    python tools/fw-pack.py build/RailRadio/k10.railradio.v0.0.4.bin \
        RAILRADIO 0.0.4 archive/k10.railradio.v0.0.4.bin

Layout: the raw image is split at 0x2000, a 16-byte ASCII version block
(`*` + author + space + version, truncated and NUL-padded) is inserted there,
the whole image is XOR-obfuscated with the stock 128-byte table, and a
little-endian CRC16/XMODEM of the obfuscated bytes is appended.
"""

import argparse
from binascii import crc_hqx
from itertools import cycle
from pathlib import Path

OBFUSCATION = bytes(
    [
        0x47, 0x22, 0xC0, 0x52, 0x5D, 0x57, 0x48, 0x94, 0xB1, 0x60, 0x60, 0xDB, 0x6F, 0xE3, 0x4C, 0x7C,
        0xD8, 0x4A, 0xD6, 0x8B, 0x30, 0xEC, 0x25, 0xE0, 0x4C, 0xD9, 0x00, 0x7F, 0xBF, 0xE3, 0x54, 0x05,
        0xE9, 0x3A, 0x97, 0x6B, 0xB0, 0x6E, 0x0C, 0xFB, 0xB1, 0x1A, 0xE2, 0xC9, 0xC1, 0x56, 0x47, 0xE9,
        0xBA, 0xF1, 0x42, 0xB6, 0x67, 0x5F, 0x0F, 0x96, 0xF7, 0xC9, 0x3C, 0x84, 0x1B, 0x26, 0xE1, 0x4E,
        0x3B, 0x6F, 0x66, 0xE6, 0xA0, 0x6A, 0xB0, 0xBF, 0xC6, 0xA5, 0x70, 0x3A, 0xBA, 0x18, 0x9E, 0x27,
        0x1A, 0x53, 0x5B, 0x71, 0xB1, 0x94, 0x1E, 0x18, 0xF2, 0xD6, 0x81, 0x02, 0x22, 0xFD, 0x5A, 0x28,
        0x91, 0xDB, 0xBA, 0x5D, 0x64, 0xC6, 0xFE, 0x86, 0x83, 0x9C, 0x50, 0x1C, 0x73, 0x03, 0x11, 0xD6,
        0xAF, 0x30, 0xF4, 0x2C, 0x77, 0xB2, 0x7D, 0xBB, 0x3F, 0x29, 0x28, 0x57, 0x22, 0xD6, 0x92, 0x8B,
    ]
)

VERSION_OFFSET = 0x2000
VERSION_SIZE = 16


def pack(image: bytes, author: str, version: str) -> bytes:
    if len(image) < VERSION_OFFSET:
        raise ValueError("image is shorter than the 0x2000 version offset")
    block = ("*" + author + " " + version).encode("ascii")[:VERSION_SIZE]
    block += b"\x00" * (VERSION_SIZE - len(block))
    plain = image[:VERSION_OFFSET] + block + image[VERSION_OFFSET:]
    encoded = bytes(a ^ b for a, b in zip(plain, cycle(OBFUSCATION)))
    crc = crc_hqx(encoded, 0)
    return encoded + crc.to_bytes(2, "little")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="raw firmware image")
    parser.add_argument("author", help="ASCII author/edition, e.g. RAILRADIO")
    parser.add_argument("version", help="ASCII version, e.g. 0.0.4")
    parser.add_argument("output", type=Path, help="packed .bin output")
    args = parser.parse_args()

    image = args.input.read_bytes()
    packed = pack(image, args.author, args.version)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(packed)
    print(f"wrote {args.output} ({len(packed)} B), "
          f"version {(('*' + args.author + ' ' + args.version)[:VERSION_SIZE])!r}")


if __name__ == "__main__":
    main()
