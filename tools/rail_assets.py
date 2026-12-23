#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Write RailRadio external assets (fonts, train/model/line tables) to the
UV-K10 Pro external SPI flash through the USB-C CDC port.

The firmware reserves 0x160000..0x1FFFFF for these files:
  0x160000  16x16 GB2312 font (261,696 B)
  0x1A0000  8x8 GB2312 font (65,424 B)
  0x1B0000  train-type table (LBJT, 4 KiB)
  0x1B1000  locomotive-model table (LBJM, 4 KiB)
  0x1B2000  route/line table (optional)
"""

import argparse
import struct
import sys
import time

FRAME_HEAD = b"\xab\xcd"
FRAME_TAIL = b"\xdc\xba"
OBF = bytes([
    0x16, 0x6C, 0x14, 0xE6, 0x2E, 0x91, 0x0D, 0x40,
    0x21, 0x35, 0xD5, 0x40, 0x13, 0x03, 0xE9, 0x80,
])

CMD_INFO, REPLY_INFO = 0x0514, 0x0515
CMD_INFO_ASSETS, REPLY_INFO_ASSETS = 0x0742, 0x0743
CMD_ERASE, REPLY_ERASE = 0x0744, 0x0745
CMD_WRITE, REPLY_WRITE = 0x0746, 0x0747
CMD_READ, REPLY_READ = 0x0748, 0x0749

SECTOR = 0x1000
CHUNK = 128
REGION_BASE = 0x160000
REGION_SIZE = 0x0A0000
FONT16_SIZE = 0x3FE40
FONT8_SIZE = 0xFF90
FONT16_BASE = 0x160000
FONT8_BASE = 0x1A0000


def crc16(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc & 0xFFFF


def build_frame(cmd_id: int, data: bytes = b"") -> bytes:
    payload = struct.pack("<HH", cmd_id, len(data)) + data
    body = payload + struct.pack("<H", crc16(payload))
    body = bytes(b ^ OBF[i % 16] for i, b in enumerate(body))
    return FRAME_HEAD + struct.pack("<H", len(payload)) + body + FRAME_TAIL


class Device:
    def __init__(self, port: str, baud: int, debug: bool = False):
        import serial
        self.ser = serial.Serial(port, baudrate=baud, timeout=0.2, write_timeout=5)
        self.rx = bytearray()
        self.timestamp = 0
        self.debug = debug

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def send(self, cmd_id: int, data: bytes = b""):
        frame = build_frame(cmd_id, data)
        if self.debug:
            print("TX", frame.hex(" "))
        self.ser.write(frame)
        self.ser.flush()

    def _pump(self, deadline: float):
        while time.time() < deadline:
            chunk = self.ser.read(256)
            if chunk:
                self.rx.extend(chunk)
                if self.debug:
                    print("RX", chunk.hex(" "))

    def read_reply(self, expect_id: int, timeout: float = 3.0, settle: float = 0.06):
        deadline = time.time() + timeout
        while True:
            while True:
                idx = self.rx.find(FRAME_HEAD)
                if idx < 0:
                    if len(self.rx) > 1:
                        del self.rx[:-1]
                    break
                if len(self.rx) < idx + 4:
                    break
                size = self.rx[idx + 2] | (self.rx[idx + 3] << 8)
                total = idx + 4 + size + 2 + 2
                if len(self.rx) < total:
                    break
                if bytes(self.rx[total - 2:total]) != FRAME_TAIL:
                    del self.rx[:idx + 1]
                    continue
                payload = bytes(b ^ OBF[i % 16]
                                for i, b in enumerate(self.rx[idx + 4:idx + 4 + size]))
                pad0 = self.rx[idx + 4 + size] ^ OBF[(size + 0) % 16] ^ 0xFF
                pad1 = self.rx[idx + 4 + size + 1] ^ OBF[(size + 1) % 16] ^ 0xFF
                del self.rx[:total]
                if pad0 != 0 or pad1 != 0:
                    continue
                reply_id = struct.unpack_from("<H", payload, 0)[0]
                if reply_id != expect_id:
                    continue
                return payload[4:]
            if time.time() > deadline:
                raise TimeoutError("no reply from radio")
            self._pump(min(deadline, time.time() + settle))

    def handshake(self):
        self.timestamp = int(time.time()) & 0xFFFFFFFF or 0x12345678
        self.send(CMD_INFO, struct.pack("<I", self.timestamp))
        data = self.read_reply(REPLY_INFO)
        return data[:16].split(b"\0")[0].decode("ascii", "replace")

    def info(self):
        self.send(CMD_INFO_ASSETS)
        data = self.read_reply(REPLY_INFO_ASSETS)
        base, size, sector, chunk = struct.unpack_from("<IIHH", data, 0)
        return base, size, sector, chunk

    def erase_sector(self, addr: int):
        self.send(CMD_ERASE, struct.pack("<II", addr, self.timestamp))
        data = self.read_reply(REPLY_ERASE, timeout=5.0)
        if len(data) < 5 or data[4] != 0:
            raise IOError(f"erase 0x{addr:06X} failed ({data[4] if len(data) > 4 else -1})")

    def write_chunk(self, addr: int, blob: bytes):
        self.send(CMD_WRITE, struct.pack("<IHI", addr, len(blob), self.timestamp) + blob)
        data = self.read_reply(REPLY_WRITE, timeout=5.0)
        if len(data) < 7 or data[6] != 0:
            raise IOError(f"write 0x{addr:06X} failed ({data[6] if len(data) > 6 else -1})")

    def read_chunk(self, addr: int, length: int) -> bytes:
        self.send(CMD_READ, struct.pack("<IH", addr, length))
        data = self.read_reply(REPLY_READ, timeout=5.0)
        if len(data) < 7 or data[6] != 0:
            raise IOError(f"read 0x{addr:06X} failed ({data[6] if len(data) > 6 else -1})")
        return data[7:7 + length]


def write_blob(dev: Device, base: int, blob: bytes, verify: bool = True):
    if base < REGION_BASE or base + len(blob) > REGION_BASE + REGION_SIZE:
        raise SystemExit(f"address 0x{base:06X}..0x{base + len(blob):06X} outside asset region")

    # 0x0744/0x0746/0x0748 take offsets relative to the 0x160000 asset base.
    rel = base - REGION_BASE
    sectors = (len(blob) + SECTOR - 1) // SECTOR
    print(f"erase {sectors} sectors at 0x{base:06X}")
    for i in range(sectors):
        dev.erase_sector(rel + i * SECTOR)

    print(f"write {len(blob)} bytes")
    for off in range(0, len(blob), CHUNK):
        dev.write_chunk(rel + off, blob[off:off + CHUNK])

    if verify:
        print("verify", end="", flush=True)
        for off in range(0, len(blob), CHUNK):
            part = blob[off:off + CHUNK]
            got = dev.read_chunk(rel + off, len(part))
            if got != part:
                raise SystemExit(f"\nmismatch at 0x{base + off:06X}")
        print(" OK")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("files", nargs="+")
    ap.add_argument("--port", required=True, help="COM port, e.g. COM5 or /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=38400)
    ap.add_argument("--base", type=lambda x: int(x, 0),
                    help="override destination address for one file")
    ap.add_argument("--no-verify", action="store_true")
    ap.add_argument("--debug", action="store_true")
    args = ap.parse_args()

    jobs = []
    for path in args.files:
        with open(path, "rb") as f:
            blob = f.read()
        if args.base is not None:
            base = args.base
        elif len(blob) == FONT16_SIZE:
            base = FONT16_BASE
        elif len(blob) == FONT8_SIZE:
            base = FONT8_BASE
        else:
            raise SystemExit(f"{path}: {len(blob)} bytes; pass --base for tables")
        jobs.append((path, base, blob))

    dev = Device(args.port, args.baud, args.debug)
    try:
        version = dev.handshake()
        base, size, sector, chunk = dev.info()
        print(f"connected: {version}, asset region 0x{base:06X}+0x{size:X}")
        if base != REGION_BASE or size != REGION_SIZE:
            raise SystemExit("firmware asset region does not match RailRadio")
        for path, addr, blob in jobs:
            print(f"\n{path} -> 0x{addr:06X}")
            write_blob(dev, addr, blob, not args.no_verify)
    finally:
        dev.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
