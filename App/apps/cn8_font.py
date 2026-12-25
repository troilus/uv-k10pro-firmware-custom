#!/usr/bin/env python3
"""GB2312 8x8 glyph subset shared by the overlay apps that draw their own
Chinese labels (LBJ RX, TDCS RX).

The bitmaps are the ones the firmware flashes from 8x8.fon: 87 rows x 94
columns x 8 bytes, index (hi - 0xA1) * 94 + (lo - 0xA1), each glyph 7 dot
columns plus one blank margin column.  A label an app blits therefore looks
exactly like the resident CN UI, on a radio that has the font flashed and on
one that has not.

cn8.bin (committed) holds one 8-byte glyph per character of CHARS, in order, so
a build needs no 65 KB font file.  Regenerate it after CHARS changes or when
the font is replaced:

    CN8_FONT=/path/8x8.fon python cn8_font.py
"""

import os
import sys

# Every character the two apps draw, sorted by GB2312 code (the order of
# cn8.bin).  TDCS RX: 17 field labels + 7 signal names + 4 crew names + 未知.
# LBJ RX: 车次 速度 公里标 车型 线路 短报文 长报文 合并报文.
CHARS = (
    "报本编标并补长车出次度短段发告公过号合货机计际交进客类里辆路区容实始"
    "数司速态通未文务线信型许预站知种重状总组"
)

HERE = os.path.dirname(os.path.abspath(__file__))


def _load():
    path = os.path.join(HERE, "cn8.bin")
    with open(path, "rb") as f:
        data = f.read()
    if len(data) != len(CHARS) * 8:
        sys.exit("cn8.bin does not match CHARS; rerun cn8_font.py with CN8_FONT")
    return {c: data[i * 8:(i + 1) * 8] for i, c in enumerate(CHARS)}


_GLYPHS = None


def strip(text):
    """8x8 glyphs for a label/value, 8 bytes per character (space = blank)."""
    global _GLYPHS
    if _GLYPHS is None:
        _GLYPHS = _load()
    out = bytearray()
    for ch in text:
        out += _GLYPHS.get(ch, b"\0" * 8)
    return bytes(out)


def main():
    fon = os.environ.get("CN8_FONT") or (sys.argv[1] if len(sys.argv) > 1 else "")
    if not fon or not os.path.exists(fon):
        sys.exit("usage: CN8_FONT=/path/8x8.fon python cn8_font.py")
    data = open(fon, "rb").read()
    out = bytearray()
    for ch in CHARS:
        gb = ch.encode("gb2312")
        idx = (gb[0] - 0xA1) * 94 + (gb[1] - 0xA1)
        glyph = data[idx * 8:idx * 8 + 8]
        if len(glyph) != 8 or not any(glyph[:7]):
            sys.exit(f"blank or missing glyph for {ch!r} in {fon}")
        out += glyph
    with open(os.path.join(HERE, "cn8.bin"), "wb") as f:
        f.write(out)
    print(f"cn8.bin: {len(out)} B, {len(CHARS)} glyphs")


if __name__ == "__main__":
    main()
