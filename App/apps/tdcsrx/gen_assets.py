#!/usr/bin/env python3
# TDCS RX read-only assets.
#
# The app draws its own Chinese labels and Chinese values: one "strip" is the
# 8x8 glyphs of a label (or of one of the enumerated values), blitted straight
# into the frame buffer at 9 px per character.  That is why the app behaves
# the same on a radio with the CN font flashed and on the original F4HWN 8.0.0,
# whose UI has no GB2312 path at all.
#
# Layout: CN8_DIR (one 3-byte entry per strip: u16 offset into CN8_DATA, u8
# characters), then CN8_DATA (8 B per character).  The strip ids are fixed:
#   S_LABEL + 0..16   the 17 field labels, in the field order of the app
#   S_SIG   + 0..6    the signal names
#   S_CREW  + 0..3    the crew names
#   S_UNK             the invalid-value marker
#
#   ./gen_assets.py tdcsrx_assets.bin tdcsrx_assets.h
import os
import struct
import sys

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
from app_assets import Assets
from cn8_font import strip

# Field order of draw_field()/PAGE_MAP (18 fields minus the two extensions).
LABELS = [
    "信号机", "信号种类", "本补客货", "车次种类", "车次", "机车类型",
    "机车号", "公里标", "速度", "总重", "计长", "辆数", "车站号",
    "区段号", "实际交路", "司机号", "状态",
]
SIG = ["始发车", "编组站", "出站", "进站", "通过", "预告", "容许"]
CREW = ["本务 货", "本务 客", "补机 货", "补机 客"]
UNK = "未知"

strips = LABELS + SIG + CREW + [UNK]
data = b"".join(strip(t) for t in strips)

directory = bytearray()
off = 0
for text in strips:
    directory += struct.pack("<HB", off, len(text))
    off += 8 * len(text)
assert off == len(data)

a = Assets("TDCSRX")
a.raw("CN8_DIR", bytes(directory))
a.raw("CN8_DATA", data)
a.const("S_LABEL", 0)
a.const("S_SIG", len(LABELS))
a.const("S_CREW", len(LABELS) + len(SIG))
a.const("S_UNK", len(LABELS) + len(SIG) + len(CREW))
a.main()
