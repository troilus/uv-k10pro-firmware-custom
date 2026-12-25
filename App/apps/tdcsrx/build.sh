#!/usr/bin/env bash
# Build the TDCS RX overlay-app blob (.app). Invoked by ../../../compile-app.sh
# inside the uvk1-uvk5v3 image, run from this app's directory.
#
# The labels and the Chinese values are drawn by the app from the 8x8 glyph
# strips in its own assets (see gen_assets.py and ../cn8_font.py), so the blob
# looks the same on a CN-font firmware (RailRadio, LBJRadio) and on the original
# F4HWN 8.0.0, whose UI has no GB2312 path.  There is one build only.
#
# The 4 KiB overlay is full: the decoder, the 18-field window and the drawing
# leave a few dozen bytes free. Anything added here has to be paid for.
set -euo pipefail

APP="$(basename "$PWD")"            # tdcsrx
APP_NAME="TDCS RX 8.0.0"            # menu label: the firmware it is built for
APP_VER="0.4.0"
APP_API_MIN=3
APP_VMA=${APP_VMA:-0x20000280}      # pinned overlay VMA (Core/py32f071xb.ld)
OUT="TDCSRX-for-f4hwn-8.0.0"

CC=/opt/toolchain/bin/arm-none-eabi-gcc
OBJCOPY=/opt/toolchain/bin/arm-none-eabi-objcopy
command -v arm-none-eabi-gcc >/dev/null 2>&1 && { CC=arm-none-eabi-gcc; OBJCOPY=arm-none-eabi-objcopy; }
PY=python3
command -v python3 >/dev/null 2>&1 || PY=python

# GCC 13 supports -Oz; the 10.3 toolchain some hosts use does not, and -Os then
# lands inside the limit - keep the flag conditional.
OPT=-Os
echo 'int main(void){return 0;}' | "$CC" -mcpu=cortex-m0plus -mthumb -Oz -x c -c - -o /dev/null 2>/dev/null && OPT=-Oz

CFLAGS="-mcpu=cortex-m0plus -mthumb $OPT -fno-jump-tables -std=gnu11 -ffreestanding -fno-builtin -fno-common \
  -fomit-frame-pointer -ffunction-sections -fdata-sections -fno-inline-functions-called-once -Wall -Wextra \
  -fwhole-program -I.."
LDFLAGS="-nostdlib -nostartfiles -T app.ld -Wl,--defsym,APP_VMA=${APP_VMA} \
  -Wl,--gc-sections -Wl,-Map=${APP}.map -Wl,--build-id=none"

rm -f ./*.app ./*.elf ./*.bin

step() { printf '  [%d/4] %-8s\n' "$1" "$2"; }
trap 'printf "  TDCS RX build failed\n"' ERR

step 1 assets  ; "$PY" ./gen_assets.py "${APP}_assets.bin" "${APP}_assets.h"
step 2 compile ; "$CC" $CFLAGS $LDFLAGS "${APP}_app.c" -lgcc -o "${APP}.elf" \
                   || { "$CC" $CFLAGS -c "${APP}_app.c" -o "${APP}.o"
                        SIZE="${OBJCOPY%objcopy}size"; NM="${OBJCOPY%objcopy}nm"
                        echo; echo "--- ${APP}.o size ---"; "$SIZE" -A "${APP}.o" 2>/dev/null || true
                        echo "--- largest symbols ---"; "$NM" --print-size --size-sort --radix=d "${APP}.o" 2>/dev/null | tail -40 || true
                        false; }
step 3 objcopy ; "$OBJCOPY" -O binary "${APP}.elf" "${APP}.bin"
# The K10 pack_app.py writes header version 2 (APP_HDR_VERSION is 2 here); the
# page map is filled in by the installer, not by the blob.
step 4 pack    ; "$PY" ../pack_app.py "${APP}.bin" "${OUT}.app" \
                   --name "$APP_NAME" --ver "$APP_VER" --api-min "$APP_API_MIN" --vma "${APP_VMA}" \
                   --shortcut none --assets "${APP}_assets.bin" >/dev/null
trap - ERR

BYTES=$(wc -c < "${APP}.bin")
ABYTES=$(wc -c < "${APP}_assets.bin")
if [ "$BYTES" -gt 4096 ]; then
  printf '  TDCS RX OVERFLOWS 4 KiB (%d B)\n' "$BYTES"
  exit 1
fi
printf '  ok %-13s %4d B  (%d%% of 4 KiB, %d left) + %d B assets  ->  %s.app\n' \
       "$APP_NAME" "$BYTES" "$(( BYTES * 100 / 4096 ))" "$(( 4096 - BYTES ))" "$ABYTES" "$OUT"
