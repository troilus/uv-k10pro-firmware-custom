#!/usr/bin/env bash
# Build the LBJ RX paged overlay app (.app): a resident root (receiver, decoder,
# keys) plus two drawing leaves swapped into the overlay window.  Invoked by
# ../../../compile-app.sh inside the uvk1-uvk5v3 image; run from this directory.
#
# The labels are drawn from the app's own 8x8 glyph strips (assets, see
# gen_assets.py and ../cn8_font.py), so the window looks the same on a CN-font
# firmware and on the original F4HWN 8.0.0, whose small font has no GB2312 path.
set -euo pipefail

APP="$(basename "$PWD")"            # lbj
APP_NAME="LBJ RX 8.0.0"             # menu label: the firmware it is built for
APP_VER="0.5.0"
APP_API_MIN=2                       # asset_read + leaf_load is 5, but the root
                                    # is the packed entry: raise to 5 for paged
APP_API_MIN=5
APP_VMA=${APP_VMA:-0x20000280}      # pinned overlay VMA (Core/py32f071xb.ld)
LEAF_WIN_SIZE=${LEAF_WIN_SIZE:-0x400}
WIN_BYTES=$(( LEAF_WIN_SIZE ))          # bash $(( )) needs the 0x prefix handled
NLEAF=2
OUT="LBJRX-for-f4hwn-8.0.0"

CC=/opt/toolchain/bin/arm-none-eabi-gcc
OBJCOPY=/opt/toolchain/bin/arm-none-eabi-objcopy
command -v arm-none-eabi-gcc >/dev/null 2>&1 && { CC=arm-none-eabi-gcc; OBJCOPY=arm-none-eabi-objcopy; }

PY=python3
if ! command -v python3 >/dev/null 2>&1 || ! python3 --version >/dev/null 2>&1; then PY=python; fi

# GCC 13 supports -Oz: prioritize overlay size over instruction count.
OPT=-Os
echo 'int main(void){return 0;}' | "$CC" -mcpu=cortex-m0plus -mthumb -Oz -x c -c - -o /dev/null 2>/dev/null && OPT=-Oz

CFLAGS="-mcpu=cortex-m0plus -mthumb $OPT -fno-jump-tables -std=gnu11 -ffreestanding -fno-builtin -fno-common \
  -fomit-frame-pointer -ffunction-sections -fdata-sections -Wall -Wextra -I.. -DLBJ_HIDE9 -DLBJ_PIN_FREQ -DLBJ_NO_BL"
LDFLAGS="-nostdlib -nostartfiles -T app.ld -Wl,--defsym,APP_VMA=${APP_VMA} \
  -Wl,--defsym,LEAF_WIN_SIZE=${LEAF_WIN_SIZE} -Wl,--gc-sections -Wl,-Map=${APP}.map \
  -Wl,--build-id=none -Wl,--no-warn-rwx-segments"

rm -f ./*.app ./*.elf ./*.bin ./*.o

step() { printf '\r  %-13s [%d/5] %-8s' "$APP_NAME" "$1" "$2"; }
trap 'printf "\r  %-13s build failed            \n" "$APP_NAME"' ERR

step 1 assets  ; APP_VER="$APP_VER" $PY ./gen_assets.py "${APP}_assets.bin" "${APP}_assets.h"
step 2 compile ; "$CC" $CFLAGS -c "${APP}_app.c" -o "${APP}_root.o"
                 "$CC" $CFLAGS -c leaf_sum.c -o leaf0.o
                 "$CC" $CFLAGS -c leaf_det.c -o leaf1.o
step 3 link    ; "$CC" $CFLAGS $LDFLAGS "${APP}_root.o" leaf0.o leaf1.o -lgcc -o "${APP}.elf"
step 4 objcopy ; "$OBJCOPY" -O binary -j .app "${APP}.elf" "${APP}.bin"
                 leaves=()
                 for ((i = 0; i < NLEAF; i++)); do
                     "$OBJCOPY" -O binary -j ".leaf${i}" "${APP}.elf" "leaf${i}.bin"
                     leaves+=(--leaf "leaf${i}.bin")
                 done
step 5 pack    ; $PY ../pack_app.py "${APP}.bin" "${OUT}.app" \
                   --name "$APP_NAME" --ver "$APP_VER" --api-min "$APP_API_MIN" --vma "${APP_VMA}" \
                   --win-size "$LEAF_WIN_SIZE" --shortcut none --assets "${APP}_assets.bin" \
                   "${leaves[@]}" >/dev/null
trap - ERR

BYTES=$(wc -c < "${APP}.bin")
ABYTES=$(wc -c < "${APP}_assets.bin")
if [ "$BYTES" -gt $(( 4096 - WIN_BYTES )) ]; then
  printf '  %-13s ROOT OVERFLOWS (%d B > %d)\n' "$APP_NAME" "$BYTES" "$(( 4096 - WIN_BYTES ))"
  exit 1
fi
for ((i = 0; i < NLEAF; i++)); do
  L=$(wc -c < "leaf${i}.bin")
  if [ "$L" -gt "$WIN_BYTES" ]; then
    printf '  %-13s leaf%d OVERFLOWS (%d B > %d)\n' "$APP_NAME" "$i" "$L" "$WIN_BYTES"
    exit 1
  fi
  printf '  leaf%d %4d / %d B\n' "$i" "$L" "$WIN_BYTES"
done
printf '  %-13s root %4d / %d B, %d B assets  ->  %s.app\n' \
       "$APP_NAME" "$BYTES" "$(( 4096 - WIN_BYTES ))" "$ABYTES" "$OUT"
