#!/usr/bin/env bash
# Build the TDCS RX overlay-app blobs (.app). Invoked by ../../../compile-app.sh
# inside the uvk1-uvk5v3 image, run from this app's directory.
#
# Two blobs come out of the same source:
#   TDCSRX-cn   GB2312 labels, for a firmware with the CN font (RailRadio,
#               LBJRadio, the CN Fusion builds).
#   TDCSRX-en   ASCII labels, for the original F4HWN 8.0.0, whose UI has no
#               GB2312 path and would draw the Chinese labels as garbage.
#
# The 4 KiB overlay is full: the decoder, the 18-field window and the labels
# leave a few dozen bytes free. Anything added here has to be paid for.
set -euo pipefail

APP="$(basename "$PWD")"            # tdcsrx
APP_VER="0.3.3"
APP_API_MIN=3
APP_VMA=${APP_VMA:-0x20000280}      # pinned overlay VMA (Core/py32f071xb.ld)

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
  -fwhole-program -fexec-charset=GB2312 -I.."

rm -f ./*.app ./*.elf ./*.bin

# build <suffix> <display name> [extra cflags...]
build() {
  local sfx=$1 name=$2; shift 2
  local extra="$*"
  local base="${APP}-${sfx}"
  echo "  building ${name} (${base}.app)"
  if ! "$CC" $CFLAGS $extra -nostdlib -nostartfiles -T app.ld \
         -Wl,--defsym,APP_VMA=${APP_VMA} -Wl,--gc-sections \
         -Wl,-Map=${base}.map -Wl,--build-id=none \
         "${APP}_app.c" -lgcc -o "${base}.elf"; then
    "$CC" $CFLAGS $extra -c "${APP}_app.c" -o "${base}.o"
    local SIZE="${OBJCOPY%objcopy}size" NM="${OBJCOPY%objcopy}nm"
    echo "--- ${base}.o size ---"; "$SIZE" -A "${base}.o" 2>/dev/null || true
    echo "--- largest symbols ---"; "$NM" --print-size --size-sort --radix=d "${base}.o" 2>/dev/null | tail -40 || true
    return 1
  fi
  "$OBJCOPY" -O binary "${base}.elf" "${base}.bin"
  # The K10 pack_app.py writes header version 2 (APP_HDR_VERSION is 2 here);
  # the page map is filled in by the installer, not by the blob.
  "$PY" ../pack_app.py "${base}.bin" "TDCSRX-${sfx}.app" \
        --name "$name" --ver "$APP_VER" --api-min "$APP_API_MIN" --vma "${APP_VMA}" \
        --shortcut none >/dev/null
  local BYTES
  BYTES=$(wc -c < "${base}.bin")
  if [ "$BYTES" -gt 4096 ]; then
    echo "  ${name} OVERFLOWS 4 KiB (${BYTES} B)"
    exit 1
  fi
  printf '  ok %-11s %4d B  (%d%% of 4 KiB)  ->  TDCSRX-%s.app\n' \
         "$name" "$BYTES" "$(( BYTES * 100 / 4096 ))" "$sfx"
}

build cn "TDCS RX"
build en "TDCS RX EN" -DTDCS_EN
