# Broadcast (broadcast)

Paged overlay bigapp for the UV-K10 Pro that joins broadcast **FM** and broadcast **AM** into one app. FM runs on either the resident **BK1080** or the **Si4732**; AM runs on the **Si4732** only. Without a Si4732 the AM page shows `SI4732 ABSENT` and cannot be tuned.

The app is sovereign: it drives the BK1080 through the resident services and the Si4732 directly over the shared bit-bang I2C bus (PB8 = SCL, PB9 = SDA), with no BK4819 dual-watch while it runs.

This fork removes three features from the upstream `broadcastradio` app: the FM band selector, the channel memories (and their `M` save/delete flow), and the `F + STAR` auto scan. FM is fixed to 87.5–108 MHz; `*` still scans to the next station manually.

## Pages

Two pages, switched with **F + BAND**:

- **FM** (`BROADCAST FM`): VFO, manual scan, RDS (station name + RadioText) on the Si4732, BK1080 / Si4732 receiver choice. Frequencies in 0.1 MHz. The band is fixed to 87.5–108 MHz.
- **AM** (`BROADCAST AM`): the same engine, in LW / MW / SW. Frequencies in kHz. The tuning / scan step is cycled with `A/B` between 1, 5, 9 and 10 kHz (shown next to the band, for example `MW 9k`) and is remembered across restarts. Tuning, wrapping and scanning stay on that step's raster (multiples of the step: 531, 540 ... kHz in 9 kHz, 530, 540 ... in 10 kHz); the band limits are rounded inwards to it, and changing the step puts the VFO back on it.

Returning to the app restores the page and frequency it was left on.

## Keys

| Key | FM page | AM page |
|-----|---------|---------|
| `0`-`9` | VFO frequency (MHz) | VFO frequency (kHz) |
| `UP` / `DOWN` | tune, or scan direction while scanning | same |
| `STAR` | manual scan (toggle) | manual scan (toggle) |
| `MENU` | — | tune to a typed frequency that is still ambiguous |
| `BAND` (or long `BAND`) | — (FM band fixed) | cycle LW / MW / SW |
| `F + BAND` | switch to the AM page | switch to the FM page |
| `A/B` (or `F + 2`, long `2`) | BK1080 <-> Si4732 | cycle the step 1 / 5 / 9 / 10 kHz |
| `F + 1` (or long `1`) | — (FM band fixed) | cycle the band |
| `EXIT` / `F + 0` | cancel input, then quit | cancel input, then quit |

There is no `V/M` mode, no channel bank and no `F + STAR` auto scan.

AM direct frequency entry: type the kHz digits; it tunes as soon as the value is inside the current band and no further digit could keep it there, which on LW and MW is always the first in-band value (for example `999` on MW). On SW, `2300` to `2610` could still become `23000` to `26100`: type the fifth digit, or press `MENU` to tune to the four-digit value. Typing past the band restarts the entry. Without a Si4732 the AM page takes no key but `EXIT` / `F + 0`: no tuning, no scan.

## Architecture

A full single-page FM app already fills most of the 4 KiB overlay, so two pages cannot both sit in RAM at once. The app is therefore **paged**: a resident root plus four leaves copied on demand into an overlay window.

```
root (resident)        Si4732 bit-bang driver, the resume store,
                       the display primitives and the key loop / dispatch
leaf ui    (leaf0)     RDS poll + the whole screen (FM, AM, SI4732 ABSENT)
leaf keys  (leaf1)     key handling
leaf scan  (leaf2)     the non-blocking manual scan; at launch, the store load
leaf life  (leaf3)     page enter / leave: audio routing, Si4732 power, band,
                       A/B swap / AM step
```

One parameterised FM/AM engine (`broadcast_engine.h`) is shared by the leaves that need it; `--gc-sections` keeps only the functions each leaf actually calls. Leaves are linked `NOCROSSREFS`: a leaf may call the root and the API, never another leaf. Leaf `.data` / `.bss` live in the root region, so leaf state persists across swaps.

### Resume store

The last page, both frequencies, the FM receiver choice and the AM band/step live in one 16-byte `rec_log` record (`br_store_t`), kept in two 4 KiB sectors of the app's own log (`--log-sectors 2`, so a ring erase never drops the only copy; at launch the newest whole record is read). It is flushed on exit and when the AM band/step changes. There are no channel memories.

## Files

| File | Role |
|------|------|
| `broadcast_app.h` | shared types, the store layout, the root/leaf contract |
| `broadcast_engine.h` | the parameterised FM/AM engine (shared static helpers) |
| `broadcast_app.c` | the root: Si4732 driver, store, display primitives, key loop |
| `leaf_ui.c` | leaf0: RDS poll and drawing |
| `leaf_keys.c` | leaf1: key handling |
| `leaf_scan.c` | leaf2: manual scan, store load at launch |
| `leaf_life.c` | leaf3: page enter / leave / receiver swap |
| `gen_assets.py` | read-only assets (texts, band names, Si4732 scripts, RDS table) |
| `app.ld` | paged overlay link script (root + 4-leaf OVERLAY) |
| `build.sh` | self-contained build (window size, leaf order, pack flags) |

## Build

From the repository root, inside the `uvk1-uvk5v3` toolchain image:

```sh
./compile-app.sh broadcast
```

The output `broadcast.app` lands in `build/Apps/`.

---

Copyright 2026 Johan Denoyer (F4WAT) - https://github.com/jdenoy
Derived in part from Armel F4HWN's UV-K10 Broadcast FM app and overlay framework, and F4WAT's si4732test. Licensed under the Apache License, Version 2.0.
