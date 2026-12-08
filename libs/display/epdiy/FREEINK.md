# FreeInk fork notes (branch `esp32s31`)

This branch is [EPDiy](https://github.com/vroland/epdiy) 2.1.3 with the
ESP32-S31 / ESP-IDF 6.1 port that the Metalio E-Ink4-Plus vendor made in
[CloudZao/Metalio-E-INK4-Plus](https://github.com/CloudZao/Metalio-E-INK4-Plus)
(commit `690a023c66862af103a3187464373ee7c5efcd14`,
`main/boards/metalio-e-ink4-plus/display/`). The vendor repository has an MIT
license at its root; this fork carries the EPDiy library's [LGPL v3](LICENSE).
The vendor's panel waveform tables are MIT (see below).

## Changes against upstream 2.1.3

- Render core, LCD driver, high-level API and board core from the vendor port.
- `src/output_common/riscv_ve.c`: C versions of the Xtensa vector routines in
  `diff.S` / `lut.S`, from the vendor port without its self-test.
- `src/output_lcd/lcd_driver.c`: the S31 LCD low-level calls take LCD group 0,
  as the ESP-IDF 6.1 snapshot in pioarduino's Arduino 4.0 expects.
- `src/output_common/lut.c`: an S31 pixel-pair lookup, used when EPDiy is
  initialized with `EPD_LUT_64K`. The 1K lookup needs about 37 us per
  1216-pixel row on the S31, more than the 34 us each of the two line producers
  has, so the LCD stream underran. The 64K table is expanded from the 1K table
  each phase and keeps its bit order.
- `src/render.c`: line queues of 104 rows per producer instead of the vendor's
  128, which frees about 14.6 KB of internal RAM. The 192-row prefill needs 96.
- `src/displays.c`: only the `E0470A14_AF` panel, so the built-in waveform
  tables are not linked.
- `src/waveforms/my_*`: the vendor's E0470A14-AF waveforms. `my_gray8_*.h` are
  Apache-2.0 (`src/waveforms/LICENSE.gray8`).
- `src/font.c`: `uncompress` renamed to `epd_uncompress` to avoid the zlib
  symbol.
- `library.json`: the upstream board files and the I2S output are left out of
  the build.

## Metalio Plus waveforms

[WAVEFORM-SOURCES.tsv](WAVEFORM-SOURCES.tsv) compares every file under
`waveforms/`, plus `builtin_waveforms.c` and `displays.c`. Paths are relative
both to the vendor's `main/boards/metalio-e-ink4-plus/display/` at the commit
above and to the SDK's `libs/display/epdiy/src/` at
`435aab78556a61a0d24670a4ef1bd00417cc749a`. The columns are SHA-256 of the
committed file bytes, **not** Git object IDs or Windows checkout hashes.
To reproduce a cell in a POSIX shell, use
`git -C "$repo" cat-file blob "$commit:$prefix/$path" | sha256sum`.

- **8-gray tables.** `my_gray8_gc16.h` and `my_gray8_gl16.h` match the vendor
  copies. Each header says `SPDX-License-Identifier: Apache-2.0` and names
  `wegooo-cell/read-pico-reader:components/e0470_epaper_waveform/waveforms/`
  (`gray8_gc16.h` and `gray8_gl16.h`, respectively). That is the attribution
  in the headers, not a separately verified revision of that project. Retain
  those comments and the matching [mindreset notice](src/waveforms/LICENSE.gray8).
  It is a short Apache notice, not the full license; the [full text](licenses/Apache-2.0.txt)
  is copied from `components/esp-ml307/LICENSE` at the same vendor commit as
  license text only, not as evidence of rights in unrelated files.
- **Panel-specific DU, GC and GL tables.** `my_waveform_du.h`, `my_waveform_gc.h`
  and `my_waveform_gl.h` match byte for byte. Their comments identify EPD
  Waveform Engineering Studio V2 and `TB8_24_DU`, `TB8_24_GC16` and `TB8_24_GL16`.
  They carry no file-specific license; they are covered by the
  [vendor's MIT License](licenses/Metalio-MIT.txt) (Shenzhen Xinzhi Future
  Technology Co., Ltd. and Project Contributors, 2025). Redistribution as source,
  modification and embedding in firmware under MIT was confirmed for this project
  by the vendor's co-developer in December 2026. Keep `licenses/Metalio-MIT.txt`
  with them. The gray8 tables keep their own Apache-2.0 notice (above).
- **Selection and integration.** The SDK's `displays.c` selects only `E0470A14_AF`
  with `MY_WAVEFORM`. `my_waveform.c` and `.h` differ from the vendor's: the SDK
  adds GC endpoint adjustments and a black-settle waveform/accessor. The trim
  implementation differs as noted below; `my_waveform_trim.h` matches. The
  built-in table collection is distinct from this panel's selected profile:
  `builtin_waveforms.c` and eight of the nine `epdiy_*.h` match; `epdiy_ED047TC2.h`
  does not. The full SDK source distributes even tables not selected by the board.

## Distribution

Keep the library's [LGPL v3](LICENSE) and [GPL v3](licenses/GPL-3.0.txt) texts
with its notices. For a statically linked firmware image, identify EPDiy and
its changes, and arrange the corresponding source and application materials
needed to relink with a modified library (and installation information where
required); see LGPL v3 section 4. A source hash or a pointer to an unmodified
upstream alone is not a relinking package. Check the actual source archive and
firmware delivery separately; this comparison is not distribution clearance.

## BoBoOS changes

- `src/waveforms/my_waveform_trim.c`: the 17 KB `seqs` working table is allocated on the PSRAM heap for the duration of `my_waveform_trim()` instead of static internal `.bss`.

