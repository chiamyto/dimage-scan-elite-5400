# dimage-scan-elite-5400 (`dse5400`)

Native user-space USB 2.0 driver and scanning suite for the **Minolta DiMAGE Scan Elite 5400** (Mark I, Model `2890`, USB `0686:400e`, firmware `FS-V4`) on **macOS 14 (Sonoma)+** (Apple Silicon & Intel universal) and Linux (simulator & tests).

Forked and ported from [`vikramrojo/dimage-scan-dual-iv`](https://github.com/vikramrojo/dimage-scan-dual-iv), reimplemented from the PowerPC Mac OS driver (`DS116E`: `MFSBaseLib`, `MFSLib`, `MFSIFLib`, `MFSIOUsb`, `MFSButton Monitor`). Zero kernel extensions are installed, and firmware updates remain strictly opt-in and off by default.

> **Milestone 1 Status**: Driver core (`libdse5400.a`), CLI (`dse5400`), portable DSP/IR cleaning, AirScan/eSCL bridge (`dse5400 serve`), packaging, CI, and Unicorn differential verification harness are implemented. Milestone 2 (native SwiftUI `DiMAGE 5400.app`) begins after hardware validation of Milestone 1.

## Features (Milestone 1)

- **Native 5400 dpi scanning** (35 mm only: FH-M10 6-frame strip holder, FH-S10 4-slide holder), 675 dpi preview, 168 dpi index
- **Verified `FS-V4` protocol**: `12`-bit `SET WINDOW` (`d[26] = 0x0c`), `DoSetupV4` `2 × 3` shading calibration (`normal`, `double-clock`, `diffuser`), `SEND 0x91` dark config, `SEND 0x82` IR/multi-sample tables, `READ 0x60`/`0x70` 42-byte format blocks
- **Motorized Grain Dissolver**: `--gd auto|on|off` (default `auto` mirrors Minolta's coupling: ON with color IR scans)
- **4th-channel Infrared (IR) dust & scratch cleaning**: open-source tiled sub-pixel IR↔RGB registration + in-place healing (`--ir off|normal|strong`, silver-halide B&W auto-guard, `--no-silver-guard`), raw 4-ch RGBI export (`--rgbi`), sidecar IR/mask export (`--save-ir`, `--save-mask`), and offline `dse5400 clean-ir IN.tiff -o OUT.tiff`
- **Autofocus & manual focus keep**: `[-170, +170]` sweep, `±190` hardware clamp, backlash `+20`, GD focus shift `-5`, `--focus keep` (`-0x8000` / `d[62] |= 0x02`)
- **Negative processing**: Minolta AE + film curves (`MLTF5400n.icc`) by default for negative TIFFs, plus one-click Raw Linear DNG (`--format dng`, `MLTF5400p.icc` matrix)
- **Multi-sampling & HDR**: 2×/4×/8× multi-sampling (`ExtractMultiScanWithIR` 3-to-2 unpack + double-clock 1-line delay) and two-pass HDR DNG (`--hdr[=ev]`)
- **Quick Scan button**: `READ/SEND 0xA1` via `dse5400 watch-button` and `dse5400 serve --watch-button`
- **Safe coexistence & abort**: advisory `flock` lock (`usb.lock`) shared by CLI, `watch-button`, and `serve`; `SIGINT`/`SIGTERM` cleanly stops scanning, parks the carriage home, and releases `usb.lock`
- **AirScan / eSCL bridge**: `dse5400 serve` exposes the scanner to macOS Image Capture and Preview with temp-file streaming (safe RAM footprint at 5400 dpi)

## Build & Test

```sh
make clean && make && make test
```

On macOS 14+:

```sh
make pkg   # builds unsigned build/dse5400-<version>.pkg
make dmg   # wraps the .pkg in a .dmg
```

Differential testing against extracted `DS116E` PowerPC libraries (requires Python `unicorn`; binaries are never stored in git):

```sh
ORIGINAL_BASE=/path/to/MFSBaseLib \
ORIGINAL_MFS=/path/to/MFSLib \
DSE5400_FIRMWARE=/path/to/DS_Elite5400.BIN \
make difftest
```

## Staged Hardware Bring-Up (macOS)

Connect the Elite 5400 via USB 2.0, switch it on, and step through the probe stages in order:

```sh
dse5400 probe --stage 1 --log stage1.log          # read-only: INQUIRY, holder, cal fmt, light, button
dse5400 probe --stage 2 --log stage2.log          # prompts y/N: home + clamped focus nudge (+/-20 max)
dse5400 probe --stage 3 --log stage3.log          # lamp warm-up + DoSetupV4 + 6-bank summary
dse5400 probe --stage 4 --log stage4.log -o p.tiff # GD toggle + button + 675 dpi preview
dse5400 probe --stage 5 --log stage5.log --area 1000,1000,512,512 -o c.tiff --rgbi --save-mask m.tiff
```

Common scanning commands:

```sh
dse5400 preview -o preview.tiff
dse5400 scan --dpi 5400 --film posi --ir normal -o slide.tiff
dse5400 scan --dpi 5400 --film nega -o neg_minolta.tiff          # default: Minolta curves + MLTF5400n.icc
dse5400 scan --dpi 5400 --film nega --format dng -o neg_raw.dng  # raw linear DNG + MLTF5400p.icc matrix
dse5400 scan --dpi 5400 --film posi --rgbi -o slide_rgbi.tiff
dse5400 clean-ir slide_rgbi.tiff -o slide_clean.tiff --ir strong --save-mask mask.tiff
dse5400 watch-button --exec "dse5400 scan --dpi 5400 -o quick.tiff"
dse5400 serve --local --watch-button
```

Firmware updates are **disabled by default**. `--firmware-update` is strictly opt-in and never needed for normal scanning.

## Licensing & Provenance

- Project code is licensed under the [MIT License](LICENSE).
- `src/minolta_ae.c` and `src/minolta_lut.c` are derived from Konica Minolta's `MFSLib` and are excluded from MIT.
- `profiles/MLTF5400.icc`, `profiles/MLTF5400p.icc`, and `profiles/MLTF5400n.icc` are unmodified Konica Minolta profiles redistributed solely for colour tagging (see [`profiles/NOTICE`](profiles/NOTICE)).
- No firmware binary (`DS_Elite5400.BIN`) or DS116E installer/binary is included in this repository.
