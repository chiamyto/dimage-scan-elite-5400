# Minolta DiMAGE Scan Elite 5400 (`FS-V4`) USB Protocol

Reference specification for the **Minolta DiMAGE Scan Elite 5400 (Mark I, Model `2890`)**, derived from the PowerPC Mac OS driver (`DS116E`: `MFSBaseLib`, `MFSLib`, `MFSIFLib`, `MFSIOUsb`, `MFSButton Monitor`).

## 1. USB Identification & Framing (`MFSIOUsb`)

| Field | Value |
|---|---|
| Vendor / Product ID | `0x0686:0x400e` |
| `INQUIRY` Vendor / Product | `"MINOLTA "` / `"FS-V4           "` |
| `product_type` | `11` (`0x0b`, `"DS Elite5400"`) |
| Calibration mode (`cal_mode`) | `3` (4-channel RGBI shading) |
| Firmware magic / version offset | `"FS-V4"` / `match + 0x10` (DS116E: `"1.10"`, `57,165` B, `sum32` LE32 trailer) |

Every SCSI-style command on USB `0x400e` uses 3-phase bulk framing (`_MFSIOUsbExecCommand`):

1. **Command (bulk-OUT)**: 10-byte CDB, zero-padded.
2. **Data (optional)**: bulk-IN (`READ`) or bulk-OUT (`SEND`, `SET WINDOW`).
3. **Status (bulk-IN)**: 1 byte (`0` = GOOD, `2` = CHECK CONDITION, `8` = BUSY). Unlike `0x4004`, `0x400e` reads status from **bulk-IN**, not interrupt-IN.

## 2. Geometry, Resolutions & Focus (`CBaseMethod2890`)

- **35 mm only** (no APS): FH-M10 strip holder (6 frames), FH-S10 mounted slide holder (4 slides).
- **Native resolutions**: `5400`, `2700`, `1350`, `675`, `337`, `168` dpi.
  - Final: `5232 × 7800` @ `5400` dpi
  - Preview: `654 × 975` @ `675` dpi
  - Index: `163 × 243` @ `168` dpi
  - IR final allowed native steps: `5400` or `2700` dpi
- **Double-clock mode**: active when `xres > 1350 && !calibrating`.
- **Focus**: `focus_range = 340`, AF sweep `[-170, +170]`, hardware clamp `[-190, +190]` (`±0xbe`), backlash `+20`, Grain Dissolver focus shift `-5`, initial `last_focus = -150`, manual keep sentinel `-0x8000` (`sp_t[0x4f] = 1`, `d[62] |= 0x02`).
- **Exposure defaults (`GetAddDtg` / `GetControllableExpGain`)**: `{3.04, 2.98, 2.5}`, controllable gain `3.03`, `GetGainCode = {0x19, 0x19, 0x19}`.

## 3. Opcodes & Data Type Codes

| Command | DTC / Params | Size / Semantics |
|---|---|---|
| `TEST UNIT READY` | `0x00` | Poll readiness |
| `REQUEST SENSE` | `0x03` | 22 B (`ASC 0x80`: `1→0x67, 2→0x68, 3→0x69, 5→0xd1, 6→0xd2`; `ASC 0x81`: `0..8→200..208`) |
| `INQUIRY` | `0x12` | 96 B (`"MINOLTA FS-V4"`) |
| `RESERVE` / `RELEASE` | `0x16` / `0x17` | Exclusive reservation |
| `SCAN` | `0x1b` | Start scan |
| `SET WINDOW` | `0x24` | 8 B header + descriptor (`xfer = 0x48` ext/no-MS, `0x49` ext/MS; always `+2`) |
| `OBJECT POSITION` | `0x31` | Carrier ops (`2` = home/feed) |
| `READ` | `0x00` | Image bulk stream |
| `READ` | `0x60` / `0x70` | **42 B (`0x2a`)** calibration format / raw info (9 LE16 words at `+0x15..+0x25`, byte `+0x27`) |
| `READ` | `0x61` / `0x62` / `0x66` | Gray / white color / dark shading (`2×` lines for `cal_mode == 2 \| 3`) |
| `READ` | `0x69` | 128 B NVM (`nvm[0x14]`) |
| `READ` / `SEND` | `0x6c` | Acceleration table |
| `SEND` | `0x81` | 512 B gamma table per channel |
| `SEND` | `0x82` | Shading tables (qual `0..2` white RGB, `3..5` dark RGB) |
| `READ` / `SEND` | `0x87` | 8 B film holder query / frame select |
| `SEND` | `0x88` | 8 B focus control (clamped `[-190, +190]`, `force` flag) |
| `READ` / `SEND` | `0x90` | Firmware status (34 B) / download (`"FS-V4"`, opt-in only) |
| `SEND` | `0x91` | **8 B dark calib cfg**: `{0x19, 0x19, 0x19, 0, 0, 0, 0, 0}` |
| `SEND` | `0x92` | 8 B reset to initial state |
| `READ` | `0xa0` | 1 B lamp status |
| `READ` / `SEND` | `0xa1` | 8 B Quick Scan button latch (`buf[0] == 1`) / clear (`{1,0,0,0,0,0,0,0}`) |

## 4. `SET WINDOW` Descriptor Key Bytes (`SetScanParameterEx` V4)

Parameter block `sp_t` is `0x63` bytes (`0x4c`: diffuser bits `1 << (type + 1)`, `0x4d`: `exp_ir`, `0x4e`: `diffuser_on`, `0x4f`: `manual_focus_keep`, `0x50`: `subx_half`).

- `w[6..7]`: `0x003e` (extended) or `0x0033` (base)
- `xfer`: `0x3b + (ext ? 0x0b : 0) + (ms ? 1 : 0) + 2` (`0x48` ext/no-MS, `0x49` ext/MS)
- `d[26]`: bits per channel = **`0x0c` (12)** for both 48-bit RGB (`0x30`) and 16-bit gray (`0x10`); `0x08` for 24-bit RGB (`0x18`)
- `d[50]`: `exp_ir` (default `0x64` = 100%)
- `d[51..56]`: BE16 `exp_r`, `exp_g`, `exp_b`
- `d[57]`: bit `0x01` IR (`SPF_IR`), bit `0x02` MS, bit `0x04` multi-scan, bit `0x10` cleared when `SPF_IR` set, bit `0x40` `index_not_last`, bit `0x80` force focus
- `d[62]`: Grain Dissolver `0x01 | (sp_t[0x4c] & 0xfc)` when `diffuser_on` (e.g., `0x05` in `DoSetupV4`), plus `|= 0x02` when `manual_focus_keep`

`SetScanParameterV4` skips `SEND 0x82` when `SPF_IR` (`0x0001`) is set.

## 5. `DoSetupV4` Calibration & Shading Banks

`DoSetupV4` performs a `2 × 3` sweep: dark (`READ 0x66`) then white (`READ 0x62`), each across:
1. `double_clock = 1, diffuser = 0` (`2700` dpi, `2616` px) → `{dark,white}AvgofDoubleClock.bin`
2. `double_clock = 0, diffuser = 1` (`5400` dpi, `5232` px, `d[62] = 0x05`) → `{dark,white}AvgofDiffuser.bin`
3. `double_clock = 0, diffuser = 0` (`5400` dpi, `5232` px) → `{dark,white}AvgofNormal.bin`

Each bank is `4 × 5400 × 2 = 43,200` (`0xa8c0`) bytes. `DarkSmoothProcess` runs over **4 channels**, window **`1200`**, threshold **`55`**.

### `SEND 0x82` Wire Packing (LE16, per channel `n` pixels)

| `ir_mode` | `multi_sample` | Bytes/ch | Qual `3`/`0` (R) | Qual `4`/`1` (G) | Qual `5`/`2` (B) |
|---|---|---|---|---|---|
| `0` | `0` | `2n` | `[R]` | `[G]` | `[B]` |
| `0` | `2` | `4n` | `[R, R]` | `[G, G]` | `[B, B]` |
| `0` | `4`/`8` | `8n` | `[R, R, R, R]` | `[G, G, G, G]` | `[B, B, B, B]` |
| `1` | `0` | `4n` | `[IR, R]` | `[0, G]` | `[0, B]` |
| `1` | `2` | `6n` | `[IR, R, R]` | `[IR, G, G]` | `[IR, B, B]` |
| `1` | `4`/`8` | `12n` | `[IR, R, R, IR, R, R]` | `[IR, G, G, IR, G, G]` | `[IR, B, B, IR, B, B]` |

## 6. IR & Multi-Sample Unpacking

- `ir_mode == 1, multisample == 0`: wire delivers `2 × scan_line_bytes` (`[IR, RGB]`).
- `ir_mode == 1, multisample == 1`: wire delivers `3 × scan_line_bytes` (`[IR, RGB1, RGB2]`).
  - `ExtractMultiScanWithIR` outputs `2 × scan_line_bytes`: `Half0 = IR`, `Half1 = (RGB1 + RGB2) / 2`.
  - For RGBI, `MultiSampleScan` shifts `count >>= 1` (hardware averages 2× per sub-line block) and `raw_remaining`/`out_remaining` halve.
- `DoExtractRGBData` interleaves `[R, G, B, IR]` (`41,856 B` per 5232 px 16-bit line).
- **Double-clock 1-line shift**: when `double_clock != 0` (`xres > 1350 && !calibrating`), `IR[y]` pairs with `RGB[y - 1]` (using saved `prev_rgb` across chunk boundaries, and `RGB[0]` for line 0 of the first chunk).
- Read chunks are sized to hold at least 1 full wire line (`>= 94,176 B` for 5400 dpi 16-bit RGBI+MS).

## 7. Verified `DS116E` `MFSBaseLib` Quirks (0-byte Unicorn Diff Parity)

All 345 scanner commands and 74 image reads in `tests/diff/scenario.txt` match `DS116E` `MFSBaseLib` byte-for-byte. Notable quirks confirmed from disassembly:

- **`sp_t` field layout (`0x44`/`0x48`)**: `nonstd_dark` is at `sp_t + 0x44` (`0x135c4c`) and `index_last` is at `sp_t + 0x48` (`0x134684`).
- **`DoSetupV4` dark phase & target**: `cal_dark_shading` overrides dark target to `0x10` when `cal_mode == 3` (`0x11dc98..0x11dcc4`), and `cal_dark_shading` + `cal_dark_smooth` execute in `pass == 0` so `pass == 1` subtracts the smoothed dark from white (`0x133208..0x1332a0`). No extra `TEST UNIT READY` is sent between `READ 0x60` and `READ 0x66`/`0x62`.
- **`SetScanParameterV4` focus skip**: `SEND 0x88` (`SetOpticalControl`) is skipped when `calibrating`, `manual_focus_keep`, **or** `focus_mode` is non-zero (`0x1343a4..0x134400`).
- **73-byte `SET WINDOW` trailing byte**: `MFSBaseLib` copies only `0x40` bytes into `w + 8` (`w[8..71]`), leaving `w[72]` as an uninitialized PPC stack byte (`0x1357f0`). `libdse5400` keeps `w[72] = 0x00`; `tests/diff/ppc_runner.py` masks that stack byte during comparison.
- **`InitializeScanner`**: calls `DoPaperFeed` (`OBJECT POSITION 2`) when `do_initialize_scanner` returns `1` (`0x122830`).
- **`AllocatePackBuf` cap**: `0x10000` normally, `0xa000` when `flag4000` is set (`0x122254`/`0x122270`).
- **Firmware download version check**: strictly newer only (`img[v + 3] > q[35]`, `0x128ea8` `bgt`); equal version (`1.10 == 1.10`) skips `SEND 0x90`.
- **Temp scan parameter dimensions**: `p->length = p->lines; p->width = p->pixels` (`0x131c10..0x131c1c`).
- **`MFSLib` AE & LUT kernel parity**: `tests/diff/ae_diff.py` passes **120/120** and `tests/diff/lut_diff.py` passes **920/920** bit-for-bit against DS116E `MFSLib`. Scan Dual IV (`product_type = 0x0c`) postdates DS116E and is excluded from the DS116E `ae_window_for` / `nega_fixed_gain` / `nega_transmission` switches (DS116E leaves film gamma uninitialized for `0x0c`).

