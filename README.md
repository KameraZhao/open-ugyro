# Open uGyro v2 (`UGYRO-2`)

**Open, self-describing ultrasonic IMU telemetry carried inside standard 48 kHz LPCM audio channels.**

**English** | [简体中文](README.zh-CN.md)

[![CI](https://github.com/KameraZhao/open-ugyro/actions/workflows/ci.yml/badge.svg)](https://github.com/KameraZhao/open-ugyro/actions/workflows/ci.yml)
[![License: MITNC-1.0](https://img.shields.io/badge/license-MITNC--1.0-blue.svg)](LICENSE)

External HDMI/SDI recorders (Atomos Ninja V/Shogun, Blackmagic Video Assist) and legacy cameras do not record proprietary IMU metadata tracks into `.MOV`/`.MP4` files, yet virtually all of them record frame-locked uncompressed **48 kHz LPCM audio**.

**Open uGyro v2** modulates high-rate 3-axis gyroscope telemetry (plus a 32-byte self-describing device descriptor) into the inaudible **20–23 kHz** ultrasonic band at **-68.9 dBFS RMS** using raised-cosine-windowed 4-subcarrier CP-OFDM QPSK.

## Key Features

- **Completely self-describing (`UG2` 32B descriptor)**: Carries device model, sample rate, LSB/(deg/s) scale, 3-char Gyroflow orientation, rolling shutter readout time, and static A/V offset — zero hardcoded camera tables.
- **Audio-safe & inaudible**: 20–23 kHz band at `-68.9 dBFS` RMS (`<16 kHz` audible leakage `-97.7 dBFS`), paired with a continuous 31-tap 14 kHz Kaiser brickwall LPF (`-75..-96 dB` across 20–23 kHz, `-1.72 dB` Gibbs headroom) and `±32700` digital peak headroom clamp so live scratch audio survives cleanly while 20–23 kHz remains exclusively reserved for gyro telemetry even under `0 dBFS` clipping or strong ultrasonic interference.
- **Stereo (`0xA7`) & Mono (`0xA9`)**:
  - **Stereo `0xA7`**: Up to 6 samples/page (~250 Hz 3-axis gyro) across L+R.
  - **Mono `0xA9`**: 1 sample/page (`46.875 Hz`) on a single channel — leave the other channel for LTC timecode or scratch mic on a 3.5 mm TRS cable.
- **Zero-copy, bounded-memory streaming parser**: Probes only the first ~3 seconds of 48 kHz PCM audio before rejecting non-uGyro files in milliseconds (`< 4 MiB` RAM), then streams full recordings in 256-page blocks with cancellation & progress callbacks.
- **Zero external dependencies**: Both the Rust decoder crate and the C99 single-header embedded transmitter (`open_ugyro_tx.h`, pure integer, no `<math.h>` / no FPU required) build standalone.

---

## Repository Layout

```text
open-ugyro/
├── SPEC.md                    # Open uGyro v2 (UGYRO-2) Stable v2.0 protocol specification
├── Cargo.toml                 # Zero-dependency Rust library & CLI crate
├── src/
│   ├── lib.rs                 # Library entry point
│   ├── ugyro.rs               # Two-phase streaming MOV/MP4/WAV decoder + reference encoder + unit tests
│   └── main.rs                # CLI: inspect telemetry, export Gyroflow .gcsv, or print JSON summary
├── include/
│   └── open_ugyro_tx.h        # Single-header pure-integer C99 transmitter (ESP32 / RP2040 / STM32)
├── examples/
│   ├── c_tx_wav_demo.c        # Host C99 WAV generator for C <-> Rust interop verification
│   └── esp32_i2s_sketch.c     # ESP32 / RP2040 I2S DMA real-time integration skeleton
└── LICENSE                    # MIT + NO CLAUDE License (MITNC-1.0)
```

---

## Usage

### 1. CLI — Decode `.MOV` / `.MP4` / `.WAV` and Export Gyroflow `.gcsv`

Build the release CLI (requires Rust 1.70+, zero crates downloaded):

```bash
cargo build --release
```

Inspect a recording (QuickTime `.MOV`, `.MP4` with `sowt`/`twos`/`in24`/`fl32`/`lpcm`, or `.WAV`):

```bash
./target/release/open-ugyro clip.MOV
```

Export a Gyroflow-ready `.gcsv` file (automatically populates `id`, `orientation`, `gscale`, and `frame_readout_time` from the embedded `UG2` descriptor):

```bash
./target/release/open-ugyro clip.MOV --gcsv clip.gcsv
```

Optional flags:
- `--offset-ms <MS>`: Add an extra timestamp offset in milliseconds on top of the descriptor's `av_offset`.
- `--json`: Output a single-line JSON summary for scripts / CI pipelines.

Then drag `clip.MOV` and `clip.gcsv` into **Gyroflow** (or load the `.gcsv` under *Motion data*).

---

### 2. Rust Library — Embedding in Gyroflow (`telemetry-parser`) or Other Tools

Add `open-ugyro` (or vendor `src/ugyro.rs` directly — it has zero dependencies):

```rust
use open_ugyro::ugyro;
use std::fs::File;
use std::sync::atomic::AtomicBool;

let mut file = File::open("clip.MOV")?;
let size = file.metadata()?.len();
let cancel = AtomicBool::new(false);

let res = ugyro::decode_auto_stream_with_progress(
    &mut file,
    size,
    &cancel,
    |progress| {
        // progress in 0.0..=1.0
        let _ = progress;
    },
)?;

println!(
    "model={} orient={} rate={}Hz samples={}",
    res.descriptor.model,
    res.descriptor.orientation,
    res.descriptor.imu_rate_hz,
    res.samples.len()
);
```

Supported containers & audio formats (strictly verified to `48,000 Hz ± 1 Hz`):
- **QuickTime / MP4**: `sowt` (16-bit LE), `twos` (16-bit BE), `in24` (respects `wave/enda` endianness), `fl32`, QuickTime SoundDescription v2 `lpcm` (16/24-bit signed, 32-bit float, BE/LE, interleaved or planar), plus multi-track mono `soun` pairing.
- **RIFF / WAVE (`.wav`)**: 16-bit PCM, 24-bit PCM, 32-bit IEEE float, and `WAVE_FORMAT_EXTENSIBLE`.

---

### 3. C99 Single-Header Transmitter — ESP32 / RP2040 / STM32 / Camera Firmware

Copy [`include/open_ugyro_tx.h`](include/open_ugyro_tx.h) into your firmware project. It uses **pure integer C99** (no `<math.h>`, no FPU, 4 KiB LUT RAM) and runs cleanly inside an I2S DMA interrupt or RTOS audio task:

```c
#define OPEN_UGYRO_TX_IMPLEMENTATION
#include "open_ugyro_tx.h"

static ugyro_tx_t g_tx;
static int16_t g_page_lr[UGYRO_PAGE_N * 2]; // 1024 stereo frames @ 48 kHz (21.333 ms)

void setup(void) {
    // 200 Hz IMU, +/-500 dps (65.5 LSB/dps -> scale_q4 = 1048), orientation "YXz", readout 15.0 ms
    ugyro_tx_init(
        &g_tx,
        UGYRO_DEFAULT_AMP16, // 8 for digital I2S/HDMI; tune (e.g. 64..256) for analog 3.5mm mic input
        "ESP32-HotShoe",
        200,                 // imu_rate_hz
        1,                   // tick_stride
        0,                   // flags (0 = Stereo 0xA7; UGYRO_FLAG_MONO for Mono 0xA9)
        1048,                // scale_q4 = round(LSB_per_dps * 16)
        "YXz",               // Gyroflow orientation
        0,                   // readout_dir (0 = top-to-bottom)
        1500,                // readout_10us (15.00 ms)
        0                    // av_offset_100us
    );
}

void on_i2s_page(const ugyro_sample_i16_t *samples, uint8_t n_samp, uint16_t first_imu_seq) {
    uint8_t pkt[26];
    ugyro_tx_pack_stereo(&g_tx, first_imu_seq, samples, n_samp, pkt);

    // apply_lpf = 1 mixes into live mic audio safely; apply_lpf = 0 writes pure ultrasonic telemetry
    ugyro_tx_modulate_stereo_i16(&g_tx, pkt, g_page_lr, /*apply_lpf=*/0);
    // Feed g_page_lr to 48 kHz 16-bit stereo I2S DAC (e.g. PCM5102A / ES8388)
}
```

For **Mono `0xA9`** on a 3.5 mm TRS splitter (Left = scratch mic / LTC, Right = IMU telemetry):
- Initialize with `extra_flags = UGYRO_FLAG_MONO`, `imu_rate_hz = 47`.
- Pack with `ugyro_tx_pack_mono(&g_tx, imu_seq, sample, pkt13)`.
- Modulate only the Right channel with `ugyro_tx_modulate_mono_i16(&g_tx, pkt13, g_page_lr, /*stride=*/2, /*ch_offset=*/1, /*apply_lpf=*/1)`.

See [`examples/esp32_i2s_sketch.c`](examples/esp32_i2s_sketch.c) for a full MCU I2S DMA skeleton.

---

### 4. Verify & Run Cross-Language Tests (C99 TX → Rust RX)

Run the Rust unit test suite:

```bash
cargo test --release
```

Build and run the C99 WAV generator (note: zero `-lm` required) and decode its output with the Rust CLI:

```bash
cc -O2 -std=c99 -Wall -Wextra -Werror -Iinclude examples/c_tx_wav_demo.c -o /tmp/c_tx_wav_demo

# Stereo 0xA7 end-to-end test
/tmp/c_tx_wav_demo stereo /tmp/ugyro_stereo.wav
./target/release/open-ugyro /tmp/ugyro_stereo.wav --gcsv /tmp/ugyro_stereo.gcsv --json

# Mono 0xA9 (Right channel, untouched Left audio) end-to-end test
/tmp/c_tx_wav_demo mono /tmp/ugyro_mono.wav
./target/release/open-ugyro /tmp/ugyro_mono.wav --gcsv /tmp/ugyro_mono.gcsv --json
```

---

## AI-Assisted Deployment & Integration Prompts

Because `open-ugyro` is self-contained with zero external dependencies, AI coding assistants (Codex, Cursor, etc.) can deploy or integrate it directly. Copy and customize one of the prompts below (Chinese prompt templates are available in [`README.zh-CN.md`](README.zh-CN.md)):

- **Local CLI & Batch `.gcsv` Exporter**:
  > Clone `https://github.com/KameraZhao/open-ugyro`, run `cargo test --release` and `cargo build --release`, install `open-ugyro` into my PATH, and write a batch script that scans a directory of `.MOV`/`.MP4`/`.WAV` clips and generates matching Gyroflow `.gcsv` sidecars while silently skipping non-uGyro files.
- **ESP32 / RP2040 / STM32 Hot-Shoe IMU Transmitter**:
  > Read `SPEC.md`, `include/open_ugyro_tx.h`, and `examples/esp32_i2s_sketch.c`. Build a `[ESP-IDF / PlatformIO / Pico SDK]` firmware for `[MCU]` + `[IMU]` + `[I2S DAC]` transmitting Open uGyro v2 `[Stereo 0xA7 @ 200 Hz / Mono 0xA9 on Right channel]`. Reuse `include/open_ugyro_tx.h` verbatim (do not reimplement OFDM/CRC), and verify a recorded 48 kHz `.wav` achieves 100% CRC-16 pass rate with `./target/release/open-ugyro`.
- **Integrate into Gyroflow (`telemetry-parser`) or Custom Pipeline**:
  > Read `SPEC.md` and `src/ugyro.rs`. Integrate `open-ugyro` into `[target repo]`, preserving the two-phase ~3s streaming probe (< 4 MiB RAM on non-uGyro files), strict 48 kHz sample-rate validation, `cancel_flag`, and `progress_cb`, mapping `UGyroDescriptor` fields (`model`, `orientation`, `readout_ms`, `av_offset_s`) into the target telemetry schema.

---

## Specification

See [`SPEC.md`](SPEC.md) for the complete physical layer, packet layouts (`0xA7` Stereo, `0xA9` Mono, legacy `0xA6`), 32-byte `UG2` descriptor format, CRC polynomials, and linear-regression clock lock algorithm.

## License

Licensed under the [MIT + NO CLAUDE License (MITNC-1.0)](LICENSE) (`SPDX-License-Identifier: LicenseRef-MITNC-1.0`).

## Contact

For specification feedback, hardware integrations, or test clips: [Kamera@rollkamera.com](mailto:Kamera@rollkamera.com) or open a GitHub issue.
