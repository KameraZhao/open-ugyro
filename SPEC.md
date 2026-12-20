# Open uGyro v2 (`UGYRO-2`) — Open Audio-Channel IMU Telemetry Specification

**Status**: Stable v2.0 (Backwards-compatible with legacy `0xA6` streams)  
**License**: MIT + NO CLAUDE License (MITNC-1.0) (`LicenseRef-MITNC-1.0`)  
**Target Consumers**: Gyroflow (`AdrianEddy/telemetry-parser`), NLE stabilization plugins, external HDMI/SDI recorders (Atomos / Blackmagic), camera firmware, and DIY hot-shoe IMU transmitters (ESP32 / RP2040 / STM32).

---

## 1. Motivation

External HDMI/SDI recorders (e.g., Atomos Ninja V/Shogun, Blackmagic Video Assist) and legacy cameras do not write proprietary IMU metadata tracks (such as Sony `rtmd`) into recorded `.MOV`/`.MP4` files. However, virtually every camera and recorder passes uncompressed **48 kHz LPCM stereo/mono audio** frame-locked to video.

**Open uGyro v2** defines a self-describing, inaudible ultrasonic digital telemetry modulation carried inside standard 48 kHz PCM audio channels:

- **Completely self-describing**: Carries camera/device model, IMU sample rate, exact scale factor, 3-axis orientation, rolling-shutter readout time, and A/V latency offset in a 32-byte rotating sideband descriptor — zero hardcoded device tables required in decoders.
- **Ultra-quiet & audio-safe**: 4-subcarrier raised-cosine-windowed CP-OFDM QPSK placed strictly in the **20–23 kHz** ultrasonic band at **-68.9 dBFS RMS** (`amp16 = 8`, `<16 kHz` audible leakage `-97.7 dBFS`), preceded by a continuous **31-tap 14 kHz Kaiser brickwall LPF** (`-75..-96 dB` stopband across 20–23 kHz, `-1.72 dB` Gibbs headroom) plus `±32700` digital peak clamping so 20–23 kHz stays exclusively reserved for gyro telemetry even under `0 dBFS` clipping or strong ultrasonic ambient noise. Decoders remain 100% compatible with legacy 5-tap LPF and `-54.2 dBFS` rectangular-window transmitters.
- **Sub-millisecond drift-free clock lock**: Monotonic hardware IMU sequence numbers are locked via linear regression to the exact 48 kHz audio sample position (< 1 ms residual over multi-hour takes).
- **Zero-copy fast parsing**: Readers seek only audio chunks (`stco`/`co64`) and skip multi-gigabyte video `mdat` payloads completely.

---

## 2. Physical Layer (48 kHz LPCM)

| Parameter | Value | Notes |
| :--- | :--- | :--- |
| Audio Sample Rate | `48,000 Hz` | Decoders MUST verify sample rate == `48,000 Hz` (±1 Hz). Supports MOV/MP4 `sowt`, `twos`, `in24` (with `enda` endianness), `fl32`, QuickTime v2 `lpcm`, and `.wav` (16/24-bit PCM or 32-bit float) |
| Modulation | 4-subcarrier CP-OFDM QPSK | Subcarriers at bins `k = 20, 21, 22, 23` (`20, 21, 22, 23 kHz`) |
| FFT Length (`FFT_N`) | `48` samples | `1.000 ms` active symbol (`1000 Hz` subcarrier spacing) |
| Cyclic Prefix (`CP_N`) | `16` samples | `0.333 ms` guard interval |
| Symbol Length (`SYM_N`) | `64` samples | `1.333 ms` per OFDM symbol, carries **1 byte** (4 bins × 2 bits) |
| Page Length (`PAGE_N`) | `1024` samples (`16` symbols) | `21.333 ms` per page (`46.875 pages/sec`) |
| Nominal Level | `-68.9 dBFS` RMS | Peak ≈ `31 / 32768` (`-60.5 dBFS`), 8-sample symmetric raised-cosine edge taper (`<16 kHz` leakage `-97.7 dBFS`) |
| TX Anti-Interference | 31-tap 14 kHz Kaiser brickwall LPF + peak clamp | `fc=14 kHz`, `β=7.0`, `gain=0.82` (`-1.72 dB` Gibbs headroom); `0..10 kHz` `0.0 dB`, `12 kHz` `-0.57 dB`, `20..23 kHz` `-75..-96 dB`; clamps filtered audio to `±32700` before adding OFDM (backward-compatible with legacy 5-tap halfband LPF) |

### 2.1 Bit-to-Subcarrier Mapping (1 byte per 64-sample symbol)

For each byte `b` (`0x00..0xFF`) and subcarrier index `i ∈ {0, 1, 2, 3}` (bin `k = 20 + i`):
- In-phase bit `I_i = +1` if `(b >> (2*i)) & 1 == 1`, else `-1`
- Quadrature bit `Q_i = +1` if `(b >> (2*i + 1)) & 1 == 1`, else `-1`
- Time-domain waveform for `n ∈ [0..63]` (with circular CP shift `m = (n + FFT_N - CP_N) mod FFT_N = (n + 32) mod 48`):

```text
s(n) = w(n) * A * sum_{i=0..3} [ I_i * cos(2*pi*(20+i)*m/48) + Q_i * sin(2*pi*(20+i)*m/48) ]
```

where `A = 8 * sqrt(2)/2 ≈ 5.657` LSB in signed 16-bit PCM (`A ≈ 1.726e-4` normalized float), and `w(n)` is an 8-sample symmetric raised-cosine taper on `n ∈ [0..7]` and `n ∈ [56..63]` (`w(n) = 1.0` across the entire `n ∈ [8..55]` receiver FFT window):

```text
w(t) = w(63 - t) = 0.5 * (1 - cos(pi * (t + 0.5) / 8)),  t ∈ [0..7]
```

This produces `-68.9 dBFS` RMS in 20–23 kHz while keeping `<16 kHz` audible-band sidelobes at `-97.7 dBFS` (near the 16-bit quantization floor) and eliminating speaker IMD2 buzz. Receivers using the `[8..55]` DFT window remain 100% compatible with both windowed `-68.9 dBFS` and legacy unwindowed `-54.2 dBFS` streams.

### 2.2 Page Layout (`1024` samples = `16` symbols)

- **`sym 0..1`** (samples `0..127`): Unmodulated guard / DMA prefetch margin.
- **`sym 2`** (samples `128..191`): Constant phase-reference pilot symbol:
  - **Stereo Mode (`0xA7` / `0xA6`)**: Left = `0xFF`, Right = `0xAA`.
  - **Mono Mode (`0xA9`)**: Single channel = `0xF5`.
- **`sym 3..15`** (samples `192..1023`): 13 payload symbols per channel:
  - **Stereo Mode**: 13 bytes on Left (`pkt[0..12]`) + 13 bytes on Right (`pkt[13..25]`) = **26 bytes/page** (`9,750 bps` gross).
  - **Mono Mode**: 13 bytes on a single channel (`pkt[0..12]`, `4,875 bps` gross — allows pairing LTC timecode or scratch mic on the other stereo channel).

---

## 3. Packet Formats

### 3.1 Stereo Self-Describing Packet (`magic = 0xA7`, 26 bytes)

| Offset | Size | Type | Field | Description |
| :---: | :---: | :--- | :--- | :--- |
| `0` | 1 | `u8` | `magic` | `0xA7` (Open uGyro v2 Stereo) |
| `1` | 1 | `u8` | `pg_seq` | Rolling page counter (`0..255`). Low 5 bits `pg_seq & 0x1F` index the 32-byte descriptor ring |
| `2` | 1 | `u8` | `pack_meta` | `shift = (b >> 4) & 0x07` (`0..7`); `n_samp = b & 0x0F` (`1..6`) |
| `3..4` | 2 | `u16 LE` | `imu_seq` | Monotonic 16-bit hardware IMU tick counter of sample `0` (wraps modulo `65536`) |
| `5..10` | 6 | `i16 LE × 3` | `anchor` | Sample `0` angular velocity `(gx, gy, gz)` in `scale_q4 / 16` LSB per `deg/s` |
| `11..22` | 12 | `bitstream` | `deltas` | Up to 5 subsequent samples × 3 axes × 6-bit two's-complement signed delta (`-31..+31`, LSB-first packed). Sample `i`: `v[i] = v[i-1] + (delta << shift)` |
| `23` | 1 | `u8` | `meta_byte` | Rotating sideband descriptor byte `desc[pg_seq & 0x1F]` (full 32 B descriptor repeats every `0.683 s`) |
| `24..25` | 2 | `u16 LE` | `crc16` | CRC-16/CCITT (poly `0x1021`, init `0xFFFF`, no reflection/xorout) over `pkt[0..23]` |

### 3.2 Legacy v1.1 Compatibility (`magic = 0xA6`, 26 bytes)

Identical framing to `0xA7` with `pkt[23] = 0x00` and fixed legacy parameters:
- `anchor` / `deltas` axis order: `(yaw, pitch, roll)` mapped to Gyroflow `XYZ = (-yaw, -pitch, +roll)` (matching `0xA7` payload `(pitch, roll, yaw)` + `orientation = "zxY"`).
- `imu_rate_hz = 250`, `tick_stride = 2` (500 Hz HW counter), `scale = 128.0 LSB/(deg/s)`, `model = "Panasonic DC-S1H"`.

### 3.3 Mono Self-Describing Packet (`magic = 0xA9`, 13 bytes)

For single-channel 3.5 mm TRS setups (e.g., Left = scratch audio or LTC, Right = Open uGyro Mono) or standalone mono `.wav` tracks:

| Offset | Size | Type | Field | Description |
| :---: | :---: | :--- | :--- | :--- |
| `0` | 1 | `u8` | `magic` | `0xA9` (Open uGyro v2 Mono, `1` sample/page = `46.875 Hz` @ 48 kHz) |
| `1` | 1 | `u8` | `pg_seq` | Rolling page counter (`0..255`), low 5 bits index `desc[pg_seq & 0x1F]` |
| `2..3` | 2 | `u16 LE` | `imu_seq` | Monotonic 16-bit hardware IMU tick counter |
| `4..9` | 6 | `i16 LE × 3` | `sample` | Angular velocity `(gx, gy, gz)` in `scale_q4 / 16` LSB per `deg/s` |
| `10` | 1 | `u8` | `meta_byte` | Sideband descriptor byte `desc[pg_seq & 0x1F]` |
| `11..12` | 2 | `u16 LE` | `crc16` | CRC-16/CCITT over `pkt[0..10]` |

In Mono mode, transmitters set `desc.flags bit0 = 1`. `flags bits [3:2]` are reserved (`0` in v2.0).

---

## 4. 32-Byte Rotating Sideband Descriptor (`desc[0..31]`)

Assembled by placing `pkt[23]` (or `pkt[10]` in Mono) into `desc[pg_seq & 0x1F]` for every CRC-16 valid packet. Once all 32 slots are populated (within `0.683 s` in Stereo/Mono), verify `desc[0..2] == "UG2"` and `crc8_smbus(desc[0..30]) == desc[31]`.

| Offset | Size | Type | Field | Description |
| :---: | :---: | :--- | :--- | :--- |
| `0..2` | 3 | ASCII | `sig` | Literal `"UG2"` (`0x55 0x47 0x32`) |
| `3` | 1 | `u8` | `flags` | `[7:4]`: `tick_stride` (`0` or `1` = 1 tick/sample; `2` = 2 HW ticks/sample, e.g. 500→250 Hz); `bit0`: mono mode; `bit1`: IBIS/OIS active |
| `4..5` | 2 | `u16 LE` | `imu_rate_hz` | Effective transmitted gyro sample rate in Hz (e.g. `250`) |
| `6..7` | 2 | `u16 LE` | `scale_q4` | `round(LSB_per_dps * 16)` (e.g. `128.0 * 16 = 2048`; supports `0.0625..4095.9375 LSB/(deg/s)`) |
| `8..10` | 3 | ASCII | `orientation` | Gyroflow 3-char IMU orientation string (e.g. `"XYZ"`, `"YXz"`, `"zxY"`) |
| `11` | 1 | `u8` | `readout_dir` | Rolling shutter direction (`0`=top→bottom, `1`=bottom→top, `2`=left→right, `3`=right→left) |
| `12..13` | 2 | `u16 LE` | `readout_10us` | Rolling shutter readout time in `10 µs` units (e.g. `2250` = `22.50 ms`; `0` = unknown / global shutter) |
| `14..15` | 2 | `i16 LE` | `av_offset_100us` | Known static audio-to-video pipeline latency offset in `100 µs` units (`t_video = t_audio + av_offset`) |
| `16..30` | 15 | ASCII | `model` | NUL-padded ASCII device identifier (e.g. `"ESP32-IMU-V1"`, `"RP2040-HotShoe"`) |
| `31` | 1 | `u8` | `desc_crc8` | CRC-8/SMBUS (poly `0x07`, init `0x00`) over `desc[0..30]` |

---

## 5. Clock Synchronization & Streaming Decode

Each CRC-16 valid page `p` observed at audio sample index `off + p * 1024` yields a `(tick_end, page_t)` anchor pair where:

```text
tick_end = unwrapped_imu_seq + n_samp * tick_stride
page_t   = (off + p * 1024) / 48000.0
```

Fitting a linear regression `t(tick) = slope * (tick - tick0) + intercept` over all valid pages locks every IMU sample timestamp to the 48 kHz video-locked audio master clock with sub-millisecond accuracy and zero cumulative drift. Each sample's final video timestamp is:

```text
t_final = max(0.0, slope * (sample_tick - tick0) + intercept + av_offset_100us * 1e-4)
```

### 5.1 Two-Phase Streaming Probe (Recommended for Media Parsers)

To guarantee negligible CPU and memory overhead on non-uGyro media files:
1. **Probe phase**: Verify `sample_rate == 48,000 Hz`, then read only the first `~3.0 s` (`<= 140` pages, ~143,360 samples) of each audio track once. Normalize samples to `[-1.0, +1.0]` full-scale and reject silent channels below `-96.5 dBFS` (`peak < 1.5e-5`). Run pilot coherence + CRC-16 lock (`0xA7`, `0xA6`, or `0xA9`). Non-uGyro files abort within milliseconds with `< 4 MiB` peak memory.
2. **Stream decode phase**: Only after a channel locks, stream remaining audio chunks sequentially with a 16-sample overlap for the 33-tap HPF, emitting progress callbacks and honoring cancellation flags.

---

## 6. Reference Implementations in This Repository

- **C99 Single-Header Embedded Transmitter (ESP32 / RP2040 / STM32 / Camera Firmware)**: [include/open_ugyro_tx.h](include/open_ugyro_tx.h) — zero-dependency, 4 KiB LUT, integer-only real-time ISR hot path supporting Stereo `0xA7` and Mono `0xA9`.
- **Rust Streaming Decoder & CLI (PR-ready for `AdrianEddy/telemetry-parser`)**: [src/ugyro.rs](src/ugyro.rs) and [src/main.rs](src/main.rs) — zero-external-dependency, two-phase streaming parser for MOV/MP4 (`sowt`/`twos`/`in24`/`fl32`/`lpcm`, multi-track mono pairing) and `.wav`, with Gyroflow `.gcsv` export.
- **Examples**: [examples/c_tx_wav_demo.c](examples/c_tx_wav_demo.c) (host WAV generator for C↔Rust interop tests) and [examples/esp32_i2s_sketch.c](examples/esp32_i2s_sketch.c) (ESP32/RP2040 I2S DMA integration template).
