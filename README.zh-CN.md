# Open uGyro v2 (`UGYRO-2`)

**基于标准 48 kHz LPCM 音轨的开源、自描述超声波 IMU（陀螺仪）遥测协议**

[English](README.md) | **简体中文**

[![CI](https://github.com/KameraZhao/open-ugyro/actions/workflows/ci.yml/badge.svg)](https://github.com/KameraZhao/open-ugyro/actions/workflows/ci.yml)
[![License: MITNC-1.0](https://img.shields.io/badge/license-MITNC--1.0-blue.svg)](LICENSE)

外录机（如 Atomos Ninja V/Shogun、Blackmagic Video Assist）与许多不支持原厂陀螺仪元数据的相机，无法在 `.MOV`/`.MP4` 中写入私有 IMU 轨道（例如 Sony `rtmd`），但几乎所有相机和外录机都会同步录制**与视频帧锁相的未压缩 48 kHz LPCM 音频**。

**Open uGyro v2** 将高采样率三轴陀螺仪数据与 32 字节自描述设备头，以人耳不可闻的 **20–23 kHz** 超声波 **4 子载波升余弦窗 CP-OFDM QPSK** 信号（**-68.9 dBFS RMS**）调制进 48 kHz PCM 音轨，让任何外录视频或独立录音文件都能直接为 **Gyroflow** 提供亚毫秒级精度的零漂移防抖数据。

---

## 核心特性

- **完全自描述（32B `UG2` 描述符）**：音轨内自动循环携带机型名、IMU 采样率、灵敏度 `LSB/(deg/s)`、Gyroflow 三字符轴向（`orientation`）、果冻读出时间（`readout_ms`）与静态音画延迟偏移（`av_offset`）——解码器无需硬编码机型表。
- **人耳不可闻且独占 20–23 kHz 超声波段**：20–23 kHz 频段电平仅 `-68.9 dBFS` RMS（`<16 kHz` 可闻带旁瓣泄露 `-97.7 dBFS`），发射端内置连续 31-tap 14 kHz Kaiser 砖墙低通滤波器（20–23 kHz 深度抑制 `-75..-96 dB`，内置 `-1.72 dB` 防 Gibbs 削波余量）与 `±32700` 峰值安全区钳位，即便现场出现 `0 dBFS` 爆音削波或强超声波干扰，陀螺仪频段依然被永久清空独占。
- **支持立体声（`0xA7`）与单声道（`0xA9`）**：
  - **立体声 `0xA7`**：每页最多打包 6 个采样（最高 ~250 Hz 三轴陀螺仪）。
  - **单声道 `0xA9`**：每页 1 个采样（`46.875 Hz`），仅占用单个声道——3.5 mm TRS 线可做到「左声道录 LTC 时码或人声、右声道录陀螺仪」。
- **两阶段流式零拷贝解析**：先仅读取前约 3 秒音频做导频 + CRC-16 快速探测，非 Open uGyro 视频毫秒级退出（峰值内存 `< 4 MiB`）；命中后按 256 页分块流式解码，支持进度回调与随时取消。
- **彻底零外部依赖**：Rust 解码库/CLI 零外部 crate；C99 单头文件发射器（`include/open_ugyro_tx.h`）纯整数实现（无需 `<math.h>`、无需 FPU，仅占 4 KiB LUT 内存），可直接跑在 ESP32 / RP2040 / STM32 与相机裸机固件中。

---

## 目录结构

```text
open-ugyro/
├── README.md                  # 英文项目说明
├── README.zh-CN.md            # 中文项目说明与 AI 部署提示词
├── SPEC.md                    # Open uGyro v2 (UGYRO-2) Stable v2.0 完整协议规范
├── Cargo.toml                 # 零依赖 Rust 解码库与命令行工具
├── src/
│   ├── lib.rs                 # Rust 库入口
│   ├── ugyro.rs               # 两阶段流式 MOV/MP4/WAV 解码器 + 参考编码器 + 单元测试
│   └── main.rs                # CLI：解析遥测摘要、导出 Gyroflow .gcsv、输出 JSON
├── include/
│   └── open_ugyro_tx.h        # 纯整型 C99 单头文件发射器（供 ESP32 / RP2040 / STM32）
├── examples/
│   ├── c_tx_wav_demo.c        # 主机 C99 示例（生成 Stereo/Mono WAV 用于 C<->Rust 互测）
│   └── esp32_i2s_sketch.c     # ESP32 / RP2040 I2S DMA 实时发射参考骨架
└── LICENSE                    # MIT + NO CLAUDE 协议 (MITNC-1.0)
```

---

## 快速上手

### 1. 命令行工具（解码 `.MOV`/`.MP4`/`.WAV` 并导出 Gyroflow `.gcsv`）

编译发布版（需要 Rust 1.70+，全程零网络依赖）：

```bash
cargo build --release
```

查看视频或音频文件中的 Open uGyro 遥测状态：

```bash
./target/release/open-ugyro clip.MOV
```

直接导出 Gyroflow 可读的 `.gcsv`（自动写入 `id`、`orientation`、`gscale`、`frame_readout_time`）：

```bash
./target/release/open-ugyro clip.MOV --gcsv clip.gcsv
```

常用参数：
- `--offset-ms <MS>`：在描述符自带的 `av_offset` 基础上额外微调时间偏移（毫秒）。
- `--json`：输出单行 JSON 摘要，方便脚本或自动化流程解析。

导出后，将原视频 `clip.MOV` 与 `clip.gcsv` 拖入 **Gyroflow**（或在 *Motion data* 中加载 `.gcsv`）即可进行防抖。

### 2. Rust 项目 / Gyroflow (`telemetry-parser`) 集成

支持容器与编码（强制校验采样率为 `48,000 Hz ± 1 Hz`）：
- **QuickTime / MP4**：`sowt`（16-bit LE）、`twos`（16-bit BE）、`in24`（自动识别 `wave/enda` 端序）、`fl32`、QuickTime SoundDescription v2 `lpcm`（16/24-bit 整数、32-bit 浮点、大小端、交错或平面存储），并支持多条单声道 `soun` 轨自动跨轨配对。
- **RIFF / WAVE (`.wav`)**：16-bit PCM、24-bit PCM、32-bit IEEE 浮点与 `WAVE_FORMAT_EXTENSIBLE`。

调用示例：

```rust
use open_ugyro::ugyro;
use std::fs::File;
use std::sync::atomic::AtomicBool;

let mut file = File::open("clip.MOV")?;
let size = file.metadata()?.len();
let cancel = AtomicBool::new(false);

let res = ugyro::decode_auto_stream_with_progress(&mut file, size, &cancel, |progress| {
    // progress 范围 0.0..=1.0
    let _ = progress;
})?;

println!(
    "model={} orient={} rate={}Hz samples={}",
    res.descriptor.model,
    res.descriptor.orientation,
    res.descriptor.imu_rate_hz,
    res.samples.len()
);
```

### 3. 嵌入式发射端（ESP32 / RP2040 / STM32 热靴 IMU）

将 [`include/open_ugyro_tx.h`](include/open_ugyro_tx.h) 复制到你的单片机工程中，在**一个** `.c`/`.cpp` 文件中定义 `#define OPEN_UGYRO_TX_IMPLEMENTATION` 后引入：

- **立体声 `0xA7`（高采样率 200–250 Hz）**：初始化调用 `ugyro_tx_init(...)`，每 21.333 ms（1024 帧 @ 48 kHz）调用 `ugyro_tx_pack_stereo()` + `ugyro_tx_modulate_stereo_i16(..., apply_lpf)` 写入 I2S DAC（如 PCM5102A / ES8388）。
- **单声道 `0xA9`（46.875 Hz，单声道与人声/LTC 共存）**：初始化传入 `UGYRO_FLAG_MONO`，用 `ugyro_tx_pack_mono()` + `ugyro_tx_modulate_mono_i16(..., stride=2, ch_offset=1, apply_lpf)` 仅调制右声道，左声道保持原样。
- **电平提示**：数字直注（HDMI/I2S）建议 `amp16 = 8`（`-68.9 dBFS`）；走相机 3.5 mm 模拟麦克风口时，建议先设 `amp16 = 64..256` 并配合电阻衰减，使相机实录 PCM 中 20–23 kHz 落在 `-55..-40 dBFS` 区间。

完整实时架构参考见 [`examples/esp32_i2s_sketch.c`](examples/esp32_i2s_sketch.c)。

### 4. 本地端到端交叉测试（C99 发射 → Rust 解码）

```bash
cargo test --release
cc -O2 -std=c99 -Wall -Wextra -Werror -Iinclude examples/c_tx_wav_demo.c -o /tmp/c_tx_wav_demo

# 立体声 0xA7 互通验证
/tmp/c_tx_wav_demo stereo /tmp/ugyro_stereo.wav
./target/release/open-ugyro /tmp/ugyro_stereo.wav --gcsv /tmp/ugyro_stereo.gcsv --json

# 单声道 0xA9 互通验证（右声道遥测 + 左声道人声保留）
/tmp/c_tx_wav_demo mono /tmp/ugyro_mono.wav
./target/release/open-ugyro /tmp/ugyro_mono.wav --gcsv /tmp/ugyro_mono.gcsv --json
```

---

## 如何用 AI 编程助手部署与集成（提示词建议）

本仓库文档自包含且零外部依赖，非常适合直接交给 **Codex、Cursor、Antigravity、T3 Code** 等 AI 编程助手自动部署或二次开发。建议按你的使用场景直接复制下面对应的提示词（替换方括号 `[...]` 中的实际参数即可）：

### 场景 1：摄影师 / 后期用户 — 本机一键部署 CLI 与批量转 `.gcsv`

> ```text
> 请帮我把 https://github.com/KameraZhao/open-ugyro 部署到本机：
> 1. 检查本机是否已安装 Rust（rustc/cargo），如果没有请帮我安装或给出最小安装步骤；
> 2. 克隆仓库到 [~/tools/open-ugyro]，运行 `cargo test --release` 和 `cargo build --release` 验证通过；
> 3. 将编译好的 `open-ugyro` 安装到 PATH（例如 `~/.local/bin/open-ugyro`）；
> 4. 顺便帮我写一个批处理脚本，扫描指定文件夹下的所有 `.MOV`/`.MP4`/`.WAV`，自动在同目录生成同名 `.gcsv`（已有 `.gcsv` 则跳过，不含 uGyro 信号的普通视频静默跳过并汇总报告）。
> ```

### 场景 2：DIY 硬件玩家 — 移植到 ESP32 / RP2040 / STM32 热靴陀螺仪

> ```text
> 请先阅读当前仓库的 `SPEC.md`、`include/open_ugyro_tx.h` 和 `examples/esp32_i2s_sketch.c`。
> 我要做一个基于 [ESP32-S3 / RP2040 / STM32F4] + [ICM-42688-P / BMI270 / MPU6500] IMU + [PCM5102A / ES8388] I2S DAC 的热靴 Open uGyro v2 发射器：
> - 开发框架：[ESP-IDF / PlatformIO / Pico SDK / STM32Cube]
> - 引脚定义：IMU SPI/I2C 引脚为 [...]，I2S BCLK/WS/DOUT 引脚为 [...]
> - 传输模式：[Stereo 0xA7 @ 200Hz / Mono 0xA9 @ 47Hz（仅右声道，左声道留空）]
> - IMU 量程与灵敏度：[例如 +/-500 dps, 65.536 LSB/dps -> scale_q4=1049]
> - 相机果冻时间与方向：[例如 15.0 ms, orientation="XYZ"]
> 请直接复用 `include/open_ugyro_tx.h`（不要重写 OFDM 调制与 CRC 逻辑），实现：
> 1. 定时/中断读取 IMU FIFO 到环形缓冲，维护单调递增 `imu_seq`；
> 2. 48 kHz 16-bit 立体声 I2S DMA 双缓冲（每页 1024 帧 = 21.333 ms）调用 `ugyro_tx_pack_*` 与 `ugyro_tx_modulate_*`；
> 3. 输出完整的工程代码与编译烧录命令，并用仓库里的 `open-ugyro` Rust CLI 验证录制的测试 `.wav` 能否 100% CRC-16 解码。
> ```

### 场景 3：开发者 — 集成到 Gyroflow (`telemetry-parser`) 或自有音视频工具

> ```text
> 请阅读 `open-ugyro` 仓库中的 `SPEC.md` 与 `src/ugyro.rs`，帮我将 Open uGyro v2 解码能力集成到目标项目 [项目路径或 AdrianEddy/telemetry-parser] 中：
> 1. 严格保留两阶段流式解析架构（探测阶段仅读取前 ~3 秒 48 kHz PCM，对普通非 uGyro 视频必须毫秒级返回且内存 < 4 MiB）；
> 2. 完整接入取消标志 `cancel_flag` 与进度回调 `progress_cb`；
> 3. 将解码出的 `UGyroDescriptor` 字段（`model`、`orientation`、`readout_ms`、`av_offset_s`、`scale_lsb_per_dps`）正确映射到目标项目的元数据结构；
> 4. 编写单元测试，覆盖 Stereo 0xA7、Mono 0xA9、44.1 kHz 采样率拒绝与普通无信号长视频快速退出。
> ```

### 场景 4：实拍联调 — 用 AI 帮我标定轴向、电平与音画延迟

> ```text
> 我刚用 Open uGyro 发射器录了一段测试视频：[素材路径.MOV 或 .WAV]。
> 请运行 `./target/release/open-ugyro [素材路径] --json` 和 `--gcsv` 分析：
> 1. 检查 CRC-16 通过率、锁定通道、采样率与时钟回归残差（`max_residual_ms`）；
> 2. 如果未锁定或 CRC 偏低，请对音轨做 18–24 kHz 频谱分析，诊断是电平过小/削波、相机低通滤波截断、还是采样率不为 48 kHz；
> 3. 结合我拍摄的「先纯偏航（左右摇）、再纯俯仰（上下仰）、再纯滚转（左右歪）」动作片段，帮我核对并给出正确的 Gyroflow 3 字符 `orientation` 与 `av_offset_100us` 参数。
> ```

**给 AI 的最佳实践小贴士**：
- 每次让 AI 改发射端代码时，加上一句「**必须直接包含 `include/open_ugyro_tx.h`，并用 `open-ugyro` CLI 交叉解码验证 `crc_ok == pages_total`**」，可避免 AI 自己手写公式引入位序/CRC 偏差。
- 涉及嵌入式 MCU 时，先明确告诉 AI 你的 **DAC 是数字直连还是接相机 3.5 mm 模拟麦口**，以及是否需要开启 `apply_lpf = 1` 混音。

---

## 协议规范与开源许可

- 详细物理层公式、数据包字节布局、CRC 多项式与线性回归时钟锁定算法见 [`SPEC.md`](SPEC.md)。
- 本项目采用 **[MIT + NO CLAUDE 协议 (MITNC-1.0)](LICENSE)**（`SPDX-License-Identifier: LicenseRef-MITNC-1.0`）。

## 联系方式

协议讨论、硬件集成合作或提交实拍测试样片，请联系：[Kamera@rollkamera.com](mailto:Kamera@rollkamera.com) 或直接提交 GitHub Issue。
