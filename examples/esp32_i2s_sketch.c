/*
 * examples/esp32_i2s_sketch.c — Reference Real-Time I2S DMA Integration for ESP32 / RP2040 / STM32
 *
 * SPDX-License-Identifier: LicenseRef-MITNC-1.0
 *
 * Shows the minimal real-time pipeline for a DIY hot-shoe IMU transmitter (e.g. ICM-42688-P / BMI270
 * + PCM5102A / ES8388 I2S DAC -> camera 3.5 mm stereo mic input @ 48 kHz LPCM).
 *
 * Replace `imu_pop_samples()` and `i2s_write_blocking()` with your MCU SDK calls
 * (ESP-IDF `i2s_channel_write`, Pico SDK PIO-I2S DMA, or STM32 HAL `HAL_I2S_Transmit_DMA`).
 */
#define OPEN_UGYRO_TX_IMPLEMENTATION
#include "open_ugyro_tx.h"

#include <stdint.h>

/* Replace with your SPI/I2C IMU FIFO drain (returns 1..6 samples at ~200-250 Hz) */
extern uint8_t imu_pop_samples(ugyro_sample_i16_t *out, uint8_t max_n, uint16_t *first_seq);

/* Replace with your MCU 48 kHz 16-bit stereo I2S TX write (blocks ~21.333 ms per 1024-frame page) */
extern void i2s_write_stereo_48k(const int16_t *pcm_lr, size_t frames);

/* Optional: fill buffer with ADC mic audio before calling ugyro_tx_modulate_stereo_i16(..., apply_lpf=1) */
static int16_t g_i2s_page_lr[UGYRO_PAGE_N * 2u];
static ugyro_tx_t g_tx;

void app_ugyro_setup(void) {
    /*
     * Example: ICM-42688-P @ +/-500 dps (65.536 LSB/dps -> scale_q4 = 1049), 200 Hz ODR,
     * 1 HW tick per sample, orientation "XYZ", rolling shutter 15.00 ms (1500 * 10 us).
     *
     * Note on camera mic preamp gain:
     *   - For direct digital HDMI/I2S injection, use UGYRO_DEFAULT_AMP16 = 8 (-68.9 dBFS).
     *   - For analog 3.5 mm TRS line/mic input, increase amp16 (e.g. 64..256) or attenuate
     *     externally with a resistive pad so the signal lands around -55..-40 dBFS in camera PCM.
     */
    ugyro_tx_init(
        &g_tx,
        64u,               /* amp16: tune for your DAC + camera mic preamp */
        "ESP32-ICM42688",  /* max 15 ASCII chars */
        200u,              /* IMU ODR in Hz */
        1u,                /* tick_stride */
        0u,                /* flags (0 = Stereo 0xA7; use UGYRO_FLAG_MONO for Mono 0xA9) */
        1049u,             /* scale_q4 = round(65.536 * 16) */
        "XYZ",             /* Gyroflow 3-char IMU orientation */
        0u,                /* readout_dir: 0 = top-to-bottom */
        1500u,             /* readout_10us: 15.00 ms */
        0                  /* av_offset_100us: calibrated static A/V offset */
    );
}

void app_ugyro_loop_once(void) {
    ugyro_sample_i16_t batch[6];
    uint16_t first_seq = 0u;
    uint8_t n = imu_pop_samples(batch, 6u, &first_seq);

    uint8_t pkt[26];
    ugyro_tx_pack_stereo(&g_tx, first_seq, batch, n, pkt);

    /* apply_lpf = 0 for pure IMU-only TX (no scratch mic mixed on this bus) */
    ugyro_tx_modulate_stereo_i16(&g_tx, pkt, g_i2s_page_lr, 0);
    i2s_write_stereo_48k(g_i2s_page_lr, UGYRO_PAGE_N);
}
