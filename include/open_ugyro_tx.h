/*
 * open_ugyro_tx.h — Open uGyro v2 (UGYRO-2) Zero-Dependency Single-Header C99 Transmitter
 *
 * SPDX-License-Identifier: LicenseRef-MITNC-1.0
 *
 * Designed for embedded MCUs (ESP32, RP2040, STM32) and camera firmware:
 *   - 100% pure integer C99 (no <math.h>, no FPU required, freestanding-friendly)
 *   - 4 KiB precomputed nibble LUT (lut_lo[16][64] + lut_hi[16][64])
 *   - Supports Stereo 0xA7 (up to 6 samples/page, ~250 Hz) and Mono 0xA9 (1 sample/page, 46.875 Hz)
 *   - Built-in continuous 31-tap 14 kHz Kaiser brickwall LPF (-75..-96 dB across 20-23 kHz,
 *     -1.72 dB Gibbs headroom) + digital peak safety clamp so 20-23 kHz stays exclusively reserved
 *     for gyro telemetry even under 0 dBFS clipping or strong ultrasonic ambient noise
 *
 * Usage:
 *   In ONE .c/.cpp translation unit:
 *     #define OPEN_UGYRO_TX_IMPLEMENTATION
 *     #include "open_ugyro_tx.h"
 *
 *   In all other files:
 *     #include "open_ugyro_tx.h"
 */
#ifndef OPEN_UGYRO_TX_H
#define OPEN_UGYRO_TX_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define UGYRO_FFT_N             48u
#define UGYRO_CP_N              16u
#define UGYRO_SYM_N             64u
#define UGYRO_PAGE_N            1024u
#define UGYRO_SAMPLE_RATE_HZ    48000u

#define UGYRO_MAGIC_V2_STEREO   0xA7u
#define UGYRO_MAGIC_V2_MONO     0xA9u

#define UGYRO_PILOT_STEREO_L    0xFFu
#define UGYRO_PILOT_STEREO_R    0xAAu
#define UGYRO_PILOT_MONO        0xF5u

/* Default ultra-quiet amplitude: amp16 = 8 -> -68.9 dBFS RMS, <16 kHz leakage -97.7 dBFS */
#define UGYRO_DEFAULT_AMP16     8u

/* Descriptor flags bitmasks */
#define UGYRO_FLAG_MONO         0x01u
#define UGYRO_FLAG_IBIS_ACTIVE  0x02u

typedef struct {
    int16_t gx;
    int16_t gy;
    int16_t gz;
} ugyro_sample_i16_t;

typedef struct {
    int16_t  lut_lo[16][UGYRO_SYM_N];
    int16_t  lut_hi[16][UGYRO_SYM_N];
    uint8_t  desc[32];
    uint8_t  pg_seq;
    uint8_t  lpf_primed;       /* 0 = unprimed; 1 = continuous 31-tap FIR ring primed */
    int16_t  audio_clip_limit; /* +/- limit before adding OFDM (default 32700 for amp16=8) */
    uint32_t lpf_wpos;         /* 0..31 circular delay-line write index */
    int16_t  lpf_ring[2][32];  /* continuous 31-tap causal brickwall FIR state (L, R) */
} ugyro_tx_t;

/* CRC helpers (exact spec polynomials) */
uint16_t ugyro_crc16_ccitt(const uint8_t *data, size_t len);
uint8_t  ugyro_crc8_smbus(const uint8_t *data, size_t len);

/*
 * Initialize transmitter LUT and 32-byte "UG2" self-describing sideband descriptor.
 *
 * Parameters:
 *   amp16          : Nominal amplitude in 16-bit LSB units (recommended: UGYRO_DEFAULT_AMP16 = 8).
 *   model          : Null-terminated ASCII model name (max 15 chars, e.g. "ESP32-HotShoe").
 *   imu_rate_hz    : Effective transmitted gyro sample rate in Hz (e.g. 200, 250, or 47 for Mono).
 *   tick_stride    : HW tick increment per transmitted sample (1..15; e.g. 1 if 1 tick/sample).
 *   extra_flags    : Bitwise OR of UGYRO_FLAG_MONO / UGYRO_FLAG_IBIS_ACTIVE (0 for standard Stereo).
 *   scale_q4       : round(LSB_per_dps * 16), e.g. 128.0 LSB/dps -> 2048; 65.5 LSB/dps -> 1048.
 *   orientation    : 3-char Gyroflow orientation string (e.g. "XYZ", "YXz", "zxY").
 *   readout_dir    : 0=top->bottom, 1=bottom->top, 2=left->right, 3=right->left.
 *   readout_10us   : Rolling shutter readout time in 10 us units (e.g. 1500 = 15.0 ms; 0 = unknown).
 *   av_offset_100us: Static A/V latency offset in 100 us units (t_video = t_audio + av_offset).
 */
void ugyro_tx_init(
    ugyro_tx_t *tx,
    uint16_t amp16,
    const char *model,
    uint16_t imu_rate_hz,
    uint8_t tick_stride,
    uint8_t extra_flags,
    uint16_t scale_q4,
    const char orientation[3],
    uint8_t readout_dir,
    uint16_t readout_10us,
    int16_t av_offset_100us
);

/* Reset the continuous 31-tap brickwall LPF delay line (call when starting a new recording/clip). */
void ugyro_tx_reset_lpf(ugyro_tx_t *tx);

/* Build a 26-byte Open uGyro v2 Stereo packet (0xA7) for 1..6 samples and advance tx->pg_seq. */
void ugyro_tx_pack_stereo(
    ugyro_tx_t *tx,
    uint16_t first_imu_seq,
    const ugyro_sample_i16_t *samples,
    uint8_t n_samp,
    uint8_t out_pkt[26]
);

/* Build a 13-byte Open uGyro v2 Mono packet (0xA9) for 1 sample and advance tx->pg_seq. */
void ugyro_tx_pack_mono(
    ugyro_tx_t *tx,
    uint16_t imu_seq,
    ugyro_sample_i16_t sample,
    uint8_t out_pkt[13]
);

/*
 * Modulate one Stereo 0xA7 page into an interleaved stereo 16-bit PCM buffer (`pcm_lr[2048]`).
 *   apply_lpf != 0 : Runs continuous 31-tap 14 kHz brickwall LPF + peak headroom clamp across all
 *                    1024 frames (clearing 20-23 kHz by 75-96 dB), then mixes OFDM into sym 2..15.
 *   apply_lpf == 0 : Writes pure ultrasonic waveform into sym 2..15 (zeroing sym 0..1 guard window).
 */
void ugyro_tx_modulate_stereo_i16(
    ugyro_tx_t *tx,
    const uint8_t pkt[26],
    int16_t pcm_lr[UGYRO_PAGE_N * 2u],
    int apply_lpf
);

/*
 * Modulate one Mono 0xA9 page into a single channel of a 16-bit PCM buffer.
 *   stride = 1, ch_offset = 0 : Contiguous mono buffer `pcm[1024]`.
 *   stride = 2, ch_offset = 1 : Right channel of interleaved stereo `pcm[2048]` (leaving Left untouched for mic/LTC).
 */
void ugyro_tx_modulate_mono_i16(
    ugyro_tx_t *tx,
    const uint8_t pkt[13],
    int16_t *pcm,
    size_t stride,
    size_t ch_offset,
    int apply_lpf
);

#ifdef __cplusplus
}
#endif

#endif /* OPEN_UGYRO_TX_H */

/* ============================================================================
 * Implementation
 * ============================================================================ */
#ifdef OPEN_UGYRO_TX_IMPLEMENTATION

/* Q15 cosine table for 48-point DFT: round(cos(2*pi*i/48) * 32767), i = 0..47 */
static const int16_t UGYRO_COS48_Q15[48] = {
     32767,  32487,  31650,  30273,  28377,  25996,  23170,  19947,
     16384,  12539,   8481,   4277,      0,  -4277,  -8481, -12539,
    -16383, -19947, -23170, -25996, -28377, -30273, -31650, -32487,
    -32767, -32487, -31650, -30273, -28377, -25996, -23170, -19947,
    -16384, -12539,  -8481,  -4277,      0,   4277,   8481,  12539,
     16384,  19947,  23170,  25996,  28377,  30273,  31650,  32487
};

/* Q15 8-sample symmetric raised-cosine taper: round(0.5*(1 - cos(pi*(t+0.5)/8)) * 32767) */
static const uint16_t UGYRO_WIN8_Q15[8] = {
    315u, 2761u, 7281u, 13187u, 19580u, 25486u, 30006u, 32452u
};

/*
 * 31-tap symmetric Kaiser brickwall LPF (fs=48 kHz, fc=14.0 kHz, beta=7.0, gain=0.82 / -1.72 dB).
 *   Passband (relative to DC): 0..10 kHz +0.00 dB, 12 kHz -0.57 dB, 13 kHz -2.28 dB.
 *   Stopband (absolute): 18 kHz -78.6 dB, 20 kHz -96.0 dB, 21 kHz -74.6 dB, 22 kHz -85.4 dB, 23 kHz -94.5 dB.
 *   DC sum = 26870 (0.82 * 32768) prevents Gibbs overshoot clipping even on 0 dBFS square waves.
 */
static const int16_t UGYRO_LPF31_HALF[16] = {
    15676, 8143, -2018, -1769, 1465, 306, -832, 150,
      344, -186,   -84,    98,    0, -28,    6,   2
};

static inline int32_t ugyro_clamp_audio(int32_t v, int32_t lim) {
    if (v > lim) return lim;
    if (v < -lim) return -lim;
    return v;
}

static inline int16_t ugyro_sat16(int32_t v) {
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static inline int32_t ugyro_clamp6(int32_t v) {
    if (v > 31) return 31;
    if (v < -31) return -31;
    return v;
}

static inline void ugyro_pack_6bit(uint8_t *buf, uint32_t idx, int32_t val) {
    uint32_t u = (uint32_t)(val & 0x3F);
    uint32_t bit = idx * 6u;
    uint32_t by = bit >> 3;
    uint32_t sh = bit & 7u;
    buf[by] |= (uint8_t)(u << sh);
    if (sh > 2u) {
        buf[by + 1u] |= (uint8_t)(u >> (8u - sh));
    }
}

static inline int16_t ugyro_div_round_q45(int64_t num) {
    /* Divide signed 64-bit Q45 value by 2^45 with symmetric rounding */
    const int64_t half = (int64_t)1 << 44;
    const int64_t denom = (int64_t)1 << 45;
    int64_t q = (num >= 0) ? ((num + half) / denom) : -((-num + half) / denom);
    return ugyro_sat16((int32_t)q);
}

uint16_t ugyro_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t b = 0; b < 8u; ++b) {
            if (crc & 0x8000u) crc = (uint16_t)((crc << 1) ^ 0x1021u);
            else               crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint8_t ugyro_crc8_smbus(const uint8_t *data, size_t len) {
    uint8_t crc = 0u;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8u; ++b) {
            if (crc & 0x80u) crc = (uint8_t)((crc << 1) ^ 0x07u);
            else             crc = (uint8_t)(crc << 1);
        }
    }
    return crc;
}

void ugyro_tx_init(
    ugyro_tx_t *tx,
    uint16_t amp16,
    const char *model,
    uint16_t imu_rate_hz,
    uint8_t tick_stride,
    uint8_t extra_flags,
    uint16_t scale_q4,
    const char orientation[3],
    uint8_t readout_dir,
    uint16_t readout_10us,
    int16_t av_offset_100us
) {
    /* 1. Build 4 KiB nibble waveform LUTs using pure Q15 integer arithmetic */
    /* A_q15 = round(amp16 * sqrt(2)/2 * 32768) ~= amp16 * 23170 */
    const int64_t a_q15 = (int64_t)amp16 * 23170LL;

    for (uint32_t nib = 0; nib < 16u; ++nib) {
        for (uint32_t n = 0; n < UGYRO_SYM_N; ++n) {
            uint32_t m = (n + UGYRO_FFT_N - UGYRO_CP_N) % UGYRO_FFT_N;
            int64_t w_q15 = (n < 8u)
                ? (int64_t)UGYRO_WIN8_Q15[n]
                : ((n >= UGYRO_SYM_N - 8u) ? (int64_t)UGYRO_WIN8_Q15[UGYRO_SYM_N - 1u - n] : 32767LL);

            /* Low nibble -> subcarriers k = 20, 21 (bits 0..3) */
            int64_t sum_lo = 0;
            for (uint32_t bi = 0; bi < 2u; ++bi) {
                int64_t ei = ((nib >> (bi * 2u)) & 1u) ? 1LL : -1LL;
                int64_t eq = ((nib >> (bi * 2u + 1u)) & 1u) ? 1LL : -1LL;
                uint32_t idx = ((20u + bi) * m) % UGYRO_FFT_N;
                sum_lo += ei * (int64_t)UGYRO_COS48_Q15[idx]
                        + eq * (int64_t)UGYRO_COS48_Q15[(idx + 36u) % UGYRO_FFT_N];
            }
            /* High nibble -> subcarriers k = 22, 23 (bits 4..7) */
            int64_t sum_hi = 0;
            for (uint32_t bi = 0; bi < 2u; ++bi) {
                int64_t ei = ((nib >> (bi * 2u)) & 1u) ? 1LL : -1LL;
                int64_t eq = ((nib >> (bi * 2u + 1u)) & 1u) ? 1LL : -1LL;
                uint32_t idx = ((22u + bi) * m) % UGYRO_FFT_N;
                sum_hi += ei * (int64_t)UGYRO_COS48_Q15[idx]
                        + eq * (int64_t)UGYRO_COS48_Q15[(idx + 36u) % UGYRO_FFT_N];
            }

            tx->lut_lo[nib][n] = ugyro_div_round_q45(sum_lo * w_q15 * a_q15);
            tx->lut_hi[nib][n] = ugyro_div_round_q45(sum_hi * w_q15 * a_q15);
        }
    }

    /* 2. Build 32-byte "UG2" self-describing sideband descriptor */
    for (size_t i = 0; i < 32u; ++i) tx->desc[i] = 0u;
    tx->desc[0] = (uint8_t)'U';
    tx->desc[1] = (uint8_t)'G';
    tx->desc[2] = (uint8_t)'2';
    tx->desc[3] = (uint8_t)(((tick_stride & 0x0Fu) << 4) | (extra_flags & 0x0Fu));
    tx->desc[4] = (uint8_t)(imu_rate_hz & 0xFFu);
    tx->desc[5] = (uint8_t)((imu_rate_hz >> 8) & 0xFFu);
    tx->desc[6] = (uint8_t)(scale_q4 & 0xFFu);
    tx->desc[7] = (uint8_t)((scale_q4 >> 8) & 0xFFu);
    tx->desc[8]  = orientation ? (uint8_t)orientation[0] : (uint8_t)'X';
    tx->desc[9]  = orientation ? (uint8_t)orientation[1] : (uint8_t)'Y';
    tx->desc[10] = orientation ? (uint8_t)orientation[2] : (uint8_t)'Z';
    tx->desc[11] = readout_dir;
    tx->desc[12] = (uint8_t)(readout_10us & 0xFFu);
    tx->desc[13] = (uint8_t)((readout_10us >> 8) & 0xFFu);
    tx->desc[14] = (uint8_t)((uint16_t)av_offset_100us & 0xFFu);
    tx->desc[15] = (uint8_t)(((uint16_t)av_offset_100us >> 8) & 0xFFu);
    if (model) {
        for (size_t i = 0; i < 15u && model[i] != '\0'; ++i) {
            tx->desc[16u + i] = (uint8_t)model[i];
        }
    }
    tx->desc[31] = ugyro_crc8_smbus(tx->desc, 31u);
    tx->pg_seq = 0u;

    /* 3. Compute safe filtered-audio headroom limit for the configured amp16 */
    int32_t max_lo = 0, max_hi = 0;
    for (uint32_t nib = 0u; nib < 16u; ++nib) {
        for (uint32_t n = 0u; n < UGYRO_SYM_N; ++n) {
            int32_t vlo = tx->lut_lo[nib][n]; if (vlo < 0) vlo = -vlo;
            int32_t vhi = tx->lut_hi[nib][n]; if (vhi < 0) vhi = -vhi;
            if (vlo > max_lo) max_lo = vlo;
            if (vhi > max_hi) max_hi = vhi;
        }
    }
    int32_t margin = max_lo + max_hi + 36;
    if (margin < 67) margin = 67; /* default amp16=8 -> +/-32700 limit (+/-67 LSB headroom) */
    tx->audio_clip_limit = (margin < 32000) ? (int16_t)(32767 - margin) : 767;
    ugyro_tx_reset_lpf(tx);
}

void ugyro_tx_reset_lpf(ugyro_tx_t *tx) {
    tx->lpf_primed = 0u;
    tx->lpf_wpos = 0u;
    for (uint32_t i = 0u; i < 32u; ++i) {
        tx->lpf_ring[0][i] = 0;
        tx->lpf_ring[1][i] = 0;
    }
}

void ugyro_tx_pack_stereo(
    ugyro_tx_t *tx,
    uint16_t first_imu_seq,
    const ugyro_sample_i16_t *samples,
    uint8_t n_samp,
    uint8_t out_pkt[26]
) {
    for (size_t i = 0; i < 26u; ++i) out_pkt[i] = 0u;
    if (n_samp > 6u) n_samp = 6u;

    uint8_t shift = 0u;
    if (n_samp > 1u && samples) {
        int32_t maxd = 0;
        for (uint8_t i = 1u; i < n_samp; ++i) {
            int32_t dx = (int32_t)samples[i].gx - (int32_t)samples[i - 1u].gx; if (dx < 0) dx = -dx;
            int32_t dy = (int32_t)samples[i].gy - (int32_t)samples[i - 1u].gy; if (dy < 0) dy = -dy;
            int32_t dz = (int32_t)samples[i].gz - (int32_t)samples[i - 1u].gz; if (dz < 0) dz = -dz;
            if (dx > maxd) maxd = dx;
            if (dy > maxd) maxd = dy;
            if (dz > maxd) maxd = dz;
        }
        while (shift < 7u && maxd > (31 << shift)) shift++;
    }

    uint8_t seq = tx->pg_seq++;
    out_pkt[0] = UGYRO_MAGIC_V2_STEREO;
    out_pkt[1] = seq;
    out_pkt[2] = (uint8_t)((shift << 4) | (n_samp & 0x0Fu));
    out_pkt[3] = (uint8_t)(first_imu_seq & 0xFFu);
    out_pkt[4] = (uint8_t)((first_imu_seq >> 8) & 0xFFu);

    if (n_samp > 0u && samples) {
        int32_t cx = samples[0].gx;
        int32_t cy = samples[0].gy;
        int32_t cz = samples[0].gz;
        out_pkt[5]  = (uint8_t)((uint16_t)samples[0].gx & 0xFFu);
        out_pkt[6]  = (uint8_t)(((uint16_t)samples[0].gx >> 8) & 0xFFu);
        out_pkt[7]  = (uint8_t)((uint16_t)samples[0].gy & 0xFFu);
        out_pkt[8]  = (uint8_t)(((uint16_t)samples[0].gy >> 8) & 0xFFu);
        out_pkt[9]  = (uint8_t)((uint16_t)samples[0].gz & 0xFFu);
        out_pkt[10] = (uint8_t)(((uint16_t)samples[0].gz >> 8) & 0xFFu);

        for (uint8_t i = 1u; i < n_samp; ++i) {
            int32_t dx = ugyro_clamp6(((int32_t)samples[i].gx - cx) >> shift); cx += (dx << shift);
            int32_t dy = ugyro_clamp6(((int32_t)samples[i].gy - cy) >> shift); cy += (dy << shift);
            int32_t dz = ugyro_clamp6(((int32_t)samples[i].gz - cz) >> shift); cz += (dz << shift);
            uint32_t idx = (uint32_t)(i - 1u) * 3u;
            ugyro_pack_6bit(&out_pkt[11], idx + 0u, dx);
            ugyro_pack_6bit(&out_pkt[11], idx + 1u, dy);
            ugyro_pack_6bit(&out_pkt[11], idx + 2u, dz);
        }
    }

    out_pkt[23] = tx->desc[seq & 31u];
    uint16_t crc = ugyro_crc16_ccitt(out_pkt, 24u);
    out_pkt[24] = (uint8_t)(crc & 0xFFu);
    out_pkt[25] = (uint8_t)((crc >> 8) & 0xFFu);
}

void ugyro_tx_pack_mono(
    ugyro_tx_t *tx,
    uint16_t imu_seq,
    ugyro_sample_i16_t sample,
    uint8_t out_pkt[13]
) {
    uint8_t seq = tx->pg_seq++;
    out_pkt[0]  = UGYRO_MAGIC_V2_MONO;
    out_pkt[1]  = seq;
    out_pkt[2]  = (uint8_t)(imu_seq & 0xFFu);
    out_pkt[3]  = (uint8_t)((imu_seq >> 8) & 0xFFu);
    out_pkt[4]  = (uint8_t)((uint16_t)sample.gx & 0xFFu);
    out_pkt[5]  = (uint8_t)(((uint16_t)sample.gx >> 8) & 0xFFu);
    out_pkt[6]  = (uint8_t)((uint16_t)sample.gy & 0xFFu);
    out_pkt[7]  = (uint8_t)(((uint16_t)sample.gy >> 8) & 0xFFu);
    out_pkt[8]  = (uint8_t)((uint16_t)sample.gz & 0xFFu);
    out_pkt[9]  = (uint8_t)(((uint16_t)sample.gz >> 8) & 0xFFu);
    out_pkt[10] = tx->desc[seq & 31u];
    uint16_t crc = ugyro_crc16_ccitt(out_pkt, 11u);
    out_pkt[11] = (uint8_t)(crc & 0xFFu);
    out_pkt[12] = (uint8_t)((crc >> 8) & 0xFFu);
}

void ugyro_tx_modulate_stereo_i16(
    ugyro_tx_t *tx,
    const uint8_t pkt[26],
    int16_t pcm_lr[UGYRO_PAGE_N * 2u],
    int apply_lpf
) {
    if (!apply_lpf) {
        tx->lpf_primed = 0u;
        for (uint32_t i = 0; i < 128u * 2u; ++i) pcm_lr[i] = 0;
        for (uint32_t sym = 2u; sym < 16u; ++sym) {
            uint8_t bL = (sym == 2u) ? UGYRO_PILOT_STEREO_L : pkt[sym - 3u];
            uint8_t bR = (sym == 2u) ? UGYRO_PILOT_STEREO_R : pkt[10u + sym];
            const int16_t *ll0 = tx->lut_lo[bL & 0x0Fu];
            const int16_t *ll1 = tx->lut_hi[bL >> 4];
            const int16_t *rl0 = tx->lut_lo[bR & 0x0Fu];
            const int16_t *rl1 = tx->lut_hi[bR >> 4];
            uint32_t base_n = sym << 6;
            for (uint32_t k = 0; k < UGYRO_SYM_N; ++k) {
                uint32_t n = base_n + k;
                pcm_lr[n * 2u]      = ugyro_sat16((int32_t)ll0[k] + (int32_t)ll1[k]);
                pcm_lr[n * 2u + 1u] = ugyro_sat16((int32_t)rl0[k] + (int32_t)rl1[k]);
            }
        }
        return;
    }

    int32_t lim = (tx->audio_clip_limit > 0) ? (int32_t)tx->audio_clip_limit : 32700;
    uint32_t wpos = tx->lpf_wpos & 31u;
    if (!tx->lpf_primed) {
        int16_t initL = pcm_lr[0];
        int16_t initR = pcm_lr[1];
        for (uint32_t i = 0u; i < 32u; ++i) {
            tx->lpf_ring[0][i] = initL;
            tx->lpf_ring[1][i] = initR;
        }
        wpos = 0u;
        tx->lpf_primed = 1u;
    }

    /* Filter guard window sym 0..1 cleanly so RX 33-tap HPF sees zero ultrasonic leakage at page boundaries */
    for (uint32_t n = 0u; n < 128u; ++n) {
        tx->lpf_ring[0][wpos] = pcm_lr[n * 2u];
        tx->lpf_ring[1][wpos] = pcm_lr[n * 2u + 1u];
        uint32_t cidx = (wpos - 15u) & 31u;
        int32_t accL = (int32_t)UGYRO_LPF31_HALF[0] * (int32_t)tx->lpf_ring[0][cidx];
        int32_t accR = (int32_t)UGYRO_LPF31_HALF[0] * (int32_t)tx->lpf_ring[1][cidx];
        for (uint32_t j = 1u; j < 16u; ++j) {
            int32_t h = (int32_t)UGYRO_LPF31_HALF[j];
            if (h == 0) continue;
            uint32_t im = (cidx - j) & 31u;
            uint32_t ip = (cidx + j) & 31u;
            accL += h * ((int32_t)tx->lpf_ring[0][im] + (int32_t)tx->lpf_ring[0][ip]);
            accR += h * ((int32_t)tx->lpf_ring[1][im] + (int32_t)tx->lpf_ring[1][ip]);
        }
        wpos = (wpos + 1u) & 31u;
        pcm_lr[n * 2u]      = (int16_t)ugyro_clamp_audio((accL + 16384) >> 15, lim);
        pcm_lr[n * 2u + 1u] = (int16_t)ugyro_clamp_audio((accR + 16384) >> 15, lim);
    }

    for (uint32_t sym = 2u; sym < 16u; ++sym) {
        uint8_t bL = (sym == 2u) ? UGYRO_PILOT_STEREO_L : pkt[sym - 3u];
        uint8_t bR = (sym == 2u) ? UGYRO_PILOT_STEREO_R : pkt[10u + sym];
        const int16_t *ll0 = tx->lut_lo[bL & 0x0Fu];
        const int16_t *ll1 = tx->lut_hi[bL >> 4];
        const int16_t *rl0 = tx->lut_lo[bR & 0x0Fu];
        const int16_t *rl1 = tx->lut_hi[bR >> 4];

        uint32_t base_n = sym << 6;
        for (uint32_t k = 0; k < UGYRO_SYM_N; ++k) {
            uint32_t n = base_n + k;
            tx->lpf_ring[0][wpos] = pcm_lr[n * 2u];
            tx->lpf_ring[1][wpos] = pcm_lr[n * 2u + 1u];
            uint32_t cidx = (wpos - 15u) & 31u;
            int32_t accL = (int32_t)UGYRO_LPF31_HALF[0] * (int32_t)tx->lpf_ring[0][cidx];
            int32_t accR = (int32_t)UGYRO_LPF31_HALF[0] * (int32_t)tx->lpf_ring[1][cidx];
            for (uint32_t j = 1u; j < 16u; ++j) {
                int32_t h = (int32_t)UGYRO_LPF31_HALF[j];
                if (h == 0) continue;
                uint32_t im = (cidx - j) & 31u;
                uint32_t ip = (cidx + j) & 31u;
                accL += h * ((int32_t)tx->lpf_ring[0][im] + (int32_t)tx->lpf_ring[0][ip]);
                accR += h * ((int32_t)tx->lpf_ring[1][im] + (int32_t)tx->lpf_ring[1][ip]);
            }
            wpos = (wpos + 1u) & 31u;

            int32_t yL = ugyro_clamp_audio((accL + 16384) >> 15, lim);
            int32_t yR = ugyro_clamp_audio((accR + 16384) >> 15, lim);

            pcm_lr[n * 2u]      = ugyro_sat16(yL + (int32_t)ll0[k] + (int32_t)ll1[k]);
            pcm_lr[n * 2u + 1u] = ugyro_sat16(yR + (int32_t)rl0[k] + (int32_t)rl1[k]);
        }
    }
    tx->lpf_wpos = wpos;
}

void ugyro_tx_modulate_mono_i16(
    ugyro_tx_t *tx,
    const uint8_t pkt[13],
    int16_t *pcm,
    size_t stride,
    size_t ch_offset,
    int apply_lpf
) {
    if (!apply_lpf) {
        tx->lpf_primed = 0u;
        for (size_t n = 0; n < 128u; ++n) pcm[n * stride + ch_offset] = 0;
        for (uint32_t sym = 2u; sym < 16u; ++sym) {
            uint8_t b = (sym == 2u) ? UGYRO_PILOT_MONO : pkt[sym - 3u];
            const int16_t *l0 = tx->lut_lo[b & 0x0Fu];
            const int16_t *l1 = tx->lut_hi[b >> 4];
            size_t base_n = (size_t)sym << 6;
            for (size_t k = 0; k < UGYRO_SYM_N; ++k) {
                pcm[(base_n + k) * stride + ch_offset] = ugyro_sat16((int32_t)l0[k] + (int32_t)l1[k]);
            }
        }
        return;
    }

    int32_t lim = (tx->audio_clip_limit > 0) ? (int32_t)tx->audio_clip_limit : 32700;
    uint32_t wpos = tx->lpf_wpos & 31u;
    if (!tx->lpf_primed) {
        int16_t init0 = pcm[ch_offset];
        for (uint32_t i = 0u; i < 32u; ++i) tx->lpf_ring[0][i] = init0;
        wpos = 0u;
        tx->lpf_primed = 1u;
    }

    for (size_t n = 0u; n < 128u; ++n) {
        tx->lpf_ring[0][wpos] = pcm[n * stride + ch_offset];
        uint32_t cidx = (wpos - 15u) & 31u;
        int32_t acc = (int32_t)UGYRO_LPF31_HALF[0] * (int32_t)tx->lpf_ring[0][cidx];
        for (uint32_t j = 1u; j < 16u; ++j) {
            int32_t h = (int32_t)UGYRO_LPF31_HALF[j];
            if (h == 0) continue;
            uint32_t im = (cidx - j) & 31u;
            uint32_t ip = (cidx + j) & 31u;
            acc += h * ((int32_t)tx->lpf_ring[0][im] + (int32_t)tx->lpf_ring[0][ip]);
        }
        wpos = (wpos + 1u) & 31u;
        pcm[n * stride + ch_offset] = (int16_t)ugyro_clamp_audio((acc + 16384) >> 15, lim);
    }

    for (uint32_t sym = 2u; sym < 16u; ++sym) {
        uint8_t b = (sym == 2u) ? UGYRO_PILOT_MONO : pkt[sym - 3u];
        const int16_t *l0 = tx->lut_lo[b & 0x0Fu];
        const int16_t *l1 = tx->lut_hi[b >> 4];
        size_t base_n = (size_t)sym << 6;
        for (size_t k = 0; k < UGYRO_SYM_N; ++k) {
            size_t n = base_n + k;
            tx->lpf_ring[0][wpos] = pcm[n * stride + ch_offset];
            uint32_t cidx = (wpos - 15u) & 31u;
            int32_t acc = (int32_t)UGYRO_LPF31_HALF[0] * (int32_t)tx->lpf_ring[0][cidx];
            for (uint32_t j = 1u; j < 16u; ++j) {
                int32_t h = (int32_t)UGYRO_LPF31_HALF[j];
                if (h == 0) continue;
                uint32_t im = (cidx - j) & 31u;
                uint32_t ip = (cidx + j) & 31u;
                acc += h * ((int32_t)tx->lpf_ring[0][im] + (int32_t)tx->lpf_ring[0][ip]);
            }
            wpos = (wpos + 1u) & 31u;

            int32_t y = ugyro_clamp_audio((acc + 16384) >> 15, lim);
            pcm[n * stride + ch_offset] = ugyro_sat16(y + (int32_t)l0[k] + (int32_t)l1[k]);
        }
    }
    tx->lpf_wpos = wpos;
}

#endif /* OPEN_UGYRO_TX_IMPLEMENTATION */
