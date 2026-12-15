/*
 * open_ugyro_tx.h — Open uGyro v2 (UGYRO-2) Zero-Dependency Single-Header C99 Transmitter
 *
 * SPDX-License-Identifier: MIT OR Apache-2.0
 *
 * Designed for embedded MCUs (ESP32, RP2040, STM32) and camera firmware:
 *   - 100% pure integer C99 (no <math.h>, no FPU required, freestanding-friendly)
 *   - 4 KiB precomputed nibble LUT (lut_lo[16][64] + lut_hi[16][64])
 *   - Supports Stereo 0xA7 (up to 6 samples/page, ~250 Hz) and Mono 0xA9 (1 sample/page, 46.875 Hz)
 *   - Built-in 5-tap zero-phase halfband LPF for audible-safe mixing into live scratch audio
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
    int16_t lut_lo[16][UGYRO_SYM_N];
    int16_t lut_hi[16][UGYRO_SYM_N];
    uint8_t desc[32];
    uint8_t pg_seq;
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
 *   apply_lpf != 0 : Mixes into existing live scratch audio with the 5-tap halfband LPF (audible-safe).
 *   apply_lpf == 0 : Writes pure ultrasonic waveform into sym 2..15 (zeroing sym 0..1 guard window).
 */
void ugyro_tx_modulate_stereo_i16(
    const ugyro_tx_t *tx,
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
    const ugyro_tx_t *tx,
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
    const ugyro_tx_t *tx,
    const uint8_t pkt[26],
    int16_t pcm_lr[UGYRO_PAGE_N * 2u],
    int apply_lpf
) {
    if (!apply_lpf) {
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

    int32_t l3 = pcm_lr[125u * 2u], l2 = pcm_lr[126u * 2u], l1 = pcm_lr[127u * 2u];
    int32_t r3 = pcm_lr[125u * 2u + 1u], r2 = pcm_lr[126u * 2u + 1u], r1 = pcm_lr[127u * 2u + 1u];

    for (uint32_t sym = 2u; sym < 16u; ++sym) {
        uint8_t bL = (sym == 2u) ? UGYRO_PILOT_STEREO_L : pkt[sym - 3u];
        uint8_t bR = (sym == 2u) ? UGYRO_PILOT_STEREO_R : pkt[10u + sym];
        const int16_t *ll0 = tx->lut_lo[bL & 0x0Fu];
        const int16_t *ll1 = tx->lut_hi[bL >> 4];
        const int16_t *rl0 = tx->lut_lo[bR & 0x0Fu];
        const int16_t *rl1 = tx->lut_hi[bR >> 4];

        uint32_t base_n = sym << 6;
        for (uint32_t k = 0; k < UGYRO_SYM_N; ++k) {
            uint32_t n  = base_n + k;
            uint32_t n1 = (n + 1u < UGYRO_PAGE_N) ? (n + 1u) : (UGYRO_PAGE_N - 1u);
            uint32_t n3 = (n + 3u < UGYRO_PAGE_N) ? (n + 3u) : (UGYRO_PAGE_N - 1u);

            int32_t cL  = pcm_lr[n * 2u];
            int32_t cR  = pcm_lr[n * 2u + 1u];
            int32_t xL1 = pcm_lr[n1 * 2u];
            int32_t xR1 = pcm_lr[n1 * 2u + 1u];
            int32_t xL3 = pcm_lr[n3 * 2u];
            int32_t xR3 = pcm_lr[n3 * 2u + 1u];

            int32_t yL = ((cL << 4) + ((l1 + xL1) * 9) - (l3 + xL3) + 16) >> 5;
            int32_t yR = ((cR << 4) + ((r1 + xR1) * 9) - (r3 + xR3) + 16) >> 5;

            pcm_lr[n * 2u]      = ugyro_sat16(yL + (int32_t)ll0[k] + (int32_t)ll1[k]);
            pcm_lr[n * 2u + 1u] = ugyro_sat16(yR + (int32_t)rl0[k] + (int32_t)rl1[k]);

            l3 = l2; l2 = l1; l1 = cL;
            r3 = r2; r2 = r1; r1 = cR;
        }
    }
}

void ugyro_tx_modulate_mono_i16(
    const ugyro_tx_t *tx,
    const uint8_t pkt[13],
    int16_t *pcm,
    size_t stride,
    size_t ch_offset,
    int apply_lpf
) {
    if (!apply_lpf) {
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

    int32_t p3 = pcm[125u * stride + ch_offset];
    int32_t p2 = pcm[126u * stride + ch_offset];
    int32_t p1 = pcm[127u * stride + ch_offset];

    for (uint32_t sym = 2u; sym < 16u; ++sym) {
        uint8_t b = (sym == 2u) ? UGYRO_PILOT_MONO : pkt[sym - 3u];
        const int16_t *l0 = tx->lut_lo[b & 0x0Fu];
        const int16_t *l1 = tx->lut_hi[b >> 4];
        size_t base_n = (size_t)sym << 6;
        for (size_t k = 0; k < UGYRO_SYM_N; ++k) {
            size_t n  = base_n + k;
            size_t n1 = (n + 1u < UGYRO_PAGE_N) ? (n + 1u) : (UGYRO_PAGE_N - 1u);
            size_t n3 = (n + 3u < UGYRO_PAGE_N) ? (n + 3u) : (UGYRO_PAGE_N - 1u);

            int32_t c  = pcm[n * stride + ch_offset];
            int32_t x1 = pcm[n1 * stride + ch_offset];
            int32_t x3 = pcm[n3 * stride + ch_offset];
            int32_t y  = ((c << 4) + ((p1 + x1) * 9) - (p3 + x3) + 16) >> 5;

            pcm[n * stride + ch_offset] = ugyro_sat16(y + (int32_t)l0[k] + (int32_t)l1[k]);
            p3 = p2; p2 = p1; p1 = c;
        }
    }
}

#endif /* OPEN_UGYRO_TX_IMPLEMENTATION */
