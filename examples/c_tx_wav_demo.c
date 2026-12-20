/*
 * examples/c_tx_wav_demo.c — Host C99 Demo & Cross-Language Interop Generator
 *
 * SPDX-License-Identifier: LicenseRef-MITNC-1.0
 *
 * Compiles with zero external libraries (not even -lm!):
 *   cc -O2 -std=c99 -Wall -Wextra -Werror -Iinclude examples/c_tx_wav_demo.c -o c_tx_wav_demo
 *   ./c_tx_wav_demo stereo out_stereo.wav
 *   ./c_tx_wav_demo mono   out_mono.wav
 *   ./c_tx_wav_demo stress out_stress.wav  (0 dBFS clipping + 20-23 kHz ultrasonic interference)
 */
#define OPEN_UGYRO_TX_IMPLEMENTATION
#include "open_ugyro_tx.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void write_u16_le(FILE *f, uint16_t v) {
    uint8_t b[2] = { (uint8_t)(v & 0xFFu), (uint8_t)(v >> 8) };
    fwrite(b, 1, 2, f);
}

static void write_u32_le(FILE *f, uint32_t v) {
    uint8_t b[4] = {
        (uint8_t)(v & 0xFFu), (uint8_t)((v >> 8) & 0xFFu),
        (uint8_t)((v >> 16) & 0xFFu), (uint8_t)((v >> 24) & 0xFFu)
    };
    fwrite(b, 1, 4, f);
}

static void write_wav_header(FILE *f, uint16_t nch, uint32_t sample_rate, uint32_t total_frames) {
    uint32_t data_bytes = total_frames * (uint32_t)nch * 2u;
    fwrite("RIFF", 1, 4, f);
    write_u32_le(f, 36u + data_bytes);
    fwrite("WAVEfmt ", 1, 8, f);
    write_u32_le(f, 16u);
    write_u16_le(f, 1u); /* PCM */
    write_u16_le(f, nch);
    write_u32_le(f, sample_rate);
    write_u32_le(f, sample_rate * (uint32_t)nch * 2u);
    write_u16_le(f, (uint16_t)(nch * 2u));
    write_u16_le(f, 16u);
    fwrite("data", 1, 4, f);
    write_u32_le(f, data_bytes);
}

/* Simple deterministic triangle tone to simulate audible scratch speech/music without <math.h> */
static int16_t synth_tone(uint32_t n, uint32_t period, int32_t amp) {
    uint32_t p = n % period;
    uint32_t half = period / 2u;
    int32_t tri = (p < half) ? (int32_t)(p * 2u) - (int32_t)half
                             : (int32_t)(period - p) * 2 - (int32_t)half;
    return (int16_t)((tri * amp) / (int32_t)half);
}

int main(int argc, char **argv) {
    if (argc < 3) {
        fprintf(stderr, "Usage: %s <stereo|mono|stress> <output.wav>\n", argv[0]);
        return 1;
    }
    int is_mono = (strcmp(argv[1], "mono") == 0);
    int is_stress = (strcmp(argv[1], "stress") == 0);
    if (!is_mono && !is_stress && strcmp(argv[1], "stereo") != 0) {
        fprintf(stderr, "Mode must be 'stereo', 'mono', or 'stress'\n");
        return 1;
    }

    const uint32_t lead_in = 277u; /* arbitrary non-aligned start offset */
    const uint32_t n_pages = 64u;  /* ~1.37 s (> 32 pages so full UG2 descriptor arrives) */
    const uint32_t total_frames = lead_in + n_pages * UGYRO_PAGE_N;

    FILE *f = fopen(argv[2], "wb");
    if (!f) {
        perror("fopen");
        return 1;
    }
    write_wav_header(f, 2u, UGYRO_SAMPLE_RATE_HZ, total_frames);

    /* Write lead-in audible audio */
    for (uint32_t i = 0; i < lead_in; ++i) {
        int16_t lr[2] = { synth_tone(i, 96u, 8000), synth_tone(i, 64u, 7500) };
        fwrite(lr, sizeof(int16_t), 2, f);
    }

    ugyro_tx_t tx;
    if (!is_mono) {
        /* 200 Hz stereo hot-shoe IMU: scale = 65.5 LSB/dps (1048 Q4), orientation = "YXz", readout = 15.0 ms */
        ugyro_tx_init(&tx, UGYRO_DEFAULT_AMP16, "ESP32-HotShoe", 200u, 1u, 0u, 1048u, "YXz", 0u, 1500u, 20);
    } else {
        /* 47 Hz mono TRS IMU on Right channel (Left keeps untouched scratch/LTC audio) */
        ugyro_tx_init(&tx, UGYRO_DEFAULT_AMP16, "RP2040-Mono", 47u, 1u, UGYRO_FLAG_MONO, 1048u, "zyX", 0u, 1200u, -40);
    }

    int16_t page_lr[UGYRO_PAGE_N * 2u];
    uint16_t imu_seq = 1000u;

    for (uint32_t pg = 0; pg < n_pages; ++pg) {
        uint32_t base_idx = lead_in + pg * UGYRO_PAGE_N;
        for (uint32_t n = 0; n < UGYRO_PAGE_N; ++n) {
            uint32_t idx = base_idx + n;
            if (is_stress) {
                /* Extreme stress: L = 0 dBFS hard-clipped 1 kHz square wave;
                 * R = 0 dBFS 20 kHz + 22 kHz ultrasonic carrier interference (pure Q15 LUT, no <math.h>) */
                page_lr[n * 2u] = ((idx % 48u) < 24u) ? 32767 : -32768;
                int32_t u20 = (int32_t)UGYRO_COS48_Q15[(idx * 20u) % 48u];
                int32_t u22 = (int32_t)UGYRO_COS48_Q15[(idx * 22u) % 48u];
                page_lr[n * 2u + 1u] = (int16_t)((u20 + u22) / 2);
            } else {
                page_lr[n * 2u]      = synth_tone(idx, 96u, 8000);
                page_lr[n * 2u + 1u] = synth_tone(idx, 64u, 7500);
            }
        }

        if (!is_mono) {
            ugyro_sample_i16_t samps[4];
            for (uint8_t s = 0; s < 4u; ++s) {
                int16_t k = (int16_t)(pg * 4u + s);
                samps[s].gx = (int16_t)(k * 6 - 300);
                samps[s].gy = (int16_t)(-k * 4 + 200);
                samps[s].gz = (int16_t)(k * 3);
            }
            uint8_t pkt[26];
            ugyro_tx_pack_stereo(&tx, imu_seq, samps, 4u, pkt);
            ugyro_tx_modulate_stereo_i16(&tx, pkt, page_lr, 1);
            imu_seq = (uint16_t)(imu_seq + 4u);
        } else {
            ugyro_sample_i16_t s = {
                (int16_t)((int32_t)pg * 20 - 500),
                (int16_t)(-(int32_t)pg * 15 + 300),
                (int16_t)((int32_t)pg * 11)
            };
            uint8_t pkt[13];
            ugyro_tx_pack_mono(&tx, imu_seq, s, pkt);
            /* Inject into Right channel (offset=1, stride=2) leaving Left channel untouched */
            ugyro_tx_modulate_mono_i16(&tx, pkt, page_lr, 2u, 1u, 1);
            imu_seq = (uint16_t)(imu_seq + 1u);
        }

        fwrite(page_lr, sizeof(int16_t), UGYRO_PAGE_N * 2u, f);
    }

    fclose(f);
    printf("Wrote %s Open uGyro v2 WAV: %s (%u frames, %u pages)\n",
           is_mono ? "Mono (0xA9)" : (is_stress ? "Stereo Stress (0xA7)" : "Stereo (0xA7)"),
           argv[2], total_frames, n_pages);
    return 0;
}
