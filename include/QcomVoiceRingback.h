/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Integer-only (GPR-only, zero FP/NEON) 48 kHz local cellular ringback synthesizer.
 * Generates 450 Hz ITU/3GPP ringback (1.0 s tone, 4.0 s silence = 5.0 s cadence),
 * smoothed with a 16 ms ramp-in/out envelope, peak below -24 dBFS (~2048 in int16).
 */
#ifndef QCOM_VOICE_RINGBACK_H
#define QCOM_VOICE_RINGBACK_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define QCOM_RINGBACK_RATE_HZ         48000u
#define QCOM_RINGBACK_ON_FRAMES       48000u   /* 1.0 s active tone */
#define QCOM_RINGBACK_CYCLE_FRAMES    240000u  /* 5.0 s full cadence (1 s on, 4 s off) */
#define QCOM_RINGBACK_RAMP_FRAMES     768u     /* 16 ms fade-in / fade-out */
#define QCOM_RINGBACK_PEAK_I16        1800u    /* ~ -25.2 dBFS (safe for earpiece) */

typedef struct {
    uint32_t frame;
} QcomVoiceRingback;

static inline void qcom_voice_ringback_reset(QcomVoiceRingback *rb) {
    if (rb) rb->frame = 0u;
}

/* Bhaskara I rational sine approximation at 450 Hz / 48 kHz (450/48000 = 3/320 cycles/frame). */
static inline int16_t qcom_voice_ringback_next_i16(QcomVoiceRingback *rb) {
    if (!rb) return 0;
    const uint32_t i = rb->frame;
    if (++rb->frame >= QCOM_RINGBACK_CYCLE_FRAMES) {
        rb->frame = 0u;
    }
    if (i >= QCOM_RINGBACK_ON_FRAMES) {
        return 0;
    }

    const uint32_t phase = (i * 3u) % 320u;
    const uint32_t x = phase % 160u;
    const uint32_t prod = x * (160u - x);
    uint32_t ramp = QCOM_RINGBACK_RAMP_FRAMES;
    if (i < QCOM_RINGBACK_RAMP_FRAMES) {
        ramp = i;
    } else if ((QCOM_RINGBACK_ON_FRAMES - 1u - i) < QCOM_RINGBACK_RAMP_FRAMES) {
        ramp = QCOM_RINGBACK_ON_FRAMES - 1u - i;
    }

    const uint64_t num = (uint64_t)QCOM_RINGBACK_PEAK_I16 * 16u * prod * ramp;
    const uint64_t den = (uint64_t)(5u * 160u * 160u - 4u * prod) * QCOM_RINGBACK_RAMP_FRAMES;
    const int32_t mag = (int32_t)(num / den);
    return (int16_t)(phase >= 160u ? -mag : mag);
}

/* Fills an interleaved int16 PCM buffer (1 = mono, 2 = stereo duplicated to both slots). */
static inline void qcom_voice_ringback_fill_i16(QcomVoiceRingback *rb, int16_t *pcm,
                                                uint32_t frames, uint32_t channels) {
    if (!rb || !pcm || channels == 0u) return;
    for (uint32_t f = 0u; f < frames; ++f) {
        const int16_t s = qcom_voice_ringback_next_i16(rb);
        for (uint32_t c = 0u; c < channels; ++c) {
            pcm[f * channels + c] = s;
        }
    }
}

#ifdef __cplusplus
}
#endif

#endif /* QCOM_VOICE_RINGBACK_H */
