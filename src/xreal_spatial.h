#ifndef XREAL_SPATIAL_H
#define XREAL_SPATIAL_H

#include <stdint.h>
#include <string.h>
#include "xreal_hrtf_data.h"

#if defined(__aarch64__)
#include <arm_neon.h>
#endif

/* Diffuse-field equalized KEMAR HRIRs. Stereo is upmixed to virtual 7.1,
 * then the linear upmix is folded into four FIRs (two input channels x two
 * ears). Native 5.1/7.1 retains each directional speaker. No block latency. */
enum { SPATIAL_ATTACK = 48 }; /* 1 ms at 48 kHz */
struct xreal_spatial {
    float delay[SPATIAL_ATTACK][2];
    float reduction[SPATIAL_ATTACK];
    float peak_reduction;
    int delay_pos, hold;
    float history[8][HRTF_TAPS * 2];
    float filter[2][8][HRTF_TAPS];
    float previous[2][8][HRTF_TAPS];
    int cursor, ready, yaw, channels, fade;
};

static inline void spatial_filters(struct xreal_spatial *s, int channels, int yaw) {
    static const int azimuth[8] = {-30, 30, 0, 0, -145, 145, -90, 90};
    /* Center = common signal; sides/rears = stereo difference. LFE stays in fronts. */
    static const float upmix[8][2] = {
        {0.75f, 0}, {0, 0.75f}, {0.16f, 0.16f}, {0, 0},
        {0.12f, -0.12f}, {-0.12f, 0.12f}, {0.20f, -0.20f}, {-0.20f, 0.20f}
    };
    if (s->channels != channels) memset(s, 0, sizeof(*s));
    if (s->ready) memcpy(s->previous, s->filter, sizeof(s->filter));
    memset(s->filter, 0, sizeof(s->filter));
    for (int c = 0; c < 8; c++) {
        int angle = azimuth[c] + yaw;
        if (angle > 180) angle -= 360;
        if (angle < -180) angle += 360;
        int abs_angle = angle < 0 ? -angle : angle;
        int lo = abs_angle / HRTF_STEP;
        int hi = lo < 36 ? lo + 1 : lo;
        float fraction = (float)(abs_angle % HRTF_STEP) / HRTF_STEP;
        for (int ear = 0; ear < 2; ear++) {
            int data_ear = angle < 0 ? 1-ear : ear;
            for (int tap = 0; tap < HRTF_TAPS; tap++) {
                /* Reversed coefficients match the chronological mirrored history. */
                int t = HRTF_TAPS-1-tap;
                float coefficient = (xreal_hrtf[lo][data_ear][t]*(1-fraction) +
                    xreal_hrtf[hi][data_ear][t]*fraction) / 32768.0f;
                if (channels == 2) {
                    s->filter[ear][0][tap] += coefficient * upmix[c][0] * 0.66f;
                    s->filter[ear][1][tap] += coefficient * upmix[c][1] * 0.66f;
                } else if (c != 3) {
                    s->filter[ear][c][tap] = coefficient * 0.46f;
                }
            }
        }
    }
    s->fade = s->ready ? 240 : 0;
    s->ready = 1;
    s->yaw = yaw;
    s->channels = channels;
}

/* Accumulate both ears together so each history vector is loaded once. */
static inline void spatial_dot(const float *signal, const float *left, const float *right,
                               float *out_left, float *out_right) {
#if defined(__aarch64__)
    float32x4_t l0 = vdupq_n_f32(0), l1 = l0, r0 = l0, r1 = l0;
    for (int k = 0; k < HRTF_TAPS; k += 8) {
        float32x4_t x0 = vld1q_f32(signal+k), x1 = vld1q_f32(signal+k+4);
        l0 = vfmaq_f32(l0, x0, vld1q_f32(left+k));
        l1 = vfmaq_f32(l1, x1, vld1q_f32(left+k+4));
        r0 = vfmaq_f32(r0, x0, vld1q_f32(right+k));
        r1 = vfmaq_f32(r1, x1, vld1q_f32(right+k+4));
    }
    *out_left += vaddvq_f32(vaddq_f32(l0, l1));
    *out_right += vaddvq_f32(vaddq_f32(r0, r1));
#else
    float l = 0, r = 0;
    for (int k = 0; k < HRTF_TAPS; k++) {
        l += signal[k] * left[k];
        r += signal[k] * right[k];
    }
    *out_left += l;
    *out_right += r;
#endif
}

static inline void spatial_render(struct xreal_spatial *s, int32_t *pcm,
                                  int samples, int channels, int yaw) {
    if (!s->ready || s->yaw != yaw || s->channels != channels)
        spatial_filters(s, channels, yaw);
    for (int i = 0; i < samples; i++) {
        int cursor = s->cursor;
        for (int c = 0; c < channels; c++) {
            float sample = pcm[channels*i+c] * (1.0f/2147483648.0f);
            s->history[c][cursor] = s->history[c][cursor+HRTF_TAPS] = sample;
        }
        if (++cursor == HRTF_TAPS) cursor = 0;
        s->cursor = cursor;
        float out[2] = {0, 0}, old[2] = {0, 0};
        for (int c = 0; c < channels; c++) {
            const float *history = s->history[c]+cursor;
            if (channels == 8 && c == 3) {
                float bass = history[HRTF_TAPS-25] * 0.35f;
                out[0] += bass; out[1] += bass;
                old[0] += bass; old[1] += bass;
                continue;
            }
            spatial_dot(history, s->filter[0][c], s->filter[1][c], &out[0], &out[1]);
            if (s->fade) spatial_dot(history, s->previous[0][c], s->previous[1][c], &old[0], &old[1]);
        }
        if (channels == 2) {
            /* Stereo difference speakers can add coherently. Reserve 2 dB,
             * then ramp both ears together before the peak reaches output. */
            int pos = s->delay_pos;
            float peak = 0;
            for (int ear = 0; ear < 2; ear++) {
                float v = out[ear];
                if (s->fade) v += (old[ear]-v) * (s->fade/240.0f);
                v *= 0.794328f;
                out[ear] = s->delay[pos][ear];
                s->delay[pos][ear] = v;
                float mag = v < 0 ? -v : v;
                if (mag > peak) peak = mag;
            }
            float needed = peak > 0.89f ? 1.0f - 0.89f/peak : 0;
            if (needed >= s->peak_reduction * 0.98f) {
                if (needed > s->peak_reduction) s->peak_reduction = needed;
                s->hold = 960; /* 20 ms, including the lookahead */
            } else if (s->hold) {
                s->hold--;
            } else {
                s->peak_reduction *= 0.99974f; /* ~80 ms release */
            }
            /* Average the preceding millisecond without a drifting running sum. */
            float total = 0;
            for (int k = 0; k < SPATIAL_ATTACK; k++) total += s->reduction[k];
            float gain = 1.0f - total / SPATIAL_ATTACK;
            s->reduction[pos] = s->peak_reduction;
            s->delay_pos = (pos+1) % SPATIAL_ATTACK;
            for (int ear = 0; ear < 2; ear++)
                pcm[2*i+ear] = (int32_t)(out[ear] * gain * 2147483648.0f);
            if (s->fade) s->fade--;
            continue;
        }
        for (int ear = 0; ear < 2; ear++) {
            float value = out[ear];
            if (s->fade) value += (old[ear]-value) * (s->fade/240.0f);
            /* Soft knee leaves headroom for coherent multichannel peaks. */
            if (value > 0.8f) value = 0.8f + 0.199999f*(value-0.8f)/(value-0.6f);
            if (value < -0.8f) value = -0.8f - 0.199999f*(value+0.8f)/(0.6f+value);
            pcm[2*i+ear] = (int32_t)(value * 2147483648.0f);
        }
        if (s->fade) s->fade--;
    }
}
#endif
