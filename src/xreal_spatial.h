#ifndef XREAL_SPATIAL_H
#define XREAL_SPATIAL_H

#include <stdint.h>
#include <string.h>
#include "xreal_hrtf_data.h"

#if defined(__aarch64__)
#include <arm_neon.h>
#endif

/* Horizontal-plane equalized, 1/3-octave smoothed minimum-phase KEMAR HRIRs
 * with separate fractional ITD delays. Stereo is upmixed to virtual 7.1 with
 * band-limited surround difference channels, folded into four FIRs (two input
 * channels x two ears). Native 5.1/7.1 retains each directional speaker and
 * phase-aligned LFE. Both modes share a 1 ms lookahead peak limiter. */
enum { SPATIAL_ATTACK = 48 }; /* 1 ms at 48 kHz */
struct xreal_spatial {
    float delay[SPATIAL_ATTACK][2];
    float reduction[SPATIAL_ATTACK];
    float peak_reduction;
    int delay_pos, hold;
    float history[8][HRTF_TAPS * 2];
    float filter[2][8][HRTF_TAPS];
    float previous[2][8][HRTF_TAPS];
    int direct_center, cursor, ready, yaw, channels, fade;
};

static inline float spatial_tap(const float *src, int idx) {
    return (idx >= 0 && idx < HRTF_MIN_TAPS) ? src[idx] : 0.0f;
}

static inline void spatial_filters(struct xreal_spatial *s, int channels, int yaw, int direct_center) {
    static const int azimuth[8] = {-30, 30, 0, 0, -145, 145, -90, 90};
    /* Center = common signal; sides/rears = band-limited stereo difference. */
    static const float upmix[8][2] = {
        {0.75f, 0}, {0, 0.75f}, {0.16f, 0.16f}, {0, 0},
        {0.12f, -0.12f}, {-0.12f, 0.12f}, {0.20f, -0.20f}, {-0.20f, 0.20f}
    };
    if (s->channels != channels) memset(s, 0, sizeof(*s));
    if (s->ready) {
        if (s->fade > 0) {
            float alpha = s->fade / 240.0f;
            for (int ear = 0; ear < 2; ear++)
                for (int c = 0; c < channels; c++)
                    for (int tap = 0; tap < HRTF_TAPS; tap++)
                        s->previous[ear][c][tap] = s->filter[ear][c][tap] +
                            (s->previous[ear][c][tap] - s->filter[ear][c][tap]) * alpha;
        } else {
            memcpy(s->previous, s->filter, sizeof(s->filter));
        }
    }
    memset(s->filter, 0, sizeof(s->filter));
    for (int c = 0; c < 8; c++) {
        if (c == 3) continue;
        int angle = azimuth[c] + yaw;
        if (angle > 180) angle -= 360;
        if (angle < -180) angle += 360;
        int abs_angle = angle < 0 ? -angle : angle;
        int lo = abs_angle / HRTF_STEP;
        int hi = lo < 36 ? lo + 1 : lo;
        float fraction = (float)(abs_angle % HRTF_STEP) / HRTF_STEP;
        for (int ear = 0; ear < 2; ear++) {
            int data_ear = angle < 0 ? 1-ear : ear;
            /* Interpolate time-aligned minimum-phase HRIR and scalar ITD separately
             * to avoid comb-filter dips at intermediate angles. */
            float h_min[HRTF_MIN_TAPS];
            for (int t = 0; t < HRTF_MIN_TAPS; t++) {
                h_min[t] = (xreal_hrtf[lo][data_ear][t]*(1.0f-fraction) +
                    xreal_hrtf[hi][data_ear][t]*fraction) * (1.0f/32768.0f);
            }
            float delay = (xreal_hrtf_delay[lo][data_ear]*(1.0f-fraction) +
                xreal_hrtf_delay[hi][data_ear]*fraction) * (1.0f/16.0f);
            int d_int = (int)delay;
            float frac = delay - (float)d_int;
            float f = 1.0f - frac;
            float w0 = -f*(f-1.0f)*(f-2.0f) * (1.0f/6.0f);
            float w1 = (f+1.0f)*(f-1.0f)*(f-2.0f) * 0.5f;
            float w2 = -(f+1.0f)*f*(f-2.0f) * 0.5f;
            float w3 = (f+1.0f)*f*(f-1.0f) * (1.0f/6.0f);
            float delayed[HRTF_TAPS];
            for (int n = 0; n < HRTF_TAPS; n++) {
                int i0 = n - d_int - 1;
                delayed[n] = w0*spatial_tap(h_min, i0-1) + w1*spatial_tap(h_min, i0) +
                             w2*spatial_tap(h_min, i0+1) + w3*spatial_tap(h_min, i0+2);
            }
            if (channels == 2 && c >= 4) {
                /* Band-limit virtual L-R surrounds (~4.5 kHz 2-pole LPF) so high-frequency
                 * codec noise and sibilance stay clean in the front speakers. */
                float s1 = 0.0f, s2 = 0.0f;
                for (int n = 0; n < HRTF_TAPS; n++) {
                    s1 += 0.45f * (delayed[n] - s1);
                    s2 += 0.45f * (s1 - s2);
                    delayed[n] = s2;
                }
            }
            for (int tap = 0; tap < HRTF_TAPS; tap++) {
                /* Reversed coefficients match the chronological mirrored history. */
                float coefficient = delayed[HRTF_TAPS-1-tap];
                if (channels == 2) {
                    s->filter[ear][0][tap] += coefficient * upmix[c][0] * 0.66f;
                    s->filter[ear][1][tap] += coefficient * upmix[c][1] * 0.66f;
                } else {
                    s->filter[ear][c][tap] = coefficient * 0.46f;
                }
            }
        }
    }
    /* Tame the 14.1 kHz common-mode peak in the stereo upmix only.
     * Fold a -6 dB, Q=3 peaking EQ at 48 kHz into the reversed FIRs.
     * Identical response at both ears, no new buffer or block boundary. */
    if (channels == 2) {
        for (int ear = 0; ear < 2; ++ear) {
            for (int c = 0; c < 2; ++c) {
                float z1 = 0, z2 = 0;
                for (int k = HRTF_TAPS - 1; k >= 0; --k) {
                    float x = s->filter[ear][c][k];
                    float y = 0.90785547f*x + z1;
                    z1 = 0.44259577f*(x-y) + z2;
                    z2 = 0.72268916f*x - 0.63054463f*y;
                    s->filter[ear][c][k] = y;
                }
            }
        }
    }
    /* Keep virtual side cues below the speech sibilance band. Blend to
     * original stereo above it. A symmetric 41-tap lowpass and its exact
     * complement share the 20-sample centre delay; no per-block state. */
    if (channels == 2 && direct_center) {
        static const float lp[21] = {
            -1.1046867866e-19f, 3.0941052919e-05f, 1.6061584258e-04f, 3.8645621807e-04f,
            5.9469922253e-04f, 5.3975930050e-04f, -1.2067827293e-04f, -1.7060727959e-03f,
            -4.3097733893e-03f, -7.5620759190e-03f, -1.0456867450e-02f, -1.1356144784e-02f,
            -8.2526056797e-03f, 7.1438310837e-04f, 1.6603574094e-02f, 3.9081016584e-02f,
            6.6122393373e-02f, 9.4174745543e-02f, 1.1880525467e-01f, 1.3569603876e-01f,
            1.4170868105e-01f
        };
        float delta[HRTF_TAPS];
        for (int k = 0; k < HRTF_TAPS; ++k) {
            float side = 0.25f * ((s->filter[0][0][k] - s->filter[0][1][k])
                                + (s->filter[1][1][k] - s->filter[1][0][k]));
            float mid = k == HRTF_TAPS - 1 - HRTF_BASE_DELAY ? 0.30f : 0.0f;
            delta[k] = 0.35f * (side - mid);
        }
        for (int k = 0; k < HRTF_TAPS; ++k) {
            float mid = k == HRTF_TAPS - 1 - HRTF_BASE_DELAY ? 0.30f : 0.0f;
            float diff = 0;
            for (int j = -20; j <= 20; ++j)
                if (k+j >= 0 && k+j < HRTF_TAPS)
                    diff += lp[20-(j < 0 ? -j : j)] * delta[k+j];
            s->filter[0][0][k] = s->filter[1][1][k] = 2*mid + diff;
            s->filter[0][1][k] = s->filter[1][0][k] = -diff;
        }
        /* Same zero-phase high shelf for both ears. A centred 5-tap
         * binomial mixed with dry preserves DC and tends to -3 dB.
         * Fold into FIR once; no extra per-sample work or delay. */
        for (int ear = 0; ear < 2; ++ear) {
            for (int c = 0; c < 2; ++c) {
                float tmp[HRTF_TAPS + 4] = {0};
                float *h = s->filter[ear][c];
                memcpy(tmp + 2, h, sizeof(s->filter[ear][c]));
                for (int k = 0; k < HRTF_TAPS; ++k) {
                    float low = (tmp[k] + tmp[k+4] + 4*(tmp[k+1]+tmp[k+3]) + 6*tmp[k+2]) / 16;
                    h[k] += 0.29205422f * (low - h[k]);
                }
            }
        }
    }
    s->fade = s->ready ? 240 : 0;
    s->ready = 1;
    s->direct_center = direct_center;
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
                                  int samples, int channels, int yaw, int direct_center) {
    if (!s->ready || s->direct_center != direct_center || s->yaw != yaw || s->channels != channels)
        spatial_filters(s, channels, yaw, direct_center);
    float pre_scale = channels == 2 ? 0.794328f : 1.0f;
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
                float bass = history[HRTF_TAPS-1-HRTF_BASE_DELAY] * 0.35f;
                out[0] += bass; out[1] += bass;
                old[0] += bass; old[1] += bass;
                continue;
            }
            spatial_dot(history, s->filter[0][c], s->filter[1][c], &out[0], &out[1]);
            if (s->fade) spatial_dot(history, s->previous[0][c], s->previous[1][c], &old[0], &old[1]);
        }
        /* Shared 1 ms lookahead peak limiter prevents clipping and HF aliasing
         * in both virtual stereo upmix and native 5.1/7.1 modes. */
        int pos = s->delay_pos;
        float peak = 0;
        for (int ear = 0; ear < 2; ear++) {
            float v = out[ear];
            if (s->fade) v += (old[ear]-v) * (s->fade/240.0f);
            v *= pre_scale;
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
        for (int ear = 0; ear < 2; ear++) {
            float v = out[ear] * gain;
            if (v > 0.999999f) v = 0.999999f;
            if (v < -0.999999f) v = -0.999999f;
            pcm[2*i+ear] = (int32_t)(v * 2147483648.0f);
        }
        if (s->fade) s->fade--;
    }
}
#endif
