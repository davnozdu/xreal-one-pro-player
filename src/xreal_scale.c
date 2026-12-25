#include "xreal_scale.h"

#include <arm_neon.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>

enum { SCALE_THREADS = 4 };

struct pixel_group {
    uint8x16_t luma_idx0, luma_idx1;
    uint8x16_t chroma_idx0, chroma_idx1;
    int luma_base, chroma_base;
};

struct yuv_matrix {
    int16_t y_offset, y_gain, r_v, g_u, g_v, b_u;
};

struct scale_job {
    int copy_i420, range;
    const uint8_t *plane;
    int plane_stride, plane_height;
    const AVFrame *frame;
    uint8_t *pixels;
    int dst_stride;
    int width, height;
    int dst_x, dst_y;
    int fb_w, fb_h;
    int clipped;
    int rgb565;
    struct yuv_matrix matrix;
};

struct xreal_scale {
    int width, output_width, downscale;
    int pool_ready;
    int stop;
    unsigned generation;
    int pending;
    pthread_mutex_t lock;
    pthread_cond_t start_cond;
    pthread_cond_t done_cond;
    pthread_t workers[SCALE_THREADS - 1];
    struct scale_job job;
    struct pixel_group groups[];
};

struct worker_arg {
    struct xreal_scale *s;
    int id;
};

static uint8x8x4_t to_bgra(uint8x8_t y, uint8x8_t u, uint8x8_t v, struct yuv_matrix m) {
    int16x8_t luma = vreinterpretq_s16_u16(vmovl_u8(y));
    int16x8_t cb = vreinterpretq_s16_u16(vmovl_u8(u));
    int16x8_t cr = vreinterpretq_s16_u16(vmovl_u8(v));
    luma = vmaxq_s16(vsubq_s16(luma, vdupq_n_s16(m.y_offset)), vdupq_n_s16(0));
    luma = vmulq_n_s16(luma, m.y_gain);
    cb = vsubq_s16(cb, vdupq_n_s16(128));
    cr = vsubq_s16(cr, vdupq_n_s16(128));
    int16x8_t red = vmlaq_n_s16(luma, cr, m.r_v);
    int16x8_t green = vmlaq_n_s16(vmlaq_n_s16(luma, cb, m.g_u), cr, m.g_v);
    int16x8_t blue = vmlaq_n_s16(luma, cb, m.b_u);
    return (uint8x8x4_t){{vqrshrun_n_s16(blue, 5), vqrshrun_n_s16(green, 5),
                          vqrshrun_n_s16(red, 5), vdup_n_u8(255)}};
}

static inline void blend_rows_neon(uint8_t *dst, const uint8_t *a, const uint8_t *b, size_t bytes) {
    size_t i = 0;
    for (; i + 64 <= bytes; i += 64) {
        vst1q_u8(dst + i,      vrhaddq_u8(vld1q_u8(a + i),      vld1q_u8(b + i)));
        vst1q_u8(dst + i + 16, vrhaddq_u8(vld1q_u8(a + i + 16), vld1q_u8(b + i + 16)));
        vst1q_u8(dst + i + 32, vrhaddq_u8(vld1q_u8(a + i + 32), vld1q_u8(b + i + 32)));
        vst1q_u8(dst + i + 48, vrhaddq_u8(vld1q_u8(a + i + 48), vld1q_u8(b + i + 48)));
    }
    for (; i + 16 <= bytes; i += 16) {
        vst1q_u8(dst + i, vrhaddq_u8(vld1q_u8(a + i), vld1q_u8(b + i)));
    }
}

static inline uint16x8_t to_rgb565(uint8x8_t y, uint8x8_t u, uint8x8_t v,
                                   struct yuv_matrix m, uint8x8_t dither) {
    int16x8_t luma = vreinterpretq_s16_u16(vmovl_u8(y));
    int16x8_t cb = vreinterpretq_s16_u16(vmovl_u8(u));
    int16x8_t cr = vreinterpretq_s16_u16(vmovl_u8(v));
    luma = vmaxq_s16(vsubq_s16(luma, vdupq_n_s16(m.y_offset)), vdupq_n_s16(0));
    luma = vmulq_n_s16(luma, m.y_gain);
    cb = vsubq_s16(cb, vdupq_n_s16(128));
    cr = vsubq_s16(cr, vdupq_n_s16(128));
    int16x8_t red = vmlaq_n_s16(luma, cr, m.r_v);
    int16x8_t green = vmlaq_n_s16(vmlaq_n_s16(luma, cb, m.g_u), cr, m.g_v);
    int16x8_t blue = vmlaq_n_s16(luma, cb, m.b_u);
    uint8x8_t r8 = vqadd_u8(vqrshrun_n_s16(red, 5), dither);
    uint8x8_t g8 = vqadd_u8(vqrshrun_n_s16(green, 5), vshr_n_u8(dither, 1));
    uint8x8_t b8 = vqadd_u8(vqrshrun_n_s16(blue, 5), dither);
    uint16x8_t r5 = vshll_n_u8(vshr_n_u8(r8, 3), 11);
    uint16x8_t g6 = vshll_n_u8(vshr_n_u8(g8, 2), 5);
    uint16x8_t b5 = vmovl_u8(vshr_n_u8(b8, 3));
    return vorrq_u16(vorrq_u16(r5, g6), b5);
}

static inline void blend_rows_rgb565_neon(uint8_t *dst, const uint8_t *a, const uint8_t *b, size_t bytes) {
    const uint16x8_t mask = vdupq_n_u16(0xF7DEu);
    size_t i = 0;
    for (; i + 32 <= bytes; i += 32) {
        uint16x8_t a0 = vld1q_u16((const uint16_t *)(a + i));
        uint16x8_t b0 = vld1q_u16((const uint16_t *)(b + i));
        uint16x8_t a1 = vld1q_u16((const uint16_t *)(a + i + 16));
        uint16x8_t b1 = vld1q_u16((const uint16_t *)(b + i + 16));
        vst1q_u16((uint16_t *)(dst + i),
                  vaddq_u16(vandq_u16(a0, b0), vshrq_n_u16(vandq_u16(veorq_u16(a0, b0), mask), 1)));
        vst1q_u16((uint16_t *)(dst + i + 16),
                  vaddq_u16(vandq_u16(a1, b1), vshrq_n_u16(vandq_u16(veorq_u16(a1, b1), mask), 1)));
    }
    for (; i + 16 <= bytes; i += 16) {
        uint16x8_t a0 = vld1q_u16((const uint16_t *)(a + i));
        uint16x8_t b0 = vld1q_u16((const uint16_t *)(b + i));
        vst1q_u16((uint16_t *)(dst + i),
                  vaddq_u16(vandq_u16(a0, b0), vshrq_n_u16(vandq_u16(veorq_u16(a0, b0), mask), 1)));
    }
    for (; i + 2 <= bytes; i += 2) {
        uint16_t a0 = *(const uint16_t *)(a + i);
        uint16_t b0 = *(const uint16_t *)(b + i);
        *(uint16_t *)(dst + i) = (uint16_t)((a0 & b0) + (((a0 ^ b0) & 0xF7DEu) >> 1));
    }
}

static void render_band_rgb565(const struct xreal_scale *s, int row_begin, int row_end) {
    static const uint8_t dither_even[8] = {0, 4, 0, 4, 0, 4, 0, 4};
    static const uint8_t dither_odd[8]  = {6, 2, 6, 2, 6, 2, 6, 2};
    const uint8x8_t d_even = vld1_u8(dither_even);
    const uint8x8_t d_odd  = vld1_u8(dither_odd);
    const struct scale_job *j = &s->job;
    const AVFrame *f = j->frame;
    const int width = j->width;
    const int height = j->height;
    const int groups = width / 16;
    const struct yuv_matrix m = j->matrix;
    const size_t row_bytes = (size_t)width * 2;
    const size_t dst_stride = (size_t)j->dst_stride;

    if (f->width == width && f->height == height) {
        /* Fast 1:1 native RGB565 path (e.g. 1920x1080 -> 1920x1080): zero vqtbl, zero vrhadd. */
        for (int row = row_begin; row < row_end; row++) {
            const uint8_t *luma = f->data[0] + row * f->linesize[0];
            const uint8_t *cb = f->data[1] + (row >> 1) * f->linesize[1];
            const uint8_t *cr = f->data[2] + (row >> 1) * f->linesize[2];
            uint8x8_t dith = (row & 1) ? d_odd : d_even;
            uint16_t *dst = (uint16_t *)(j->pixels + (size_t)row * dst_stride);
            for (int g = 0; g < groups; g++) {
                uint8x16_t yy = vld1q_u8(luma);
                uint8x8_t u8 = vld1_u8(cb);
                uint8x8_t v8 = vld1_u8(cr);
                uint8x8x2_t uu = vzip_u8(u8, u8);
                uint8x8x2_t vv = vzip_u8(v8, v8);
                vst1q_u16(dst,     to_rgb565(vget_low_u8(yy),  uu.val[0], vv.val[0], m, dith));
                vst1q_u16(dst + 8, to_rgb565(vget_high_u8(yy), uu.val[1], vv.val[1], m, dith));
                luma += 16;
                cb += 8;
                cr += 8;
                dst += 16;
            }
        }
        return;
    }

    int previous = -1;
    uint8_t *prev_out = NULL;
    uint8_t *pending_blend = NULL;

    for (int row = row_begin; row < row_end; row++) {
        int y = row * f->height / height;
        uint8_t *out = j->pixels + (size_t)row * dst_stride;
        if (y == previous && prev_out) {
            if (!pending_blend && row + 1 < row_end) {
                pending_blend = out;
            } else {
                memcpy(out, prev_out, row_bytes);
            }
            continue;
        }
        const uint8_t *luma = f->data[0] + y * f->linesize[0];
        const uint8_t *cb = f->data[1] + (y >> 1) * f->linesize[1];
        const uint8_t *cr = f->data[2] + (y >> 1) * f->linesize[2];
        uint8x8_t dith = (row & 1) ? d_odd : d_even;
        uint16_t *dst = (uint16_t *)out;
        for (int g = 0; g < groups; g++) {
            struct pixel_group map = s->groups[g];
            uint8x16_t yy, uu, vv;
            if (s->downscale) {
                const uint8_t *lp = luma + map.luma_base;
                const uint8_t *up = cb + map.chroma_base;
                const uint8_t *vp = cr + map.chroma_base;
                uint8x16x4_t lsrc = {{vld1q_u8(lp), vld1q_u8(lp + 16), vld1q_u8(lp + 32), vld1q_u8(lp + 48)}};
                uint8x16x2_t usrc = {{vld1q_u8(up), vld1q_u8(up + 16)}};
                uint8x16x2_t vsrc = {{vld1q_u8(vp), vld1q_u8(vp + 16)}};
                yy = vrhaddq_u8(vqtbl4q_u8(lsrc, map.luma_idx0), vqtbl4q_u8(lsrc, map.luma_idx1));
                uu = vrhaddq_u8(vqtbl2q_u8(usrc, map.chroma_idx0), vqtbl2q_u8(usrc, map.chroma_idx1));
                vv = vrhaddq_u8(vqtbl2q_u8(vsrc, map.chroma_idx0), vqtbl2q_u8(vsrc, map.chroma_idx1));
            } else {
                uint8x16_t lsrc = vld1q_u8(luma + map.luma_base);
                uint8x16_t usrc = vld1q_u8(cb + map.chroma_base);
                uint8x16_t vsrc = vld1q_u8(cr + map.chroma_base);
                yy = vrhaddq_u8(vqtbl1q_u8(lsrc, map.luma_idx0), vqtbl1q_u8(lsrc, map.luma_idx1));
                uu = vrhaddq_u8(vqtbl1q_u8(usrc, map.chroma_idx0), vqtbl1q_u8(usrc, map.chroma_idx1));
                vv = vrhaddq_u8(vqtbl1q_u8(vsrc, map.chroma_idx0), vqtbl1q_u8(vsrc, map.chroma_idx1));
            }
            vst1q_u16(dst,     to_rgb565(vget_low_u8(yy),  vget_low_u8(uu),  vget_low_u8(vv),  m, dith));
            vst1q_u16(dst + 8, to_rgb565(vget_high_u8(yy), vget_high_u8(uu), vget_high_u8(vv), m, dith));
            dst += 16;
        }
        if (pending_blend && prev_out) {
            blend_rows_rgb565_neon(pending_blend, prev_out, out, row_bytes);
            pending_blend = NULL;
        }
        previous = y;
        prev_out = out;
    }
    if (pending_blend && prev_out) {
        memcpy(pending_blend, prev_out, row_bytes);
    }
}

static void render_band_rgb565_clipped(const struct xreal_scale *s, int row_begin, int row_end) {
    static const uint8_t dither_even[8] = {0, 4, 0, 4, 0, 4, 0, 4};
    static const uint8_t dither_odd[8]  = {6, 2, 6, 2, 6, 2, 6, 2};
    const uint8x8_t d_even = vld1_u8(dither_even);
    const uint8x8_t d_odd  = vld1_u8(dither_odd);
    const struct scale_job *j = &s->job;
    const AVFrame *f = j->frame;
    const int width = j->width;
    const int height = j->height;
    const int dst_x = j->dst_x;
    const int dst_y = j->dst_y;
    const int fb_w = j->fb_w;
    const int groups = width / 16;
    const struct yuv_matrix m = j->matrix;
    const size_t dst_stride = (size_t)j->dst_stride;

    int vis_x0 = dst_x < 0 ? 0 : dst_x;
    int vis_x1 = dst_x + width > fb_w ? fb_w : dst_x + width;
    if (vis_x0 >= vis_x1) return;
    const size_t vis_bytes = (size_t)(vis_x1 - vis_x0) * 2;

    int g_first = (vis_x0 - dst_x) / 16;
    int g_last  = (vis_x1 - dst_x + 15) / 16;
    if (g_first < 0) g_first = 0;
    if (g_last > groups) g_last = groups;

    int previous = -1;
    uint8_t *prev_out = NULL;
    uint8_t *pending_blend = NULL;

    for (int row = row_begin; row < row_end; row++) {
        int fb_row = dst_y + row;
        int y = row * f->height / height;
        uint8_t *out_vis = j->pixels + (size_t)fb_row * dst_stride + (size_t)vis_x0 * 2;
        if (y == previous && prev_out) {
            if (!pending_blend && row + 1 < row_end) {
                pending_blend = out_vis;
            } else {
                memcpy(out_vis, prev_out, vis_bytes);
            }
            continue;
        }
        const uint8_t *luma = f->data[0] + y * f->linesize[0];
        const uint8_t *cb = f->data[1] + (y >> 1) * f->linesize[1];
        const uint8_t *cr = f->data[2] + (y >> 1) * f->linesize[2];
        uint8x8_t dith = (fb_row & 1) ? d_odd : d_even;
        uint16_t *fb_line = (uint16_t *)(j->pixels + (size_t)fb_row * dst_stride);

        for (int g = g_first; g < g_last; g++) {
            int gx0 = dst_x + g * 16;
            struct pixel_group map = s->groups[g];
            uint8x16_t yy, uu, vv;
            if (s->downscale) {
                const uint8_t *lp = luma + map.luma_base;
                const uint8_t *up = cb + map.chroma_base;
                const uint8_t *vp = cr + map.chroma_base;
                uint8x16x4_t lsrc = {{vld1q_u8(lp), vld1q_u8(lp + 16), vld1q_u8(lp + 32), vld1q_u8(lp + 48)}};
                uint8x16x2_t usrc = {{vld1q_u8(up), vld1q_u8(up + 16)}};
                uint8x16x2_t vsrc = {{vld1q_u8(vp), vld1q_u8(vp + 16)}};
                yy = vrhaddq_u8(vqtbl4q_u8(lsrc, map.luma_idx0), vqtbl4q_u8(lsrc, map.luma_idx1));
                uu = vrhaddq_u8(vqtbl2q_u8(usrc, map.chroma_idx0), vqtbl2q_u8(usrc, map.chroma_idx1));
                vv = vrhaddq_u8(vqtbl2q_u8(vsrc, map.chroma_idx0), vqtbl2q_u8(vsrc, map.chroma_idx1));
            } else {
                uint8x16_t lsrc = vld1q_u8(luma + map.luma_base);
                uint8x16_t usrc = vld1q_u8(cb + map.chroma_base);
                uint8x16_t vsrc = vld1q_u8(cr + map.chroma_base);
                yy = vrhaddq_u8(vqtbl1q_u8(lsrc, map.luma_idx0), vqtbl1q_u8(lsrc, map.luma_idx1));
                uu = vrhaddq_u8(vqtbl1q_u8(usrc, map.chroma_idx0), vqtbl1q_u8(usrc, map.chroma_idx1));
                vv = vrhaddq_u8(vqtbl1q_u8(vsrc, map.chroma_idx0), vqtbl1q_u8(vsrc, map.chroma_idx1));
            }
            uint16x8_t p0 = to_rgb565(vget_low_u8(yy),  vget_low_u8(uu),  vget_low_u8(vv),  m, dith);
            uint16x8_t p1 = to_rgb565(vget_high_u8(yy), vget_high_u8(uu), vget_high_u8(vv), m, dith);
            if (gx0 >= 0 && gx0 + 16 <= fb_w) {
                vst1q_u16(fb_line + gx0,     p0);
                vst1q_u16(fb_line + gx0 + 8, p1);
            } else {
                uint16_t tmp[16];
                vst1q_u16(tmp,     p0);
                vst1q_u16(tmp + 8, p1);
                int c0 = gx0 < 0 ? -gx0 : 0;
                int c1 = gx0 + 16 > fb_w ? fb_w - gx0 : 16;
                if (c0 < c1) {
                    memcpy(fb_line + gx0 + c0, tmp + c0, (size_t)(c1 - c0) * 2);
                }
            }
        }
        if (pending_blend && prev_out) {
            blend_rows_rgb565_neon(pending_blend, prev_out, out_vis, vis_bytes);
            pending_blend = NULL;
        }
        previous = y;
        prev_out = out_vis;
    }
    if (pending_blend && prev_out) {
        memcpy(pending_blend, prev_out, vis_bytes);
    }
}

/* 16..235 -> 0..255 and 16..240 -> 0..255 around 128, rounded. */
static inline uint8x16_t expand_range(uint8x16_t v, int range) {
    if (range == XREAL_RANGE_LUMA) {
        uint8x16_t x = vqsubq_u8(v, vdupq_n_u8(16));
        const uint8x8_t k = vdup_n_u8(42);
        return vqaddq_u8(x, vcombine_u8(vrshrn_n_u16(vmull_u8(vget_low_u8(x), k), 8),
                                        vrshrn_n_u16(vmull_u8(vget_high_u8(x), k), 8)));
    }
    if (range == XREAL_RANGE_CHROMA) {
        const uint8x8_t mid = vdup_n_u8(128);
        int16x8_t lo = vreinterpretq_s16_u16(vsubl_u8(vget_low_u8(v), mid));
        int16x8_t hi = vreinterpretq_s16_u16(vsubl_u8(vget_high_u8(v), mid));
        lo = vaddq_s16(vaddq_s16(lo, vrshrq_n_s16(vmulq_n_s16(lo, 71), 9)), vdupq_n_s16(128));
        hi = vaddq_s16(vaddq_s16(hi, vrshrq_n_s16(vmulq_n_s16(hi, 71), 9)), vdupq_n_s16(128));
        return vcombine_u8(vqmovun_s16(lo), vqmovun_s16(hi));
    }
    return v;
}

/* expand_range() for a whole row, 64 bytes per turn. The prefetch matters most: the picture
 * was just written by the decoder, so every line comes from the memory. */
static int copy_expanded_luma(uint8_t *dst, const uint8_t *src, int width) {
    const uint8x16_t black = vdupq_n_u8(16), k = vdupq_n_u8(42);
    int x = 0;
    for (; x + 64 <= width; x += 64) {
        __builtin_prefetch(src + x + 384);
        uint8x16_t v[4];
        for (int i = 0; i < 4; i++) {
            uint8x16_t a = vqsubq_u8(vld1q_u8(src + x + i * 16), black);
            v[i] = vqaddq_u8(a, vrshrn_high_n_u16(vrshrn_n_u16(vmull_u8(vget_low_u8(a), vget_low_u8(k)), 8),
                                                  vmull_high_u8(a, k), 8));
        }
        for (int i = 0; i < 4; i++) vst1q_u8(dst + x + i * 16, v[i]);
    }
    return x;
}

static int copy_expanded_chroma(uint8_t *dst, const uint8_t *src, int width) {
    const uint8x16_t mid = vdupq_n_u8(128);
    const int8x16_t k = vdupq_n_s8(71);
    int x = 0;
    for (; x + 64 <= width; x += 64) {
        __builtin_prefetch(src + x + 384);
        uint8x16_t v[4];
        for (int i = 0; i < 4; i++) {
            int8x16_t a = vreinterpretq_s8_u8(veorq_u8(vld1q_u8(src + x + i * 16), mid));
            int16x8_t lo = vrsraq_n_s16(vmovl_s8(vget_low_s8(a)), vmull_s8(vget_low_s8(a), vget_low_s8(k)), 9);
            int16x8_t hi = vrsraq_n_s16(vmovl_high_s8(a), vmull_high_s8(a, k), 9);
            v[i] = veorq_u8(vreinterpretq_u8_s8(vqmovn_high_s16(vqmovn_s16(lo), hi)), mid);
        }
        for (int i = 0; i < 4; i++) vst1q_u8(dst + x + i * 16, v[i]);
    }
    return x;
}

static void copy_expanded(uint8_t *dst, const uint8_t *src, int width, int range) {
    int x = range == XREAL_RANGE_LUMA ? copy_expanded_luma(dst, src, width) :
            range == XREAL_RANGE_CHROMA ? copy_expanded_chroma(dst, src, width) : 0;
    for (; x + 16 <= width; x += 16) vst1q_u8(dst + x, expand_range(vld1q_u8(src + x), range));
    if (x < width) {
        uint8_t tail[16] = {0};
        memcpy(tail, src + x, (size_t)(width - x));
        vst1q_u8(tail, expand_range(vld1q_u8(tail), range));
        memcpy(dst + x, tail, (size_t)(width - x));
    }
}

static void render_plane(const struct xreal_scale *s, int begin, int end) {
    const struct scale_job *j = &s->job;
    const uint8_t *source = j->plane;
    uint8_t *destination = j->pixels;
    int stride = j->plane_stride, dst_stride = j->dst_stride;
    int source_width = s->width, source_height = j->plane_height;
    int width = j->width, height = j->height;
    for (int row = begin; row < end; row++) {
        const uint8_t *line = source + (size_t)(row * source_height / height) * stride;
        uint8_t narrow[64] = {0};
        if (s->downscale && source_width < 64) {
            memcpy(narrow,line,(size_t)source_width);
            line=narrow;
        }
        uint8_t *out = destination + (size_t)row * dst_stride;
        for (int g = 0; g < width / 16; g++) {
            const struct pixel_group *group = &s->groups[g];
            const uint8_t *p = line + group->luma_base;
            uint8x16_t a, b;
            if (s->downscale) {
                uint8x16x4_t bytes = {{vld1q_u8(p),vld1q_u8(p+16),vld1q_u8(p+32),vld1q_u8(p+48)}};
                a=vqtbl4q_u8(bytes,group->luma_idx0);b=vqtbl4q_u8(bytes,group->luma_idx1);
            } else {
                uint8x16_t bytes=vld1q_u8(p);
                a=vqtbl1q_u8(bytes,group->luma_idx0);b=vqtbl1q_u8(bytes,group->luma_idx1);
            }
            vst1q_u8(out+g*16,expand_range(vrhaddq_u8(a,b),j->range));
        }
    }
}

static void render_band(const struct xreal_scale *s, int row_begin, int row_end) {
    if (s->job.copy_i420) {
        const AVFrame *f = s->job.frame;
        uint8_t *dst = s->job.pixels;
        /* Divide in pairs of luma rows so each worker owns whole chroma rows. */
        for (int i = 0; i < 3; ++i) {
            int width = f->width >> !!i;
            int first = row_begin * (i ? 1 : 2);
            int end = row_end * (i ? 1 : 2);
            int stride = f->linesize[i];
            if (s->job.range) {
                int range = i ? XREAL_RANGE_CHROMA : XREAL_RANGE_LUMA;
                for (int y = first; y < end; ++y)
                    copy_expanded(dst + y * width, f->data[i] + (size_t)y * stride, width, range);
            } else if (stride == width)
                memcpy(dst + first * width, f->data[i] + first * width, (end-first) * width);
            else for (int y = first; y < end; ++y)
                memcpy(dst + y * width, f->data[i] + (size_t)y * stride, width);
            dst += width * (f->height >> !!i);
        }
        return;
    }
    if (s->job.plane) {
        render_plane(s, row_begin, row_end);
        return;
    }
    if (s->job.rgb565) {
        if (s->job.clipped)
            render_band_rgb565_clipped(s, row_begin, row_end);
        else
            render_band_rgb565(s, row_begin, row_end);
        return;
    }
    const struct scale_job *j = &s->job;
    const AVFrame *f = j->frame;
    const int width = j->width;
    const int height = j->height;
    const int groups = width / 16;
    const struct yuv_matrix m = j->matrix;

    if (f->width == width && f->height == height) {
        /* Fast 1:1 native path (e.g. 1920x1080 -> 1920x1080): zero row-copy, no vqtbl. */
        for (int row = row_begin; row < row_end; row++) {
            const uint8_t *luma = f->data[0] + row * f->linesize[0];
            const uint8_t *cb = f->data[1] + (row >> 1) * f->linesize[1];
            const uint8_t *cr = f->data[2] + (row >> 1) * f->linesize[2];
            uint8_t *dst = j->pixels + (size_t)row * (size_t)j->dst_stride;
            for (int g = 0; g < groups; g++) {
                uint8x16_t yy = vld1q_u8(luma);
                uint8x8_t u8 = vld1_u8(cb);
                uint8x8_t v8 = vld1_u8(cr);
                uint8x8x2_t uu = vzip_u8(u8, u8);
                uint8x8x2_t vv = vzip_u8(v8, v8);
                uint8x8x4_t lo = to_bgra(vget_low_u8(yy), uu.val[0], vv.val[0], m);
                uint8x8x4_t hi = to_bgra(vget_high_u8(yy), uu.val[1], vv.val[1], m);
                vst4_u8(dst, lo);
                vst4_u8(dst + 32, hi);
                luma += 16;
                cb += 8;
                cr += 8;
                dst += 64;
            }
        }
        return;
    }

    int previous = -1;
    uint8_t *prev_out = NULL;
    uint8_t *pending_blend = NULL;
    const size_t row_bytes = (size_t)width * 4;
    const size_t dst_stride = (size_t)j->dst_stride;

    for (int row = row_begin; row < row_end; row++) {
        int y = row * f->height / height;
        uint8_t *out = j->pixels + (size_t)row * dst_stride;
        if (y == previous && prev_out) {
            /* Interpolated output row: defer and fill with 50/50 NEON bilinear blend
             * once the next distinct source row is converted (smooths upscaled edges). */
            if (!pending_blend && row + 1 < row_end) {
                pending_blend = out;
            } else {
                memcpy(out, prev_out, row_bytes);
            }
            continue;
        }
        const uint8_t *luma = f->data[0] + y * f->linesize[0];
        const uint8_t *cb = f->data[1] + (y >> 1) * f->linesize[1];
        const uint8_t *cr = f->data[2] + (y >> 1) * f->linesize[2];

        uint8_t *dst = out;
        for (int g = 0; g < groups; g++) {
            struct pixel_group map = s->groups[g];
            uint8x16_t yy, uu, vv;
            if (s->downscale) {
                const uint8_t *lp = luma + map.luma_base;
                const uint8_t *up = cb + map.chroma_base;
                const uint8_t *vp = cr + map.chroma_base;
                uint8x16x4_t lsrc = {{vld1q_u8(lp), vld1q_u8(lp + 16), vld1q_u8(lp + 32), vld1q_u8(lp + 48)}};
                uint8x16x2_t usrc = {{vld1q_u8(up), vld1q_u8(up + 16)}};
                uint8x16x2_t vsrc = {{vld1q_u8(vp), vld1q_u8(vp + 16)}};
                yy = vrhaddq_u8(vqtbl4q_u8(lsrc, map.luma_idx0), vqtbl4q_u8(lsrc, map.luma_idx1));
                uu = vrhaddq_u8(vqtbl2q_u8(usrc, map.chroma_idx0), vqtbl2q_u8(usrc, map.chroma_idx1));
                vv = vrhaddq_u8(vqtbl2q_u8(vsrc, map.chroma_idx0), vqtbl2q_u8(vsrc, map.chroma_idx1));
            } else {
                uint8x16_t lsrc = vld1q_u8(luma + map.luma_base);
                uint8x16_t usrc = vld1q_u8(cb + map.chroma_base);
                uint8x16_t vsrc = vld1q_u8(cr + map.chroma_base);
                yy = vrhaddq_u8(vqtbl1q_u8(lsrc, map.luma_idx0), vqtbl1q_u8(lsrc, map.luma_idx1));
                uu = vrhaddq_u8(vqtbl1q_u8(usrc, map.chroma_idx0), vqtbl1q_u8(usrc, map.chroma_idx1));
                vv = vrhaddq_u8(vqtbl1q_u8(vsrc, map.chroma_idx0), vqtbl1q_u8(vsrc, map.chroma_idx1));
            }
            uint8x8x4_t lo = to_bgra(vget_low_u8(yy), vget_low_u8(uu), vget_low_u8(vv), m);
            uint8x8x4_t hi = to_bgra(vget_high_u8(yy), vget_high_u8(uu), vget_high_u8(vv), m);
            vst4_u8(dst, lo);
            vst4_u8(dst + 32, hi);
            dst += 64;
        }
        if (pending_blend && prev_out) {
            blend_rows_neon(pending_blend, prev_out, out, row_bytes);
            pending_blend = NULL;
        }
        previous = y;
        prev_out = out;
    }
    if (pending_blend && prev_out) {
        memcpy(pending_blend, prev_out, row_bytes);
    }
}

static void *worker_main(void *opaque) {
    struct worker_arg *arg = (struct worker_arg *)opaque;
    struct xreal_scale *s = arg->s;
    int id = arg->id;
    free(arg);

    unsigned seen = 0;
    for (;;) {
        pthread_mutex_lock(&s->lock);
        while (!s->stop && s->generation == seen) {
            pthread_cond_wait(&s->start_cond, &s->lock);
        }
        if (s->stop) {
            pthread_mutex_unlock(&s->lock);
            return NULL;
        }
        seen = s->generation;
        int r0 = s->job.clipped ? (s->job.dst_y < 0 ? -s->job.dst_y : 0) : 0;
        int r1 = s->job.clipped ? (s->job.dst_y + s->job.height > s->job.fb_h
                                   ? s->job.fb_h - s->job.dst_y : s->job.height)
                                : s->job.height;
        int span = r1 - r0;
        pthread_mutex_unlock(&s->lock);

        if (span > 0) {
            int begin = r0 + id * span / SCALE_THREADS;
            int end = r0 + (id + 1) * span / SCALE_THREADS;
            render_band(s, begin, end);
        }

        pthread_mutex_lock(&s->lock);
        if (--s->pending == 0) {
            pthread_cond_broadcast(&s->done_cond);
        }
        pthread_mutex_unlock(&s->lock);
    }
}

void xreal_scale_free(struct xreal_scale *s) {
    if (!s) return;
    if (s->pool_ready) {
        pthread_mutex_lock(&s->lock);
        s->stop = 1;
        pthread_cond_broadcast(&s->start_cond);
        pthread_mutex_unlock(&s->lock);
        for (int i = 0; i < SCALE_THREADS - 1; i++) {
            pthread_join(s->workers[i], NULL);
        }
        pthread_cond_destroy(&s->done_cond);
        pthread_cond_destroy(&s->start_cond);
        pthread_mutex_destroy(&s->lock);
    }
    free(s);
}

static inline void bilinear_pair(int col, int src_len, int dst_len, int *x0, int *x1) {
    int num = (2 * col + 1) * src_len - dst_len;
    int den = 2 * dst_len;
    int max_num = (src_len - 1) * den;
    if (num <= 0) {
        *x0 = 0;
        *x1 = 0;
    } else if (num >= max_num) {
        *x0 = src_len - 1;
        *x1 = src_len - 1;
    } else {
        int base = num / den;
        int rem = num % den;
        if (rem * 4 < den) {
            *x0 = base;
            *x1 = base;
        } else if (rem * 4 >= 3 * den) {
            *x0 = base + 1;
            *x1 = base + 1;
        } else {
            *x0 = base;
            *x1 = base + 1;
        }
    }
}

static inline uint8_t clamp_u8_max(int v, int max_v) {
    return (uint8_t)(v < 0 ? 0 : (v > max_v ? max_v : v));
}

static struct xreal_scale *make_scale(int width, int out_width) {
    int groups = out_width / 16;
    struct xreal_scale *s = calloc(1, sizeof(*s) + (size_t)groups * sizeof(s->groups[0]));
    if (!s) return NULL;
    s->width = width;
    s->output_width = out_width;
    s->downscale = width > out_width;
    int luma_win = s->downscale ? 64 : 16;
    int chroma_win = s->downscale ? 32 : 16;
    int chroma_width = (width + 1) / 2;
    for (int g = 0; g < groups; g++) {
        int lx0[16], lx1[16], cx0[16], cx1[16];
        for (int i = 0; i < 16; i++) {
            int col = 16 * g + i;
            bilinear_pair(col, width, out_width, &lx0[i], &lx1[i]);
            bilinear_pair(col, chroma_width, out_width, &cx0[i], &cx1[i]);
        }
        int luma_base = lx0[0];
        if (luma_base > width - luma_win) luma_base = width - luma_win;
        if (luma_base < 0) luma_base = 0;
        int chroma_base = cx0[0];
        if (chroma_base > chroma_width - chroma_win) chroma_base = chroma_width - chroma_win;
        if (chroma_base < 0) chroma_base = 0;
        uint8_t l0[16], l1[16], c0[16], c1[16];
        for (int i = 0; i < 16; i++) {
            l0[i] = clamp_u8_max(lx0[i] - luma_base, luma_win - 1);
            l1[i] = clamp_u8_max(lx1[i] - luma_base, luma_win - 1);
            c0[i] = clamp_u8_max(cx0[i] - chroma_base, chroma_win - 1);
            c1[i] = clamp_u8_max(cx1[i] - chroma_base, chroma_win - 1);
        }
        s->groups[g] = (struct pixel_group){
            vld1q_u8(l0), vld1q_u8(l1), vld1q_u8(c0), vld1q_u8(c1), luma_base, chroma_base,
        };
    }

    if (pthread_mutex_init(&s->lock, NULL) == 0 &&
        pthread_cond_init(&s->start_cond, NULL) == 0 &&
        pthread_cond_init(&s->done_cond, NULL) == 0) {
        int created = 0;
        for (int i = 0; i < SCALE_THREADS - 1; i++) {
            struct worker_arg *arg = malloc(sizeof(*arg));
            if (!arg) break;
            arg->s = s;
            arg->id = i + 1;
            if (pthread_create(&s->workers[i], NULL, worker_main, arg) != 0) {
                free(arg);
                break;
            }
            created++;
        }
        if (created == SCALE_THREADS - 1) {
            s->pool_ready = 1;
        } else {
            pthread_mutex_lock(&s->lock);
            s->stop = 1;
            pthread_cond_broadcast(&s->start_cond);
            pthread_mutex_unlock(&s->lock);
            for (int i = 0; i < created; i++) pthread_join(s->workers[i], NULL);
            pthread_cond_destroy(&s->done_cond);
            pthread_cond_destroy(&s->start_cond);
            pthread_mutex_destroy(&s->lock);
        }
    }
    return s;
}

static int dispatch_bands(struct xreal_scale *s, int r0, int r1) {
    int span = r1 - r0;
    if (!s->pool_ready) {
        render_band(s, r0, r1);
        return 1;
    }

    pthread_mutex_lock(&s->lock);
    s->pending = SCALE_THREADS - 1;
    s->generation++;
    pthread_cond_broadcast(&s->start_cond);
    pthread_mutex_unlock(&s->lock);

    render_band(s, r0, r0 + span / SCALE_THREADS);

    pthread_mutex_lock(&s->lock);
    while (s->pending > 0) {
        pthread_cond_wait(&s->done_cond, &s->lock);
    }
    pthread_mutex_unlock(&s->lock);
    return 1;
}

int xreal_copy_i420_1080(struct xreal_scale **pool, const AVFrame *f, uint8_t *dst, int expand) {
    if (!pool || !dst || !f || f->width != 1920 || f->height != 1080 ||
        (f->format != AV_PIX_FMT_YUV420P && f->format != AV_PIX_FMT_YUVJ420P)) return 0;
    for (int i = 0; i < 3; ++i)
        if (!f->data[i] || f->linesize[i] < (i ? 960 : 1920)) return 0;
    if (!*pool || (*pool)->width != f->width || (*pool)->output_width != f->width) {
        xreal_scale_free(*pool);
        *pool = make_scale(f->width, f->width);
        if (!*pool) return 0;
    }
    (*pool)->job = (struct scale_job){
        .copy_i420 = 1, .range = expand, .frame = f, .pixels = dst, .height = f->height / 2,
    };
    return dispatch_bands(*pool, 0, f->height / 2);
}

int xreal_scale_plane_strided(struct xreal_scale **scaler, const uint8_t *source, int stride,
                              int source_width, int source_height, uint8_t *destination,
                              int dst_stride, int width, int height) {
    return xreal_scale_plane_range(scaler, source, stride, source_width, source_height, destination,
                                   dst_stride, width, height, XREAL_RANGE_KEEP);
}

int xreal_scale_plane_range(struct xreal_scale **scaler, const uint8_t *source, int stride,
                            int source_width, int source_height, uint8_t *destination,
                            int dst_stride, int width, int height, int range) {
    if (!source || !destination || stride < source_width || dst_stride < width ||
        source_width <= 0 || source_height <= 0 || width <= 0 || height <= 0) return 0;
    if (source_width == width && source_height == height) {
        if (range) {
            for (int row = 0; row < height; ++row)
                copy_expanded(destination + (size_t)row * dst_stride, source + (size_t)row * stride, width, range);
        } else if (stride == width && dst_stride == width) memcpy(destination, source, (size_t)width * height);
        else for (int row = 0; row < height; row++)
            memcpy(destination + (size_t)row * dst_stride, source + (size_t)row * stride, (size_t)width);
        return 1;
    }
    if (source_width < 32 || source_width > 1920 || source_width > width * 4 || width % 16) return 0;
    if (!*scaler || (*scaler)->width != source_width || (*scaler)->output_width != width) {
        xreal_scale_free(*scaler);
        *scaler = make_scale(source_width, width);
        if (!*scaler) return 0;
    }
    struct xreal_scale *s = *scaler;
    s->job = (struct scale_job){
        .plane = source, .range = range, .plane_stride = stride, .plane_height = source_height,
        .pixels = destination, .dst_stride = dst_stride, .width = width, .height = height,
    };
    if (width * (size_t)height >= 500000)
        return dispatch_bands(s, 0, height);
    render_plane(s, 0, height);
    return 1;
}
int xreal_scale_plane(struct xreal_scale **scaler, const uint8_t *source, int stride,
                      int source_width, int source_height, uint8_t *destination,
                      int width, int height) {
    return xreal_scale_plane_strided(scaler,source,stride,source_width,source_height,
                                     destination,width,width,height);
}

static int run_scale_job_ex(struct xreal_scale **scaler, const AVFrame *f, uint8_t *pixels,
                            int dst_stride, int width, int height, int rgb565,
                            int clipped, int dst_x, int dst_y, int fb_w, int fb_h) {
    if ((f->format != AV_PIX_FMT_YUV420P && f->format != AV_PIX_FMT_YUVJ420P) ||
        f->width < 32 || f->width > 1920 || width < 64 || height < 36 || width % 16 ||
        (f->width > width && (f->width < 64 || f->width > width * 3))) {
        return 0;
    }
    if (f->colorspace != AVCOL_SPC_BT709 && f->colorspace != AVCOL_SPC_UNSPECIFIED &&
        f->colorspace != AVCOL_SPC_BT470BG && f->colorspace != AVCOL_SPC_SMPTE170M) {
        return 0;
    }
    if (!*scaler || (*scaler)->width != f->width || (*scaler)->output_width != width) {
        xreal_scale_free(*scaler);
        *scaler = make_scale(f->width, width);
        if (!*scaler) return 0;
    }
    int full_range = f->color_range == AVCOL_RANGE_JPEG || f->format == AV_PIX_FMT_YUVJ420P;
    int hd_matrix = (f->colorspace == AVCOL_SPC_BT709) ||
                    (f->colorspace == AVCOL_SPC_UNSPECIFIED && (f->width >= 1280 || f->height >= 720));
    struct yuv_matrix m;
    if (full_range) m = hd_matrix ? (struct yuv_matrix){0, 32, 50, -6, -15, 59}
                                  : (struct yuv_matrix){0, 32, 45, -11, -23, 57};
    else m = hd_matrix ? (struct yuv_matrix){16, 37, 57, -7, -17, 68}
                       : (struct yuv_matrix){16, 37, 51, -13, -26, 65};

    int r0 = clipped ? (dst_y < 0 ? -dst_y : 0) : 0;
    int r1 = clipped ? (dst_y + height > fb_h ? fb_h - dst_y : height) : height;
    int span = r1 - r0;
    if (span <= 0) return 1;

    struct xreal_scale *s = *scaler;
    s->job = (struct scale_job){
        .frame = f, .pixels = pixels, .dst_stride = dst_stride,
        .width = width, .height = height,
        .dst_x = dst_x, .dst_y = dst_y, .fb_w = fb_w, .fb_h = fb_h,
        .clipped = clipped, .rgb565 = rgb565, .matrix = m,
    };

    return dispatch_bands(s, r0, r1);
}

int xreal_scale_yuv420(struct xreal_scale **scaler, const AVFrame *f, uint8_t *pixels,
                       int dst_stride, int width, int height) {
    return run_scale_job_ex(scaler, f, pixels, dst_stride, width, height, 0, 0, 0, 0, 0, 0);
}

int xreal_scale_yuv420_rgb565(struct xreal_scale **scaler, const AVFrame *f, uint16_t *pixels,
                              int dst_stride_bytes, int width, int height) {
    return run_scale_job_ex(scaler, f, (uint8_t *)pixels, dst_stride_bytes, width, height, 1, 0, 0, 0, 0, 0);
}

int xreal_scale_yuv420_rgb565_clipped(struct xreal_scale **scaler, const AVFrame *f,
                                      uint16_t *fb, int fb_w, int fb_h,
                                      int dst_x, int dst_y, int dst_w, int dst_h) {
    return run_scale_job_ex(scaler, f, (uint8_t *)fb, fb_w * 2, dst_w, dst_h, 1, 1, dst_x, dst_y, fb_w, fb_h);
}
