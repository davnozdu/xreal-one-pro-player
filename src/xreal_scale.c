#include "xreal_scale.h"

#include <arm_neon.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>

enum { SCALE_THREADS = 4 };

struct pixel_group {
    uint8x16_t luma_indices, chroma_indices;
    int luma_base, chroma_base;
};

struct yuv_matrix {
    int16_t y_offset, y_gain, r_v, g_u, g_v, b_u;
};

struct scale_job {
    const AVFrame *frame;
    uint8_t *pixels;
    int width, height;
    struct yuv_matrix matrix;
};

struct xreal_scale {
    int width, output_width;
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

static void render_band(const struct xreal_scale *s, int row_begin, int row_end) {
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
            uint8_t *dst = j->pixels + (size_t)row * (size_t)width * 4;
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

    for (int row = row_begin; row < row_end; row++) {
        int y = row * f->height / height;
        uint8_t *out = j->pixels + (size_t)row * row_bytes;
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
            uint8x16_t yy = vqtbl1q_u8(vld1q_u8(luma + map.luma_base), map.luma_indices);
            uint8x16_t uu = vqtbl1q_u8(vld1q_u8(cb + map.chroma_base), map.chroma_indices);
            uint8x16_t vv = vqtbl1q_u8(vld1q_u8(cr + map.chroma_base), map.chroma_indices);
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
        int h = s->job.height;
        pthread_mutex_unlock(&s->lock);

        int begin = id * h / SCALE_THREADS;
        int end = (id + 1) * h / SCALE_THREADS;
        render_band(s, begin, end);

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

static struct xreal_scale *make_scale(int width, int out_width) {
    int groups = out_width / 16;
    struct xreal_scale *s = calloc(1, sizeof(*s) + (size_t)groups * sizeof(s->groups[0]));
    if (!s) return NULL;
    s->width = width;
    s->output_width = out_width;
    int chroma_width = (width + 1) / 2;
    for (int g = 0; g < groups; g++) {
        int src_x = 16 * g * width / out_width;
        int luma_base = src_x < width - 16 ? src_x : width - 16;
        int chroma_base = src_x / 2 < chroma_width - 16 ? src_x / 2 : chroma_width - 16;
        uint8_t luma[16], chroma[16];
        for (int i = 0; i < 16; i++) {
            int x = (16 * g + i) * width / out_width;
            luma[i] = (uint8_t)(x - luma_base);
            chroma[i] = (uint8_t)(x / 2 - chroma_base);
        }
        s->groups[g] = (struct pixel_group){
            vld1q_u8(luma), vld1q_u8(chroma), luma_base, chroma_base,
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

int xreal_scale_plane(struct xreal_scale **scaler, const uint8_t *source, int stride,
                      int source_width, int source_height, uint8_t *destination,
                      int width, int height) {
    if (source_width < 32 || source_width > width || source_height > height || width % 16) {
        return 0;
    }
    if (!*scaler || (*scaler)->width != source_width || (*scaler)->output_width != width) {
        xreal_scale_free(*scaler);
        *scaler = make_scale(source_width, width);
        if (!*scaler) return 0;
    }
    for (int row = 0; row < height; row++) {
        const uint8_t *line = source + (row * source_height / height) * stride;
        for (int g = 0; g < width / 16; g++) {
            const struct pixel_group *group = &(*scaler)->groups[g];
            uint8x16_t bytes = vld1q_u8(line + group->luma_base);
            vst1q_u8(destination, vqtbl1q_u8(bytes, group->luma_indices));
            destination += 16;
        }
    }
    return 1;
}

int xreal_scale_yuv420(struct xreal_scale **scaler, const AVFrame *f, uint8_t *pixels,
                       int width, int height) {
    if ((f->format != AV_PIX_FMT_YUV420P && f->format != AV_PIX_FMT_YUVJ420P) ||
        f->width < 32 || f->width > 1920 || f->width > width || f->height > height || width % 16) {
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
    int hd_matrix = f->colorspace == AVCOL_SPC_BT709;
    struct yuv_matrix m;
    if (full_range) m = hd_matrix ? (struct yuv_matrix){0, 32, 50, -6, -15, 59}
                                  : (struct yuv_matrix){0, 32, 45, -11, -23, 57};
    else m = hd_matrix ? (struct yuv_matrix){16, 37, 57, -7, -17, 68}
                       : (struct yuv_matrix){16, 37, 51, -13, -26, 65};

    struct xreal_scale *s = *scaler;
    s->job = (struct scale_job){
        .frame = f, .pixels = pixels, .width = width, .height = height, .matrix = m,
    };

    if (!s->pool_ready) {
        render_band(s, 0, height);
        return 1;
    }

    pthread_mutex_lock(&s->lock);
    s->pending = SCALE_THREADS - 1;
    s->generation++;
    pthread_cond_broadcast(&s->start_cond);
    pthread_mutex_unlock(&s->lock);

    render_band(s, 0, height / SCALE_THREADS);

    pthread_mutex_lock(&s->lock);
    while (s->pending > 0) {
        pthread_cond_wait(&s->done_cond, &s->lock);
    }
    pthread_mutex_unlock(&s->lock);
    return 1;
}
