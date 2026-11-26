#include "xreal_vdec.h"

#include <dlfcn.h>
#include <pthread.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <libavcodec/bsf.h>

/* libxrlinux_codec firmware ABI on the Kuiper-9411 aarch64 build. */
struct decoder_packet {
    int64_t pts;
    const uint8_t *data;
    uint32_t size, reserved;
    uint64_t continuation;
    uint32_t flags, padding;
    uint64_t extra[2];
};

struct frame_metadata {
    uint32_t flags, width, height, format;
    uint8_t *planes[3];
    uint8_t firmware[0x70 - 0x28];
    uint32_t stride_y, stride_uv;
};

struct decoder_frame {
    uint64_t index;
    int64_t pts;
    uint64_t size, physical_address;
    uint8_t *contiguous;
    void *firmware;
    struct frame_metadata *metadata;
};

_Static_assert(sizeof(struct decoder_packet) == 56, "decoder packet ABI");
_Static_assert(sizeof(struct decoder_frame) == 56, "decoder frame ABI");
_Static_assert(offsetof(struct frame_metadata, stride_y) == 0x70, "decoder metadata ABI");

enum { VDEC_REORDER_DEPTH = 4, VDEC_READY_CAP = 3, VDEC_SLOTS = 8 };

struct vdec_slot {
    int64_t pts;
    uint8_t *y, *u, *v;
    int in_use;
};

struct xreal_vdec {
    void *handle;
    AVFormatContext *format;
    AVStream *stream;
    AVBSFContext *filter;
    AVPacket *packet;
    struct vdec_slot slots[VDEC_SLOTS];
    int queue[VDEC_SLOTS];
    int ready_q[VDEC_READY_CAP];
    int q_count, reorder_depth, ready_head, ready_tail, ready_count, current_slot;
    int active, fps, width, height, bitrate, pending, max_pending, eof, pts_logged;
    pthread_mutex_t lock;
    pthread_cond_t cond;
    pthread_t thread;
    int sync_init, thread_running, stop_thread, thread_eof, thread_err;
    int (*start)(void *, int, int, int, int, int, int, int, int);
    int (*stop)(void *);
    int (*release)(void *);
    int (*send)(void *, const struct decoder_packet *);
    int (*receive)(void *, struct decoder_frame *, int);
    int (*release_frame)(void *, struct decoder_frame *);
    void *(*mmap_cache)(uint64_t, uint32_t);
    int (*munmap_cache)(void *, uint32_t);
    int (*invalid_cache_pa)(uint64_t, uint32_t);
};

static int start_decoder(struct xreal_vdec *d) {
    const int h264 = 1, profile = 3;
    int high_res = (d->width * d->height) > (1280 * 720);
    int queued_frames = high_res ? 4 : 10;
    int references = high_res ? 2 : 4;
    d->max_pending = high_res ? 3 : 6;
    if (d->start(d->handle, h264, profile, d->width, d->height,
                 d->bitrate, d->fps, queued_frames, references) != 0) return -1;
    d->active = 1;
    return 0;
}

static void release_current_slot(struct xreal_vdec *d) {
    if (d->current_slot >= 0) {
        d->slots[d->current_slot].in_use = 0;
        d->current_slot = -1;
    }
}

static int finish_decoder(struct xreal_vdec *d) {
    static const uint8_t end[] = {0, 0, 0, 1, 0};
    const struct decoder_packet packet = {.pts = -1, .data = end};
    d->eof = 1;
    return d->send(d->handle, &packet);
}

static void stop_worker(struct xreal_vdec *d) {
    if (!d || !d->thread_running) return;
    pthread_mutex_lock(&d->lock);
    d->stop_thread = 1;
    pthread_cond_broadcast(&d->cond);
    pthread_mutex_unlock(&d->lock);
    pthread_join(d->thread, NULL);
    d->thread_running = 0;
    d->stop_thread = 0;
    d->thread_eof = 0;
    d->thread_err = 0;
    d->ready_head = d->ready_tail = d->ready_count = 0;
}

void xreal_vdec_prepare_seek(struct xreal_vdec *d) {
    stop_worker(d);
}

static void drain_ready(struct xreal_vdec *d) {
    release_current_slot(d);
    for (int i = 0; i < VDEC_SLOTS; i++) d->slots[i].in_use = 0;
    d->q_count = 0;
    d->ready_head = d->ready_tail = d->ready_count = 0;
    for (int i = 0; i < 16 && d->pending > 0; i++) {
        struct decoder_frame frame = {0};
        if (d->receive(d->handle, &frame, 0) != 0 || !frame.metadata) break;
        d->release_frame(d->handle, &frame);
        d->pending--;
    }
}

void xreal_vdec_close(struct xreal_vdec *d) {
    if (!d) return;
    stop_worker(d);
    if (d->active) {
        drain_ready(d);
        /* Guard against firmware XrlinuxCodecStop blocking indefinitely on exit. */
        alarm(3);
        d->stop(d->handle);
        alarm(0);
    }
    if (d->handle) {
        alarm(3);
        d->release(d->handle);
        alarm(0);
    }
    if (d->sync_init) {
        pthread_cond_destroy(&d->cond);
        pthread_mutex_destroy(&d->lock);
    }
    for (int i = 0; i < VDEC_SLOTS; i++) free(d->slots[i].y);
    av_bsf_free(&d->filter);
    av_packet_free(&d->packet);
    free(d);
}

struct xreal_vdec *xreal_vdec_open(AVStream *stream, int reorder_depth) {
    const AVCodecParameters *params = stream->codecpar;
    if (params->codec_id != AV_CODEC_ID_H264 || params->width <= 0 || params->height <= 0 ||
        params->width > 1920 || params->height > 1080) return NULL;
    const AVBitStreamFilter *bsf = av_bsf_get_by_name("h264_mp4toannexb");
    if (!bsf) return NULL;
    struct xreal_vdec *d = calloc(1, sizeof(*d));
    if (!d) return NULL;
    d->stream = stream;
    d->width = params->width;
    d->height = params->height;
    d->reorder_depth = (reorder_depth >= 1 && reorder_depth <= VDEC_REORDER_DEPTH) ? reorder_depth : VDEC_REORDER_DEPTH;
    d->current_slot = -1;
    size_t y_bytes = (size_t)d->width * (size_t)d->height;
    size_t uv_bytes = (size_t)((d->width + 1) / 2) * (size_t)((d->height + 1) / 2);
    for (int i = 0; i < VDEC_SLOTS; i++) {
        uint8_t *buf = malloc(y_bytes + 2 * uv_bytes);
        if (!buf) goto fail;
        d->slots[i].y = buf;
        d->slots[i].u = buf + y_bytes;
        d->slots[i].v = buf + y_bytes + uv_bytes;
    }
    d->bitrate = 5000000;
    if (params->bit_rate > 0 && params->bit_rate < 40000000) d->bitrate = (int)params->bit_rate;
    double fps = av_q2d(stream->avg_frame_rate);
    d->fps = fps >= 1 && fps <= 120 ? (int)(fps + 0.5) : 30;
    d->packet = av_packet_alloc();
    if (!d->packet || av_bsf_alloc(bsf, &d->filter) < 0 ||
        avcodec_parameters_copy(d->filter->par_in, params) < 0) goto fail;
    d->filter->time_base_in = stream->time_base;
    if (av_bsf_init(d->filter) < 0) goto fail;

    void *library = dlopen("/usrdata/pilot/bin/libxrlinux_codec.so", RTLD_NOW | RTLD_GLOBAL);
    if (!library) {
        printf("Cannot load native decoder: %s\n", dlerror());
        goto fail;
    }
    int (*create)(void **) = dlsym(library, "XrlinuxCodecCreateDecoder");
    d->start = dlsym(library, "XrlinuxCodecStart");
    d->stop = dlsym(library, "XrlinuxCodecStop");
    d->release = dlsym(library, "XrlinuxCodecRelease");
    d->send = dlsym(library, "XrlinuxCodecSendPacketBuffer");
    d->receive = dlsym(library, "XrlinuxCodecAcquireFrameBuffer");
    d->release_frame = dlsym(library, "XrlinuxCodecReleaseFrameBuffer");
    if (!create || !d->start || !d->stop || !d->release ||
        !d->send || !d->receive || !d->release_frame) goto fail;
    void *hal = dlopen("/usr/lib/libhal_sys.so", RTLD_LAZY | RTLD_GLOBAL);
    if (hal) {
        d->mmap_cache = dlsym(hal, "ar_hal_sys_mmap_cache");
        d->munmap_cache = dlsym(hal, "ar_hal_sys_munmap");
        d->invalid_cache_pa = dlsym(hal, "ar_hal_sys_mmz_invalid_cache_pa");
    }
    if (pthread_mutex_init(&d->lock, NULL) != 0) goto fail;
    if (pthread_cond_init(&d->cond, NULL) != 0) {
        pthread_mutex_destroy(&d->lock);
        goto fail;
    }
    d->sync_init = 1;
    if (create(&d->handle) != 0 || !d->handle || start_decoder(d) != 0) goto fail;
    printf("Hardware H.264 decoder ready: %dx%d at %d fps (cached=%d)\n",
           d->width, d->height, d->fps, !!(d->mmap_cache && d->munmap_cache && d->invalid_cache_pa));
    fflush(stdout);
    return d;

fail:
    xreal_vdec_close(d);
    return NULL;
}

static int send_packet(struct xreal_vdec *d, AVFormatContext *format) {
    int result = av_bsf_receive_packet(d->filter, d->packet);
    while (result == AVERROR(EAGAIN)) {
        do {
            av_packet_unref(d->packet);
            result = av_read_frame(format, d->packet);
        } while (result == 0 && d->packet->stream_index != d->stream->index);
        if (result < 0 && result != AVERROR_EOF) return -1;
        if (av_bsf_send_packet(d->filter, result == AVERROR_EOF ? NULL : d->packet) < 0) return -1;
        result = av_bsf_receive_packet(d->filter, d->packet);
    }
    if (result == AVERROR_EOF) {
        /* The firmware may reject an empty packet. Retrieve buffered pictures
         * until AcquireFrameBuffer reports the queue is empty. */
        finish_decoder(d);
        return 0;
    }
    if (result < 0) return -1;
    const struct decoder_packet packet = {
        .pts = d->packet->pts, .data = d->packet->data, .size = (uint32_t)d->packet->size,
    };
    result = d->send(d->handle, &packet);
    av_packet_unref(d->packet);
    if (result != 0) return -1;
    d->pending++;
    return 1;
}

static void copy_plane(uint8_t *dst, const uint8_t *src, int dst_stride, int src_stride, int rows) {
    if (src_stride == dst_stride) {
        memcpy(dst, src, (size_t)dst_stride * (size_t)rows);
        return;
    }
    for (int r = 0; r < rows; r++) {
        memcpy(dst + (size_t)r * (size_t)dst_stride, src + (size_t)r * (size_t)src_stride, (size_t)dst_stride);
    }
}

static int acquire_to_slot(struct xreal_vdec *d, AVFormatContext *format) {
    while (!d->eof && d->pending < d->max_pending) {
        if (send_packet(d, format) < 0) return -1;
    }
    if (d->eof && d->pending <= 0) return 0;
    struct decoder_frame hw = {0};
    if (d->receive(d->handle, &hw, 0) != 0 || !hw.metadata) {
        return d->eof ? 0 : -1;
    }
    d->pending--;

    const struct frame_metadata *m = hw.metadata;
    if (m->width != (uint32_t)d->width || m->height != (uint32_t)d->height ||
        !m->planes[0] || !m->planes[1] || !m->planes[2] ||
        m->stride_y < m->width || m->stride_uv < (m->width + 1) / 2) {
        printf("Hardware decoder frame layout: %ux%u format=%u flags=%u stride=%u/%u planes=%d%d%d bytes=%lu\n",
               m->width, m->height, m->format, m->flags, m->stride_y, m->stride_uv,
               !!m->planes[0], !!m->planes[1], !!m->planes[2], (unsigned long)hw.size);
        fflush(stdout);
        d->release_frame(d->handle, &hw);
        return -1;
    }

    int slot_idx = -1;
    pthread_mutex_lock(&d->lock);
    for (int i = 0; i < VDEC_SLOTS; i++) {
        if (!d->slots[i].in_use) {
            d->slots[i].in_use = 1;
            slot_idx = i;
            break;
        }
    }
    pthread_mutex_unlock(&d->lock);
    if (slot_idx < 0) {
        d->release_frame(d->handle, &hw);
        return -1;
    }

    const uint8_t *src0 = m->planes[0];
    const uint8_t *src1 = m->planes[1];
    const uint8_t *src2 = m->planes[2];
    uint8_t *cached = NULL;
    uint32_t cached_sz = 0;
    if (d->mmap_cache && d->munmap_cache && d->invalid_cache_pa &&
        hw.physical_address >= 0x33000000ULL &&
        hw.size >= (uint64_t)m->stride_y * m->height * 3 / 2 &&
        hw.size <= 16U * 1024U * 1024U &&
        hw.contiguous &&
        m->planes[0] >= hw.contiguous &&
        m->planes[1] >= hw.contiguous &&
        m->planes[2] >= hw.contiguous) {
        ptrdiff_t off0 = m->planes[0] - hw.contiguous;
        ptrdiff_t off1 = m->planes[1] - hw.contiguous;
        ptrdiff_t off2 = m->planes[2] - hw.contiguous;
        if (off0 >= 0 && off1 >= 0 && off2 >= 0 &&
            (uint64_t)off0 < hw.size &&
            (uint64_t)off1 < hw.size &&
            (uint64_t)off2 < hw.size) {
            uint32_t sz = (uint32_t)hw.size;
            void *v = d->mmap_cache(hw.physical_address, sz);
            if (v && v != (void *)-1) {
                int irc = d->invalid_cache_pa(hw.physical_address, sz);
                if (d->pts_logged == 0 && d->q_count == 0) {
                    printf("VDEC invalid_cache_pa rc=0x%x\n", (unsigned)irc);
                    fflush(stdout);
                }
                if (irc == 0) {
                    cached = (uint8_t *)v;
                    cached_sz = sz;
                    src0 = cached + off0;
                    src1 = cached + off1;
                    src2 = cached + off2;
                } else {
                    d->munmap_cache(v, sz);
                }
            }
        }
    }

    struct vdec_slot *s = &d->slots[slot_idx];
    int uv_w = (d->width + 1) / 2;
    int uv_h = (d->height + 1) / 2;
    copy_plane(s->y, src0, d->width, (int)m->stride_y, d->height);
    copy_plane(s->u, src1, uv_w, (int)m->stride_uv, uv_h);
    copy_plane(s->v, src2, uv_w, (int)m->stride_uv, uv_h);
    s->pts = hw.pts;
    s->in_use = 1;

    if (cached) d->munmap_cache(cached, cached_sz);
    d->release_frame(d->handle, &hw);
    d->queue[d->q_count++] = slot_idx;
    return 1;
}

static void *vdec_worker(void *opaque) {
    struct xreal_vdec *d = (struct xreal_vdec *)opaque;
    for (;;) {
        pthread_mutex_lock(&d->lock);
        while (!d->stop_thread && d->ready_count >= VDEC_READY_CAP) {
            pthread_cond_wait(&d->cond, &d->lock);
        }
        int stopping = d->stop_thread;
        pthread_mutex_unlock(&d->lock);
        if (stopping) break;

        while (d->q_count < d->reorder_depth) {
            int rc = acquire_to_slot(d, d->format);
            if (rc < 0) {
                pthread_mutex_lock(&d->lock);
                d->thread_err = 1;
                pthread_cond_broadcast(&d->cond);
                pthread_mutex_unlock(&d->lock);
                return NULL;
            }
            if (rc == 0) break;
        }
        if (d->q_count == 0) {
            pthread_mutex_lock(&d->lock);
            d->thread_eof = 1;
            pthread_cond_broadcast(&d->cond);
            pthread_mutex_unlock(&d->lock);
            return NULL;
        }

        int best = 0;
        for (int i = 1; i < d->q_count; i++) {
            if (d->slots[d->queue[i]].pts < d->slots[d->queue[best]].pts) best = i;
        }
        int slot_idx = d->queue[best];
        for (int i = best + 1; i < d->q_count; i++) {
            d->queue[i - 1] = d->queue[i];
        }
        d->q_count--;

        pthread_mutex_lock(&d->lock);
        d->ready_q[d->ready_tail] = slot_idx;
        d->ready_tail = (d->ready_tail + 1) % VDEC_READY_CAP;
        d->ready_count++;
        pthread_cond_broadcast(&d->cond);
        pthread_mutex_unlock(&d->lock);
    }
    return NULL;
}

int xreal_vdec_next(struct xreal_vdec *d, AVFormatContext *format, AVFrame *frame) {
    if (!d->thread_running) {
        d->format = format;
        d->stop_thread = d->thread_eof = d->thread_err = 0;
        d->ready_head = d->ready_tail = d->ready_count = 0;
        if (pthread_create(&d->thread, NULL, vdec_worker, d) != 0) return -1;
        d->thread_running = 1;
    }

    pthread_mutex_lock(&d->lock);
    release_current_slot(d);
    pthread_cond_broadcast(&d->cond);
    while (d->ready_count == 0 && !d->thread_eof && !d->thread_err) {
        pthread_cond_wait(&d->cond, &d->lock);
    }
    if (d->ready_count == 0) {
        int err = d->thread_err;
        pthread_mutex_unlock(&d->lock);
        return err ? -1 : 0;
    }
    int slot_idx = d->ready_q[d->ready_head];
    d->ready_head = (d->ready_head + 1) % VDEC_READY_CAP;
    d->ready_count--;
    d->current_slot = slot_idx;
    pthread_cond_broadcast(&d->cond);
    pthread_mutex_unlock(&d->lock);

    struct vdec_slot *s = &d->slots[slot_idx];
    if (d->pts_logged < 12) {
        if (d->pts_logged == 0) printf("VDEC reordered PTS:");
        d->pts_logged++;
        printf(" %lld%s", (long long)s->pts, d->pts_logged == 12 ? "\n" : "");
        if (d->pts_logged == 12) fflush(stdout);
    }

    frame->width = d->width;
    frame->height = d->height;
    frame->format = AV_PIX_FMT_YUV420P;
    frame->colorspace = d->stream->codecpar->color_space;
    frame->color_range = d->stream->codecpar->color_range;
    frame->best_effort_timestamp = s->pts;
    frame->data[0] = s->y;
    frame->data[1] = s->u;
    frame->data[2] = s->v;
    frame->linesize[0] = d->width;
    frame->linesize[1] = frame->linesize[2] = (d->width + 1) / 2;
    return 1;
}

int xreal_vdec_reset(struct xreal_vdec *d) {
    stop_worker(d);
    drain_ready(d);
    if (d->stop(d->handle) != 0) return -1;
    d->active = 0;
    av_bsf_flush(d->filter);
    av_packet_unref(d->packet);
    d->pending = d->eof = 0;
    return start_decoder(d);
}
