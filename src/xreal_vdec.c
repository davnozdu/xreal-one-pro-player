#include "xreal_vdec.h"

#include <dlfcn.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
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

enum { VDEC_REORDER_CAP = 3 };

struct xreal_vdec {
    void *handle;
    AVStream *stream;
    AVBSFContext *filter;
    AVPacket *packet;
    struct decoder_frame image;
    struct decoder_frame queue[VDEC_REORDER_CAP];
    int q_count, reorder_depth;
    uint8_t *cached_map;
    uint32_t cached_size;
    int active, fps, width, height, bitrate, pending, max_pending, eof, have_frame, pts_logged;
    int (*start)(void *, int, int, int, int, int, int, int, int);
    int (*stop)(void *);
    int (*release)(void *);
    int (*send)(void *, const struct decoder_packet *);
    int (*receive)(void *, struct decoder_frame *, int);
    int (*release_frame)(void *, struct decoder_frame *);
    void *(*mmap_cache)(uint64_t, uint32_t);
    int (*munmap_cache)(void *, uint32_t);
    int (*invalid_cache)(uint64_t, void *, uint32_t);
};

static int start_decoder(struct xreal_vdec *d) {
    const int h264 = 1, profile = 3;
    int high_res = (d->width * d->height) > (1280 * 720);
    int queued_frames = high_res ? 4 : 10;
    int references = high_res ? 2 : 4;
    d->max_pending = high_res ? 3 : 6;
    d->reorder_depth = VDEC_REORDER_CAP;
    if (d->start(d->handle, h264, profile, d->width, d->height,
                 d->bitrate, d->fps, queued_frames, references) != 0) return -1;
    d->active = 1;
    return 0;
}

static void release_image(struct xreal_vdec *d) {
    if (d->cached_map) {
        if (d->munmap_cache) d->munmap_cache(d->cached_map, d->cached_size);
        d->cached_map = NULL;
        d->cached_size = 0;
    }
    if (d->have_frame) {
        d->release_frame(d->handle, &d->image);
        d->have_frame = 0;
    }
}

static int finish_decoder(struct xreal_vdec *d) {
    static const uint8_t end[] = {0, 0, 0, 1, 0};
    const struct decoder_packet packet = {.pts = -1, .data = end};
    d->eof = 1;
    return d->send(d->handle, &packet);
}

static void drain_ready(struct xreal_vdec *d) {
    release_image(d);
    for (int i = 0; i < d->q_count; i++) {
        d->release_frame(d->handle, &d->queue[i]);
    }
    d->q_count = 0;
    for (int i = 0; i < 16 && d->pending > 0; i++) {
        struct decoder_frame frame = {0};
        if (d->receive(d->handle, &frame, 0) != 0 || !frame.metadata) break;
        d->release_frame(d->handle, &frame);
        d->pending--;
    }
}

void xreal_vdec_close(struct xreal_vdec *d) {
    if (!d) return;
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
    av_bsf_free(&d->filter);
    av_packet_free(&d->packet);
    free(d);
}

struct xreal_vdec *xreal_vdec_open(AVStream *stream) {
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
        d->invalid_cache = dlsym(hal, "ar_hal_sys_mmz_invalid_cache");
    }
    if (create(&d->handle) != 0 || !d->handle || start_decoder(d) != 0) goto fail;
    printf("Hardware H.264 decoder ready: %dx%d at %d fps (cached=%d)\n",
           d->width, d->height, d->fps, !!(d->mmap_cache && d->munmap_cache && d->invalid_cache));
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

int xreal_vdec_next(struct xreal_vdec *d, AVFormatContext *format, AVFrame *frame) {
    release_image(d);
    while (d->q_count < d->reorder_depth) {
        while (!d->eof && d->pending < d->max_pending) {
            if (send_packet(d, format) < 0) return -1;
        }
        if (d->eof && d->pending <= 0) break;
        struct decoder_frame next = {0};
        if (d->receive(d->handle, &next, 0) != 0 || !next.metadata) {
            if (d->eof) break;
            return -1;
        }
        d->pending--;
        d->queue[d->q_count++] = next;
    }
    if (d->q_count == 0) return 0;

    int best = 0;
    for (int i = 1; i < d->q_count; i++) {
        if (d->queue[i].pts < d->queue[best].pts) best = i;
    }
    d->image = d->queue[best];
    for (int i = best + 1; i < d->q_count; i++) {
        d->queue[i - 1] = d->queue[i];
    }
    d->q_count--;
    d->have_frame = 1;
    if (d->pts_logged < 12) {
        if (d->pts_logged == 0) printf("VDEC reordered PTS:");
        d->pts_logged++;
        printf(" %lld%s", (long long)d->image.pts, d->pts_logged == 12 ? "\n" : "");
        if (d->pts_logged == 12) fflush(stdout);
    }
    const struct frame_metadata *m = d->image.metadata;
    if (m->width != (uint32_t)d->width || m->height != (uint32_t)d->height ||
        !m->planes[0] || !m->planes[1] || !m->planes[2] ||
        m->stride_y < m->width || m->stride_uv < (m->width + 1) / 2) {
        printf("Hardware decoder frame layout: %ux%u format=%u flags=%u stride=%u/%u planes=%d%d%d bytes=%lu\n",
               m->width, m->height, m->format, m->flags, m->stride_y, m->stride_uv,
               !!m->planes[0], !!m->planes[1], !!m->planes[2], (unsigned long)d->image.size);
        fflush(stdout);
        return -1;
    }
    frame->width = m->width;
    frame->height = m->height;
    frame->format = AV_PIX_FMT_YUV420P;
    frame->best_effort_timestamp = d->image.pts;
    int mapped = 0;
    if (d->mmap_cache && d->munmap_cache && d->invalid_cache &&
        d->image.physical_address >= 0x33000000ULL &&
        d->image.size >= (uint64_t)m->stride_y * m->height * 3 / 2 &&
        d->image.size <= 16U * 1024U * 1024U &&
        d->image.contiguous &&
        m->planes[0] >= d->image.contiguous &&
        m->planes[1] >= d->image.contiguous &&
        m->planes[2] >= d->image.contiguous) {
        ptrdiff_t off0 = m->planes[0] - d->image.contiguous;
        ptrdiff_t off1 = m->planes[1] - d->image.contiguous;
        ptrdiff_t off2 = m->planes[2] - d->image.contiguous;
        if (off0 >= 0 && off1 >= 0 && off2 >= 0 &&
            (uint64_t)off0 < d->image.size &&
            (uint64_t)off1 < d->image.size &&
            (uint64_t)off2 < d->image.size) {
            uint32_t sz = (uint32_t)d->image.size;
            void *v = d->mmap_cache(d->image.physical_address, sz);
            if (v && v != (void *)-1) {
                int irc = d->invalid_cache(d->image.physical_address, v, sz);
                if (irc == 0 || (uint32_t)irc == 0x80028003u) {
                    d->cached_map = (uint8_t *)v;
                    d->cached_size = sz;
                    frame->data[0] = d->cached_map + off0;
                    frame->data[1] = d->cached_map + off1;
                    frame->data[2] = d->cached_map + off2;
                    mapped = 1;
                } else {
                    d->munmap_cache(v, sz);
                }
            }
        }
    }
    if (!mapped) {
        for (int plane = 0; plane < 3; plane++) frame->data[plane] = m->planes[plane];
    }
    frame->linesize[0] = m->stride_y;
    frame->linesize[1] = frame->linesize[2] = m->stride_uv;
    return 1;
}

int xreal_vdec_reset(struct xreal_vdec *d) {
    drain_ready(d);
    if (d->stop(d->handle) != 0) return -1;
    d->active = 0;
    av_bsf_flush(d->filter);
    av_packet_unref(d->packet);
    d->pending = d->eof = 0;
    return start_decoder(d);
}
