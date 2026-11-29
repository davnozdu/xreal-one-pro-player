#include "xreal_vdec.h"

#include <dlfcn.h>
#include <pthread.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <stdlib.h>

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

enum { VDEC_REORDER_DEPTH = 4, VDEC_READY_CAP = 3, VDEC_SLOTS = 8, VDEC_LOOKAHEAD = 16 };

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
    AVPacket *ahead[VDEC_LOOKAHEAD];
    int ahead_head, ahead_count, ahead_limit, input_eof;
    int64_t timestamps[VDEC_LOOKAHEAD + VDEC_SLOTS];
    int timestamp_count;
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

static int vdbg_on(void) {
    static int v = -1;
    if (v < 0) { const char *e = getenv("XREAL_VDEC_VERBOSE"); v = e && *e && *e != '0'; }
    return v;
}

static int env_int(const char *name, int fallback) {
    const char *v = getenv(name);
    return v && *v ? (int)strtol(v, NULL, 10) : fallback;
}

static int start_decoder(struct xreal_vdec *d) {
    const int h264 = 1;
    int profile = env_int("XREAL_VDEC_PROFILE", 3);
    int high_res = (d->width * d->height) > (1280 * 720);
    int queued_frames = env_int("XREAL_VDEC_QUEUE", high_res ? 4 : 10);
    int references = env_int("XREAL_VDEC_REFS", high_res ? 2 : 4);
    d->max_pending = env_int("XREAL_VDEC_PENDING", high_res ? 3 : 6);
    printf("[vdec] start profile=%d queue=%d refs=%d %dx%d br=%d fps=%d\n",
            profile, queued_frames, references, d->width, d->height, d->bitrate, d->fps);
    {
        int rc = d->start(d->handle, h264, profile, d->width, d->height,
                          d->bitrate, d->fps, queued_frames, references);
        if (vdbg_on()) { printf("[vdbg] start rc=%d %dx%d q=%d refs=%d\n", rc, d->width, d->height, queued_frames, references); fflush(stdout); }
        if (rc != 0) return -1;
    }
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
    for (int i = 0; i < d->ahead_limit; i++) av_packet_free(&d->ahead[i]);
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
    d->ahead_limit = params->video_delay > 0 ? VDEC_LOOKAHEAD : 4;
    for (int i = 0; i < d->ahead_limit; i++) {
        d->ahead[i] = av_packet_alloc();
        if (!d->ahead[i]) goto fail;
    }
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
    AVRational rate = stream->avg_frame_rate.num > 0 ? stream->avg_frame_rate : stream->r_frame_rate;
    double fps = rate.den > 0 ? av_q2d(rate) : 0;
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
    static const char *chain[] = {
        "/usr/lib/libbinder_ipc.so", "/usr/lib/libhal_sys.so", "/usr/lib/libmpi_sys.so",
        "/usr/lib/libmpi_vb.so", "/usr/lib/libmpi_vdec.so",
    };
    void *lib = NULL;
    for (unsigned i = 0; i < sizeof(chain) / sizeof(chain[0]); i++) {
        void *h = dlopen(chain[i], RTLD_NOW | RTLD_GLOBAL);
        printf("probe: %s -> %s\n", chain[i], h ? "ok" : dlerror());
        fflush(stdout);
        lib = h;
    }

    if (!lib) { printf("probe: libmpi_vdec.so не загрузилась: %s\n", dlerror()); return 1; }
    int (*get_mod)(void *) = dlsym(lib, "AR_MPI_VDEC_GetModParam");
    int (*set_mod)(void *) = dlsym(lib, "AR_MPI_VDEC_SetModParam");
    void (*sys_init)(void) = dlsym(lib, "AR_MPI_SYS_Init");
    printf("probe: get_mod=%p set_mod=%p sys_init=%p\n", (void *)get_mod, (void *)set_mod, (void *)sys_init);
    if (sys_init) { sys_init(); }
    static unsigned char mod[1024];
    for (int i = 0; i < (int)sizeof(mod); i++) mod[i] = 0;
    int rc = get_mod ? get_mod(mod) : -999;
    printf("probe: GetModParam rc=%d\n", rc);
    for (int i = 0; i < 256; i += 32) {
        printf("  %03x:", i);
        for (int j = 0; j < 32; j++) printf(" %02x", mod[i + j]);
        printf("%c", 10);
        fflush(stdout);
    }
    /* ищем max-размеры в структуре: значения 1024/576/1280/720/1920/1080 */
    for (int i = 0; i + 8 <= 256; i += 4) {
        unsigned a, b;
        memcpy(&a, mod + i, 4); memcpy(&b, mod + i + 4, 4);
        if (a == 1024 || a == 1280 || a == 1920 || a == 576 || a == 720)
            printf("probe: offset %03x: %u, %u\n", i, a, b);
    }
    fflush(stdout);
    return 0;
}
