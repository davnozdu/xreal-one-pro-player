#include "xreal_nal_fast.h"
#include "xreal_pts.h"
#include "xreal_vdec.h"
#include "xreal_frame.h"
#include <sys/mman.h>
#include <sys/syscall.h>
#include <linux/futex.h>
#include <fcntl.h>
#include "xreal_stream_io.h"
#include "xreal_audio.h"
#include "xreal_h264_sps.h"
#include "xreal_hevc.h"

#include <dlfcn.h>
#include <pthread.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <stdlib.h>

#include <libavcodec/avcodec.h>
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

/* AR_MPI_VDEC_SendStream argument, as libxrlinux_codec fills it (the pointer is unaligned). */
struct __attribute__((packed)) vdec_stream {
    uint32_t size, reserved;
    int64_t pts;
    uint32_t end_of_frame, end_of_stream, display;
    const uint8_t *data;
    uint32_t tail[7];
};

_Static_assert(offsetof(struct vdec_stream, data) == 0x1c, "vdec stream ABI");
_Static_assert(sizeof(struct decoder_packet) == 56, "decoder packet ABI");
_Static_assert(sizeof(struct decoder_frame) == 56, "decoder frame ABI");
_Static_assert(offsetof(struct frame_metadata, stride_y) == 0x70, "decoder metadata ABI");

enum { VDEC_REORDER_DEPTH = 4, VDEC_READY_CAP = 3, VDEC_SLOTS = 8, VDEC_LOOKAHEAD = 96, VDEC_MAX_PENDING = 16, VDEC_FILE_QUEUE = 4, VDEC_FILE_STARVED = 4 };
_Static_assert(PTS_ROOM >= VDEC_LOOKAHEAD + VDEC_MAX_PENDING + VDEC_SLOTS, "room for every packet on its way");
/* Bound the decoder's reference surfaces independently of the torrent ring.
 * 12.5 MiB fits four aligned 1080p NV12 surfaces, with a little headroom. */
#define VDEC_REFERENCE_BUDGET (12u * 1024u * 1024u + 512u * 1024u)

/* libmpi_vdec.so calls these through its PLT, so the program's copies win over its own. */
#define VDEC_EXPORT __attribute__((visibility("default"), used))
VDEC_EXPORT int h264_find_nal_unit(const uint8_t *b, int n, int *start, int *end) { return nal_find_unit(b, n, start, end); }
VDEC_EXPORT int h265_find_nal_unit(const uint8_t *b, int n, int *start, int *end) { return nal_find_unit(b, n, start, end); }
VDEC_EXPORT int h264_nal_to_rbsp(const uint8_t *nal, int *n, uint8_t *out, int *room) { return nal_unescape(nal, n, out, room); }
VDEC_EXPORT int h265_nal_to_rbsp(const uint8_t *nal, int *n, uint8_t *out, int *room) { return nal_unescape(nal, n, out, room); }

/* Files shown straight from the decoder's buffers. Its pool (10-12 pictures at 1080p) also holds
 * the references, so only this many may be kept; further pictures are copied as before. */
#define VDEC_FILE_HOLD 3
/* The library asks for a stream buffer of 2073600 bytes. The decoder stops at two unfetched
 * pictures and leaves about three packets in there: 2 MB in a heavy scene. Sending into a full
 * buffer blocks, and the thread that would fetch the pictures is the same one: this is how
 * films froze on resume. Never fill it up. */
#define VDEC_STREAM_BYTES 2000000u
/* Pictures the decoder may have out at once, waiting or kept by the player. The library sets 3,
 * which leaves nothing in reserve once the player keeps two of them. Each one more adds a
 * picture (3060 KB at 1080p) to the decoder's pool. */
#define VDEC_LIBRARY_DISPLAY 3
#define VDEC_FILE_DISPLAY 5

struct vdec_slot {
    int64_t pts;
    uint8_t *y, *u, *v;      /* own copy buffers */
    uint8_t *py, *pu, *pv;   /* planes to show: own buffers, or the decoder's (held) */
    int sy, suv;             /* their strides */
    int w, h;                /* picture size: smaller than the film when the decoder scaled it */
    int in_use;
    int held, release_req;   /* live zero-copy: decoder frame kept until the picture is shown */
    int scanout_layout;
    int stale;        /* the CPU cache has not been cleared of the previous picture yet */
    struct decoder_frame hw;
};

struct xreal_vdec {
    void *handle;
    AVFormatContext *format;
    AVStream *stream;
    AVBSFContext *filter;
    AVPacket *packet;
    AVPacket *ahead[VDEC_LOOKAHEAD];
    int ahead_head, ahead_count, ahead_limit, input_eof, input_failed;
    struct pts_queue times;
    int lost, damaged;        /* packets that gave no picture; packets left out */
    struct vdec_slot slots[VDEC_SLOTS];
    struct xreal_frame_shm *scanout;
    int pinned[3];
    int64_t replaced[3];
    unsigned published;
    int queue[VDEC_SLOTS];
    int ready_q[VDEC_READY_CAP];
    int q_count, reorder_depth, ready_head, ready_tail, ready_count, current_slot;
    int starved;      /* waits without a picture although the queue was full, lately */
    int64_t starved_us;
    int file_queue;   /* packets a file keeps in the decoder; grows to max_pending on demand */
    int file_started; /* a picture has come out since the start or the last seek */
    int active, fps, width, height, bitrate, pending, max_pending, eof, pts_logged, live, level;
    int coded_w, coded_h;   /* with the rows the stream crops away: 1088 for 1080 */
    int out_w, out_h;       /* visible part of a scaled picture, 0 = not scaled */
    int vendor_codec;   /* 1 = H.264, 2 = HEVC in the vendor API */
    const char *codec_name;
    int hevc_pictures, hevc_state;   /* DPB size from the SPS; HEVC_* feeding state */
    int (*send_stream)(int, const struct vdec_stream *, int);
    int skipped;   /* live: decoded pictures dropped because a newer one was already ready */
    int live_aud, live_idle, live_zero, allow_live_drop;
    int display;              /* files: pictures the decoder may have out, 0 = not chosen yet */
    uint32_t sent_size[64];   /* sizes of the last packets sent */
    unsigned sent;
    int (*query)(int, uint32_t *);
    int kept, copied;         /* pictures shown without / with a copy */
    int64_t st_read_us, st_hw_us, st_copy_us;   /* live stats, taken by xreal_vdec_take_stats */
    /* cached CPU mappings of the decoder's output buffers (its pool is small and fixed):
     * mapping 3 MB per picture cost several ms */
    struct { uint64_t pa; uint32_t size; void *virt; } maps[16];
    int map_count;
    int st_n;   /* live tuning: append an access unit delimiter; polls before feeding */
    uint8_t *aud_buf;
    uint32_t aud_cap;
    int sps_fix, sps_logged;   /* game: declare no reordering in the SPS (xreal_h264_sps.h) */
    uint8_t *sps_buf;
    uint32_t sps_cap;
    pthread_mutex_t lock;
    pthread_cond_t cond;
    pthread_t thread;
    int sync_init, thread_running, stop_thread, thread_eof, thread_err;
    /* The last two are a stream header and its size. They are passed on the stack, so leaving
     * them out makes the library read whatever lies there: std::bad_alloc when it is not 0. */
    int (*start)(void *, int, int, int, int, int, int, int, int, const void *, int);
    int (*stop)(void *);
    int (*release)(void *);
    int (*send)(void *, const struct decoder_packet *);
    int (*receive)(void *, struct decoder_frame *, int);
    int (*release_frame)(void *, struct decoder_frame *);
    void *(*mmap_cache)(uint64_t, uint32_t);
    int (*munmap_cache)(void *, uint32_t);
    int (*invalid_cache_pa)(uint64_t, uint32_t);
    int audio_stream_index;
    xreal_audio_pkt_cb audio_cb;
    void *audio_opaque;
};

static int vdbg_on(void) {
    static int v = -1;
    if (v < 0) { const char *e = getenv("XREAL_VDEC_VERBOSE"); v = e && *e && *e != '0'; }
    return v;
}

static int dpb_frames(int level, int width, int height) {
    static const struct { int level, max_dpb_mbs; } table[] = {
        {9, 396}, {10, 396}, {11, 900}, {12, 2376}, {13, 2376}, {20, 2376}, {21, 4752}, {22, 8100},
        {30, 8100}, {31, 18000}, {32, 20480}, {40, 32768}, {41, 32768}, {42, 34816}, {50, 110400},
        {51, 184320}, {52, 184320},
    };
    int mbs = ((width + 15) / 16) * ((height + 15) / 16);
    if (mbs <= 0) return 0;
    for (size_t i = 0; i < sizeof(table) / sizeof(table[0]); i++)
        if (table[i].level == level) return table[i].max_dpb_mbs / mbs > 16 ? 16 : table[i].max_dpb_mbs / mbs;
    return 0;
}

static int64_t vdec_now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

static int env_int(const char *name, int fallback) {
    const char *v = getenv(name);
    return v && *v ? (int)strtol(v, NULL, 10) : fallback;
}

/* The decoder can write its pictures smaller than the film (VPU command DEC_SET_SCALER_INFO):
 * the reduction for DISTANCE then costs no CPU. Words 5 and 6 of the channel parameters are
 * the output size, 0 = as coded. The driver reads them with the stream headers, so a new size
 * takes effect at a start or a seek; until then the CPU scales what comes. */
static int g_out_w, g_out_h;

void xreal_vdec_set_output(int width, int height) {
    g_out_w = width;
    g_out_h = height;
}

/* The size the decoder can deliver for the wanted one; 0 = as coded. */
static void output_size(const struct xreal_vdec *d, int *width, int *height) {
    int w = g_out_w & ~15, h = g_out_h & ~1;
    /* Up to 1/4 was measured; 1/8 comes back unscaled. */
    if (d->live || !env_int("XREAL_VDEC_SCALE", 1) || w < 64 || h < 36 || w >= d->width || h >= d->height ||
        w * 4 < d->width || h * 4 < d->height || d->coded_w != d->width ||
        d->coded_h < d->height || d->coded_h > d->height + 64) w = h = 0;
    *width = w;
    *height = h;
}

static void apply_output(struct xreal_vdec *d) {
    int w, h;
    output_size(d, &w, &h);
    if (!w) return;   /* the driver has no way to switch the scaler off: see xreal_vdec_reset */
    int (*get)(int, uint32_t *) = dlsym(RTLD_DEFAULT, "AR_MPI_VDEC_GetChnParam");
    int (*set)(int, const uint32_t *) = dlsym(RTLD_DEFAULT, "AR_MPI_VDEC_SetChnParam");
    if (!get || !set) return;
    /* The scaler takes all coded rows. Ask for as many more rows as the stream hides and
     * leave them out when the picture is read. */
    int rows = (int)(((int64_t)h * d->coded_h + d->height / 2) / d->height + 1) & ~1;
    uint32_t param[64] = {0};
    if (get(0, param) != 0 || param[0] != (d->vendor_codec == 2 ? 265u : 96u)) return;
    if (param[5] != (uint32_t)w || param[6] != (uint32_t)rows) {
        param[5] = (uint32_t)w;
        param[6] = (uint32_t)rows;
        int rc = set(0, param);
        if (rc != 0) {
            printf("[vdec] output size refused: %x\n", (unsigned)rc);
            fflush(stdout);
            return;
        }
    }
    if (d->out_w == w && d->out_h == h) return;
    d->out_w = w;
    d->out_h = h;
    printf("[vdec] output %dx%d (%d rows)\n", w, h, rows);
    fflush(stdout);
}

static int free_video_memory_kb(void) {
    FILE *f = fopen("/proc/media-mem", "r");
    if (!f) return 0;
    char line[512];
    int kb = 0;
    while (fgets(line, sizeof(line), f)) {
        const char *p = strstr(line, "remain=");
        if (p) kb = (int)strtol(p + 7, NULL, 10);
    }
    fclose(f);
    return kb;
}

/* Before the first start: how many pictures the memory allows to have out. Without room for at
 * least one more than the library's three the pictures are copied, as before. */
static void choose_display(struct xreal_vdec *d, int references) {
    if (d->live || !d->live_zero || d->display) return;
    /* Measured at 1080p with three pictures out: H.264 57 MB, HEVC 46 MB with five references;
     * the three display buffers made after the first picture take 9 MB more. */
    int picture = (int)((int64_t)3060 * d->coded_w * d->coded_h / (1920 * 1088)) + 1;
    int need = (d->vendor_codec == 2 ? 15 * picture + (references > 5 ? (references - 5) * picture : 0)
                                     : 19 * picture) + 9200 + 1500;
    int left = free_video_memory_kb() - need;
    int extra = left > 0 ? left / picture : 0;
    d->display = VDEC_LIBRARY_DISPLAY + extra;
    if (d->display > VDEC_FILE_DISPLAY) d->display = VDEC_FILE_DISPLAY;
    d->display = env_int("XREAL_VDEC_DISPLAY", d->display);
    if (d->display <= VDEC_LIBRARY_DISPLAY) d->live_zero = 0;
    if (d->live_zero && !getenv("XREAL_VDEC_PENDING")) d->max_pending += d->display - VDEC_LIBRARY_DISPLAY;
    printf("[vdec] %d MB over the need: %s\n", left / 1024, d->live_zero ? "pictures without a copy" : "copying pictures");
}

/* The library asks the decoder to scale to the film size without the rows the stream
 * hides: all 1088 were squeezed into 1080, blurred and up to 7 rows off at the bottom. The
 * parameters read back have no output size, and writing them as they are ends the scaling. */
static void apply_display(struct xreal_vdec *d) {
    int (*get)(int, uint32_t *) = dlsym(RTLD_DEFAULT, "AR_MPI_VDEC_GetChnParam");
    int (*set)(int, const uint32_t *) = dlsym(RTLD_DEFAULT, "AR_MPI_VDEC_SetChnParam");
    uint32_t param[64] = {0};
    int ok = get && set && get(0, param) == 0 && param[0] == (d->vendor_codec == 2 ? 265u : 96u);
    if (ok) {
        if (!d->live && d->live_zero) param[4] = (uint32_t)d->display;
        param[5] = param[6] = 0;
        ok = set(0, param) == 0;
    }
    if (ok || d->live || !d->live_zero) return;
    puts("[vdec] display count refused: copying pictures");
    d->live_zero = 0;
}

static int start_decoder(struct xreal_vdec *d) {
    int profile = env_int("XREAL_VDEC_PROFILE", d->vendor_codec == 2 ? 1 : 3);
    int high_res = (d->width * d->height) > (1280 * 720);
    int queued_frames = env_int("XREAL_VDEC_QUEUE", high_res ? 4 : 10);
    /* Size the reference pool from the H.264 level and frame size, while
     * keeping it within a fixed memory budget. 1080p Level 4.1 allows four
     * DPB pictures, which fit in the budget after stride alignment. */
    int dpb = d->vendor_codec == 2 ? d->hevc_pictures : dpb_frames(d->level, d->width, d->height);
    int default_references = dpb > 0 ? dpb : (high_res ? 2 : 4);
    if (!high_res && default_references > 8) default_references -= 2;
    int aligned_w = (d->width + 63) & ~63;
    int aligned_h = (d->height + 15) & ~15;
    uint64_t surface_bytes = (uint64_t)aligned_w * aligned_h * 3 / 2;
    int budget_references = surface_bytes ? (int)(VDEC_REFERENCE_BUDGET / surface_bytes) : 1;
    if (budget_references < 1) budget_references = 1;
    if (default_references > budget_references) default_references = budget_references;
    int references = env_int("XREAL_VDEC_REFS", default_references);
    if (references < 1) references = default_references;
    if (references > budget_references) references = budget_references;
    /* HEVC: the library makes a pool of refs + 5 pictures and the driver refuses a stream
     * whose SPS asks for more than it can give, so the H.264 budget does not apply. */
    if (d->vendor_codec == 2) {
        references = env_int("XREAL_VDEC_REFS", d->hevc_pictures > 5 ? d->hevc_pictures : 5);
        d->hevc_state = HEVC_WAIT_KEY;
    }
    /* AcquireFrameBuffer is polled without waiting, and a stream with B-frames
     * needs several packets before the first picture leaves the decoder. With 3
     * in flight a 1080p start failed on the first poll; 8 starts and plays it
     * (compressed packets only - the frame pool size is fixed by the library). */
    /* A stream without VUI bitstream_restriction makes the decoder hold a full DPB before its
     * first picture: MaxDpbFrames from the level and frame size (H.264 table A-1). A WhatsApp
     * Baseline 768x576 L3.1 video needs 10 and never started with 8 packets in flight. */
    /* dpb_frames() reads the H.264 level table; an HEVC level has other numbers. */
    int pending = dpb + 2 > 8 ? dpb + 2 : 8;
    if (pending > VDEC_MAX_PENDING) pending = VDEC_MAX_PENDING;
    d->max_pending = env_int("XREAL_VDEC_PENDING", d->live ? 1 : pending);
    if (d->max_pending > VDEC_MAX_PENDING) d->max_pending = VDEC_MAX_PENDING;
    choose_display(d, references);
    printf("[vdec] start profile=%d queue=%d refs=%d %dx%d br=%d fps=%d level=%d pending=%d\n",
            profile, queued_frames, references, d->width, d->height, d->bitrate, d->fps, d->level, d->max_pending);
    {
        int rc = d->start(d->handle, d->vendor_codec, profile, d->width, d->height,
                          d->bitrate, d->fps, queued_frames, references, NULL, 0);
        if (vdbg_on()) { printf("[vdbg] start rc=%d %dx%d q=%d refs=%d\n", rc, d->width, d->height, queued_frames, references); fflush(stdout); }
        if (rc != 0) return -1;
    }
    if (xreal_game == GAME_H264) {
        int (*preview)(int, int) = dlsym(RTLD_DEFAULT, "AR_MPI_VDEC_SetDisplayMode");
        if (preview) printf("[game] VDEC preview rc=%d\n", preview(0, 1));
    }
    d->active = 1;
    d->out_w = d->out_h = 0;
    apply_display(d);
    apply_output(d);
    return 0;
}

/* A held decoder frame goes back to the decoder from the worker thread (all decoder calls
 * stay on one thread); the slot stays busy until then. */
static void free_slot(struct xreal_vdec *d, int idx) {
    if (d->slots[idx].held) d->slots[idx].release_req = 1;
    else d->slots[idx].in_use = 0;
}

/* worker thread (or with the worker stopped): return the frames the player is done with */
static void release_requested(struct xreal_vdec *d) {
    for (int i = 0; i < VDEC_SLOTS; i++) {
        struct vdec_slot *s = &d->slots[i];
        if (!s->release_req) continue;
        d->release_frame(d->handle, &s->hw);
        s->held = s->release_req = s->in_use = 0;
    }
}

static void release_current_slot(struct xreal_vdec *d) {
    if (d->current_slot >= 0) {
        free_slot(d, d->current_slot);
        d->current_slot = -1;
    }
}

/* HEVC goes straight to the driver. XrlinuxCodecSendPacketBuffer takes only NAL type 19
 * (IDR_W_RADL) for a key frame and drops everything until it sees one: x265 writes type 20
 * and CRA (21), so no picture ever came out. The driver itself takes all of them. */
static int submit(struct xreal_vdec *d, const struct decoder_packet *packet) {
    if (d->vendor_codec != 2) return d->send(d->handle, packet);
    const struct vdec_stream stream = {
        .size = packet->size, .pts = packet->pts, .end_of_frame = 1,
        .end_of_stream = !packet->size, .display = !!packet->size, .data = packet->size ? packet->data : NULL,
    };
    return d->send_stream(0, &stream, 2000);
}

static int finish_decoder(struct xreal_vdec *d) {
    static const uint8_t end[] = {0, 0, 0, 1, 0};
    const struct decoder_packet packet = {.pts = -1, .data = end};
    d->eof = 1;
    return submit(d, &packet);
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
    /* Pictures nobody has asked for yet. One was forgotten here at every resume, and its buffer
     * was missing in the decoder until the end of the film. */
    for (int i = 0; i < d->ready_count; i++) free_slot(d, d->ready_q[(d->ready_head + i) % VDEC_READY_CAP]);
    for (int i = 0; i < d->q_count; i++) free_slot(d, d->queue[i]);
    release_requested(d);
    d->q_count = 0;
    d->ready_head = d->ready_tail = d->ready_count = 0;
}

void xreal_vdec_prepare_seek(struct xreal_vdec *d) {
    stop_worker(d);
}

#include "xreal_scanout.h"

static void drain_ready(struct xreal_vdec *d) {
    stop_scanout(d);
    release_current_slot(d);
    for (int i = 0; i < VDEC_SLOTS; i++) free_slot(d, i);
    release_requested(d);   /* the worker is stopped here */
    d->q_count = 0;
    d->ready_head = d->ready_tail = d->ready_count = 0;
    for (int i = 0; i < 16 && d->pending > 0; i++) {
        struct decoder_frame frame = {0};
        if (d->receive(d->handle, &frame, 0) != 0 || !frame.metadata) break;
        d->release_frame(d->handle, &frame);
        d->pending--;
    }
}

static void drop_maps(struct xreal_vdec *d) {
    for (int i = 0; i < d->map_count; i++) d->munmap_cache(d->maps[i].virt, d->maps[i].size);
    d->map_count = 0;
}

void xreal_vdec_close(struct xreal_vdec *d) {
    if (!d) return;
    stop_worker(d);
    if (!d->live && d->kept + d->copied)
        printf("[vdec] pictures without a copy: %d, copied: %d, queue %d, without a picture: %d, damaged: %d\n",
               d->kept, d->copied, d->file_queue, d->lost, d->damaged);
    if (d->munmap_cache) drop_maps(d);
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
    free(d->aud_buf);
    free(d->sps_buf);
    for (int i = 0; i < d->ahead_limit; i++) av_packet_free(&d->ahead[i]);
    av_bsf_free(&d->filter);
    av_packet_free(&d->packet);
    free(d);
}

struct xreal_vdec *xreal_vdec_open(AVStream *stream, int reorder_depth) {
    const AVCodecParameters *params = stream->codecpar;
    if ((params->codec_id != AV_CODEC_ID_H264 && params->codec_id != AV_CODEC_ID_HEVC) ||
        params->width <= 0 || params->height <= 0 ||
        params->width > 1920 || params->height > 1080) return NULL;
    if (params->codec_id == AV_CODEC_ID_HEVC && !env_int("XREAL_VDEC_HEVC", 1)) return NULL;
    /* 10-bit pictures hang the decoder, and it has no 4:2:2 or 4:4:4. HEVC: below. */
    if (params->codec_id == AV_CODEC_ID_H264) {
        int profile = params->profile & ~(FF_PROFILE_H264_CONSTRAINED | FF_PROFILE_H264_INTRA);
        if ((params->format != AV_PIX_FMT_NONE && params->format != AV_PIX_FMT_YUV420P &&
             params->format != AV_PIX_FMT_YUVJ420P) ||
            (params->profile > 0 && profile > FF_PROFILE_H264_HIGH && profile != FF_PROFILE_H264_STEREO_HIGH &&
             profile != FF_PROFILE_H264_MULTIVIEW_HIGH && params->format == AV_PIX_FMT_NONE)) {
            printf("H.264 profile %d, format %d: no hardware decoding\n", params->profile, params->format);
            return NULL;
        }
    }
    const AVBitStreamFilter *bsf = av_bsf_get_by_name(
        params->codec_id == AV_CODEC_ID_HEVC ? "hevc_mp4toannexb" : "h264_mp4toannexb");
    if (!bsf) return NULL;
    struct xreal_vdec *d = calloc(1, sizeof(*d));
    if (!d) return NULL;
    d->stream = stream;
    d->vendor_codec = params->codec_id == AV_CODEC_ID_HEVC ? 2 : 1;
    d->codec_name = params->codec_id == AV_CODEC_ID_HEVC ? "HEVC" : "H.264";
    d->audio_stream_index = -1;
    d->width = params->width;
    d->height = params->height;
    d->coded_w = (d->width + 15) & ~15;
    d->coded_h = (d->height + 15) & ~15;
    d->level = params->level;
    d->live = xreal_game || env_int("XREAL_LIVE", 0);
    d->live_aud = d->vendor_codec == 1 && env_int("XREAL_LIVE_AUD", xreal_game == GAME_H264);
    /* Avoid blocking for the next Steam packet while the current picture
     * is still being decoded, especially with depth processing active. */
    int steam = xreal_game == GAME_H264 && getenv("XREAL_STEAM_AU");
    d->live_idle = env_int("XREAL_LIVE_IDLE", steam ? 5 : (xreal_game ? 2 : 20));
    /* Files too: the picture is read once, straight from the cached decoder mapping,
     * instead of being copied to a slot first (3 MB per 1080p picture). Off from 2026-12-23
     * while films froze on resume; receive_file() and VDEC_FILE_HOLD are the answer to that. */
    d->live_zero = d->live ? env_int("XREAL_LIVE_ZERO", 1) : env_int("XREAL_FILE_ZERO", 1);
    d->sps_fix = xreal_game == GAME_H264 && d->vendor_codec == 1 && env_int("XREAL_GAME_SPS_FIX", 1);
    if (d->live_idle < 1) d->live_idle = 1;
    d->ahead_limit = d->live && xreal_game != GAME_TS ? 1 : VDEC_LOOKAHEAD;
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
    if (d->vendor_codec == 2) {
        /* 10-bit pictures hang the decoder for the rest of the boot (H.264 too), so only
         * a stream whose SPS says 8-bit 4:2:0 may reach it. */
        struct hevc_sps sps = {0};
        const AVCodecParameters *out = d->filter->par_out;
        if (hevc_find_sps(out->extradata, (uint32_t)(out->extradata_size > 0 ? out->extradata_size : 0), &sps) < 0 ||
            sps.depth != 8 || sps.chroma != 1) {
            printf("HEVC %d-bit chroma=%d: no hardware decoding\n", sps.depth, sps.chroma);
            goto fail;
        }
        d->hevc_pictures = sps.pictures;
        d->coded_w = sps.width;
        d->coded_h = sps.height;
    }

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
    d->query = dlsym(RTLD_DEFAULT, "AR_MPI_VDEC_QueryStatus");
    if (!create || !d->start || !d->stop || !d->release ||
        !d->send || !d->receive || !d->release_frame) goto fail;
    d->send_stream = dlsym(RTLD_DEFAULT, "AR_MPI_VDEC_SendStream");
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
    /* The vendor pool is sized by mpp_vb_config at boot; a 1080p channel then dies with
     * AR_ERR_VDEC_NOMEM. XrlinuxTestVbInit creates a dedicated pool for exactly this
     * size, so the channel has frames to hand out. Off unless asked: a pool created
     * here lives until the process exits and a botched start leaves VDEC unusable. */
    if (env_int("XREAL_VDEC_VBINIT", 0)) {
        int (*vbinit)(int *, int, int, int, int) = dlsym(library, "XrlinuxTestVbInit");
        if (vbinit) {
            int pool = -1;
            int blocks = env_int("XREAL_VDEC_VBBLOCKS", 12);
            int rc = vbinit(&pool, d->width, d->height, 0, blocks);
            printf("[vdec] vbinit %dx%d blocks=%d rc=%d pool=%d\n", d->width, d->height, blocks, rc, pool);
            fflush(stdout);
        }
    }
    if (create(&d->handle) != 0 || !d->handle || start_decoder(d) != 0) goto fail;
    /* The library loads libmpi_vdec itself, at the latest while it starts. */
    if (!d->send_stream) d->send_stream = dlsym(RTLD_DEFAULT, "AR_MPI_VDEC_SendStream");
    if (!d->query) d->query = dlsym(RTLD_DEFAULT, "AR_MPI_VDEC_QueryStatus");
    if (d->vendor_codec == 2 && !d->send_stream) goto fail;
    printf("Hardware %s decoder ready: %dx%d at %d fps (cached=%d)\n", d->codec_name,
           d->width, d->height, d->fps, !!(d->mmap_cache && d->munmap_cache && d->invalid_cache_pa));
    fflush(stdout);
    return d;

fail:
    xreal_vdec_close(d);
    return NULL;
}

void xreal_vdec_set_audio_sink(struct xreal_vdec *d, int stream_index,
                               xreal_audio_pkt_cb cb, void *opaque) {
    if (!d) return;
    d->audio_stream_index = stream_index;
    d->audio_cb = cb;
    d->audio_opaque = opaque;
}

/* A damaged packet costs one picture, not the hardware decoder. */
static int skip_damaged(struct xreal_vdec *d, int result) {
    if (d->live || result != AVERROR_INVALIDDATA || d->damaged >= 1000) return 0;
    if (!d->damaged++) puts("[vdec] damaged packet left out");
    return 1;
}

static int read_packet(struct xreal_vdec *d, AVFormatContext *format, AVPacket *output) {
    int result = av_bsf_receive_packet(d->filter, output);
    while (result == AVERROR(EAGAIN) || skip_damaged(d, result)) {
        do {
            av_packet_unref(d->packet);
            result = av_read_frame(format, d->packet);
            if (result == 0 && d->audio_cb && d->packet->stream_index == d->audio_stream_index) {
                d->audio_cb(d->audio_opaque, d->packet->pts, d->packet->data, d->packet->size);
            }
        } while ((result == 0 && d->packet->stream_index != d->stream->index) || skip_damaged(d, result));
        if (result == AVERROR(EAGAIN)) return result;   /* nonblocking game read: nothing yet */
        if (result < 0 && result != AVERROR_EOF) {
            printf("[vdec] reading the film failed (%d)\n", result);
            d->input_failed = 1;
            return -1;
        }
        result = av_bsf_send_packet(d->filter, result == AVERROR_EOF ? NULL : d->packet);
        if (skip_damaged(d, result)) {
            result = AVERROR(EAGAIN);
            continue;
        }
        if (result < 0) return -1;
        result = av_bsf_receive_packet(d->filter, output);
    }
    return result;
}

/* Game: rewrite the SPS of an access unit so the decoder may output each picture as
 * soon as it is decoded. Returns the data to send (the packet itself when unchanged). */
static const uint8_t *fix_game_sps(struct xreal_vdec *d, const uint8_t *data, uint32_t *size) {
    uint32_t n = *size;
    for (uint32_t i = 0; i + 3 < n; i++) {
        if (data[i] || data[i + 1] || data[i + 2] != 1) continue;
        uint32_t start = i + 3;
        int type = data[start] & 0x1f;
        if (type == 1 || type == 5) break;   /* parameter sets come before the slices */
        if (type != 7) continue;
        uint32_t end = start + 1;
        while (end + 2 < n && !(data[end] == 0 && data[end + 1] == 0 && data[end + 2] <= 1)) end++;
        if (end + 2 >= n) end = n;
        uint8_t fixed[1024];
        struct sps_low_delay info;
        int len = sps_fix_low_delay(data + start, end - start, fixed, sizeof(fixed), &info);
        if (d->sps_logged < 2) {
            d->sps_logged++;
            printf("[game] SPS profile=%d level=%d refs=%d poc=%d vui=%d restriction=%d reorder=%d dpb=%d -> %s\n",
                   info.profile, info.level, info.refs, info.poc_type, info.had_vui, info.had_restriction,
                   info.reorder, info.dec_buffering, len > 0 ? "no reordering declared" : "unchanged");
            fflush(stdout);
        }
        if (len <= 0) return data;
        uint32_t need = n - (end - start) + (uint32_t)len;
        if (need > d->sps_cap) {
            uint8_t *grown = realloc(d->sps_buf, need);
            if (!grown) return data;
            d->sps_buf = grown;
            d->sps_cap = need;
        }
        memcpy(d->sps_buf, data, start);
        memcpy(d->sps_buf + start, fixed, (size_t)len);
        memcpy(d->sps_buf + start + len, data + end, n - end);
        *size = need;
        return d->sps_buf;
    }
    return data;
}

static int send_packet(struct xreal_vdec *d, AVFormatContext *format) {
    /* On open/seek, only pre-read enough packets for B-frame PTS reordering
     * (8 packets) so the first keyframe hits the HW decoder immediately, then
     * grow the lookahead buffer up to ahead_limit (+2 packets per frame) in
     * the background with zero startup/seek stall. */
    int min_fill = d->live ? 1 : 8;
    /* The audio device needs PCM before its matching picture. Read only
     * enough compressed video ahead to cover that lead, never for raw AVC. */
    if (xreal_game == GAME_TS) {
        int lead = d->audio_cb ? (int)((xreal_audio_latency_us() * d->fps + 999999) / 1000000) + 1 : 1;
        min_fill = lead;
    }
    if (min_fill > d->ahead_limit) min_fill = d->ahead_limit;
    int target = d->ahead_count < min_fill ? min_fill : d->ahead_count + 2;
    if (xreal_game == GAME_TS) target = min_fill;
    if (target > d->ahead_limit) target = d->ahead_limit;
    while (!d->input_eof && d->ahead_count < target) {
        int tail = (d->ahead_head + d->ahead_count) % d->ahead_limit;
        int result = read_packet(d, format, d->ahead[tail]);
        if (result == AVERROR_EOF) {
            d->input_eof = 1;
            break;
        }
        if (result == AVERROR(EAGAIN)) {
            if (d->ahead_count == 0) return 2;
            break;
        }
        if (result < 0) return -1;
        if (d->vendor_codec == 2 &&
            !hevc_keep_packet(&d->hevc_state, hevc_picture_type(d->ahead[tail]->data, (uint32_t)d->ahead[tail]->size))) {
            av_packet_unref(d->ahead[tail]);
            continue;
        }
        if (!pts_put(&d->times, d->ahead[tail]->pts)) return -1;
        d->ahead_count++;
    }
    if (d->ahead_count == 0) {
        /* The firmware may reject an empty packet. Retrieve buffered pictures
         * until AcquireFrameBuffer reports the queue is empty. */
        finish_decoder(d);
        return 0;
    }
    AVPacket *source = d->ahead[d->ahead_head];
    const uint8_t *data = source->data;
    uint32_t size = (uint32_t)source->size;
    if (d->sps_fix) data = fix_game_sps(d, data, &size);
    if (d->live && d->live_aud) {
        /* An access unit delimiter after the picture tells a stream-mode decoder that the
         * picture is complete, so it need not wait for the next frame's start code. */
        static const uint8_t aud[] = {0, 0, 0, 1, 0x09, 0x10};
        uint32_t need = size + (uint32_t)sizeof(aud);
        if (need > d->aud_cap) {
            uint8_t *grown = realloc(d->aud_buf, need);
            if (grown) {
                d->aud_buf = grown;
                d->aud_cap = need;
            }
        }
        if (need <= d->aud_cap) {
            memcpy(d->aud_buf, data, size);
            memcpy(d->aud_buf + size, aud, sizeof(aud));
            data = d->aud_buf;
            size = need;
        }
    }
    const struct decoder_packet packet = {
        .pts = source->pts, .data = data, .size = size,
    };
    int result = submit(d, &packet);
    if (vdbg_on()) {
        static int n;
        if (n++ < 12) { printf("[vdbg] send #%d rc=%d size=%u pts=%ld\n", n, result, packet.size, (long)packet.pts); fflush(stdout); }
    }
    av_packet_unref(source);
    d->ahead_head = (d->ahead_head + 1) % d->ahead_limit;
    d->ahead_count--;
    if (result != 0) return -1;
    d->pending++;
    d->sent_size[d->sent++ % 64] = size;
    return 1;
}

static uint32_t last_packets(const struct xreal_vdec *d, unsigned count) {
    uint32_t bytes = 0;
    if (count > 64) count = 64;
    for (unsigned i = 1; i <= count && i <= d->sent; i++) bytes += d->sent_size[(d->sent - i) % 64];
    return bytes;
}

/* Does the next packet fit into the driver's stream buffer? Only near the limit is the decoder
 * asked: words 3, 6 and 7 of the channel status are packets not read yet, received, decoded.
 * The packet being read still takes its place, and one that does not fit at the end of the
 * ring starts over at its beginning, so up to its own size may be lost there. */
static int stream_room(const struct xreal_vdec *d) {
    uint32_t next = d->ahead_count ? (uint32_t)d->ahead[d->ahead_head]->size : 0;
    if (d->pending <= 0 || last_packets(d, (unsigned)d->pending) + 2 * next <= VDEC_STREAM_BYTES) return 1;
    uint32_t status[64] = {0};
    if (!d->query || d->query(0, status) != 0) return 0;
    return status[6] == status[7] || last_packets(d, status[3] + 1) + 2 * next <= VDEC_STREAM_BYTES;
}

/* The firmware outputs pictures in display order but can echo decode-order PTS.
 * Match each output picture to the earliest presentation timestamp in the input
 * window. The lookahead stays in compressed memory and does not grow the HW pool. */
static int64_t picture_timestamp(struct xreal_vdec *d, int64_t named) {
    int lost;
    if (d->live) d->times.good = 0;   /* one packet in flight: nothing to find out */
    int64_t time = pts_take(&d->times, named, &lost);
    if (lost) {
        d->lost += lost;
        d->pending = d->pending > lost ? d->pending - lost : 0;
    }
    return time;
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

/* Annex B game input from a pipe: the next frame can be read without blocking
 * (AVFMT_FLAG_NONBLOCK in xreal_annexb.h). */
static int game_input_can_poll(AVFormatContext *format) {
    return xreal_game == GAME_H264 && format && format->iformat && format->iformat->long_name &&
           !strcmp(format->iformat->long_name, "Live Annex B");
}

/* Send the next frame only if it has fully arrived. Returns 2 when it has not. */
static int send_packet_now(struct xreal_vdec *d, AVFormatContext *format) {
    int flags = format->flags;
    format->flags |= AVFMT_FLAG_NONBLOCK;
    int result = send_packet(d, format);
    format->flags = flags;
    return result;
}

/* How long a game keeps watching the decoder for the picture it was just given before
 * a blocking read of the next frame. A still screen sends no frames, so the worker then
 * sleeps in the read as before instead of polling. */
#define GAME_PICTURE_WAIT_US 100000

/* Files without a copy: feed and fetch in turns so that neither can block the other.
 * 1 = picture, 0 = end of the film, -1 = decoder failure. */
static int receive_file(struct xreal_vdec *d, AVFormatContext *format, struct decoder_frame *hw) {
    int64_t begin = vdec_now_us(), since = begin;
    /* A packet without a free picture keeps the decoder service polling: 12 % of a core all
     * through a film with ten packets queued, nothing with four. */
    if (!d->file_queue) d->file_queue = d->max_pending < VDEC_FILE_QUEUE ? d->max_pending : VDEC_FILE_QUEUE;
    for (;;) {
        while (!d->eof && d->pending < d->file_queue && stream_room(d)) {
            if (send_packet(d, format) < 0) return -1;
            begin = since = vdec_now_us();   /* a slow network is not a decoder failure */
        }
        if (d->eof && d->pending <= 0) return 0;
        memset(hw, 0, sizeof(*hw));
        /* waits up to 40 ms for a picture by itself, or comes back at once */
        int64_t asked = vdec_now_us();
        if (d->receive(d->handle, hw, 0) == 0 && hw->metadata) {
            d->file_started = 1;
            return 1;
        }
        if (d->stop_thread) return -1;
        pthread_mutex_lock(&d->lock);
        release_requested(d);   /* the decoder may be waiting for one of these */
        int waiting = d->ready_count;
        pthread_mutex_unlock(&d->lock);
        int64_t now = vdec_now_us();
        if (waiting && !d->eof) begin = now;   /* one is left to show, always so in a pause */
        if (now - begin > (d->eof ? 300000 : 5000000)) return d->eof ? 0 : -1;
        /* Ask for the state only after a real wait. Asking every millisecond was the one thing
         * new when the decoder service hung twice at the start of a film (2026-12-24). */
        if (!d->eof && now - since >= 30000) {
            uint32_t status[64] = {0};
            int known = d->query && d->query(0, status) == 0;
            since = now;
            if (!known || status[6] - status[7] <= 1) {
                /* All is decoded and no picture came out: the stream needs more packets. H.264
                 * packets are decoded when the next one arrives, so the last does not count.
                 * Before the first picture after a seek that says nothing about the rest of it. */
                if (d->pending < 48 && stream_room(d)) {
                    if (d->file_started && !waiting && d->file_queue < d->max_pending) d->file_queue++;
                    if (send_packet(d, format) < 0) return -1;
                    begin = since = vdec_now_us();
                }
            } else if (!waiting && d->live_zero && !status[4]) {
                /* Packets left unread: pictures kept back may be what the decoder is short of. */
                d->starved = now - d->starved_us < 10000000 ? d->starved + 1 : 1;
                d->starved_us = now;
                if (d->starved >= VDEC_FILE_STARVED) {
                    puts("[vdec] decoder short of pictures: copying from here on");
                    d->live_zero = 0;
                }
            }
        }
        if (now - asked < 1000) usleep(1000);
    }
}

static int acquire_to_slot(struct xreal_vdec *d, AVFormatContext *format) {
    int64_t t_start = vdec_now_us(), t_read = 0;
    /* Files, copied or not: heavy packets sent without looking at the stream buffer overwrote
     * unread ones, and half a picture came out as an old one. */
    int file = !d->live;
    while (!file && !d->eof && d->pending < d->max_pending) {
        int64_t t0 = vdec_now_us();
        if (send_packet(d, format) < 0) return -1;
        t_read += vdec_now_us() - t0;
    }
    struct decoder_frame hw = {0};
    if (file) {
        int got = receive_file(d, format, &hw);
        if (got <= 0) return got;
    } else {
        if (d->eof && d->pending <= 0) return 0;
        int rc = d->receive(d->handle, &hw, 0);
        /* Live: a screen stream has no B-frames, so wait briefly for the picture of the
         * packet just sent instead of queueing more input (each queued packet is a frame
         * of latency); feed another packet only if the decoder really needs one. */
        /* A still screen sends no packets for a long time: waiting on the network is fine.
         * Only a full queue with no picture for 5 s is a real decoder failure. */
        int idle = 0, stuck = 0;
        /* Keep polling decoded pictures while the next access unit arrives. */
        int game_poll = game_input_can_poll(format);
        int64_t wait_from = vdec_now_us();
        int limit = xreal_game == GAME_H264 ? VDEC_MAX_PENDING : 8;
        while (d->live && (rc != 0 || !hw.metadata) && !d->eof && !d->stop_thread) {
            if (xreal_game == GAME_H264 && d->live_zero) {
                pthread_mutex_lock(&d->lock);
                release_requested(d);
                pthread_mutex_unlock(&d->lock);
            }
            if (d->pending < limit && ++idle >= d->live_idle) {
                int64_t t0 = vdec_now_us();
                int sent;
                if (game_poll && t0 - wait_from < GAME_PICTURE_WAIT_US) {
                    sent = send_packet_now(d, format);
                    if (sent == 2) {
                        t_read += vdec_now_us() - t0;
                        usleep(500);
                        rc = d->receive(d->handle, &hw, 0);
                        continue;
                    }
                } else {
                    sent = send_packet(d, format);
                }
                idle = 0;
                wait_from = vdec_now_us();
                t_read += vdec_now_us() - t0;
                if (sent < 0) {
                    puts("[vdec] live: input ended");
                    fflush(stdout);
                    return -1;
                }
            } else {
                usleep(1000);
                if (d->pending >= limit && ++stuck > (xreal_game == GAME_H264 ? 200 : 5000)) {
                    printf("[vdec] live: no picture with %d packets queued (rc=%d)\n", d->pending, rc);
                    fflush(stdout);
                    break;
                }
            }
            rc = d->receive(d->handle, &hw, 0);
        }
        if (vdbg_on()) {
            static int n;
            if (n++ < 40 || rc != 0) {
                printf("[vdbg] recv #%d rc=%d meta=%s pending=%d eof=%d\n",
                       n, rc, hw.metadata ? "yes" : "no", d->pending, d->eof);
                fflush(stdout);
            }
        }
        /* HEVC reports -1 while its DPB is still filling, H.264 reports 0; both mean
         * "no picture yet". Give the decoder a few more packets before calling it dead:
         * a 1280x720 HEVC stream needs more than the 10 packets the queue allows. */
        for (int tries = 0; rc != 0 && !hw.metadata && !d->eof && !d->stop_thread && tries < 40; tries++) {
            /* Keep feeding past the queue limit while the first picture is missing:
             * a 720p HEVC stream had nothing after the 10 packets the limit allows. */
            if (send_packet(d, format) < 0) break;
            usleep(2000);
            rc = d->receive(d->handle, &hw, 0);
        }
        if (rc != 0 || !hw.metadata) return d->eof ? 0 : -1;
    }
    d->pending--;
    int64_t t_got = vdec_now_us();

    const struct frame_metadata *m = hw.metadata;
    if (m->width < 32 || m->height < 32 || m->width > (uint32_t)d->width || m->height > (uint32_t)d->height ||
        (d->live && (m->width != (uint32_t)d->width || m->height != (uint32_t)d->height)) ||
        !m->planes[0] || !m->planes[1] || !m->planes[2] ||
        m->stride_y < m->width || m->stride_uv < (m->width + 1) / 2) {
        printf("Hardware decoder frame layout: %ux%u format=%u flags=%u stride=%u/%u planes=%d%d%d bytes=%lu\n",
               m->width, m->height, m->format, m->flags, m->stride_y, m->stride_uv,
               !!m->planes[0], !!m->planes[1], !!m->planes[2], (unsigned long)hw.size);
        fflush(stdout);
        d->release_frame(d->handle, &hw);
        return -1;
    }

    int slot_idx = -1, kept = 0;
    pthread_mutex_lock(&d->lock);
    if (file) release_requested(d);
    for (int i = 0; i < VDEC_SLOTS; i++) kept += d->slots[i].held;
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
        if (d->live) {
            puts("[vdec] live: all frame slots busy");
            fflush(stdout);
        }
        return -1;
    }

    const uint8_t *src0 = m->planes[0];
    const uint8_t *src1 = m->planes[1];
    const uint8_t *src2 = m->planes[2];
    uint8_t *cached = NULL;
    uint32_t cached_sz = 0;
    int keep_map = 0;
    /* The firmware can report the full physical allocation but omit its virtual base.
     * In that layout the luma plane is the first byte of the allocation. */
    uintptr_t base = (uintptr_t)(hw.contiguous ? hw.contiguous : src0);
    uint64_t y_bytes = (uint64_t)m->stride_y * m->height;
    uint64_t uv_bytes = (uint64_t)m->stride_uv * ((m->height + 1) / 2);
    if (d->mmap_cache && d->munmap_cache && d->invalid_cache_pa &&
        hw.physical_address >= 0x33000000ULL &&
        hw.size >= y_bytes + 2 * uv_bytes && hw.size <= 16U * 1024U * 1024U &&
        (uintptr_t)src0 >= base && (uintptr_t)src1 >= base && (uintptr_t)src2 >= base) {
        uint64_t off0 = (uintptr_t)src0 - base;
        uint64_t off1 = (uintptr_t)src1 - base;
        uint64_t off2 = (uintptr_t)src2 - base;
        if (off0 <= hw.size - y_bytes && off1 <= hw.size - uv_bytes && off2 <= hw.size - uv_bytes &&
            (hw.contiguous || (off1 >= y_bytes && off2 >= off1 + uv_bytes))) {
            uint32_t sz = (uint32_t)hw.size;
            void *v = NULL;
            int cached_map = 0;
            for (int i = 0; i < d->map_count; i++) {
                if (d->maps[i].pa == hw.physical_address && d->maps[i].size == sz) {
                    v = d->maps[i].virt;
                    cached_map = 1;
                    break;
                }
            }
            if (!v) {
                v = d->mmap_cache(hw.physical_address, sz);
                if (v && v != (void *)-1 && d->map_count < 16) {
                    d->maps[d->map_count].pa = hw.physical_address;
                    d->maps[d->map_count].size = sz;
                    d->maps[d->map_count].virt = v;
                    d->map_count++;
                    cached_map = 1;
                }
            }
            if (v && v != (void *)-1) {
                /* A game picture goes to the display as it is; see xreal_vdec_cpu_reads(). */
                int direct = xreal_game == GAME_H264 && d->live_zero && cached_map;
                int irc = direct ? 0 : d->invalid_cache_pa(hw.physical_address, sz);
                if (d->pts_logged == 0 && d->q_count == 0) {
                    printf("VDEC invalid_cache_pa rc=0x%x\n", (unsigned)irc);
                    fflush(stdout);
                }
                if (irc == 0) {
                    cached = (uint8_t *)v;
                    cached_sz = sz;
                    keep_map = cached_map;
                    src0 = cached + off0;
                    src1 = cached + off1;
                    src2 = cached + off2;
                } else if (!cached_map) {
                    d->munmap_cache(v, sz);
                }
            }
        }
    }

    struct vdec_slot *s = &d->slots[slot_idx];
    s->w = (int)m->width;
    s->h = (int)m->height;
    if (d->out_w && s->w == d->out_w && s->h >= d->out_h) s->h = d->out_h;
    int uv_w = (s->w + 1) / 2;
    int uv_h = (s->h + 1) / 2;
    s->pts = picture_timestamp(d, hw.pts);
    s->in_use = 1;
    int keep = d->live_zero && cached && keep_map && (d->live || kept < VDEC_FILE_HOLD);
    if (keep) d->kept++;
    else d->copied++;
    if (keep) {
        /* Live: show straight from the decoder's buffer (cache already invalidated); the
         * 3 MB copy was ~7 ms of the ~18 ms per picture. Released once shown. */
        s->py = (uint8_t *)src0;
        s->pu = (uint8_t *)src1;
        s->pv = (uint8_t *)src2;
        s->sy = (int)m->stride_y;
        s->suv = (int)m->stride_uv;
        s->hw = hw;
        s->scanout_layout = m->format == 23 && (!hw.contiguous || m->planes[0] == hw.contiguous);
        s->held = 1;
        s->stale = xreal_game == GAME_H264;
        s->release_req = 0;
    } else {
        copy_plane(s->y, src0, s->w, (int)m->stride_y, s->h);
        copy_plane(s->u, src1, uv_w, (int)m->stride_uv, uv_h);
        copy_plane(s->v, src2, uv_w, (int)m->stride_uv, uv_h);
        s->py = s->y;
        s->pu = s->u;
        s->pv = s->v;
        s->sy = s->w;
        s->suv = uv_w;
        s->held = 0;
        if (cached && !keep_map) d->munmap_cache(cached, cached_sz);
        d->release_frame(d->handle, &hw);
    }
    d->queue[d->q_count++] = slot_idx;
    int64_t t_end = vdec_now_us();
    d->st_read_us += t_read;
    d->st_hw_us += (t_got - t_start) - t_read;
    d->st_copy_us += t_end - t_got;
    d->st_n++;
    return 1;
}

static void *vdec_worker(void *opaque) {
    struct xreal_vdec *d = (struct xreal_vdec *)opaque;
    for (;;) {
        /* Allow a second ready AVC picture in games so the consumer can skip
         * a stale one when conversion takes longer than one refresh. */
        int cap = d->live_zero ? 1 + __atomic_load_n(&d->allow_live_drop, __ATOMIC_RELAXED) : VDEC_READY_CAP;
        pthread_mutex_lock(&d->lock);
        for (;;) {
            release_requested(d);
            if (d->stop_thread || d->ready_count < cap) break;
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

int xreal_vdec_next_raw(struct xreal_vdec *d, AVFormatContext *format, struct xreal_raw_frame *out) {
    memset(out, 0, sizeof(*out));
    while (!d->eof && d->pending < d->max_pending) {
        if (send_packet(d, format) < 0) return -1;
    }
    if (d->eof && d->pending <= 0) return 0;
    struct decoder_frame hw = {0};
    int rc = d->receive(d->handle, &hw, 0);
    int idle = 0;
    while ((rc != 0 || !hw.metadata) && !d->eof) {
        if (format->interrupt_callback.callback &&
            format->interrupt_callback.callback(format->interrupt_callback.opaque)) return -1;
        if (d->pending < 8 && ++idle >= 2) {   /* zero-copy is live only: keep latency low */
            idle = 0;
            if (send_packet(d, format) < 0) return -1;
        } else {
            usleep(1000);
        }
        rc = d->receive(d->handle, &hw, 0);
    }
    if (rc != 0 || !hw.metadata) return d->eof ? 0 : -1;
    d->pending--;
    (void)picture_timestamp(d, hw.pts);   /* keep the timestamp window from filling up */
    const struct frame_metadata *m = hw.metadata;
    if (!m->planes[0] || !m->planes[1] || !m->planes[2] || !hw.physical_address) {
        d->release_frame(d->handle, &hw);
        return -1;
    }
    _Static_assert(sizeof(out->hw) == sizeof(hw), "raw frame size");
    memcpy(out->hw, &hw, sizeof(hw));
    /* physical_address is the start of the contiguous buffer; the planes sit at the same
     * offsets as in the virtual mapping. */
    uint8_t *base = hw.contiguous ? hw.contiguous : m->planes[0];
    for (int i = 0; i < 3; i++) {
        out->virt[i] = m->planes[i];
        out->phys[i] = hw.physical_address + (uint64_t)(m->planes[i] - base);
    }
    out->stride[0] = m->stride_y;
    out->stride[1] = out->stride[2] = m->stride_uv;
    out->width = (int)m->width;
    out->height = (int)m->height;
    out->format = (int)m->format;
    out->valid = 1;
    static int logged;
    if (logged++ < 2) {
        printf("[zerocopy] %ux%u fmt=%u stride=%u/%u pa=0x%llx size=%llu base=%p planes=%p %p %p\n",
               m->width, m->height, m->format, m->stride_y, m->stride_uv,
               (unsigned long long)hw.physical_address, (unsigned long long)hw.size,
               (void *)base, (void *)m->planes[0], (void *)m->planes[1], (void *)m->planes[2]);
        fflush(stdout);
    }
    return 1;
}

void xreal_vdec_release_raw(struct xreal_vdec *d, struct xreal_raw_frame *f) {
    if (!f->valid) return;
    struct decoder_frame hw;
    memcpy(&hw, f->hw, sizeof(hw));
    d->release_frame(d->handle, &hw);
    f->valid = 0;
}

int xreal_vdec_wait(struct xreal_vdec *d, int timeout_ms) {
    if (!d->thread_running) return 1;   /* xreal_vdec_next starts the worker */
    struct timespec until;
    clock_gettime(CLOCK_REALTIME, &until);   /* d->cond uses the default clock */
    until.tv_nsec += (long)timeout_ms * 1000000L;
    until.tv_sec += until.tv_nsec / 1000000000L;
    until.tv_nsec %= 1000000000L;
    pthread_mutex_lock(&d->lock);
    /* The game has already converted this surface to RGB. Keeping it
     * until the next picture arrives can exhaust the decoder pool. */
    if (xreal_game == GAME_H264 && d->live_zero) {
        release_current_slot(d);
        pthread_cond_broadcast(&d->cond);
    }
    while (d->ready_count == 0 && !d->thread_eof && !d->thread_err) {
        if (pthread_cond_timedwait(&d->cond, &d->lock, &until) != 0) break;
    }
    int ready = d->ready_count > 0 || d->thread_eof || d->thread_err;
    pthread_mutex_unlock(&d->lock);
    return ready;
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
    /* Live: when pictures arrived in a burst (network jitter), show the newest and drop the
     * late ones instead of converting each (~10 ms apiece) and falling further behind. */
    while (d->live && d->ready_count > 1) {
        free_slot(d, d->ready_q[d->ready_head]);
        d->ready_head = (d->ready_head + 1) % VDEC_READY_CAP;
        d->ready_count--;
        d->skipped++;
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

    frame->width = s->w;
    frame->height = s->h;
    frame->format = AV_PIX_FMT_YUV420P;
    frame->colorspace = d->stream->codecpar->color_space;
    frame->color_range = d->stream->codecpar->color_range;
    frame->best_effort_timestamp = s->pts;
    frame->data[0] = s->py;
    frame->data[1] = s->pu;
    frame->data[2] = s->pv;
    frame->linesize[0] = s->sy;
    frame->linesize[1] = frame->linesize[2] = s->suv;
    return 1;
}

void xreal_vdec_allow_live_drop(struct xreal_vdec *d, int allow) {
    if (d) __atomic_store_n(&d->allow_live_drop, !!allow, __ATOMIC_RELAXED);
}

/* Before the CPU reads a picture. Clearing the cache costs 0.8 ms of CPU time per picture. */
void xreal_vdec_cpu_reads(struct xreal_vdec *d, const AVFrame *frame) {
    if (!d) return;
    for (int i = 0; i < VDEC_SLOTS; i++) {
        struct vdec_slot *s = &d->slots[i];
        if (!s->held || !s->stale || s->py != frame->data[0]) continue;
        d->invalid_cache_pa(s->hw.physical_address, (uint32_t)s->hw.size);
        s->stale = 0;
    }
}

int xreal_vdec_input_failed(const struct xreal_vdec *d) {
    return d && d->input_failed;
}

int xreal_vdec_skipped(const struct xreal_vdec *d) {
    return d ? d->skipped : 0;
}

void xreal_vdec_take_stats(struct xreal_vdec *d, double *read_ms, double *hw_ms, double *copy_ms) {
    int n = d && d->st_n ? d->st_n : 0;
    *read_ms = n ? d->st_read_us / 1000.0 / n : 0;
    *hw_ms = n ? d->st_hw_us / 1000.0 / n : 0;
    *copy_ms = n ? d->st_copy_us / 1000.0 / n : 0;
    if (d) d->st_read_us = d->st_hw_us = d->st_copy_us = d->st_n = 0;
}

/* Empty the channel but keep its memory. A full stop hands ~55 MB back, and the display
 * pool made since then sits in the hole the decoder needs again: with Depth 3D on, every
 * 1080p seek then died with AR_ERR_VDEC_NOMEM and went on in software. */
static int reset_channel(void) {
    int (*halt)(int) = dlsym(RTLD_DEFAULT, "AR_MPI_VDEC_StopRecvStream");
    int (*reset)(int) = dlsym(RTLD_DEFAULT, "AR_MPI_VDEC_ResetChn");
    int (*resume)(int) = dlsym(RTLD_DEFAULT, "AR_MPI_VDEC_StartRecvStream");
    if (!halt || !reset || !resume || !env_int("XREAL_VDEC_KEEP", 1)) return -1;
    if (halt(0) != 0) return -1;
    int rc = reset(0);
    int rc2 = resume(0);
    if (rc || rc2) printf("[vdec] channel reset rc=%x/%x: full restart\n", (unsigned)rc, (unsigned)rc2);
    return rc || rc2 ? -1 : 0;
}

int xreal_vdec_reset(struct xreal_vdec *d) {
    stop_worker(d);
    int fresh = !d->live && d->active && !d->sent && !d->pending;   /* packets read, none sent */
    drain_ready(d);
    int w, h;
    output_size(d, &w, &h);
    if (d->out_w && !w) printf("[vdec] output %dx%d: full restart\n", d->width, d->height);
    int kept = !d->live && d->active && !(d->out_w && !w) && (fresh || reset_channel() == 0);
    if (!kept) {
        drop_maps(d);   /* the picture on screen may be drawn again: keep the maps while the pool lives */
        if (d->stop(d->handle) != 0) return -1;
        d->active = 0;
    }
    av_bsf_flush(d->filter);
    av_packet_unref(d->packet);
    for (int i = 0; i < d->ahead_limit; i++) av_packet_unref(d->ahead[i]);
    d->ahead_count = d->ahead_head = d->times.count = d->input_eof = 0;
    d->pending = d->eof = d->file_started = 0;
    d->sent = 0;
    d->input_failed = 0;
    d->hevc_state = HEVC_WAIT_KEY;
    if (!kept) return start_decoder(d);
    apply_output(d);
    return 0;
}

int xreal_vdec_probe(void) {
    /* Кодеко-библиотека сама тянет всю цепочку HAL/MPI с RTLD_GLOBAL —
     * грузим её первой, чтобы символы разрешались в общем пространстве. */
    void *codec = dlopen("/usrdata/pilot/bin/libxrlinux_codec.so", RTLD_NOW | RTLD_GLOBAL);
    printf("probe: codec=%s\n", codec ? "ok" : dlerror());
    fflush(stdout);
    static const char *chain[] = {
        "/usr/lib/libmpp_service.so", "/usr/lib/libhal_proc.so", "/usr/lib/libhal_vb.so",
        "/usr/lib/libhal_vpss.so", "/usr/lib/libhal_vdec.so", "/usr/lib/libhal_venc.so", "/usr/lib/libhal_vo.so",
        "/usr/lib/libhal_sysctl.so", "/usr/lib/libbinder_ipc.so", "/usr/lib/libhal_sys.so",
        "/usr/lib/libmpi_sys.so", "/usr/lib/libmpi_vb.so", "/usr/lib/libmpi_vdec.so",
    };
    void *lib = NULL;
    for (unsigned ci = 0; ci < sizeof(chain) / sizeof(chain[0]); ci++) {
        void *h = dlopen(chain[ci], RTLD_NOW | RTLD_GLOBAL);
        printf("probe: %s -> %s\n", chain[ci], h ? "ok" : dlerror());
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
    static unsigned char copy[1024];
    for (int i = 0; i < (int)sizeof(copy); i++) copy[i] = mod[i];
    int rc_set = set_mod ? set_mod(copy) : -999;
    printf("probe: SetModParam(без изменений) rc=%d\n", rc_set);
    int (*get_info)(int, void *) = dlsym(lib, "AR_MPI_VDEC_GetDecInfo");
    static unsigned char info[512];
    int rc_info = get_info ? get_info(0, info) : -999;
    printf("probe: GetDecInfo(chn0) rc=%d\n", rc_info);
    for (int i = 0; i < 64; i += 16) {
        printf("  info %03x:", i);
        for (int j = 0; j < 16; j++) printf(" %02x", info[i + j]);
        printf("%c", 10);
    }
    fflush(stdout);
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
