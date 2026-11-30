/*
 * xreal_miniplay — ultra-lightweight ARM64 video & image player for XREAL One Pro.
 *
 * Features:
 *   - Decodes MP4 / MKV / MOV / AVI / JPG / PNG via the glasses' built-in FFmpeg 6.x
 *     (/usrdata/pilot/bin/libavformat.so.60, libavcodec.so.60, libswscale.so.7, libavutil.so.58).
 *   - Renders directly onto both OLED eyes at 1920x1080 using the hardware OSD.
 *   - Temple button controls via /dev/input/event0 (gpio-keys, exclusive EVIOCGRAB):
 *       Center (KEY_MODE = 373, short press) : Pause / Resume or select in the menu
 *       ALT (431, short press)               : Pause / Resume
 *       Center or ALT (double press)         : Open / close the player menu
 *       Center or ALT (long press >= 1.2s)   : Quit cleanly
 *       Up     (KEY_UP   = 103)              : Seek +10 s
 *       Down   (KEY_DOWN = 108)              : Seek -10 s
 */
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/avutil.h>
#include <libavutil/mathematics.h>
#include <libswscale/swscale.h>

#include <dlfcn.h>

#include "xreal_audio.h"
#define XREAL_MEDIA_INPUT
#include "xreal_stream_io.h"
#include "xreal_imu.h"
#include "xreal_warp.h"
#include "xreal_scale.h"
#include "xreal_vdec.h"
#include "font8x8_basic.h"



/* Linux input_event (64-bit aarch64) */
struct input_event_64 {
    int64_t tv_sec;
    int64_t tv_usec;
    uint16_t type;
    uint16_t code;
    int32_t value;
};

#define EV_KEY 0x01
#define KEY_UP_CODE   103
#define KEY_DOWN_CODE 108
#define KEY_MODE_CODE 373
#define KEY_ALT_CODE  431
#define EVIOCGRAB_REQ 0x40044590UL

enum { OLED_WIDTH = 1920, OLED_HEIGHT = 1080, OLED_FORMAT = 11, OLED_RGB565_FORMAT = 2 };
enum { OLED_PIXELS = OLED_WIDTH * OLED_HEIGHT, OLED_BYTES = OLED_PIXELS * 4 };
enum { PLANAR_BYTES = OLED_PIXELS * 3 / 2 };

/* Kuiper-9411 firmware ABI for get_osd_vb_frame. The public overlay allocator
 * always substitutes a 960x540 surface, so allocate full-size VB blocks. */
struct display_frame {
    uint32_t width, height, format, stride, size, block, pool;
    uint8_t driver_data0[0x5c - 0x1c];
    uint32_t plane_stride;
    uint8_t driver_data0b[0xf0 - 0x60];
    uint64_t phys_addr;
    uint8_t driver_data1[0x120 - 0xf8];
    uint32_t *pixels;
    uint8_t tail[0x2a8 - 0x128];
};

struct display_pool_config {
    uint64_t block_size;
    uint32_t block_count, remap_mode;
    char memory_zone[24];
};

_Static_assert(offsetof(struct display_frame, plane_stride) == 0x5c, "display stride ABI");
_Static_assert(offsetof(struct display_frame, phys_addr) == 0xf0, "display phys ABI");
_Static_assert(offsetof(struct display_frame, pixels) == 0x120, "display buffer ABI");
_Static_assert(sizeof(struct display_frame) == 0x2a8, "display frame ABI");
_Static_assert(sizeof(struct display_pool_config) == 40, "display pool ABI");

enum { OSD_MAX_BUFFERS = 4 };

struct display {
    struct display_frame frames[OSD_MAX_BUFFERS];
    uint32_t *cached_pixels[OSD_MAX_BUFFERS];
    uint8_t *planar;
    int (*draw_yuv)(const void *, uint32_t);
    int (*configure_yuv)(const uint32_t *);
    int yuv_configured;
    int rgb565;
    int width, height;
    int pose_period_us;
    uint32_t frame_bytes;
    int pool, pool_owned, num_buffers, allocated, enabled, current;
    int (*destroy_pool)(int);
    int (*free_frame)(struct display_frame *);
    int (*disable_channel)(int, int);
    int (*disable_layer)(int);
    int (*send)(int, struct display_frame *);
    int (*set_chn_attr)(int, int, const void *);
    int (*set_layer_pos)(int, const void *);
    void *(*mmap_cache)(uint64_t, uint32_t);
    int (*munmap_cache)(void *, uint32_t);
    int (*flush_cache)(uint64_t, void *, uint32_t);
    int (*flush_cache_pa)(uint64_t, uint32_t);
};

static inline uint32_t *display_pixels(struct display *d) {
    return d->cached_pixels[d->current] ? d->cached_pixels[d->current] : d->frames[d->current].pixels;
}

static const int display_layers[] = {1, 17};

static void close_display(struct display *d) {
    for (int i = 0; i < d->enabled; i++) {
        d->disable_channel(display_layers[i], 0);
        d->disable_layer(display_layers[i]);
    }
    for (int i = 0; i < OSD_MAX_BUFFERS; i++) {
        if (d->cached_pixels[i] && d->munmap_cache) {
            d->munmap_cache(d->cached_pixels[i], d->frame_bytes);
            d->cached_pixels[i] = NULL;
        }
    }
    for (int i = 0; i < d->allocated; i++) d->free_frame(&d->frames[i]);
    if (d->pool >= 0 && d->pool_owned) d->destroy_pool(d->pool);
    if (d->yuv_configured) d->configure_yuv(NULL);
    free(d->planar);
}

static int g_nocache = 0;
static int g_no_audio = 0;

/* Звук отдаёт телефон (в USB-гарнитуру очков); в очках аудио не трогаем. */
static int audio_update(struct xreal_audio_worker *w, int64_t clock, int playing, int64_t seek) {
    return g_no_audio ? 0 : xreal_audio_update(w, clock, playing, seek);
}
static int audio_volume(const struct xreal_audio_worker *w, int volume) {
    return g_no_audio ? 0 : xreal_audio_set_volume(w, volume);
}
static int g_rgb565 = 1;

#define CONFIG_PATH "/usrdata/xreal_miniplay.conf"

struct player_config {
    int volume;      /* 0..100 */
    int seek_step;   /* seconds: 5, 10, 15, 30, 60 */
    int updown_mode; /* 0 = seek, 1 = volume */
    int stretch;     /* 0 = fit aspect, 1 = stretch */
    int rgb565;      /* 1 = 4-buffer RGB565 (default), 0 = ARGB8888 */
    int dof_mode;    /* 0 = OFF, 1 = FOLLOW (Smooth), 2 = ANCHOR */
    int screen_pct;  /* 75, 85, 95, 100 (used when dof_mode != OFF) */
    int distance_cm; /* virtual screen distance: apparent size and keystone */
    int screen_width_cm; /* physical width of the virtual screen */
    int hfov_deg;    /* horizontal field of view of the display, for projection */
};

static struct player_config g_cfg = {
    .volume = 80, .seek_step = 10, .updown_mode = 1, .stretch = 0, .rgb565 = 1,
    .dof_mode = XREAL_DOF_FOLLOW, .screen_pct = 85,
    .distance_cm = 250, .screen_width_cm = 140, .hfov_deg = 50,
};

static struct xreal_imu *g_imu = NULL;

static const char *dof_mode_name(int mode) {
    if (mode == XREAL_DOF_FOLLOW) return "FOLLOW";
    if (mode == XREAL_DOF_ANCHOR) return "ANCHOR";
    return "OFF";
}

static int step_screen_pct(int cur, int dir) {
    static const int sizes[] = {75, 85, 95, 100};
    int n = (int)(sizeof(sizes) / sizeof(sizes[0]));
    int idx = 1;
    for (int i = 0; i < n; i++) {
        if (sizes[i] == cur) { idx = i; break; }
    }
    idx = (idx + (dir > 0 ? 1 : n - 1)) % n;
    return sizes[idx];
}

static int starts_with(const char *s, const char *prefix) {
    while (*prefix) {
        if (*s++ != *prefix++) return 0;
    }
    return 1;
}

static void load_config(void) {
    int fd = open(CONFIG_PATH, O_RDONLY);
    if (fd < 0) return;
    char buf[1024];
    ssize_t n = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (n <= 0) return;
    buf[n] = '\0';
    char *p = buf;
    while (*p) {
        char *line = p;
        while (*p && *p != '\n' && *p != '\r') p++;
        if (*p) *p++ = '\0';
        while (*line == ' ' || *line == '\t') line++;
        if (*line == '\0' || *line == '#') continue;
        if (starts_with(line, "volume=")) {
            int v = (int)strtol(line + 7, NULL, 10);
            if (v >= 0 && v <= 100) g_cfg.volume = v;
        } else if (starts_with(line, "seek_step=")) {
            int s = (int)strtol(line + 10, NULL, 10);
            if (s >= 1 && s <= 300) g_cfg.seek_step = s;
        } else if (starts_with(line, "updown_mode=")) {
            g_cfg.updown_mode = (starts_with(line + 12, "vol") || line[12] == '1') ? 1 : 0;
        } else if (starts_with(line, "stretch=")) {
            g_cfg.stretch = (int)strtol(line + 8, NULL, 10) ? 1 : 0;
        } else if (starts_with(line, "rgb565=")) {
            g_cfg.rgb565 = (int)strtol(line + 7, NULL, 10) ? 1 : 0;
        } else if (starts_with(line, "dof_mode=")) {
            const char *v = line + 9;
            if (starts_with(v, "anchor") || v[0] == '2') g_cfg.dof_mode = XREAL_DOF_ANCHOR;
            else if (starts_with(v, "follow") || v[0] == '1') g_cfg.dof_mode = XREAL_DOF_FOLLOW;
            else g_cfg.dof_mode = XREAL_DOF_OFF;
        } else if (starts_with(line, "screen_pct=")) {
            int pct = (int)strtol(line + 11, NULL, 10);
            if (pct == 75 || pct == 85 || pct == 95 || pct == 100) g_cfg.screen_pct = pct;
        } else if (starts_with(line, "distance=")) {
            int cm = (int)strtol(line + 9, NULL, 10);
            if (cm >= 50 && cm <= 800) g_cfg.distance_cm = cm;
        } else if (starts_with(line, "screen_width=")) {
            int cm = (int)strtol(line + 13, NULL, 10);
            if (cm >= 40 && cm <= 400) g_cfg.screen_width_cm = cm;
        } else if (starts_with(line, "hfov=")) {
            int f = (int)strtol(line + 5, NULL, 10);
            if (f >= 30 && f <= 70) g_cfg.hfov_deg = f;
        }
    }
}

static void save_config(void) {
    char buf[420];
    int len = snprintf(buf, sizeof(buf),
                       "# xreal_miniplay config\n"
                       "volume=%d\n"
                       "seek_step=%d\n"
                       "updown_mode=%s\n"
                       "stretch=%d\n"
                       "rgb565=%d\n"
                       "dof_mode=%s\n"
                       "screen_pct=%d\n"
                       "distance=%d\n"
                       "screen_width=%d\n"
                       "hfov=%d\n",
                       g_cfg.volume, g_cfg.seek_step,
                       g_cfg.updown_mode ? "volume" : "seek",
                       g_cfg.stretch, g_cfg.rgb565,
                       g_cfg.dof_mode == XREAL_DOF_ANCHOR ? "anchor" :
                       (g_cfg.dof_mode == XREAL_DOF_FOLLOW ? "follow" : "off"),
                       g_cfg.screen_pct, g_cfg.distance_cm,
                       g_cfg.screen_width_cm, g_cfg.hfov_deg);
    if (len <= 0) return;
    int fd = open(CONFIG_PATH, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return;
    ssize_t wr = write(fd, buf, (size_t)len);
    (void)wr;
    close(fd);
}

/* XREAL_VO_PROBE=1: can the VO channel rectangle move and scale the picture in hardware
 * while frames keep coming? Logs the return codes and call times, then sways the screen. */
static int64_t now_us(void);
static void *vo_probe_thread(void *arg) {
    struct display *d = arg;
    usleep(1500000);
    struct { uint32_t prio; int32_t x, y; uint32_t w, h; } r;
    const int W = OLED_WIDTH, H = OLED_HEIGHT;
    const struct { const char *name; int x, y, w, h; } cases[] = {
        {"full", 0, 0, W, H}, {"70% centered", W * 15 / 100, H * 15 / 100, W * 70 / 100, H * 70 / 100},
        {"70% shifted +200,+100", W * 15 / 100 + 200, H * 15 / 100 + 100, W * 70 / 100, H * 70 / 100},
        {"negative x", -100, 0, W, H}, {"past right edge", 200, 0, W, H},
        {"odd size", 101, 51, 1501, 841}, {"full", 0, 0, W, H},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        r = (typeof(r)){0, cases[i].x, cases[i].y, (uint32_t)cases[i].w, (uint32_t)cases[i].h};
        int64_t t0 = now_us();
        int rc0 = d->set_chn_attr(display_layers[0], 0, &r);
        int rc1 = d->set_chn_attr(display_layers[1], 0, &r);
        printf("[voprobe] chn %-22s rc=0x%x/0x%x %lld us\n", cases[i].name, (unsigned)rc0, (unsigned)rc1,
               (long long)(now_us() - t0));
        fflush(stdout);
        usleep(1500000);
    }
    int32_t pos[2] = {60, 30};
    printf("[voprobe] layer pos +60,+30 rc=0x%x\n", (unsigned)d->set_layer_pos(display_layers[0], pos));
    pos[0] = -60; pos[1] = -30;
    printf("[voprobe] layer pos -60,-30 rc=0x%x\n", (unsigned)d->set_layer_pos(display_layers[0], pos));
    pos[0] = 0; pos[1] = 0;
    d->set_layer_pos(display_layers[0], pos);
    fflush(stdout);
    /* 8 s sway at 120 Hz: 75% size, +-150 px horizontally, +-60 px vertically */
    int fails = 0;
    int64_t worst = 0, total = 0;
    int calls = 0;
    int64_t start = now_us();
    while (now_us() - start < 8000000) {
        double t = (now_us() - start) * 1e-6;
        int w = W * 3 / 4 & ~1, h = H * 3 / 4 & ~1;
        int x = (W - w) / 2 + (int)(150.0 * sin(t * 1.6));
        int y = (H - h) / 2 + (int)(60.0 * cos(t * 1.1));
        r = (typeof(r)){0, x & ~1, y & ~1, (uint32_t)w, (uint32_t)h};
        int64_t t0 = now_us();
        int rc = d->set_chn_attr(display_layers[0], 0, &r) | d->set_chn_attr(display_layers[1], 0, &r);
        int64_t took = now_us() - t0;
        total += took; calls++;
        if (took > worst) worst = took;
        if (rc && fails++ < 3) printf("[voprobe] sway rc=0x%x at %d,%d\n", (unsigned)rc, x, y);
        usleep(8333);
    }
    r = (typeof(r)){0, 0, 0, (uint32_t)W, (uint32_t)H};
    d->set_chn_attr(display_layers[0], 0, &r);
    d->set_chn_attr(display_layers[1], 0, &r);
    printf("[voprobe] sway done: %d calls, avg %lld us, worst %lld us, failures %d\n",
           calls, calls ? (long long)(total / calls) : 0LL, (long long)worst, fails);
    fflush(stdout);
    return NULL;
}

static int open_display(struct display *d, int native_yuv, int req_w, int req_h, int phone_stream) {
    void *library = dlopen("/lib/libdisplayservice.so", RTLD_NOW | RTLD_GLOBAL);
    if (!library) {
        printf("Cannot load libdisplayservice: %s\n", dlerror());
        return -1;
    }
    if (native_yuv) {
        d->width = OLED_WIDTH;
        d->height = OLED_HEIGHT;
        d->draw_yuv = dlsym(library, "NRDisplayDraw");
        d->configure_yuv = dlsym(library, "NRDisplayConfigService");
        d->planar = malloc(PLANAR_BYTES);
        /* Configuration used by the firmware's factory YUV display tool. */
        const uint32_t config[] = {4, 1, 0};
        if (!d->draw_yuv || !d->configure_yuv || !d->planar || d->configure_yuv(config) != 0) {
            puts("Firmware YUV output unavailable in the current display mode");
            return -1;
        }
        d->yuv_configured = 1;
        puts("Firmware YUV output ready: 1920x1080");
        fflush(stdout);
        return 0;
    }
    int (*init)(void) = dlsym(library, "AR_MPI_SYS_Init");
    int (*create_pool)(struct display_pool_config *) = dlsym(library, "AR_MPI_VB_CreatePool");
    int (*allocate)(struct display_frame *) = dlsym(library, "get_osd_vb_frame");
    int (*enable)(int, int, int, int, int, int) = dlsym(library, "enable_osd_vo_layer");
    int (*set_layer_attr)(int, const void *) = dlsym(library, "AR_MPI_VO_SetVideoLayerAttr");
    int (*set_layer_pos)(int, const void *) = dlsym(library, "AR_MPI_VO_SetVideoLayerPos");
    int (*set_buf_len)(int, uint32_t) = dlsym(library, "AR_MPI_VO_SetDisplayBufLen");
    int (*enable_layer)(int) = dlsym(library, "AR_MPI_VO_EnableVideoLayer");
    int (*set_chn_attr)(int, int, const void *) = dlsym(library, "AR_MPI_VO_SetChnAttr");
    int (*enable_chn)(int, int) = dlsym(library, "AR_MPI_VO_EnableChn");
    d->destroy_pool = dlsym(library, "AR_MPI_VB_DestroyPool");
    d->free_frame = dlsym(library, "put_osd_vb_frame");
    d->disable_channel = dlsym(library, "AR_MPI_VO_DisableChn");
    d->disable_layer = dlsym(library, "AR_MPI_VO_DisableVideoLayer");
    d->send = dlsym(library, "send_frame_to_osd");
    if (!init || !create_pool || !allocate || !enable || !d->destroy_pool ||
        !d->free_frame || !d->disable_channel || !d->disable_layer || !d->send || init() != 0) {
        puts("Full-screen display API unavailable");
        return -1;
    }

    int can_vo_scale = (set_layer_attr && set_layer_pos && enable_layer && set_chn_attr && enable_chn);
    d->set_chn_attr = set_chn_attr;
    d->set_layer_pos = set_layer_pos;
    d->width = OLED_WIDTH;
    d->height = OLED_HEIGHT;
    d->rgb565 = (g_rgb565 && can_vo_scale) ? 1 : 0;
    uint32_t osd_fmt = d->rgb565 ? OLED_RGB565_FORMAT : OLED_FORMAT;
    uint32_t bpp = d->rgb565 ? 2u : 4u;
    d->frame_bytes = (uint32_t)d->width * (uint32_t)d->height * bpp;

    /* Keep MMZ available for the reference frames of streamed H.264 profiles. */
    int reserve_decoder_memory = phone_stream || (int64_t)req_w * req_h > 1280 * 720;
    d->num_buffers = d->rgb565 && !reserve_decoder_memory ? OSD_MAX_BUFFERS : 2;
    struct display_pool_config config = {.block_size = d->frame_bytes, .block_count = (uint32_t)d->num_buffers};
    /* XREAL_DISPLAY_POOL borrows blocks from an existing firmware VB pool (e.g. the idle
     * DP-input pool 4, 6.6 MB blocks) instead of creating our own 8 MB pool. */
    const char *borrow = getenv("XREAL_DISPLAY_POOL");
    if (borrow && *borrow) {
        d->pool = (int)strtol(borrow, NULL, 10);
        d->pool_owned = 0;
        printf("Display buffers borrowed from VB pool %d\n", d->pool);
    } else {
        d->pool = create_pool(&config);
        d->pool_owned = 1;
    }
    if (d->pool < 0 && d->num_buffers > 2) {
        d->num_buffers = 2;
        config.block_count = 2;
        d->pool = create_pool(&config);
    }
    if (d->pool < 0 && d->num_buffers > 1) {
        d->num_buffers = 1;
        config.block_count = 1;
        d->pool = create_pool(&config);
    }
    if (d->pool < 0) {
        puts("Cannot create the display buffer pool");
        return -1;
    }
    void *hal = dlopen("/usr/lib/libhal_sys.so", RTLD_LAZY | RTLD_GLOBAL);
    if (hal) {
        d->mmap_cache = dlsym(hal, "ar_hal_sys_mmap_cache");
        d->munmap_cache = dlsym(hal, "ar_hal_sys_munmap");
        d->flush_cache = dlsym(hal, "ar_hal_sys_mmz_flush_cache");
        d->flush_cache_pa = dlsym(hal, "ar_hal_sys_mmz_flush_cache_pa");
    }
    int cached_ok = 0;
    for (int i = 0; i < d->num_buffers; i++) {
        struct display_frame *frame = &d->frames[i];
        *frame = (struct display_frame){
            .width = (uint32_t)d->width, .height = (uint32_t)d->height, .format = osd_fmt,
            .stride = (uint32_t)d->width, .size = d->frame_bytes, .pool = (uint32_t)d->pool,
        };
        int allocated = allocate(frame);
        if (allocated != 0 && !d->pool_owned) {
            /* The borrowed pool had no free block: give back what we took and use our own. */
            for (int j = 0; j < d->allocated; j++) d->free_frame(&d->frames[j]);
            d->allocated = 0;
            d->pool = create_pool(&config);
            if (d->pool < 0 && d->num_buffers > 1) {
                /* No contiguous room for two 1080p buffers next to a 1080p decoder:
                 * a single buffer still shows the video. */
                d->num_buffers = 1;
                config.block_count = 1;
                d->pool = create_pool(&config);
            }
            d->pool_owned = 1;
            printf("Borrowed VB pool is full; own display pool %d (buffers=%d)\n", d->pool, d->num_buffers);
            if (d->pool < 0) {
                puts("Cannot create the display buffer pool");
                return -1;
            }
            i = -1;
            continue;
        }
        if (allocated != 0) {
            puts("Cannot allocate a display frame");
            return -1;
        }
        d->allocated++;
        if (d->rgb565) {
            frame->plane_stride = (((uint32_t)d->width * 2u) + 127u) & ~127u;
        }
        if (!frame->pixels || frame->pixels == (void *)-1) {
            puts("Cannot map the display frame");
            return -1;
        }
        if (!g_nocache && d->mmap_cache && d->munmap_cache && (d->flush_cache || d->flush_cache_pa) &&
            frame->phys_addr >= 0x33000000ULL && frame->phys_addr < 0x40000000ULL) {
            void *cv = d->mmap_cache(frame->phys_addr, d->frame_bytes);
            if (cv && cv != (void *)-1) {
                d->cached_pixels[i] = (uint32_t *)cv;
                cached_ok++;
            }
        }
    }
    int high_fps_osd = 0;
    for (int eye = 0; eye < 2; eye++) {
        d->enabled++;
        int ok = 0;
        if (can_vo_scale) {
            uint8_t attr[0x68] = {0};
            uint32_t disp_w = OLED_WIDTH, disp_h = OLED_HEIGHT;
            uint32_t fmt = osd_fmt;
            /* The layer rate must match the panel/content rate: driving a 90 Hz
             * layer with 60 fps frames repeats frames unevenly (11/22 ms) and
             * shows up as judder. Measured scanout on this panel is 121.9 Hz. */
            float fps = 120.0f;
            uint32_t stride = ((disp_w * bpp) + 127u) & ~127u;
            uint32_t one = 1;
            memcpy(attr + 0x08, &disp_w, 4);
            memcpy(attr + 0x0c, &disp_h, 4);
            memcpy(attr + 0x10, &disp_w, 4);
            memcpy(attr + 0x14, &disp_h, 4);
            memcpy(attr + 0x18, &fps, 4);
            memcpy(attr + 0x1c, &fmt, 4);
            memcpy(attr + 0x34, &stride, 4);
            memcpy(attr + 0x64, &one, 4);
            int32_t pos[2] = {0, 0};
            uint32_t chn[5] = {0, 0, 0, disp_w, disp_h};
            int layer = display_layers[eye];
            /* Reset layer/channel in case a previous process exited abnormally. */
            d->disable_channel(layer, 0);
            d->disable_layer(layer);
            if (set_buf_len && d->num_buffers >= 3) {
                int r_bl = set_buf_len(layer, 2);
                printf("VO layer %d SetDisplayBufLen(2) rc=0x%x\n", layer, (unsigned)r_bl);
            }
            int r_attr = set_layer_attr(layer, attr);
            int r_pos = r_attr == 0 ? set_layer_pos(layer, pos) : -1;
            int r_en = r_pos == 0 ? enable_layer(layer) : -1;
            int r_chn = r_en == 0 ? set_chn_attr(layer, 0, chn) : -1;
            int r_ech = r_chn == 0 ? enable_chn(layer, 0) : -1;
            if (r_ech == 0) {
                ok = 1;
                high_fps_osd++;
            } else {
                printf("VO90 setup eye %d failed: attr=%d pos=%d en=%d chn=%d ech=%d\n",
                       eye, r_attr, r_pos, r_en, r_chn, r_ech);
            }
        }
        if (!ok && enable(eye, 0, 0, d->width, d->height, OLED_FORMAT) != 0) {
            printf("Cannot enable OLED layer %d\n", eye);
            return -1;
        }
    }
    d->pose_period_us = (high_fps_osd == 2 && d->rgb565 && d->num_buffers >= 3 &&
                         cached_ok == d->num_buffers) ? 8333 : 16667;
    if (getenv("XREAL_VO_PROBE") && high_fps_osd == 2) {
        pthread_t probe;
        if (pthread_create(&probe, NULL, vo_probe_thread, d) == 0) (void)probe;
    }
    printf("OLED overlay ready: %dx%d %s on both eyes (buffers=%d, cached_mmz=%d/%d, pose=%d Hz max)\n",
           d->width, d->height, d->rgb565 ? "RGB565" : "ARGB8888",
           d->num_buffers, cached_ok, d->num_buffers, d->pose_period_us == 8333 ? 120 : 60);
    fflush(stdout);
    return 0;
}

static int show_frame(struct display *d) {
    if (d->planar) {
        int result = d->draw_yuv(d->planar, PLANAR_BYTES);
        if (result != 0) printf("YUV frame submission failed: %d\n", result);
        return result;
    }
    struct display_frame *frame = &d->frames[d->current];
    int left = d->send(0, frame);
    int right = d->send(1, frame);
    if (left || right) {
        printf("OLED frame submission failed: left=%d right=%d\n", left, right);
        return -1;
    }
    return 0;
}

static void flush_display_frame(struct display *d) {
    if (d->planar) return;
    struct display_frame *frame = &d->frames[d->current];
    if (d->cached_pixels[d->current]) {
        static int logged = 0;
        int rc = -1;
        if (d->flush_cache) {
            rc = d->flush_cache(frame->phys_addr, d->cached_pixels[d->current], d->frame_bytes);
        }
        if (rc != 0 && d->flush_cache_pa) {
            rc = d->flush_cache_pa(frame->phys_addr, d->frame_bytes);
            if (!logged) {
                printf("OSD flush_cache_pa fallback rc=0x%x\n", (unsigned)rc);
                fflush(stdout);
                logged = 1;
            }
        } else if (!logged) {
            printf("OSD flush_cache(virt) rc=0x%x\n", (unsigned)rc);
            fflush(stdout);
            logged = 1;
        }
    }
}


static volatile sig_atomic_t g_quit = 0;
static volatile pid_t g_pilot_pid = -1;
static int64_t g_lead_us;
static int g_stretch = 0;
static int64_t g_guard_us = 8200;
static void on_sig(int sig) { (void)sig; g_quit = 1; }
static void on_fatal(int sig) {
    if (g_pilot_pid > 0) kill(g_pilot_pid, SIGCONT);
    _exit(128 + sig);
}

static int set_cpu_max_freq(const char *freq_khz, char *saved, size_t saved_sz) {
    const char *path = "/sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq";
    if (saved && saved_sz > 0) {
        saved[0] = '\0';
        int rfd = open(path, O_RDONLY);
        if (rfd >= 0) {
            ssize_t n = read(rfd, saved, saved_sz - 1);
            close(rfd);
            if (n > 0) saved[n] = '\0';
        }
        if (!saved[0]) return -1;
    }
    int wfd = open(path, O_WRONLY);
    if (wfd < 0) return -1;
    ssize_t len = (ssize_t)strlen(freq_khz);
    ssize_t wr = write(wfd, freq_khz, (size_t)len);
    close(wfd);
    return wr == len ? 0 : -1;
}

static pid_t find_pilot_pid(void) {
    DIR *dir = opendir("/proc");
    if (!dir) return -1;
    pid_t found = -1;
    struct dirent *de;
    while ((de = readdir(dir)) != NULL) {
        if (de->d_name[0] < '1' || de->d_name[0] > '9') continue;
        char path[64], comm[32];
        snprintf(path, sizeof(path), "/proc/%.20s/comm", de->d_name);
        int fd = open(path, O_RDONLY);
        if (fd < 0) continue;
        ssize_t n = read(fd, comm, sizeof(comm) - 1);
        close(fd);
        if (n > 0) {
            comm[n] = '\0';
            if (strcmp(comm, "pilot\n") == 0 || strcmp(comm, "pilot") == 0) {
                found = (pid_t)strtol(de->d_name, NULL, 10);
                break;
            }
        }
    }
    closedir(dir);
    return found;
}

static int64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000LL;
}

static void fill_rect(uint32_t *pixels, int stride_px, int x, int y, int width, int height, uint32_t color) {
    for (int row = y; row < y + height; row++) {
        uint32_t *line = pixels + row * stride_px + x;
        for (int column = 0; column < width; column++) line[column] = color;
    }
}

static void fill_panel(struct display *d, int x, int y, int width, int height, uint8_t shade) {
    if (d->planar) {
        uint8_t luma = 16 + shade * 219 / 255;
        for (int row = y; row < y + height; row++) {
            memset(d->planar + row * OLED_WIDTH + x, luma, width);
        }
        return;
    }
    if (d->rgb565) {
        uint16_t c = (uint16_t)(((shade >> 3) << 11) | ((shade >> 2) << 5) | (shade >> 3));
        uint16_t *px = (uint16_t *)display_pixels(d);
        for (int row = y; row < y + height; row++) {
            uint16_t *line = px + row * d->width + x;
            for (int col = 0; col < width; col++) line[col] = c;
        }
        return;
    }
    uint32_t color = 0xff000000 | (uint32_t)shade * 0x010101;
    fill_rect(display_pixels(d), d->width, x, y, width, height, color);
}

static void draw_text(struct display *d, int x, int y, const char *text, int max_chars) {
    const unsigned char *c = (const unsigned char *)text;
    for (int i = 0; *c && i < max_chars; i++, x += 24) {
        unsigned ch = *c++;
        if (ch >= 128) {
            while ((*c & 0xc0) == 0x80) c++;
            ch = '?';
        }
        for (int row = 0; row < 8; row++) {
            for (int col = 0; col < 8; col++) {
                if ((font8x8_basic[ch][row] >> col) & 1) {
                    fill_panel(d, x + col * 3, y + row * 3, 3, 3, 245);
                }
            }
        }
    }
}

static void draw_progress(struct display *d, const char *title, int64_t position, int64_t duration) {
    int left = 48, top = d->height - 100, width = d->width - 2 * left;
    if (position < 0) position = 0;
    int64_t seconds = position / AV_TIME_BASE;
    char timestamp[40];
    if (duration > 0) {
        int64_t total = duration / AV_TIME_BASE;
        snprintf(timestamp, sizeof(timestamp), "%02d:%02d / %02d:%02d",
                 (int)(seconds / 60), (int)(seconds % 60), (int)(total / 60), (int)(total % 60));
    } else {
        snprintf(timestamp, sizeof(timestamp), "%02d:%02d",
                 (int)(seconds / 60), (int)(seconds % 60));
    }
    fill_panel(d, 0, top, d->width, 100, 25);
    if (d->planar) {
        memset(d->planar + OLED_PIXELS + top * OLED_WIDTH / 4, 128, 100 * OLED_WIDTH / 4);
        memset(d->planar + OLED_PIXELS * 5 / 4 + top * OLED_WIDTH / 4, 128, 100 * OLED_WIDTH / 4);
    }
    int chars = (int)strlen(timestamp);
    draw_text(d, left, top + 20, title, width / 24 - chars - 1);
    draw_text(d, d->width - left - chars * 24, top + 20, timestamp, chars);
    fill_panel(d, left, top + 62, width, 8, 83);
    if (duration > 0) {
        int played = position >= duration ? width : (int)av_rescale_rnd(position, width, duration, AV_ROUND_DOWN);
        fill_panel(d, left, top + 62, played, 8, 238);
    }
}

static void render_argb_demo(uint32_t *px, int w, int stride_px, int h, int frame_idx) {
    static const uint32_t bars[8] = {
        0xFFFFFFFFu, 0xFFFFFF00u, 0xFF00FFFFu, 0xFF00FF00u,
        0xFFFF00FFu, 0xFFFF0000u, 0xFF0000FFu, 0xFF202020u,
    };
    int shift = (frame_idx * 10) % w;
    int bw = w / 8;
    int bx = (frame_idx * 14) % (w - 140);
    int by = (h / 3) + ((frame_idx * 6) % (h / 3));
    for (int r = 0; r < h; r++) {
        uint32_t *row = px + r * stride_px;
        int border = (r < 6 || r >= h - 6);
        int in_by = (r >= by && r < by + 90);
        for (int c = 0; c < w; c++) {
            if (border || c < 6 || c >= w - 6) row[c] = 0xFFFFFFFFu;
            else if (in_by && c >= bx && c < bx + 120) row[c] = 0xFFFFFFFFu;
            else row[c] = bars[(((c + shift) % w) / bw) & 7];
        }
    }
}

enum { MENU_ITEMS = 9 };

struct btn_state {
    int fd;
    int paused;
    int seek_delta; /* seconds */
    int stream_control;
    int64_t seek_absolute_us; /* -1 when idle */
    int64_t mode_down_us;
    int64_t alt_down_us;
    int mode_taps;
    int64_t mode_tap_deadline;
    int alt_taps;
    int64_t alt_tap_deadline;
    int menu_open;
    int menu_cursor;
    int menu_edit_vol;
    int vol_changed;
    int ui_dirty;
    int64_t hud_until;
    char hud_text[32];
};

static int step_seek_value(int cur, int dir) {
    static const int steps[] = {5, 10, 15, 30, 60};
    int n = (int)(sizeof(steps) / sizeof(steps[0]));
    int idx = 1;
    for (int i = 0; i < n; i++) {
        if (steps[i] == cur) { idx = i; break; }
    }
    idx = (idx + (dir > 0 ? 1 : n - 1)) % n;
    return steps[idx];
}

static void draw_hud(struct display *d, const struct btn_state *b, int volume) {
    int w = 520, h = b->hud_text[0] ? 64 : 84;
    int x = (d->width - w) / 2, y = 44;
    fill_panel(d, x - 3, y - 3, w + 6, h + 6, 180);
    fill_panel(d, x, y, w, h, 24);
    if (b->hud_text[0]) {
        draw_text(d, x + 28, y + 20, b->hud_text, 20);
        return;
    }
    char label[32];
    snprintf(label, sizeof(label), "VOLUME: %d%%", volume);
    draw_text(d, x + 28, y + 16, label, 20);
    int bar_w = w - 56;
    fill_panel(d, x + 28, y + 54, bar_w, 12, 80);
    int filled = bar_w * volume / 100;
    if (filled > 0) fill_panel(d, x + 28, y + 54, filled, 12, 240);
}

static void draw_menu(struct display *d, const struct btn_state *b, const struct player_config *cfg) {
    int w = 860, h = 576;
    int x = (d->width - w) / 2, y = (d->height - h) / 2;
    fill_panel(d, x - 4, y - 4, w + 8, h + 8, 200);
    fill_panel(d, x, y, w, h, 22);
    draw_text(d, x + 36, y + 22, "XREAL MENU (2x X/ALT=CLOSE)", 30);
    fill_panel(d, x + 24, y + 58, w - 48, 3, 120);

    char lines[MENU_ITEMS][40];
    snprintf(lines[0], sizeof(lines[0]), "GYRO: %s", dof_mode_name(cfg->dof_mode));
    snprintf(lines[1], sizeof(lines[1]), "SCREEN SIZE: %d%%", cfg->screen_pct);
    snprintf(lines[2], sizeof(lines[2]), "DISTANCE: %.2f m", cfg->distance_cm / 100.0);
    snprintf(lines[3], sizeof(lines[3]), "RECENTER SCREEN");
    snprintf(lines[4], sizeof(lines[4]), "KEYS: %s", cfg->updown_mode ? "VOLUME" : "SEEK");
    snprintf(lines[5], sizeof(lines[5]), "VOLUME: %3d%%", cfg->volume);
    snprintf(lines[6], sizeof(lines[6]), "SEEK STEP: %ds", cfg->seek_step);
    snprintf(lines[7], sizeof(lines[7]), "ASPECT: %s", cfg->stretch ? "STRETCH" : "FIT");
    snprintf(lines[8], sizeof(lines[8]), "EXIT PLAYER");

    int row_y = y + 76;
    for (int i = 0; i < MENU_ITEMS; i++) {
        int row_h = (i == 5) ? 74 : 46;
        int selected = (i == b->menu_cursor);
        int editing = (selected && b->menu_edit_vol);
        if (selected) {
            fill_panel(d, x + 24, row_y - 4, w - 48, row_h, editing ? 115 : 68);
        }
        char row[48];
        if (editing)
            snprintf(row, sizeof(row), "* %s  <UP/DN>", lines[i]);
        else
            snprintf(row, sizeof(row), "%c %s", selected ? '>' : ' ', lines[i]);
        draw_text(d, x + 36, row_y + 4, row, 32);

        if (i == 5) {
            /* Visual volume slider bar with thumb knob */
            int sx = x + 60, sy = row_y + 42, sw = w - 120, sh = 14;
            fill_panel(d, sx, sy, sw, sh, editing ? 60 : 45);
            int filled = sw * cfg->volume / 100;
            if (filled > 0) fill_panel(d, sx, sy, filled, sh, editing ? 250 : 200);
            int thumb_x = sx + filled - 5;
            if (thumb_x < sx) thumb_x = sx;
            if (thumb_x > sx + sw - 10) thumb_x = sx + sw - 10;
            fill_panel(d, thumb_x, sy - 5, 10, sh + 10, 255);
        }
        row_y += row_h + 6;
    }
}

static void toggle_pause(struct btn_state *b) {
    b->paused = !b->paused;
    printf("[btn] %s\n", b->paused ? "PAUSED" : "RESUMED");
    fflush(stdout);
}

static void toggle_menu(struct btn_state *b, const char *button) {
    b->menu_open = !b->menu_open;
    b->menu_edit_vol = 0;
    b->ui_dirty = 1;
    printf("[menu] %s (%s)\n", b->menu_open ? "OPEN" : "CLOSE", button);
    fflush(stdout);
}

static void handle_single_mode_tap(struct btn_state *b) {
    if (b->menu_cursor == 3) {
        xreal_imu_recenter(g_imu);
        b->menu_open = 0;
        b->menu_edit_vol = 0;
        snprintf(b->hud_text, sizeof(b->hud_text), "RECENTERED");
        b->hud_until = now_us() + 1200000LL;
        puts("[menu] RECENTERED");
    } else if (b->menu_cursor == 8) {
        b->menu_open = 0;
        b->menu_edit_vol = 0;
        g_quit = 1;
    } else {
        b->menu_edit_vol = !b->menu_edit_vol;
        if (!b->menu_edit_vol) save_config();
        printf("[menu] item %d %s\n", b->menu_cursor, b->menu_edit_vol ? "EDIT" : "SAVED");
    }
    b->ui_dirty = 1;
    fflush(stdout);
}

static void poll_buttons(struct btn_state *b) {
    struct stream_command command;
    while (b->stream_control >= 0 &&
           read(b->stream_control, &command, sizeof(command)) == (ssize_t)sizeof(command)) {
        switch (command.operation) {
        case STREAM_PAUSE: b->paused = 1; break;
        case STREAM_RESUME: b->paused = 0; break;
        case STREAM_SEEK:
            if (command.value >= 0 && command.value <= INT64_MAX / 1000) {
                b->seek_absolute_us = command.value * 1000;
                b->seek_delta = 0;
            }
            break;
        case STREAM_VOLUME:
            if (command.value >= 0 && command.value <= 100) {
                g_cfg.volume = (int)command.value;
                b->vol_changed = 1;
            }
            break;
        case STREAM_STOP: g_quit = 1; break;
        }
    }
    if (b->fd < 0) return;
    int64_t now = now_us();
    struct input_event_64 ev;
    while (read(b->fd, &ev, sizeof(ev)) == (ssize_t)sizeof(ev)) {
        if (ev.type != EV_KEY) continue;
        now = now_us();
        if (ev.code == KEY_MODE_CODE) {
            if (ev.value == 1) {
                b->mode_down_us = now;
            } else if (ev.value == 0 && b->mode_down_us > 0) {
                int64_t held = now - b->mode_down_us;
                b->mode_down_us = 0;
                if (held >= 1200000LL) {
                    b->mode_taps = 0;
                    g_quit = 1;
                } else {
                    b->mode_taps++;
                    b->mode_tap_deadline = now + 380000LL;
                    if (b->mode_taps >= 3) {
                        b->mode_taps = 0;
                        b->mode_tap_deadline = 0;
                        if (!b->menu_open) {
                            xreal_imu_recenter(g_imu);
                            snprintf(b->hud_text, sizeof(b->hud_text), "RECENTERED");
                            b->hud_until = now + 1200000LL;
                            b->ui_dirty = 1;
                            puts("[btn] triple-tap recenter");
                            fflush(stdout);
                        }
                    }
                }
            }
        } else if ((ev.code == KEY_UP_CODE || ev.code == KEY_DOWN_CODE) && ev.value == 1) {
            int up = (ev.code == KEY_UP_CODE);
            if (b->menu_open) {
                if (b->menu_edit_vol) {
                    if (b->menu_cursor == 0) {
                        g_cfg.dof_mode = (g_cfg.dof_mode + (up ? 1 : 2)) % 3;
                        xreal_imu_set_mode(g_imu, g_cfg.dof_mode);
                    } else if (b->menu_cursor == 1) {
                        g_cfg.screen_pct = step_screen_pct(g_cfg.screen_pct, up ? 1 : -1);
                    } else if (b->menu_cursor == 2) {
                        g_cfg.distance_cm += up ? 25 : -25;
                        if (g_cfg.distance_cm < 50) g_cfg.distance_cm = 50;
                        if (g_cfg.distance_cm > 800) g_cfg.distance_cm = 800;
                    } else if (b->menu_cursor == 4) {
                        g_cfg.updown_mode = !g_cfg.updown_mode;
                    } else if (b->menu_cursor == 5) {
                        g_cfg.volume += up ? 5 : -5;
                        if (g_cfg.volume < 0) g_cfg.volume = 0;
                        if (g_cfg.volume > 100) g_cfg.volume = 100;
                        b->vol_changed = 1;
                    } else if (b->menu_cursor == 6) {
                        g_cfg.seek_step = step_seek_value(g_cfg.seek_step, up ? 1 : -1);
                    } else if (b->menu_cursor == 7) {
                        g_stretch = !g_stretch;
                        g_cfg.stretch = g_stretch;
                    }
                    save_config();
                    b->ui_dirty = 1;
                } else {
                    b->menu_cursor = (b->menu_cursor + (up ? MENU_ITEMS - 1 : 1)) % MENU_ITEMS;
                    b->ui_dirty = 1;
                }
            } else if (g_cfg.updown_mode == 1) {
                g_cfg.volume += up ? 5 : -5;
                if (g_cfg.volume < 0) g_cfg.volume = 0;
                if (g_cfg.volume > 100) g_cfg.volume = 100;
                b->vol_changed = 1;
                b->hud_text[0] = '\0';
                b->hud_until = now + 2500000LL;
                save_config();
                printf("[btn] volume %d%%\n", g_cfg.volume);
                fflush(stdout);
            } else {
                int step = g_cfg.seek_step;
                b->seek_delta += up ? step : -step;
                printf("[btn] seek %+ds\n", up ? step : -step);
                fflush(stdout);
            }
        } else if (ev.code == KEY_ALT_CODE) {
            if (ev.value == 1) {
                b->alt_down_us = now;
            } else if (ev.value == 0 && b->alt_down_us > 0) {
                int64_t held = now - b->alt_down_us;
                b->alt_down_us = 0;
                if (held >= 1200000LL) {
                    b->alt_taps = 0;
                    printf("[btn] alt long-press quit\n");
                    fflush(stdout);
                    g_quit = 1;
                } else {
                    b->alt_taps++;
                    b->alt_tap_deadline = now + 380000LL;
                }
            }
        }
    }
    if (b->mode_taps > 0 && now >= b->mode_tap_deadline) {
        int taps = b->mode_taps;
        b->mode_taps = 0;
        b->mode_tap_deadline = 0;
        if (taps == 1) {
            if (b->menu_open) handle_single_mode_tap(b);
            else toggle_pause(b);
        } else if (taps == 2) {
            toggle_menu(b, "X");
        }
    }
    if (b->alt_taps > 0 && now >= b->alt_tap_deadline) {
        int taps = b->alt_taps;
        b->alt_taps = 0;
        b->alt_tap_deadline = 0;
        if (taps == 1) {
            toggle_pause(b);
        } else if (taps == 2) {
            toggle_menu(b, "ALT");
        } else if (taps == 3) {
            /* Give the standalone watcher a chance to see a continued five-tap gesture. */
            puts("[btn] alt triple-click quit");
            fflush(stdout);
            g_quit = 1;
        }
    }
    if ((b->mode_down_us > 0 && (now - b->mode_down_us) >= 1200000LL) ||
        (b->alt_down_us > 0 && (now - b->alt_down_us) >= 1200000LL)) {
        printf("[btn] long-press quit\n");
        fflush(stdout);
        g_quit = 1;
    }
}

static void wait_for_oled_boot(struct btn_state *buttons) {
    /* No wait by default: on a phone (boot without DP) the player started at 4.5 s
     * uptime and the OLED overlay came up and played normally (2026-11-30). The kernel
     * reports both OLED panels ready at ~2.7 s. XREAL_OLED_WAIT_MS restores a wait
     * (milliseconds of uptime) if a firmware ever needs one. */
    const char *wait_ms = getenv("XREAL_OLED_WAIT_MS");
    const int64_t ready_at_us = wait_ms && *wait_ms ? strtol(wait_ms, NULL, 10) * 1000LL : 0;
    if (now_us() >= ready_at_us) return;
    int fd = open("/sys/devices/platform/soc/a0a0000.dp/dprx_video_attrs/fps", O_RDONLY);
    if (fd < 0) return;
    char fps[16] = {0};
    ssize_t size = read(fd, fps, sizeof(fps) - 1);
    close(fd);
    if (size <= 0 || strtol(fps, NULL, 10) > 0) return;

    puts("Waiting for the OLED to initialize after boot without DisplayPort");
    fflush(stdout);
    while (!g_quit && now_us() < ready_at_us) {
        poll_buttons(buttons);
        if (!g_quit) usleep(100000);
    }
}

struct video_image {
    uint8_t *pixels;
    size_t capacity;
    int x, y, width, height, stride;
};

struct video {
    AVFormatContext *format;
    AVCodecContext *codec;
    AVPacket *packet;
    AVFrame *frame;
    AVStream *stream;
    struct SwsContext *scaler;
    struct xreal_scale *fast_scaler;
    struct xreal_scale *chroma_scaler;
    struct xreal_vdec *hardware_decoder;
    struct video_image images[2];
    int64_t decode_us, prepare_us, submit_us;
    int decoded, draining;
    int64_t origin_us;
    int prefetched; /* result of a decode_video() call made before the display was opened */
};

static int open_video(struct video *v, const char *path, int prefer_hardware, int reorder_depth,
                      int *stream_retry) {
    if (xreal_open_media(&v->format, path, 0) < 0 ||
        avformat_find_stream_info(v->format, NULL) < 0) return -1;
    const AVCodec *decoder = NULL;
    int index = av_find_best_stream(v->format, AVMEDIA_TYPE_VIDEO, -1, -1, NULL, 0);
    if (index < 0) return -1;
    v->stream = v->format->streams[index];
    AVCodecParameters *params = v->stream->codecpar;
    if (stream_retry && (params->width > OLED_WIDTH || params->height > OLED_HEIGHT)) {
        *stream_retry = STREAM_NEEDS_SCALE;
        return -1;
    }
    if (params->codec_id == AV_CODEC_ID_AV1) {
        /* FFmpeg 6's native AV1 decoder needs a hardware backend absent on this target. */
        decoder = avcodec_find_decoder_by_name("libdav1d");
        if (!decoder) decoder = avcodec_find_decoder_by_name("libaom-av1");
    } else {
        decoder = avcodec_find_decoder(params->codec_id);
    }
    v->origin_us = v->format->start_time == AV_NOPTS_VALUE ? 0 : v->format->start_time;
    v->frame = av_frame_alloc();
    if (!v->frame) return -1;
    if (prefer_hardware) {
        v->hardware_decoder = xreal_vdec_open(v->stream, reorder_depth);
        if (v->hardware_decoder) return 0;
    }
    if (!decoder) {
        if (stream_retry) *stream_retry = STREAM_NEEDS_CODEC;
        return -1;
    }
    printf("Software video decoder: %dx%d\n", v->stream->codecpar->width, v->stream->codecpar->height);
    v->codec = avcodec_alloc_context3(decoder);
    v->packet = av_packet_alloc();
    if (!v->codec || !v->packet || !v->frame ||
        avcodec_parameters_to_context(v->codec, v->stream->codecpar) < 0) return -1;
    v->codec->thread_count = 4;
    int result = avcodec_open2(v->codec, decoder, NULL);
    if (result == AVERROR(ENOSYS) && stream_retry) *stream_retry = STREAM_NEEDS_CODEC;
    return result;
}

static void report_audio_tracks(const AVFormatContext *format, int fd) {
    int ordinal = 0, count = 0;
    for (unsigned i = 0; i < format->nb_streams && count < STREAM_MAX_AUDIO_TRACKS; i++) {
        const AVStream *stream = format->streams[i];
        if (stream->codecpar->codec_type != AVMEDIA_TYPE_AUDIO) continue;
        struct stream_audio_info info = {.ordinal = ++ordinal, .kind = STREAM_AUDIO_INFO};
        if (!avcodec_find_decoder(stream->codecpar->codec_id)) continue;
        const AVDictionaryEntry *language = av_dict_get(stream->metadata, "language", NULL, 0);
        const AVDictionaryEntry *title = av_dict_get(stream->metadata, "title", NULL, 0);
        if (language) snprintf(info.language, sizeof(info.language), "%s", language->value);
        if (title) snprintf(info.title, sizeof(info.title), "%s", title->value);
        if (write(fd, &info, sizeof(info)) != sizeof(info)) break;
        count++;
    }
    const struct stream_audio_info end = {.kind = STREAM_AUDIO_INFO};
    (void)write(fd, &end, sizeof(end));
}

static void close_video(struct video *v) {
    xreal_vdec_close(v->hardware_decoder);
    sws_freeContext(v->scaler);
    xreal_scale_free(v->fast_scaler);
    xreal_scale_free(v->chroma_scaler);
    for (int i = 0; i < 2; i++) free(v->images[i].pixels);
    av_frame_free(&v->frame);
    av_packet_free(&v->packet);
    avcodec_free_context(&v->codec);
    avformat_close_input(&v->format);
}

static int decode_video(struct video *v) {
    if (v->prefetched) {
        int result = v->prefetched;
        v->prefetched = 0;
        return result;
    }
    if (v->hardware_decoder) return xreal_vdec_next(v->hardware_decoder, v->format, v->frame);
    while (1) {
        int result = avcodec_receive_frame(v->codec, v->frame);
        if (result == 0) return 1;
        if (result == AVERROR_EOF) return 0;
        if (result != AVERROR(EAGAIN)) return -1;
        if (v->draining) return 0;
        do {
            av_packet_unref(v->packet);
            result = av_read_frame(v->format, v->packet);
        } while (result == 0 && v->packet->stream_index != v->stream->index);
        v->draining = result < 0;
        if (result < 0 && result != AVERROR_EOF) return -1;
        result = avcodec_send_packet(v->codec, v->draining ? NULL : v->packet);
        if (result < 0 && result != AVERROR_EOF) return -1;
    }
}

static void compute_fit_rect(int src_w, int src_h, int dst_w, int dst_h, int stretch,
                             int *out_x, int *out_y, int *out_w, int *out_h) {
    if (stretch || src_w <= 0 || src_h <= 0 ||
        (int64_t)src_w * dst_h == (int64_t)src_h * dst_w) {
        *out_x = 0;
        *out_y = 0;
        *out_w = dst_w;
        *out_h = dst_h;
        return;
    }
    int fit_w, fit_h;
    if ((int64_t)src_w * dst_h > (int64_t)src_h * dst_w) {
        fit_w = dst_w;
        fit_h = (int)((int64_t)dst_w * src_h / src_w) & ~1;
        if (fit_h < 2) fit_h = 2;
        if (fit_h > dst_h) fit_h = dst_h;
    } else {
        fit_h = dst_h;
        fit_w = ((int)((int64_t)dst_h * src_w / src_h) + 8) & ~15;
        if (fit_w < 16) fit_w = 16;
        if (fit_w > dst_w) fit_w = dst_w;
    }
    *out_w = fit_w;
    *out_h = fit_h;
    *out_x = ((dst_w - fit_w) / 2) & ~1;
    *out_y = ((dst_h - fit_h) / 2) & ~1;
}

static int prepare_video(struct video *v, struct display *d, struct video_image *image) {
    AVFrame *f = v->frame;
    if (d->planar) {
        if (f->format != AV_PIX_FMT_YUV420P ||
            !xreal_scale_plane(&v->fast_scaler, f->data[0], f->linesize[0],
                               f->width, f->height, d->planar, OLED_WIDTH, OLED_HEIGHT) ||
            !xreal_scale_plane(&v->chroma_scaler, f->data[1], f->linesize[1],
                               (f->width + 1) / 2, (f->height + 1) / 2,
                               d->planar + OLED_PIXELS, OLED_WIDTH / 2, OLED_HEIGHT / 2) ||
            !xreal_scale_plane(&v->chroma_scaler, f->data[2], f->linesize[2],
                               (f->width + 1) / 2, (f->height + 1) / 2,
                               d->planar + OLED_PIXELS * 5 / 4, OLED_WIDTH / 2, OLED_HEIGHT / 2)) {
            puts("Direct YUV output requires YUV420P video up to 1920x1080");
            return -1;
        }
        return 0;
    }

    int virt_w = d->width, virt_h = d->height;
    if (g_imu && g_cfg.dof_mode != XREAL_DOF_OFF) {
        int pct = g_cfg.screen_pct;
        if (pct < 75 || pct > 100) pct = 85;
        virt_w = ((d->width * pct / 100) + 8) & ~15;
        virt_h = ((d->height * pct / 100) + 1) & ~1;
        if (virt_w > d->width) virt_w = d->width;
        if (virt_h > d->height) virt_h = d->height;
    }
    compute_fit_rect(f->width, f->height, virt_w, virt_h, g_stretch,
                     &image->x, &image->y, &image->width, &image->height);
    image->x += (d->width - virt_w) / 2;
    image->y += (d->height - virt_h) / 2;

    int bytes_per_pixel = d->rgb565 ? 2 : 4;
    image->stride = (image->width * bytes_per_pixel + 63) & ~63;
    /* Allow the FFmpeg SIMD scaler to write padding beyond the last row. */
    size_t need = (size_t)image->stride * image->height + 64;
    if (need > image->capacity) {
        uint8_t *pixels = malloc(need);
        if (!pixels) return -1;
        free(image->pixels);
        image->pixels = pixels;
        image->capacity = need;
    }

    int scaled = d->rgb565 ?
        xreal_scale_yuv420_rgb565(&v->fast_scaler, f, (uint16_t *)image->pixels,
                                  image->stride, image->width, image->height) :
        xreal_scale_yuv420(&v->fast_scaler, f, image->pixels, image->stride,
                           image->width, image->height);
    if (scaled) return 0;

    v->scaler = sws_getCachedContext(v->scaler, f->width, f->height, f->format,
                                    image->width, image->height,
                                    d->rgb565 ? AV_PIX_FMT_RGB565LE : AV_PIX_FMT_BGRA,
                                    SWS_FAST_BILINEAR, NULL, NULL, NULL);
    if (!v->scaler) return -1;
    uint8_t *planes[] = {image->pixels, NULL, NULL, NULL};
    int strides[] = {image->stride, 0, 0, 0};
    int rows = sws_scale(v->scaler, (const uint8_t *const *)f->data, f->linesize,
                         0, f->height, planes, strides);
    return rows == image->height ? 0 : -1;
}

static void clear_video_rect(struct display *d, int x, int y, int width, int height) {
    if (width <= 0 || height <= 0) return;
    if (!d->rgb565) {
        fill_rect(display_pixels(d), d->width, x, y, width, height, 0xff000000u);
        return;
    }
    uint16_t *row = (uint16_t *)display_pixels(d) + (size_t)y * d->width + x;
    if (width == d->width) {
        memset(row, 0, (size_t)width * height * sizeof(*row));
        return;
    }
    for (int i = 0; i < height; ++i, row += d->width)
        memset(row, 0, (size_t)width * sizeof(*row));
}

static void compose_video(struct display *d, const struct video_image *image, int dx, int dy);

static void compose_video_warp(struct display *d, const struct video_image *image) {
    double yaw = 0.0, pitch = 0.0;
    xreal_imu_get_angles(g_imu, &yaw, &pitch);

    const double rad = 3.14159265358979323846 / 180.0;
    const double focal = ((double)d->width * 0.5) / tan((double)g_cfg.hfov_deg * 0.5 * rad);
    const double dist = (double)g_cfg.distance_cm / 100.0;
    const double half_w = ((double)g_cfg.screen_width_cm / 100.0) * 0.5 * ((double)g_cfg.screen_pct / 100.0);
    const double half_h = half_w * (double)image->height / (double)image->width;

    const double cyw = cos(yaw * rad), syw = sin(yaw * rad);
    const double cpt = cos(pitch * rad), spt = sin(pitch * rad);
    const double xs[4] = {-half_w, half_w, half_w, -half_w};
    const double ys[4] = {-half_h, -half_h, half_h, half_h};

    double q[8];
    for (int i = 0; i < 4; i++) {
        const double x = xs[i], y = ys[i], z = dist;
        const double x1 =  cyw * x + syw * z;
        const double z1 = -syw * x + cyw * z;
        const double y2 =  cpt * y - spt * z1;
        const double z2 =  spt * y + cpt * z1;
        const double zz = z2 > 0.05 ? z2 : 0.05;
        q[i * 2]     = d->width * 0.5 + focal * x1 / zz;
        q[i * 2 + 1] = d->height * 0.5 + focal * y2 / zz;
    }

    /* Пока голова стоит, квад почти не двигается — варп на 1080p стоит ~50 мс,
     * а обычный memcpy того же кадра в разы дешевле. Варпуем только при движении. */
    static double last_q[8];
    static int have_last;
    double worst = 0.0;
    if (have_last) {
        for (int i = 0; i < 8; i++) {
            double dd = q[i] - last_q[i];
            if (dd < 0) dd = -dd;
            if (dd > worst) worst = dd;
        }
    }
    if (have_last && worst < 0.75) {
        compose_video(d, image, 0, 0);
        return;
    }
    for (int i = 0; i < 8; i++) last_q[i] = q[i];
    have_last = 1;

    warp_quad((uint8_t *)display_pixels(d), d->width, d->height, d->rgb565 ? 2 : 4,
              image->pixels, image->width, image->height, image->stride, q);
}

static void compose_video(struct display *d, const struct video_image *image, int dx, int dy) {
    const int x = image->x + dx, y = image->y + dy;
    const int left = x < 0 ? 0 : x;
    const int top = y < 0 ? 0 : y;
    const int right = x + image->width > d->width ? d->width : x + image->width;
    const int bottom = y + image->height > d->height ? d->height : y + image->height;
    if (left >= right || top >= bottom) {
        clear_video_rect(d, 0, 0, d->width, d->height);
        return;
    }

    clear_video_rect(d, 0, 0, d->width, top);
    clear_video_rect(d, 0, bottom, d->width, d->height - bottom);
    clear_video_rect(d, 0, top, left, bottom - top);
    clear_video_rect(d, right, top, d->width - right, bottom - top);

    const int bpp = d->rgb565 ? 2 : 4;
    const int dst_stride = d->width * bpp;
    uint8_t *dst = (uint8_t *)display_pixels(d) + (size_t)top * dst_stride + left * bpp;
    const uint8_t *src = image->pixels + (size_t)(top - y) * image->stride + (left - x) * bpp;
    const size_t row_bytes = (size_t)(right - left) * bpp;
    for (int row = 0; row < bottom - top; ++row)
        memcpy(dst + (size_t)row * dst_stride, src + (size_t)row * image->stride, row_bytes);
}

struct video_presenter {
    struct display *display;
    pthread_t thread;
    pthread_mutex_t lock;
    pthread_cond_t wake;
    const struct video_image *image;
    const char *title;
    struct btn_state buttons;
    struct player_config config;
    int64_t position, duration, progress_until;
    int64_t next_video_us;
    int64_t submit_us;
    unsigned requested, accepted, submitted;
    int started, stop, failed, ui_dirty;
};

static void *present_video_thread(void *opaque) {
    struct video_presenter *p = opaque;
    struct display *d = p->display;
    int64_t next_pose = 0, safe_at = 0;
    int64_t render_budget = d->pose_period_us;
    int prev_dx = 0, prev_dy = 0, prev_progress = 0, prev_hud = 0;

    pthread_mutex_lock(&p->lock);
    while (!p->stop) {
        int64_t now = now_us();
        int progress = p->buttons.paused || now < p->progress_until;
        int hud = !p->buttons.menu_open && now < p->buttons.hud_until;
        int tracking = g_imu && p->config.dof_mode != XREAL_DOF_OFF;
        int fresh = p->requested != p->accepted;
        int redraw = fresh || p->ui_dirty || progress != prev_progress || hud != prev_hud;
        int64_t pose_due = next_pose > safe_at ? next_pose : safe_at;
        int64_t video_due = __atomic_load_n(&p->next_video_us, __ATOMIC_RELAXED);
        /* Leave time for an upcoming video frame. If decoding stalls, resume pose updates. */
        if (video_due && now >= video_due - render_budget && now < video_due + 2000 &&
            pose_due < video_due + 2000)
            pose_due = video_due + 2000;
        if (p->image && now >= safe_at && (redraw || (tracking && now >= pose_due))) {
            int dx = 0, dy = 0;
            if (tracking) xreal_imu_get_offset(g_imu, &dx, &dy);
            next_pose = now + d->pose_period_us;
            if (redraw || dx != prev_dx || dy != prev_dy) {
                const struct video_image *image = p->image;
                const struct btn_state buttons = p->buttons;
                const struct player_config config = p->config;
                int64_t position = p->position, duration = p->duration;
                unsigned sequence = p->requested;
                p->ui_dirty = 0;
                if (fresh) {
                    /* The decoder can fill the previous image while this one is submitted. */
                    p->accepted = sequence;
                    pthread_cond_broadcast(&p->wake);
                }
                pthread_mutex_unlock(&p->lock);

                d->current = (d->current + 1) % d->num_buffers;
                if (tracking) compose_video_warp(d, image);
                else compose_video(d, image, dx, dy);
                if (progress) draw_progress(d, p->title, position, duration);
                if (buttons.menu_open) draw_menu(d, &buttons, &config);
                else if (hud) draw_hud(d, &buttons, config.volume);
                flush_display_frame(d);
                int rc = show_frame(d);
                int64_t submitted_at = now_us();

                pthread_mutex_lock(&p->lock);
                if (rc != 0) {
                    __atomic_store_n(&p->failed, 1, __ATOMIC_RELEASE);
                    break;
                }
                render_budget = (3 * render_budget + submitted_at - now + 2000) / 4;
                safe_at = next_pose;
                if (next_pose < submitted_at + 2000)
                    next_pose = submitted_at + 2000;
                if (d->num_buffers == 2 && g_guard_us > 0) {
                    int64_t guard = submitted_at + g_guard_us;
                    if (guard > safe_at) safe_at = guard;
                }
                prev_dx = dx;
                prev_dy = dy;
                prev_progress = progress;
                prev_hud = hud;
                if (fresh) {
                    p->submitted = sequence;
                    p->submit_us += submitted_at - now;
                    pthread_cond_broadcast(&p->wake);
                }
            }
            continue;
        }

        int64_t deadline = INT64_MAX;
        if (p->image) {
            if (redraw) deadline = safe_at;
            else if (tracking) deadline = pose_due;
            if (!p->buttons.paused && progress && p->progress_until < deadline)
                deadline = p->progress_until;
            if (hud && p->buttons.hud_until < deadline) deadline = p->buttons.hud_until;
        }
        if (deadline == INT64_MAX) {
            pthread_cond_wait(&p->wake, &p->lock);
        } else {
            struct timespec ts = {
                .tv_sec = deadline / 1000000,
                .tv_nsec = (deadline % 1000000) * 1000,
            };
            pthread_cond_timedwait(&p->wake, &p->lock, &ts);
        }
    }
    pthread_cond_broadcast(&p->wake);
    pthread_mutex_unlock(&p->lock);
    return NULL;
}

static int start_presenter(struct video_presenter *p, struct display *d, const char *title) {
    pthread_condattr_t attr;
    if (pthread_condattr_init(&attr) != 0) return -1;
    int rc = pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    if (rc == 0) rc = pthread_cond_init(&p->wake, &attr);
    pthread_condattr_destroy(&attr);
    if (rc != 0) return -1;
    if (pthread_mutex_init(&p->lock, NULL) != 0) {
        pthread_cond_destroy(&p->wake);
        return -1;
    }
    p->display = d;
    p->title = title;
    if (pthread_create(&p->thread, NULL, present_video_thread, p) != 0) {
        pthread_mutex_destroy(&p->lock);
        pthread_cond_destroy(&p->wake);
        return -1;
    }
    p->started = 1;
    return 0;
}

static void stop_presenter(struct video_presenter *p) {
    if (!p->started) return;
    pthread_mutex_lock(&p->lock);
    p->stop = 1;
    pthread_cond_broadcast(&p->wake);
    pthread_mutex_unlock(&p->lock);
    pthread_join(p->thread, NULL);
    pthread_cond_destroy(&p->wake);
    pthread_mutex_destroy(&p->lock);
}

static void set_presenter_ui(struct video_presenter *p, const struct btn_state *buttons) {
    p->buttons = *buttons;
    p->config = g_cfg;
    p->config.stretch = g_stretch;
}

static int present_new_image(struct video_presenter *p, const struct video_image *image,
                             const struct btn_state *buttons, int64_t position,
                             int64_t duration, int64_t progress_until) {
    pthread_mutex_lock(&p->lock);
    p->image = image;
    p->position = position;
    p->duration = duration;
    p->progress_until = progress_until;
    set_presenter_ui(p, buttons);
    ++p->requested;
    pthread_cond_broadcast(&p->wake);
    while (p->accepted != p->requested && !__atomic_load_n(&p->failed, __ATOMIC_ACQUIRE))
        pthread_cond_wait(&p->wake, &p->lock);
    int failed = __atomic_load_n(&p->failed, __ATOMIC_ACQUIRE);
    pthread_mutex_unlock(&p->lock);
    return failed ? -1 : 0;
}

struct playback {
    int64_t clock_us, paused_at_us, end_us;
    struct xreal_audio_worker audio;
    struct btn_state *buttons;
    struct display *display;
    struct video_presenter presenter;
    const char *title;
    int64_t duration, progress_until;
    int have_frame, decoder_start_failed;
    int stream_status, stream_width, stream_height, stream_seekable, stream_retry;
    int64_t stream_report_at, stream_position;
    int adaptive_cpu, cpu_step, cpu_floor;
    int64_t cpu_headroom_since;
};

/* Measured on One Pro (hardware decoder, clock pinned): 1080p30 had 0 of 149 frames
 * late at 1272, 1008, 888, 792, 696, 600 and 504 MHz, 35 late at 408; 720p (scaled up
 * on the CPU) had 0 late at 600, 5 at 504. prepare+submit: 28 ms at 1272, 35 ms at
 * 792, 42 ms at 600. Steady playback settles at 792 MHz for 1080p and 600 MHz up to
 * 720p; start, seek, menu and 3DoF use the top step, and a late frame boosts again. */
static const char *const playback_frequencies[] = {
    "600000\n", "792000\n", "1008000\n", "1272000\n", "1584000\n",
};
enum { CPU_IDLE = 1, CPU_FAST = sizeof(playback_frequencies) / sizeof(playback_frequencies[0]) - 1 };

static void playback_cpu_step(struct playback *p, int step) {
    if (!p->adaptive_cpu || p->cpu_step == step) return;
    int64_t start = now_us();
    if (set_cpu_max_freq(playback_frequencies[step], NULL, 0) != 0) {
        /* Preserve the last successfully applied limit until cleanup restores the system limit. */
        p->adaptive_cpu = 0;
        return;
    }
    p->cpu_step = step;
    printf("Playback CPU limit: %.3f GHz, change took %lld us\n",
           strtol(playback_frequencies[step], NULL, 10) / 1000000.0, (long long)(now_us() - start));
    fflush(stdout);
}

static void boost_playback_cpu(struct playback *p) {
    p->cpu_headroom_since = 0;
    playback_cpu_step(p, CPU_FAST);
}

static void tune_playback_cpu(struct playback *p, int64_t due_us, int64_t interval) {
    if (!p->adaptive_cpu || !p->have_frame || p->paused_at_us) return;
    if (p->buttons->menu_open || (g_imu && g_cfg.dof_mode != XREAL_DOF_OFF)) {
        boost_playback_cpu(p);
        return;
    }
    int64_t now = now_us();
    int64_t slack = due_us - now;
    if (slack < -interval / 8) {
        boost_playback_cpu(p);
    } else if (slack < 0) {
        p->cpu_headroom_since = 0;
    } else if (p->cpu_step > p->cpu_floor) {
        /* Change the limit during existing idle time, after several stable seconds. */
        if (!p->cpu_headroom_since) p->cpu_headroom_since = now;
        else if (now - p->cpu_headroom_since >= 5000000LL &&
                 slack >= 12000 && slack >= interval / 3) {
            playback_cpu_step(p, p->cpu_step - 1);
            p->cpu_headroom_since = now;
        }
    }
}

static void report_stream(struct playback *p, int phase, int64_t now) {
    if (p->stream_status < 0) return;
    if (phase <= STREAM_PAUSED && now < p->stream_report_at) return;
    p->stream_report_at = now + 250000;
    struct stream_status status = {
        .position_ms = p->stream_position / 1000,
        .duration_ms = p->duration > 0 ? p->duration / 1000 : 0,
        .phase = phase,
        .volume = g_cfg.volume,
        .width = p->stream_width, .height = p->stream_height,
        .seekable = p->stream_seekable,
        .reserved = p->stream_retry,
    };
    (void)write(p->stream_status, &status, sizeof(status));
}

static void wait_for_paused_input(const struct playback *p, int64_t now) {
    const struct btn_state *b = p->buttons;
    struct pollfd inputs[] = {
        { .fd = b->stream_control, .events = POLLIN },
        { .fd = b->fd, .events = POLLIN },
    };
    int64_t deadline = now + 250000;
    const int64_t deadlines[] = {
        b->mode_taps ? b->mode_tap_deadline : 0,
        b->alt_taps ? b->alt_tap_deadline : 0,
        b->mode_down_us ? b->mode_down_us + 1200000 : 0,
        b->alt_down_us ? b->alt_down_us + 1200000 : 0,
        p->stream_status >= 0 ? p->stream_report_at : 0,
        p->end_us,
    };
    for (size_t i = 0; i < sizeof(deadlines) / sizeof(deadlines[0]); i++)
        if (deadlines[i] > 0 && deadlines[i] < deadline) deadline = deadlines[i];
    int timeout_ms = deadline > now ? (int)((deadline - now + 999) / 1000) : 0;
    if (poll(inputs, sizeof(inputs) / sizeof(inputs[0]), timeout_ms) > 0) {
        if (inputs[0].revents & (POLLHUP | POLLERR | POLLNVAL)) g_quit = 1;
        if (inputs[1].revents & (POLLHUP | POLLERR | POLLNVAL)) usleep(10000);
    }
}

/* Return early for control requests, including seeks while paused. */
static int wait_for_position(struct playback *p, int64_t due_us) {
    struct video_presenter *presenter = &p->presenter;
    while (!g_quit) {
        if (__atomic_load_n(&presenter->failed, __ATOMIC_ACQUIRE)) return -1;
        poll_buttons(p->buttons);
        int64_t now = now_us();
        int phase_changed = p->buttons->paused != (p->paused_at_us != 0);
        int ui_changed = p->buttons->ui_dirty || p->buttons->vol_changed || phase_changed;
        if (phase_changed) p->stream_report_at = 0;
        if (p->buttons->vol_changed) {
            p->buttons->vol_changed = 0;
            (void)audio_volume(&p->audio, g_cfg.volume);
        }
        if (p->buttons->paused) {
            if (!p->paused_at_us) {
                p->paused_at_us = now;
                p->cpu_headroom_since = 0;
                int64_t audio_seek = p->stream_seekable ? now - p->clock_us : -1;
                if (audio_update(&p->audio, p->clock_us, 0, audio_seek) != 0) return -1;
            }
            if (ui_changed && p->adaptive_cpu) {
                int tracking = g_imu && g_cfg.dof_mode != XREAL_DOF_OFF;
                playback_cpu_step(p, tracking || p->buttons->menu_open ? CPU_FAST : CPU_IDLE);
            }
            if (!presenter->started && ui_changed && p->have_frame) {
                draw_progress(p->display, p->title, p->paused_at_us - p->clock_us, p->duration);
                if (p->buttons->menu_open) draw_menu(p->display, p->buttons, &g_cfg);
                if (show_frame(p->display) != 0) return -1;
                p->buttons->ui_dirty = 0;
            }
        } else if (p->paused_at_us) {
            boost_playback_cpu(p);
            now = now_us();
            p->clock_us += now - p->paused_at_us;
            p->paused_at_us = 0;
            p->progress_until = now + 3 * (int64_t)AV_TIME_BASE;
            if (audio_update(&p->audio, p->clock_us, 1, -1) != 0) return -1;
        }
        if (presenter->started && ui_changed) {
            int64_t video_due = !p->paused_at_us && due_us != INT64_MAX ? p->clock_us + due_us : 0;
            __atomic_store_n(&presenter->next_video_us, video_due, __ATOMIC_RELAXED);
            pthread_mutex_lock(&presenter->lock);
            set_presenter_ui(presenter, p->buttons);
            presenter->progress_until = p->progress_until;
            presenter->ui_dirty = 1;
            pthread_cond_broadcast(&presenter->wake);
            pthread_mutex_unlock(&presenter->lock);
            p->buttons->ui_dirty = 0;
        }
        report_stream(p, p->paused_at_us ? STREAM_PAUSED : STREAM_PLAYING, now);
        if (g_quit || (p->end_us && now >= p->end_us) || p->buttons->seek_delta ||
            p->buttons->seek_absolute_us >= 0) return 0;
        if (!p->paused_at_us) {
            int64_t position = now - p->clock_us;
            if (position >= due_us) return 1;
            int64_t rem = due_us - position;
            useconds_t slp = rem > 4000 ? 3000 : (rem > 500 ? (useconds_t)(rem - 300) : 200);
            usleep(slp);
            continue;
        }
        wait_for_paused_input(p, now_us());
    }
    return 0;
}

static int play_video(struct video *v, struct display *d, struct playback *p, int max_secs) {
    int64_t duration = v->format->duration;
    int64_t start = now_us();
    p->clock_us = start;
    p->duration = duration;
    int hls = v->format->iformat && !strcmp(v->format->iformat->name, "hls");
    p->stream_seekable = duration > 0 && !(v->format->ctx_flags & AVFMTCTX_UNSEEKABLE) &&
        (hls || !v->format->pb || (v->format->pb->seekable & AVIO_SEEKABLE_NORMAL));
    p->progress_until = 0;
    if (p->buttons->paused) p->paused_at_us = start;
    if (audio_volume(&p->audio, g_cfg.volume) != 0) return -1;
    p->end_us = max_secs > 0 ? start + max_secs * (int64_t)AV_TIME_BASE : 0;

    AVRational fps = v->stream->avg_frame_rate;
    if (fps.num <= 0 || fps.den <= 0) fps = v->stream->r_frame_rate;
    int64_t interval = fps.num > 0 && fps.den > 0 ?
        av_rescale_q(1, av_inv_q(fps), AV_TIME_BASE_Q) : AV_TIME_BASE / 30;
    if (interval < 10000 || interval > AV_TIME_BASE) interval = AV_TIME_BASE / 30;
    p->adaptive_cpu = p->adaptive_cpu && v->hardware_decoder && !d->planar &&
        fps.num > 0 && fps.den > 0 && (int64_t)fps.num <= 30LL * fps.den;
    p->cpu_floor = v->stream->codecpar->width <= 1280 && v->stream->codecpar->height <= 720 ? 0 : 1;
    if (p->adaptive_cpu && p->paused_at_us && g_cfg.dof_mode == XREAL_DOF_OFF)
        playback_cpu_step(p, CPU_IDLE);
    int64_t last_pts = -interval;
    int64_t next_hw_pts = 0;
    int64_t last_hw_pts = AV_NOPTS_VALUE;
    int64_t last_rendered_at = 0;
    int64_t seek_to = 0;
    int64_t dt_min = INT64_MAX, dt_max = 0, dt_sum = 0;
    int dt_count = 0, dt_spikes = 0;
    int shown = 0, dropped = 0;
    int result = 0, image_index = 0, paused_seek = 0, sync_stream_seek = 0;

    while (!g_quit && (!p->end_us || now_us() < p->end_us)) {
        if (p->stream_status >= 0 && !p->stream_seekable) {
            p->buttons->seek_delta = 0;
            p->buttons->seek_absolute_us = -1;
        }
        if (p->buttons->seek_delta || p->buttons->seek_absolute_us >= 0) {
            int64_t at = (p->paused_at_us ? p->paused_at_us : now_us()) - p->clock_us;
            int64_t target = p->buttons->seek_absolute_us >= 0 ? p->buttons->seek_absolute_us :
                at + p->buttons->seek_delta * (int64_t)AV_TIME_BASE;
            p->buttons->seek_delta = 0;
            p->buttons->seek_absolute_us = -1;
            if (target < 0) target = 0;
            if (duration > 0 && target >= duration) {
                target = duration > interval ? duration - interval : 0;
            }
            int64_t ts = av_rescale_q(target + v->origin_us, AV_TIME_BASE_Q, v->stream->time_base);
            boost_playback_cpu(p);
            v->prefetched = 0;
            if (v->hardware_decoder) xreal_vdec_prepare_seek(v->hardware_decoder);
            if (av_seek_frame(v->format, v->stream->index, ts, AVSEEK_FLAG_BACKWARD) == 0) {
                __atomic_store_n(&p->presenter.next_video_us, 0, __ATOMIC_RELAXED);
                if (v->hardware_decoder) {
                    if (v->decoded && xreal_vdec_reset(v->hardware_decoder) != 0) return -1;
                    next_hw_pts = target;
                    last_hw_pts = AV_NOPTS_VALUE;
                } else {
                    avcodec_flush_buffers(v->codec);
                }
                v->draining = 0;
                last_pts = target - interval;
                last_rendered_at = 0;
                seek_to = target;
                paused_seek = p->paused_at_us != 0;
                sync_stream_seek = p->stream_status >= 0;
                p->progress_until = now_us() + 3 * (int64_t)AV_TIME_BASE;
                p->clock_us = (p->paused_at_us ? p->paused_at_us : now_us()) - target;
                if (audio_update(&p->audio, p->clock_us,
                                       !p->paused_at_us && !sync_stream_seek, target) != 0) {
                    puts("Cannot send seek to the XREAL audio worker");
                    return -1;
                }
            }
        }

        int64_t decode_start = now_us();
        result = decode_video(v);
        v->decode_us += now_us() - decode_start;
        if (result > 0) v->decoded++;
        if (result <= 0) break;
        int64_t pts = v->frame->best_effort_timestamp;
        if (v->hardware_decoder) {
            if (pts != AV_NOPTS_VALUE) {
                int64_t source_pts = av_rescale_q(pts, v->stream->time_base, AV_TIME_BASE_Q) - v->origin_us;
                if (last_hw_pts == AV_NOPTS_VALUE || source_pts > last_hw_pts) next_hw_pts = source_pts;
            }
            pts = next_hw_pts;
            last_hw_pts = pts;
            next_hw_pts += interval;
        } else {
            pts = pts == AV_NOPTS_VALUE ? last_pts + interval :
                av_rescale_q(pts, v->stream->time_base, AV_TIME_BASE_Q) - v->origin_us;
        }
        if (pts < seek_to) continue;
        if (sync_stream_seek) {
            sync_stream_seek = 0;
            p->clock_us = (p->paused_at_us ? p->paused_at_us : now_us()) - pts;
            if (p->have_frame && audio_update(&p->audio, p->clock_us, !p->paused_at_us, -1) != 0)
                return -1;
        }
        if (!p->have_frame) {
            /* Anchor playback clock after initial hardware decoder pre-buffering. */
            int64_t anchor = p->paused_at_us ? p->paused_at_us : now_us();
            p->clock_us = anchor - pts;
            p->progress_until = 0;
            if (max_secs > 0) p->end_us = anchor + max_secs * (int64_t)AV_TIME_BASE;
            if (audio_update(&p->audio, p->clock_us, !p->paused_at_us, -1) != 0) return -1;
        } else {
            int64_t now = now_us();
            if (now - p->clock_us - pts > 2 * interval &&
                now - last_rendered_at < 2 * interval) {
                boost_playback_cpu(p);
                dropped++;
                last_pts = pts;
                continue;
            }
        }
        /* Scale the next frame while the presenter keeps tracking on the current image. */
        struct video_image *image = &v->images[image_index];
        if (p->presenter.started && p->have_frame && !p->paused_at_us)
            __atomic_store_n(&p->presenter.next_video_us, p->clock_us + pts - g_lead_us,
                             __ATOMIC_RELAXED);
        int64_t prepare_start = now_us();
        if (prepare_video(v, d, image) != 0) return -1;
        v->prepare_us += now_us() - prepare_start;
        if (p->have_frame && !paused_seek) {
            tune_playback_cpu(p, p->clock_us + pts - g_lead_us, interval);
            result = wait_for_position(p, pts - g_lead_us);
            if (result < 0) return -1;
            if (result == 0) {
                if (!g_quit && (p->buttons->seek_delta || p->buttons->seek_absolute_us >= 0)) continue;
                break;
            }
        }
        last_pts = pts;
        int64_t submit_begin = now_us();
        if (p->presenter.started) {
            int64_t next_video = p->paused_at_us ? 0 : p->clock_us + pts + interval - g_lead_us;
            __atomic_store_n(&p->presenter.next_video_us, next_video, __ATOMIC_RELAXED);
            if (present_new_image(&p->presenter, image, p->buttons, pts,
                                  duration, p->progress_until) != 0) return -1;
            image_index ^= 1;
        } else {
            if (p->buttons->paused || submit_begin < p->progress_until)
                draw_progress(d, p->title, pts, duration);
            if (show_frame(d) != 0) return -1;
        }
        paused_seek = 0;
        int64_t submitted_at = now_us();
        if (p->have_frame && !p->paused_at_us && submitted_at - (p->clock_us + pts - g_lead_us) > interval / 4)
            boost_playback_cpu(p);
        if (!p->presenter.started) v->submit_us += submitted_at - submit_begin;
        if (last_rendered_at > 0) {
            int64_t dt = submitted_at - last_rendered_at;
            if (dt < dt_min) dt_min = dt;
            if (dt > dt_max) dt_max = dt;
            dt_sum += dt;
            dt_count++;
            if (dt > interval + interval / 2) dt_spikes++;
        }
        last_rendered_at = submitted_at;
        p->have_frame = 1;
        p->stream_position = pts >= 0 ? pts : 0;
        p->stream_width = v->frame->width;
        p->stream_height = v->frame->height;
        report_stream(p, p->paused_at_us ? STREAM_PAUSED : STREAM_PLAYING, submitted_at);
        shown++;
    }
    if (result < 0) {
        p->decoder_start_failed = v->hardware_decoder && !p->have_frame;
        puts("Video decoder failed");
        return -1;
    }

    if (!g_quit && shown == 1 && !dropped && p->audio.control < 0) {
        if (!p->end_us) p->end_us = now_us() + 15 * (int64_t)AV_TIME_BASE;
        p->buttons->seek_delta = 0;
        (void)wait_for_position(p, INT64_MAX);
    } else if (!g_quit && shown && !p->buttons->seek_delta) {
        int64_t end = last_pts + interval;
        if (p->audio.control >= 0 && duration > end) end = duration;
        if (wait_for_position(p, end) < 0) return -1;
    }
    if (p->presenter.started) {
        struct video_presenter *presenter = &p->presenter;
        pthread_mutex_lock(&presenter->lock);
        while (presenter->submitted != presenter->accepted &&
               !__atomic_load_n(&presenter->failed, __ATOMIC_ACQUIRE))
            pthread_cond_wait(&presenter->wake, &presenter->lock);
        v->submit_us = presenter->submit_us;
        int failed = __atomic_load_n(&presenter->failed, __ATOMIC_ACQUIRE);
        pthread_mutex_unlock(&presenter->lock);
        if (failed) return -1;
    }
    if (shown && v->decoded && !d->planar)
        printf("Mean milliseconds: acquire %.1f, prepare %.1f, submit %.1f\n",
               v->decode_us / (1000.0 * v->decoded), v->prepare_us / (1000.0 * shown),
               v->submit_us / (1000.0 * shown));
    if (dt_count > 0)
        printf("Present interval (ms): min %.1f, avg %.1f, max %.1f, spikes(>1.5x) %d/%d\n",
               dt_min / 1000.0, dt_sum / (1000.0 * dt_count), dt_max / 1000.0, dt_spikes, dt_count);
    printf("Shown %d frames, dropped %d late frames.\n", shown, dropped);
    printf("Per frame: decode %.2f ms, prepare %.2f ms, submit %.2f ms (interval %.2f ms)\n",
           v->decoded ? v->decode_us / 1000.0 / v->decoded : 0.0,
           shown ? v->prepare_us / 1000.0 / shown : 0.0,
           shown ? v->submit_us / 1000.0 / shown : 0.0, interval / 1000.0);
    fflush(stdout);
    if (!g_quit && shown && !p->end_us && result == 0 && duration > 0 &&
        p->stream_position + 2 * interval >= duration) p->stream_position = duration;
    return shown || g_quit ? 0 : -1;
}

int main(int argc, char **argv) {
    load_config();
    g_stretch = g_cfg.stretch;
    g_rgb565 = g_cfg.rgb565;

    int stream_control = -1, stream_status = -1, audio_track = -1, start_paused = 0, report_tracks = 0;
    int64_t start_ms = -1;
    int native_yuv = 0, hardware_decode = 1, reorder_depth = 1, pause_pilot = 0;
    while (argc > 1) {
        if (strcmp(argv[1], "--vdec-probe") == 0) return xreal_vdec_probe();
        if (strcmp(argv[1], "--yuv") == 0) native_yuv = 1;
        else if (strcmp(argv[1], "--hwdecode") == 0) hardware_decode = 1;
        else if (strcmp(argv[1], "--swdecode") == 0) hardware_decode = 0;
        else if (strcmp(argv[1], "--reorder") == 0) reorder_depth = 4;
        else if (strcmp(argv[1], "--no-reorder") == 0) reorder_depth = 1;
        else if (strcmp(argv[1], "--stretch") == 0) g_stretch = 1;
        else if (strcmp(argv[1], "--nocache") == 0) g_nocache = 1;
        else if (strcmp(argv[1], "--rgb565") == 0) g_rgb565 = 1;
        else if (strcmp(argv[1], "--argb") == 0) g_rgb565 = 0;
        else if (strcmp(argv[1], "--pause-pilot") == 0) pause_pilot = 1;
        else if (strcmp(argv[1], "--start-paused") == 0) start_paused = 1;
        else if (strcmp(argv[1], "--report-audio") == 0) report_tracks = 1;
        else if (strcmp(argv[1], "--no-audio") == 0) g_no_audio = 1;
        else if (argc > 2 && (!strcmp(argv[1], "--control-fd") ||
                 !strcmp(argv[1], "--status-fd") || !strcmp(argv[1], "--start-ms") ||
                 !strcmp(argv[1], "--audio-track"))) {
            char *end;
            long value = strtol(argv[2], &end, 10);
            if (!argv[2][0] || *end || value < 0 || value > INT32_MAX) return 1;
            if (!strcmp(argv[1], "--control-fd")) stream_control = (int)value;
            else if (!strcmp(argv[1], "--status-fd")) stream_status = (int)value;
            else if (!strcmp(argv[1], "--audio-track")) audio_track = (int)value;
            else start_ms = value;
            argc--;
            argv++;
        }
        else if (strcmp(argv[1], "--dof") == 0 && argc > 2) {
            if (strcmp(argv[2], "anchor") == 0) g_cfg.dof_mode = XREAL_DOF_ANCHOR;
            else if (strcmp(argv[2], "follow") == 0) g_cfg.dof_mode = XREAL_DOF_FOLLOW;
            else g_cfg.dof_mode = XREAL_DOF_OFF;
            argc--;
            argv++;
        }
        else if (strcmp(argv[1], "--guard") == 0 && argc > 2) {
            g_guard_us = strtol(argv[2], NULL, 10) * 1000;
            argc--;
            argv++;
        }
        else break;
        argc--;
        argv++;
    }
    if (argc < 2) {
        puts("Usage: xreal_miniplay --demo [seconds] | xreal_miniplay [--hwdecode] [--argb] [--stretch] <media> [seconds]");
        return 1;
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGSEGV, on_fatal);
    signal(SIGABRT, on_fatal);
    signal(SIGBUS, on_fatal);
    signal(SIGPIPE, SIG_IGN);

    int demo = strcmp(argv[1], "--demo") == 0;
    if (demo) g_rgb565 = 0;
    int max_secs = argc >= 3 ? (int)strtol(argv[2], NULL, 10) : 0;
    g_lead_us = argc >= 4 ? strtol(argv[3], NULL, 10) * 1000 : 0;
    struct video video = {0};
    struct display display = {.pool = -1};
    struct btn_state btn = {
        .fd = -1, .stream_control = stream_control,
        .seek_absolute_us = start_ms > 0 ? start_ms * 1000 : -1,
        .paused = start_paused,
    };
    const char *basename = strrchr(argv[1], '/');
    struct playback playback = {
        .buttons = &btn, .display = &display, .audio = {.control = -1, .urgent = -1},
        .title = stream_control >= 0 ? "USB stream" : (basename ? basename + 1 : argv[1]),
        .stream_status = stream_status,
    };
    int status = 1;
    wait_for_oled_boot(&btn);
    if (g_quit) {
        report_stream(&playback, STREAM_STOPPED, now_us());
        return 0;
    }
    char saved_freq[32] = {0};
    int boosted = (set_cpu_max_freq(playback_frequencies[CPU_FAST], saved_freq, sizeof(saved_freq)) == 0);
    playback.adaptive_cpu = boosted;
    playback.cpu_step = CPU_FAST;
    pid_t pilot_pid = -1;
    if (pause_pilot) {
        pilot_pid = find_pilot_pid();
        if (pilot_pid > 0 && kill(pilot_pid, SIGSTOP) == 0) {
            g_pilot_pid = pilot_pid;
            printf("Paused Pilot (pid %d) during playback\n", (int)pilot_pid);
            fflush(stdout);
        } else {
            pilot_pid = -1;
        }
    }

    if (!demo && !g_no_audio && xreal_audio_start(&playback.audio, argv[1], audio_track) < 0) {
        puts("Cannot initialize the XREAL audio stream");
        goto cleanup;
    }
    /* Fork IMU helper BEFORE open_display() so it never inherits displayservice's
     * /dev/binder mapping, while keeping SIGALRM isolated from the main player. */
    if (!pause_pilot) {
        g_imu = xreal_imu_start();
        if (g_imu) {
            xreal_imu_set_mode(g_imu, g_cfg.dof_mode);
            printf("3DoF active: mode=%s screen=%d%%\n",
                   dof_mode_name(g_cfg.dof_mode), g_cfg.screen_pct);
            fflush(stdout);
        }
    }
    if (!demo && open_video(&video, argv[1], hardware_decode, reorder_depth,
                            report_tracks ? &playback.stream_retry : NULL) != 0) {
        printf("Cannot decode video from %s\n", playback.title);
        goto cleanup;
    }
    if (!demo && report_tracks && stream_status >= 0) report_audio_tracks(video.format, stream_status);
    int req_w = (!demo && video.stream) ? video.stream->codecpar->width : OLED_WIDTH;
    int req_h = (!demo && video.stream) ? video.stream->codecpar->height : OLED_HEIGHT;
    /* The hardware decoder allocates the rest of its MMZ (an 11.5 MB task buffer among
     * others) only when the first picture is decoded. Opening the display first put
     * its 8 MB pool into the free hole that task buffer needed, and 1080p High failed
     * with AR_ERR_VDEC_NOMEM at 64 MB free. Decode the first picture before the display
     * pool exists; the display then fits into what is left. play_video() shows it first. */
    if (!demo && video.hardware_decoder) video.prefetched = decode_video(&video);
    /* The hardware decoder allocates its frames from the same MMZ only after the
     * first packets: four 1080p display buffers left too little even for 576p. */
    int reserve_mmz = stream_control >= 0 || (!demo && video.hardware_decoder);
    if (open_display(&display, native_yuv && !demo, req_w, req_h, reserve_mmz) != 0) goto cleanup;

    btn.fd = open("/dev/input/event0", O_RDONLY | O_NONBLOCK);
    if (btn.fd < 0 || ioctl(btn.fd, EVIOCGRAB_REQ, 1) != 0) {
        puts("Cannot grab the temple buttons on /dev/input/event0");
        goto cleanup;
    }
    if (!demo && !display.planar &&
        start_presenter(&playback.presenter, &display, playback.title) != 0) {
        puts("Cannot start the OLED presenter");
        goto cleanup;
    }
    puts("Temple buttons ready");
    fflush(stdout);

    if (demo) {
        if (max_secs < 1) max_secs = 15;
        int64_t end = now_us() + max_secs * (int64_t)AV_TIME_BASE;
        int frames = 0;
        while (!g_quit && now_us() < end) {
            poll_buttons(&btn);
            if (!btn.paused && !g_quit) {
                display.current = (display.current + 1) % display.num_buffers;
                uint32_t *fb = display_pixels(&display);
                render_argb_demo(fb, display.width, display.width, display.height, frames++);
                flush_display_frame(&display);
                if (show_frame(&display) != 0) goto cleanup;
            }
            usleep(33333);
        }
        printf("Shown %d demo frames.\n", frames);
    } else {
        printf("Playing %s (%dx%d -> %dx%d)\n", playback.title, video.stream->codecpar->width,
               video.stream->codecpar->height, OLED_WIDTH, OLED_HEIGHT);
        fflush(stdout);
        int64_t initial_seek = btn.seek_absolute_us;
        int result = play_video(&video, &display, &playback, max_secs);
        if (result != 0 && playback.decoder_start_failed && !g_quit) {
            puts("Hardware decoder failed at startup; retrying with software at source resolution");
            fflush(stdout);
            close_video(&video);
            memset(&video, 0, sizeof(video));
            btn.seek_absolute_us = initial_seek;
            playback.paused_at_us = 0;
            playback.stream_report_at = 0;
            playback.decoder_start_failed = 0;
            if (open_video(&video, argv[1], 0, reorder_depth,
                           report_tracks ? &playback.stream_retry : NULL) != 0) goto cleanup;
            result = play_video(&video, &display, &playback, max_secs);
        }
        if (result != 0) goto cleanup;
    }
    status = 0;

cleanup:
    report_stream(&playback, g_quit ? STREAM_STOPPED : status ? STREAM_ERROR : STREAM_ENDED, now_us());
    stop_presenter(&playback.presenter);
    if (g_imu) {
        uint64_t pkts = 0;
        float yaw = 0.0f, pitch = 0.0f;
        xreal_imu_get_stats(g_imu, &pkts, &yaw, &pitch);
        printf("[imu] stopped: packets=%llu final_yaw=%.1fdeg final_pitch=%.1fdeg\n",
               (unsigned long long)pkts, yaw, pitch);
        xreal_imu_stop(g_imu);
        g_imu = NULL;
    }
    if (btn.fd >= 0) close(btn.fd);
    close_display(&display);
    if (!g_no_audio) xreal_audio_stop(&playback.audio);
    close_video(&video);
    if (pilot_pid > 0) {
        g_pilot_pid = -1;
        kill(pilot_pid, SIGCONT);
        printf("Resumed Pilot (pid %d)\n", (int)pilot_pid);
    }
    if (boosted && saved_freq[0]) {
        set_cpu_max_freq(saved_freq, NULL, 0);
    }
    return status;
}
