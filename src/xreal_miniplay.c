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
 *       Down   (KEY_DOWN = 108)              : Seek -10 s (in volume mode: volume; seek while paused)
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
#include <sys/mman.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <netdb.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/avutil.h>
#include <libavutil/mathematics.h>
#include <libswscale/swscale.h>

#include <dlfcn.h>

#include "xreal_audio.h"
#include "xreal_phone_audio.h"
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

enum { OLED_WIDTH = 1920, OLED_HEIGHT = 1080, OLED_FORMAT = 11, OLED_RGB565_FORMAT = 2, OLED_YUV_FORMAT = 23 };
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

/* XREAL_VO_SCALE=1: hand the display service a buffer at the video's own size and let
 * the VO stretch it to the panel, instead of scaling on the CPU into a full-size one. */
static int g_vo_scale;
static int g_live;   /* tentative definition; set in main from XREAL_LIVE */
/* Live stage timing (us totals since the last report), printed every 5 s. */
static volatile int64_t g_st_compose, g_st_flush, g_st_show, g_st_shown, g_st_poses;

struct display {
    struct display_frame frames[OSD_MAX_BUFFERS];
    uint32_t *cached_pixels[OSD_MAX_BUFFERS];
    uint8_t *planar;
    int (*draw_yuv)(const void *, uint32_t);
    int (*configure_yuv)(const uint32_t *);
    int yuv_configured;
    int compositor_yuv;
    int (*prepare_i420)(int (*)(void *, uint8_t *), void *);
    int (*finish_i420)(uint8_t *, uint32_t);
    int prepared_i420, last_i420;
    int rgb565;
    int width, height;
    int pose_period_us;
    uint32_t frame_bytes;
    int extra_pool[OSD_MAX_BUFFERS], extra_count;
    int pool, pool_owned, num_buffers, allocated, enabled, current;
    int (*destroy_pool)(int);
    int (*free_frame)(struct display_frame *);
    int (*disable_channel)(int, int);
    int (*disable_layer)(int);
    int (*send)(int, struct display_frame *);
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
    for (int i = 0; i < d->extra_count; ++i) d->destroy_pool(d->extra_pool[i]);
    if (d->pool >= 0 && d->pool_owned) d->destroy_pool(d->pool);
    if (d->yuv_configured) d->configure_yuv(NULL);
    free(d->planar);
}

static int g_nocache = 0;
static int g_no_audio = 0;
static const char *g_audio_url;   /* --audio-url: separate audio stream (live) */

/* Звук отдаёт телефон (в USB-гарнитуру очков); в очках аудио не трогаем. */
static int audio_update(struct xreal_audio_worker *w, int64_t clock, int playing, int64_t seek) {
    return g_no_audio ? 0 : xreal_audio_update(w, clock, playing, seek);
}
static int audio_volume(const struct xreal_audio_worker *w, int volume) {
    return g_no_audio ? 0 : xreal_audio_set_volume(w, volume);
}
static int g_rgb565 = 1;

/* XREAL_MINIPLAY_CONF: trial runs without touching the saved settings */
#define CONFIG_PATH (getenv("XREAL_MINIPLAY_CONF") ? getenv("XREAL_MINIPLAY_CONF") : "/usrdata/xreal_miniplay.conf")

struct player_config {
    int volume;      /* 0..100 */
    int seek_step;   /* seconds */
    int updown_mode; /* 0 = seek, 1 = volume */
    int stretch;     /* 0 = fit aspect, 1 = stretch */
    int rgb565;      /* 1 = 4-buffer RGB565 (default), 0 = ARGB8888 */
    int dof_mode;    /* 0 = OFF, 1 = FOLLOW (Smooth), 2 = ANCHOR */
    int screen_pct;  /* 80, 90, 95, 100: Pilot canvas size factor, every 3DoF mode */
    int distance_cm; /* virtual screen depth, 200-600 cm as clamped below (Pilot 1-10 m) */
    int screen_width_cm; /* physical width of the virtual screen */
    int hfov_deg;    /* horizontal field of view of the display, for projection */
    int audio_boost; /* 0..4 = +0, +3, +6, +9, +12 dB (soft-limited) */
    int audio_mode; /* stereo / virtual surround / head tracking / mute */
    int audio_delay_ms; /* -1000..1000: + sound later, - sound earlier */
    int phone_delay_ms; /* the same for headphones on the phone */
    int prox_screen_s;  /* continuous "away" before the panel goes off, seconds */
    int prox_pause_s;   /* continuous "away" before playback pauses, 0 = never */
    int peek;           /* 1 = 2x tap on the left temple gives see-through "peek" */
};

static struct player_config g_cfg = {
    .volume = 80, .seek_step = 10, .updown_mode = 1, .stretch = 0, .rgb565 = 1,
    .dof_mode = XREAL_DOF_OFF, .screen_pct = 100,
    .distance_cm = 200, .screen_width_cm = 140, .hfov_deg = 50,
    .prox_screen_s = 8, .prox_pause_s = 1, .peek = 1,
};

static struct xreal_imu *g_imu = NULL;
static struct xreal_imu *g_audio_imu = NULL;
static int g_audio_pose_reset = 1;

static const char *audio_mode_name(int mode) {
    static const char *names[] = {"STEREO", "3D", "3D HEAD", "MUTE"};
    return names[mode];
}

static const char *dof_mode_name(int mode) {
    if (mode == XREAL_DOF_FOLLOW) return "FOLLOW";
    if (mode == XREAL_DOF_ANCHOR) return "ANCHOR";
    return "OFF";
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
        } else if (starts_with(line, "audio_boost=")) {
            int v = (int)strtol(line + 12, NULL, 10);
            if (v >= 0 && v <= 4) g_cfg.audio_boost = v;
        } else if (starts_with(line, "seek_step=")) {
            int s = (int)strtol(line + 10, NULL, 10);
            if (s >= 1 && s <= 1200) g_cfg.seek_step = s;
        } else if (starts_with(line, "updown_mode=")) {
            g_cfg.updown_mode = (starts_with(line + 12, "vol") || line[12] == '1') ? 1 : 0;
        } else if (starts_with(line, "stretch=")) {
            g_cfg.stretch = (int)strtol(line + 8, NULL, 10) ? 1 : 0;
        } else if (starts_with(line, "rgb565=")) {
            g_cfg.rgb565 = (int)strtol(line + 7, NULL, 10) ? 1 : 0;
        } else if (starts_with(line, "dof_mode=")) {
            /* 3DoF is now handled globally; ignore stale per-player dof_mode. */
            g_cfg.dof_mode = XREAL_DOF_OFF;
        } else if (starts_with(line, "screen_pct=")) {
            int pct = (int)strtol(line + 11, NULL, 10);
            /* old steps 75/85 map to Pilot's 80/90 */
            if (pct == 75) pct = 80;
            if (pct == 85) pct = 90;
            if (pct == 50 || pct == 65 || pct == 80 || pct == 90 || pct == 100) g_cfg.screen_pct = pct;
        } else if (starts_with(line, "distance=")) {
            int cm = (int)strtol(line + 9, NULL, 10);
            if (cm < 200) cm = 200;
            if (cm > 600) cm = 600;
            g_cfg.distance_cm = cm;
        } else if (starts_with(line, "screen_width=")) {
            int cm = (int)strtol(line + 13, NULL, 10);
            if (cm >= 40 && cm <= 400) g_cfg.screen_width_cm = cm;
        } else if (starts_with(line, "audio_mode=")) {
            int mode = (int)strtol(line + 11, NULL, 10);
            if (mode >= AUDIO_STEREO && mode <= AUDIO_MUTE) g_cfg.audio_mode = mode;
        } else if (starts_with(line, "audio_delay=")) {
            int ms = (int)strtol(line + 12, NULL, 10);
            if (ms >= -1000 && ms <= 1000) g_cfg.audio_delay_ms = ms;
        } else if (starts_with(line, "phone_delay=")) {
            int ms = (int)strtol(line + 12, NULL, 10);
            if (ms >= -1000 && ms <= 1000) g_cfg.phone_delay_ms = ms;
        } else if (starts_with(line, "prox_screen_s=")) {
            int v = (int)strtol(line + 14, NULL, 10);
            if (v >= 1 && v <= 120) g_cfg.prox_screen_s = v;
        } else if (starts_with(line, "prox_pause_s=")) {
            int v = (int)strtol(line + 13, NULL, 10);
            if (v >= 0 && v <= 600) g_cfg.prox_pause_s = v;
        } else if (starts_with(line, "peek=")) {
            g_cfg.peek = (int)strtol(line + 5, NULL, 10) ? 1 : 0;
        } else if (starts_with(line, "hfov=")) {
            int f = (int)strtol(line + 5, NULL, 10);
            if (f >= 30 && f <= 70) g_cfg.hfov_deg = f;
        }
    }
}

static void save_config(void) {
    char buf[480];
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
                       "hfov=%d\n"
                       "audio_boost=%d\n"
                       "audio_delay=%d\n"
                       "phone_delay=%d\n"
                       "audio_mode=%d\n"
                       "prox_screen_s=%d\n"
                       "prox_pause_s=%d\n"
                       "peek=%d\n",
                       g_cfg.volume, g_cfg.seek_step,
                       g_cfg.updown_mode ? "volume" : "seek",
                       g_cfg.stretch, g_cfg.rgb565,
                       g_cfg.dof_mode == XREAL_DOF_ANCHOR ? "anchor" :
                       (g_cfg.dof_mode == XREAL_DOF_FOLLOW ? "follow" : "off"),
                       g_cfg.screen_pct, g_cfg.distance_cm,
                       g_cfg.screen_width_cm, g_cfg.hfov_deg, g_cfg.audio_boost, g_cfg.audio_delay_ms, g_cfg.phone_delay_ms, g_cfg.audio_mode,
                       g_cfg.prox_screen_s, g_cfg.prox_pause_s, g_cfg.peek);
    if (len <= 0) return;
    int fd = open(CONFIG_PATH, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return;
    ssize_t wr = write(fd, buf, (size_t)len);
    (void)wr;
    close(fd);
}

static int (*g_disp_set_screen)(int) = NULL;
static int __attribute__((unused)) (*g_disp_set_lum)(int) = NULL;
/* Kept so the eye layers can be brought back after the power-save that the
 * proximity sensor triggers: NRDisplaySetScreenEnableBsp(1) powers the panel up
 * but leaves the second eye's VO channel disabled, so that eye stays black. */
static int (*g_vo_enable_layer)(int) = NULL;
static int (*g_vo_enable_chn)(int, int) = NULL;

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
        /* Proximity and peek power the panel down through this pointer in every output
         * mode. The eye layers belong to the compositor here, so they stay untouched. */
        g_disp_set_screen = dlsym(library, "NRDisplaySetScreenEnableBsp");
        int (*comp_active)(void) = dlsym(RTLD_DEFAULT, "xreal_comp_active");
        d->compositor_yuv = comp_active && comp_active();
        printf("%s YUV output ready: 1920x1080\n", d->compositor_yuv ? "Compositor" : "Firmware");
        fflush(stdout);
        return 0;
    }
    int (*init)(void) = dlsym(library, "AR_MPI_SYS_Init");
    int (*set_screen)(int) = dlsym(library, "NRDisplaySetScreenEnableBsp");
    int (*set_lum)(int) = dlsym(library, "NRDisplaySetLuminanceValue");
    g_disp_set_screen = set_screen;
    g_disp_set_lum = set_lum;
    int (*create_pool)(struct display_pool_config *) = dlsym(library, "AR_MPI_VB_CreatePool");
    int (*allocate)(struct display_frame *) = dlsym(library, "get_osd_vb_frame");
    int (*enable)(int, int, int, int, int, int) = dlsym(library, "enable_osd_vo_layer");
    int (*set_layer_attr)(int, const void *) = dlsym(library, "AR_MPI_VO_SetVideoLayerAttr");
    int (*set_layer_pos)(int, const void *) = dlsym(library, "AR_MPI_VO_SetVideoLayerPos");
    int (*set_buf_len)(int, uint32_t) = dlsym(library, "AR_MPI_VO_SetDisplayBufLen");
    int (*enable_layer)(int) = dlsym(library, "AR_MPI_VO_EnableVideoLayer");
    g_vo_enable_layer = enable_layer;
    int (*set_chn_attr)(int, int, const void *) = dlsym(library, "AR_MPI_VO_SetChnAttr");
    int (*enable_chn)(int, int) = dlsym(library, "AR_MPI_VO_EnableChn");
    g_vo_enable_chn = enable_chn;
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
    /* Ensure Sony Micro-OLED panels stay powered on when Pilot has been unloaded. */
    if (set_screen) (void)set_screen(1);

    int can_vo_scale = (set_layer_attr && set_layer_pos && enable_layer && set_chn_attr && enable_chn);
    /* A buffer the size of the video lets the VO do the upscale: the copy then costs one
     * pass over 1280x720 instead of a table-gather over 1920x1080. */
    int vo_scale = g_vo_scale && can_vo_scale && req_w > 1 && req_h > 1 &&
                   req_w <= OLED_WIDTH && req_h <= OLED_HEIGHT &&
                   (req_w < OLED_WIDTH || req_h < OLED_HEIGHT);
    /* An RGB565 frame gets a 128-byte aligned plane stride (see alloc), while drawing and
     * the pool block size use width * bpp. Only widths where the two agree are safe: for
     * others (720, 854 px ...) the picture would shear and the VO would read past the
     * buffer, so keep the full-size CPU-scaled path. */
    if (vo_scale && g_rgb565 && ((((req_w + 1) & ~1) * 2) & 127) != 0) {
        printf("VO scaler: %dx%d needs a padded stride, using the full-size buffer\n", req_w, req_h);
        fflush(stdout);
        vo_scale = 0;
    }
    d->width = vo_scale ? ((req_w + 1) & ~1) : OLED_WIDTH;
    d->height = vo_scale ? ((req_h + 1) & ~1) : OLED_HEIGHT;
    if (vo_scale) {
        printf("VO scaler: %dx%d buffer stretched to %dx%d\n", d->width, d->height, OLED_WIDTH, OLED_HEIGHT);
        fflush(stdout);
    }
    d->rgb565 = (g_rgb565 && can_vo_scale) ? 1 : 0;
    uint32_t osd_fmt = d->rgb565 ? OLED_RGB565_FORMAT : OLED_FORMAT;
    uint32_t bpp = d->rgb565 ? 2u : 4u;
    d->frame_bytes = (uint32_t)d->width * (uint32_t)d->height * bpp;

    /* Keep MMZ available for the reference frames of streamed H.264 profiles.
     * Three RGB565 buffers take 12.4 MB (vs 16.6 MB for 4) and are enough to keep
     * SetDisplayBufLen(2) and 120 Hz pose pacing active even for 1080p streams. */
    int reserve_decoder_memory = phone_stream || (int64_t)req_w * req_h > 1280 * 720;
    /* Live: the picture is converted straight into a display buffer, and the VO keeps two
     * queued; with two buffers the one being written was still on screen (torn picture). */
    /* Use 2 display buffers for normal playback (8.3 MB MMZ, default VO double-buffering
     * with 8.2 ms guard). Keep 4 buffers only for live direct-to-display streams. */
    (void)reserve_decoder_memory;
    d->num_buffers = (d->rgb565 && g_live) ? OSD_MAX_BUFFERS
                   : 2;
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
    if (d->pool < 0 && d->num_buffers > 3) {
        d->num_buffers = 3;
        config.block_count = 3;
        d->pool = create_pool(&config);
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
    /* Full HD VDEC fragments MMZ. Complete the game display ring with
     * independent blocks when a single contiguous allocation failed. */
    if (xreal_game == GAME_H264 && d->pool >= 0 && d->pool_owned && d->rgb565) {
        config.block_count = 1;
        while (d->num_buffers < OSD_MAX_BUFFERS) {
            int pool = create_pool(&config);
            if (pool < 0) break;
            d->extra_pool[d->extra_count++] = pool;
            ++d->num_buffers;
        }
    }
    if (g_vo_scale) { printf("vo: pool=%d blocks=%d block_bytes=%u\n", d->pool, d->num_buffers, d->frame_bytes); fflush(stdout); }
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
        int extra = i - (d->num_buffers - d->extra_count);
        if (extra >= 0) frame->pool = (uint32_t)d->extra_pool[extra];
        int allocated = allocate(frame);
        if (allocated != 0 && !d->pool_owned) {
            /* The borrowed pool had no free block: give back what we took and use our own.
             * Unmap the cached views first: the next round reuses the slots. */
            for (int j = 0; j < d->allocated; j++) {
                if (d->cached_pixels[j] && d->munmap_cache) d->munmap_cache(d->cached_pixels[j], d->frame_bytes);
                d->cached_pixels[j] = NULL;
                d->free_frame(&d->frames[j]);
            }
            cached_ok = 0;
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
        if (g_vo_scale) { printf("vo: frame %d %ux%u stride=%u\n", i, frame->width, frame->height, frame->plane_stride); fflush(stdout); }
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
            uint32_t img_w = (uint32_t)d->width, img_h = (uint32_t)d->height;
            uint32_t fmt = osd_fmt;
            /* The layer rate must match the panel/content rate: driving a 90 Hz
             * layer with 60 fps frames repeats frames unevenly (11/22 ms) and
             * shows up as judder. Measured scanout on this panel is 121.9 Hz. */
            float fps = 120.0f;
            uint32_t stride = ((img_w * bpp) + 127u) & ~127u;
            uint32_t one = 1;
            /* 0x08/0x0c is the rectangle on the panel, 0x10/0x14 the size of the frames we
             * queue; keeping them apart is what makes the VO stretch the picture. */
            memcpy(attr + 0x08, &disp_w, 4);
            memcpy(attr + 0x0c, &disp_h, 4);
            memcpy(attr + 0x10, &img_w, 4);
            memcpy(attr + 0x14, &img_h, 4);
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
            if (g_vo_scale) { printf("vo: attr rc=%d img=%ux%u disp=%ux%u\n", r_attr, img_w, img_h, disp_w, disp_h); fflush(stdout); }
            /* The video layer position call blocks when the image size differs from the
             * display size; with the scaler the attribute already carries both sizes. */
            const char *skip_pos = getenv("XREAL_VO_SKIP_POS");
            int r_pos = (r_attr == 0 && !(skip_pos && skip_pos[0] == '1')) ? set_layer_pos(layer, pos) : 0;
            int r_en = r_attr == 0 && r_pos == 0 ? enable_layer(layer) : -1;
            int r_chn = r_en == 0 ? set_chn_attr(layer, 0, chn) : -1;
            int r_ech = r_chn == 0 ? enable_chn(layer, 0) : -1;
            if (g_vo_scale) { printf("vo: pos=%d en=%d chn=%d ech=%d\n", r_pos, r_en, r_chn, r_ech); fflush(stdout); }
            if (r_ech == 0) {
                ok = 1;
                high_fps_osd++;
            } else {
                printf("VO90 setup eye %d failed: attr=%d pos=%d en=%d chn=%d ech=%d\n",
                       eye, r_attr, r_pos, r_en, r_chn, r_ech);
            }
        }
        /* With the VO scaler the layer is set up with its own image size and channel attrs;
         * falling back to enable_osd_vo_layer on a half-configured layer wedges the driver
         * (only a reboot clears it), so fail cleanly instead. */
        if (!ok && vo_scale) {
            printf("VO scaler: eye %d channel refused, leaving the layer alone\n", eye);
            return -1;
        }
        if (!ok && enable(eye, 0, 0, d->width, d->height, OLED_FORMAT) != 0) {
            printf("Cannot enable OLED layer %d\n", eye);
            return -1;
        }
    }
    d->pose_period_us = (high_fps_osd == 2 && d->rgb565 && d->num_buffers >= 3 &&
                         cached_ok == d->num_buffers) ? 8333 : 16667;
    printf("OLED overlay ready: %dx%d %s on both eyes (buffers=%d, cached_mmz=%d/%d, pose=%d Hz max)\n",
           d->width, d->height, d->rgb565 ? "RGB565" : "ARGB8888",
           d->num_buffers, cached_ok, d->num_buffers, d->pose_period_us == 8333 ? 120 : 60);
    fflush(stdout);
    return 0;
}

static int show_frame(struct display *d) {
    if (d->planar) {
        if (d->prepared_i420) {
            d->prepared_i420 = 0;
            d->last_i420 = 1;
            return d->finish_i420(NULL, 0);
        }
        d->last_i420 = 0;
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
volatile int xreal_io_abort = 0;   /* see xreal_stream_io.h */
#define PILOT_SV_CTL "/etc/services/pilot/supervise/control"
static int64_t g_lead_us;
int xreal_game;
int xreal_game_hevc;   /* --game-hevc */
/* AirMouse (live only): head motion moves a cursor drawn over the picture; the temple keys
 * tap / go back / scroll at the cursor, sent to the phone as GET <media url>/input/... */
static int g_airmouse;   /* 0 off, 1 always shown, 2 auto: hides after AIRMOUSE_IDLE_US */
#define AIRMOUSE_IDLE_US 7000000LL
static volatile int g_cursor_hidden;
static volatile int64_t g_cursor_activity;
static double g_cursor_x = 5000, g_cursor_y = 5000; /* 0..10000 across the picture */
static int g_cursor_ready;
static double g_draw_x = 5000, g_draw_y = 5000;   /* drawn cursor, eases toward g_cursor_* */
static int64_t g_cursor_at;
static uint32_t g_input_addr; /* network order */
static uint16_t g_input_port; /* network order */
static char g_input_path[192];
static int g_stretch = 0;
static int64_t g_guard_us = 8200;
static int pilot_sv_send(const char *cmd) {
    int fd = open(PILOT_SV_CTL, O_WRONLY | O_NONBLOCK);
    if (fd < 0) return -1;
    ssize_t n = write(fd, cmd, strlen(cmd));
    close(fd);
    return n == (ssize_t)strlen(cmd) ? 0 : -1;
}
static void on_sig(int sig) { (void)sig; g_quit = 1; __atomic_store_n(&xreal_io_abort, 1, __ATOMIC_RELAXED); }
static void on_fatal(int sig) { _exit(128 + sig); }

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
    pid_t found = 0;
    struct dirent *de;
    while ((de = readdir(dir)) != NULL) {
        if (de->d_name[0] < '1' || de->d_name[0] > '9') continue;
        char path[64], buf[128];
        snprintf(path, sizeof(path), "/proc/%.20s/stat", de->d_name);
        int fd = open(path, O_RDONLY);
        if (fd < 0) continue;
        ssize_t n = read(fd, buf, sizeof(buf) - 1);
        close(fd);
        if (n > 0) {
            buf[n] = '\0';
            char *lp = strchr(buf, '(');
            char *rp = strrchr(buf, ')');
            if (lp && rp && rp > lp && (size_t)(rp - lp - 1) == 5 && strncmp(lp + 1, "pilot", 5) == 0) {
                char state = (rp[1] == ' ') ? rp[2] : '\0';
                if (state != 'Z' && state != 'X') {
                    found = (pid_t)strtol(de->d_name, NULL, 10);
                    break;
                }
            }
        }
    }
    closedir(dir);
    return found;
}

static int unload_pilot_for_playback(void) {
    pid_t pid = find_pilot_pid();
    if (pid < 0) return -1;
    if (pid == 0) return 0;
    pid_t original = pid;
    if (pilot_sv_send("d") == 0) {
        for (int i = 0; i < 16; i++) {
            usleep(50000);
            pid = find_pilot_pid();
            if (pid <= 0) break;
        }
        pid = find_pilot_pid();
        if (pid > 0) {
            (void)pilot_sv_send("dk");
            for (int i = 0; i < 20; i++) {
                usleep(50000);
                pid = find_pilot_pid();
                if (pid <= 0) break;
            }
        }
    }
    /* A successful write to runit's FIFO does not prove that Pilot exited. */
    for (int attempt = 0; attempt < 10; attempt++) {
        pid = find_pilot_pid();
        if (pid <= 0) break;
        (void)kill(pid, SIGTERM);
        usleep(50000);
    }
    pid = find_pilot_pid();
    if (pid < 0) {
        puts("Cannot verify that Pilot exited; refusing to start playback");
        fflush(stdout);
        return -1;
    }
    if (pid > 0) {
        (void)kill(pid, SIGKILL);
        for (int attempt = 0; attempt < 40; attempt++) {
            usleep(50000);
            pid = find_pilot_pid();
            if (pid <= 0) break;
        }
    }
    if (pid < 0) {
        puts("Cannot verify that Pilot exited; refusing to start playback");
        fflush(stdout);
        return -1;
    }
    if (pid > 0) {
        printf("Pilot is still running (pid %d); refusing to start playback\n", (int)pid);
        fflush(stdout);
        return -1;
    }
    printf("Unloaded Pilot (was pid %d) for playback\n", (int)original);
    fflush(stdout);
    return 1;
}

static int64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000LL;
}

/* ---- vsync tracking ----------------------------------------------------------------------
 * The OSD layers take a buffer at the panel's next refresh (dc_0 interrupt, ~121.9 Hz). A frame
 * handed over right at that moment lands on this refresh or the next one at random, which turns an
 * even 24/30 fps cadence into 4-5-4-6... A thread reads the interrupt counter, finds its edges and
 * keeps a phase/period model; frames and pose updates are then handed over in the middle of a
 * refresh interval, where timer jitter of up to half a period cannot move them. */
struct vsync_model { int64_t base, period; };   /* a refresh time (us), period in 1/1024 us */
static struct vsync_model g_vs[2];
static int g_vs_idx = -1, g_vs_started;
static int64_t g_present_cost_us = 1500;        /* render start -> buffer sent (EMA) */
static char g_vs_path[64];

static long vs_count(void) {
    int fd = open(g_vs_path, O_RDONLY);
    if (fd < 0) return -1;
    char buf[96];
    ssize_t n = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (n <= 0) return -1;
    buf[n] = 0;
    long sum = 0;
    for (char *s = buf; *s;) {
        char *e;
        long v = strtol(s, &e, 10);
        if (e == s) { s++; continue; }
        sum += v;
        s = e;
    }
    return sum;
}

/* The time of the next counter step, sampled every ~150 us (a late sample is thrown away). */
static int vs_edge(int64_t *at, long *count) {
    long c0 = vs_count();
    if (c0 < 0) return -1;
    int64_t prev = now_us(), limit = prev + 40000;
    for (;;) {
        usleep(150);
        long c = vs_count();
        int64_t t = now_us();
        if (c < 0 || t > limit) return -1;
        if (c != c0 && t - prev <= 500) { *at = (prev + t) / 2; *count = c; return 0; }
        c0 = c;
        prev = t;
    }
}

static void *vsync_thread(void *arg) {
    (void)arg;
    int64_t t0 = 0, base = 0, period = 8203LL * 1024, err_sum = 0;
    long c0 = 0;
    int n = 0, reported = 0;
    while (!g_quit) {
        int64_t t;
        long c;
        if (vs_edge(&t, &c) == 0) {
            if (!t0 || c - c0 < 0) { t0 = t; c0 = c; }
            else if (c - c0 >= 240) {
                int64_t p = (t - t0) * 1024 / (c - c0);
                if (p > 6000 * 1024 && p < 20000 * 1024) period = p;
            }
            if (!base) base = t;
            else {
                int64_t d = (t - base) * 1024;
                int64_t k = d >= 0 ? (d + period / 2) / period : -((-d + period / 2) / period);
                int64_t predicted = base + k * period / 1024;
                int64_t err = t - predicted;
                base = (err > 1500 || err < -1500) ? t : predicted + err / 4;
                err_sum += err < 0 ? -err : err;
                n++;
            }
            int i = (__atomic_load_n(&g_vs_idx, __ATOMIC_ACQUIRE) + 1) & 1;
            g_vs[i].base = base;
            g_vs[i].period = period;
            __atomic_store_n(&g_vs_idx, i, __ATOMIC_RELEASE);
            if (!reported && n >= 4) {
                reported = 1;
                printf("[vsync] panel %.2f Hz, phase error %lld us\n", 1024e6 / (double)period,
                       (long long)(err_sum / n));
                fflush(stdout);
            }
        }
        for (int i = 0; i < 5 && !g_quit; i++) usleep(200000);
    }
    return NULL;
}

static void vsync_start(void) {
    if (g_vs_started) return;
    g_vs_started = 1;
    const char *env = getenv("XREAL_VSYNC");
    if ((env && *env == '0') || access("/usrdata/opt/var/novsync", F_OK) == 0) return;
    FILE *f = fopen("/proc/interrupts", "r");
    if (!f) return;
    char line[256];
    long irq = -1;
    while (fgets(line, sizeof(line), f)) {
        size_t len = strlen(line);
        while (len && (line[len - 1] == '\n' || line[len - 1] == ' ')) line[--len] = 0;
        if (len >= 5 && strcmp(line + len - 5, " dc_0") == 0) { irq = strtol(line, NULL, 10); break; }
    }
    fclose(f);
    if (irq <= 0) { puts("[vsync] no dc_0 interrupt: timer pacing"); return; }
    snprintf(g_vs_path, sizeof(g_vs_path), "/sys/kernel/irq/%ld/per_cpu_count", irq);
    if (vs_count() < 0) { puts("[vsync] counter unreadable: timer pacing"); return; }
    pthread_t thread;
    if (pthread_create(&thread, NULL, vsync_thread, NULL) != 0) return;
}

/* When to start rendering something due at t (frame or pose): its buffer is then sent in the
 * middle of the refresh interval around t (shift within +-half a period, zero on average). */
static int64_t vsync_slot(int64_t t) {
    int i = __atomic_load_n(&g_vs_idx, __ATOMIC_ACQUIRE);
    if (i < 0) return t;
    int64_t base = g_vs[i].base, period = g_vs[i].period;
    int64_t d = (t - base) * 1024 + period / 2;
    int64_t k = d >= 0 ? (d + period / 2) / period : -((-d + period / 2) / period);
    return base + (k * period - period / 2) / 1024 - __atomic_load_n(&g_present_cost_us, __ATOMIC_RELAXED);
}

static int64_t vsync_period_us(void) {
    int i = __atomic_load_n(&g_vs_idx, __ATOMIC_ACQUIRE);
    return i < 0 ? 0 : g_vs[i].period / 1024;
}

static void fill_rect(uint32_t *pixels, int stride_px, int x, int y, int width, int height, uint32_t color) {
    for (int row = y; row < y + height; row++) {
        uint32_t *line = pixels + row * stride_px + x;
        for (int column = 0; column < width; column++) line[column] = color;
    }
}

static void fill_panel(struct display *d, int x, int y, int width, int height, uint8_t shade) {
    if (d->planar) {
        uint8_t luma = shade;   /* the compositor's input is full range */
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

/* Panels are grey: drop the picture's colour underneath them. */
static void clear_chroma(struct display *d, int x, int y, int width, int height) {
    if (!d->planar) return;
    for (int plane = 0; plane < 2; plane++) {
        uint8_t *base = d->planar + OLED_PIXELS + plane * (OLED_PIXELS / 4);
        for (int row = y / 2; row < (y + height + 1) / 2; row++)
            memset(base + row * (OLED_WIDTH / 2) + x / 2, 128, (size_t)(width + 1) / 2);
    }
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

/* ---- AirMouse ---------------------------------------------------------------------- */

static void input_start(void);

static char g_input_host[96];

static void airmouse_setup(const char *url) {
    /* http://HOST[:PORT]/path - an address from the launcher, or a server name (Cloud) */
    unsigned port = 80;
    if (strncmp(url, "http://", 7) != 0) return;
    const char *host = url + 7;
    size_t hl = strcspn(host, ":/");
    if (!hl || hl >= sizeof(g_input_host)) return;
    const char *rest = host + hl;
    if (*rest == ':') {
        port = (unsigned)strtol(rest + 1, (char **)&rest, 10);
        if (!port || port > 65535) return;
    }
    if (*rest != '/' || strlen(rest) >= sizeof(g_input_path) - 32) return;
    memcpy(g_input_host, host, hl);
    g_input_host[hl] = '\0';
    snprintf(g_input_path, sizeof(g_input_path), "%s", rest);
    g_input_port = htons((uint16_t)port);
    struct in_addr numeric;
    if (inet_pton(AF_INET, g_input_host, &numeric) == 1) g_input_addr = numeric.s_addr;
    input_start();   /* resolves a name and probes UDP now, so the first click is not delayed */
}

/* the sender thread: a host name is looked up here, off the render loop */
static int input_resolve(void) {
    if (g_input_addr) return 0;
    struct addrinfo hints, *res = NULL;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(g_input_host, NULL, &hints, &res) != 0 || !res) {
        printf("[airmouse] cannot resolve %s\n", g_input_host);
        fflush(stdout);
        return -1;
    }
    g_input_addr = ((struct sockaddr_in *)res->ai_addr)->sin_addr.s_addr;
    freeaddrinfo(res);
    return 0;
}

/* a TCP connection to the input server that never waits more than ms */
static int input_connect(int ms) {
    int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return -1;
    int one = 1;
    (void)setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    struct timeval tv = {.tv_sec = ms / 1000, .tv_usec = (ms % 1000) * 1000};
    (void)setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    (void)setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    struct sockaddr_in peer = {.sin_family = AF_INET, .sin_port = g_input_port};
    peer.sin_addr.s_addr = g_input_addr;
    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    int rc = connect(fd, (struct sockaddr *)&peer, sizeof(peer));
    if (rc != 0 && errno == EINPROGRESS) {
        struct pollfd w = {.fd = fd, .events = POLLOUT};
        int err = 0;
        socklen_t len = sizeof(err);
        rc = (poll(&w, 1, ms) == 1 && getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len) == 0 && !err) ? 0 : -1;
    }
    fcntl(fd, F_SETFL, flags);
    if (rc != 0) {
        close(fd);
        return -1;
    }
    return fd;
}

static pthread_mutex_t g_input_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_input_wake = PTHREAD_COND_INITIALIZER;
static char g_input_queue[8][48];
static int g_input_head, g_input_count, g_input_started;

/* XREAL Cloud (and any server answering "ping" with "pong" on UDP at the video port) takes
 * input as datagrams: no connection per event and no waiting for a reply, so a burst of
 * scrolls is not queued behind round trips. The phone app has no UDP listener -> HTTP. */
static int input_udp_open(void) {
    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return -1;
    struct sockaddr_in peer = {.sin_family = AF_INET, .sin_port = g_input_port};
    peer.sin_addr.s_addr = g_input_addr;
    if (connect(fd, (struct sockaddr *)&peer, sizeof(peer)) == 0) {
        for (int attempt = 0; attempt < 3; attempt++) {
            if (send(fd, "ping", 4, 0) != 4) break;
            struct pollfd wait = {.fd = fd, .events = POLLIN};
            if (poll(&wait, 1, 300) <= 0) continue;
            char reply[16];
            ssize_t n = recv(fd, reply, sizeof(reply), 0);
            if (n >= 4 && memcmp(reply, "pong", 4) == 0) return fd;
            if (n < 0) break;   /* ICMP port unreachable: nobody listens on UDP */
        }
    }
    close(fd);
    return -1;
}

static void *input_sender(void *unused) {
    (void)unused;
    while (input_resolve() != 0 && !g_quit) sleep(2);
    int udp = input_udp_open();
    printf("[airmouse] input over %s\n", udp >= 0 ? "UDP" : "HTTP");
    fflush(stdout);
    for (;;) {
        char what[48];
        pthread_mutex_lock(&g_input_lock);
        while (!g_input_count) pthread_cond_wait(&g_input_wake, &g_input_lock);
        memcpy(what, g_input_queue[g_input_head], sizeof(what));
        g_input_head = (g_input_head + 1) % 8;
        g_input_count--;
        pthread_mutex_unlock(&g_input_lock);

        if (udp >= 0) {
            /* "<stream path> <command>": the path carries the server password, if any */
            char datagram[256];
            int n = snprintf(datagram, sizeof(datagram), "%s %s", g_input_path, what);
            if (n > 0 && n < (int)sizeof(datagram)) (void)send(udp, datagram, (size_t)n, 0);
            continue;
        }
        /* bounded: a stalled phone must not hold every later click */
        int fd = input_connect(1500);
        if (fd < 0) {
            printf("[airmouse] input server not answering (%s)\n", what);
            fflush(stdout);
            continue;
        }
        {
            char request[288];
            int n = snprintf(request, sizeof(request), "GET %s/input/%s HTTP/1.1\r\nHost: phone\r\n\r\n",
                             g_input_path, what);
            if (n > 0 && write(fd, request, (size_t)n) == n) {
                char reply[128];
                (void)read(fd, reply, sizeof(reply)); /* wait for the phone, then close */
            }
        }
        close(fd);
    }
    return NULL;
}

static void input_start(void) {
    pthread_mutex_lock(&g_input_lock);
    if (!g_input_started) {
        pthread_t thread;
        g_input_started = pthread_create(&thread, NULL, input_sender, NULL) == 0;
    }
    pthread_mutex_unlock(&g_input_lock);
}

/* Queue one input event for the phone ("tap/X/Y", "back", "scroll/X/Y/D"); never blocks. */
static void airmouse_send(const char *what) {
    if (!g_input_port) return;
    pthread_mutex_lock(&g_input_lock);
    if (!g_input_started) {
        pthread_t thread;
        g_input_started = pthread_create(&thread, NULL, input_sender, NULL) == 0;
    }
    if (g_input_started && g_input_count < 8) {
        snprintf(g_input_queue[(g_input_head + g_input_count) % 8], 48, "%s", what);
        g_input_count++;
        pthread_cond_broadcast(&g_input_wake);
    } else if (g_input_started && !strncmp(what, "scroll", 6)) {
        /* full queue: a newer scroll replaces the last queued one instead of being lost */
        char *last = g_input_queue[(g_input_head + g_input_count - 1) % 8];
        if (!strncmp(last, "scroll", 6)) snprintf(last, 48, "%s", what);
    }
    pthread_mutex_unlock(&g_input_lock);
    printf("[airmouse] %s\n", what);
    fflush(stdout);
}

static void airmouse_at(const char *action, const char *extra) {
    char what[48];
    snprintf(what, sizeof(what), "%s/%d/%d%s", action, (int)g_cursor_x, (int)g_cursor_y, extra);
    airmouse_send(what);
}

/* Head motion -> cursor. Returns 1 when the cursor moved by at least one pixel.
 * Uses the helper's smoothed rates, not angle differences: per-frame angle noise random-walked
 * the cursor. A slow EMA tracks the residual gyro bias while the head is nearly still (the
 * cursor kept sliding left), and rates under 1.5 deg/s after that are ignored. */
static double g_bias_yaw, g_bias_pitch;

static int airmouse_update(void) {
    if (!g_airmouse || !g_imu) return 0;
    if (g_cursor_hidden) {
        g_cursor_at = 0;   /* frozen while hidden (a game moves the head a lot) */
        return 0;
    }
    double yaw_rate = 0, pitch_rate = 0;
    xreal_imu_get_rates(g_imu, &yaw_rate, &pitch_rate);
    int64_t now = now_us();
    double dt = g_cursor_at ? (now - g_cursor_at) / 1e6 : 0;
    g_cursor_at = now;
    if (!g_cursor_ready) {
        g_cursor_ready = 1;
        return 1;
    }
    if (dt <= 0 || dt > 0.25) return 0;
    double ry = yaw_rate - g_bias_yaw, rp = pitch_rate - g_bias_pitch;
    double k = dt / 2.0;   /* ~2 s time constant */
    if (k > 1) k = 1;
    if (ry < 4 && ry > -4) g_bias_yaw += ry * k;
    if (rp < 4 && rp > -4) g_bias_pitch += rp * k;
    /* Soft dead zone: subtract it instead of cutting at it, so starting a move has no jump. */
    ry = ry > 1.5 ? ry - 1.5 : ry < -1.5 ? ry + 1.5 : 0;
    rp = rp > 1.5 ? rp - 1.5 : rp < -1.5 ? rp + 1.5 : 0;
    /* Mouse-like acceleration: 60 % speed for slow, precise moves, full speed from 30 deg/s. */
    double speed = sqrt(ry * ry + rp * rp);
    double gain = 0.6 + 0.4 * (speed > 30 ? 1.0 : speed / 30.0);
    /* ~40 px per degree on the 1920x1080 picture at full gain. */
    g_cursor_x -= ry * gain * dt * 40.0 * 10000.0 / 1920.0;
    g_cursor_y += rp * gain * dt * 40.0 * 10000.0 / 1080.0;
    if (g_cursor_x < 0) g_cursor_x = 0;
    if (g_cursor_x > 10000) g_cursor_x = 10000;
    if (g_cursor_y < 0) g_cursor_y = 0;
    if (g_cursor_y > 10000) g_cursor_y = 10000;
    /* The drawn cursor eases toward the target (~50 ms): smooths sensor jitter without a
     * visible lag. Clicks use the target. */
    double old_x = g_draw_x, old_y = g_draw_y;
    double ease = 1.0 - exp(-dt / 0.05);
    g_draw_x += (g_cursor_x - g_draw_x) * ease;
    g_draw_y += (g_cursor_y - g_draw_y) * ease;
    int moved = (int)(old_x * 0.192) != (int)(g_draw_x * 0.192) || (int)(old_y * 0.108) != (int)(g_draw_y * 0.108);
    /* Idle = no keys and no real move: the head always trembles a little, so only a move of
     * ~80 px (about 2 degrees) away from where the last activity was resets the timer. */
    static double anchor_x = -1, anchor_y = -1;
    double away_x = (g_cursor_x - anchor_x) * 0.192, away_y = (g_cursor_y - anchor_y) * 0.108;
    if (!g_cursor_activity || anchor_x < 0 || away_x * away_x + away_y * away_y > 80.0 * 80.0) {
        g_cursor_activity = now;
        anchor_x = g_cursor_x;
        anchor_y = g_cursor_y;
    }
    if (g_airmouse == 2 && now - g_cursor_activity > AIRMOUSE_IDLE_US) {
        g_cursor_hidden = 1;   /* centre key brings it back */
        puts("[airmouse] cursor hidden (idle)");
        fflush(stdout);
        return 1;              /* redraw without it */
    }
    return moved;
}

/* Arrow cursor, white with a dark edge, tip at the cursor position inside the picture. */
static void draw_cursor(struct display *d, int left, int top, int width, int height) {
    int tip_x = left + (int)(g_draw_x * width / 10000.0);
    int tip_y = top + (int)(g_draw_y * height / 10000.0);
    for (int row = 0; row < 30; row++) {
        int span = row < 22 ? row * 2 / 3 + 1 : (30 - row);
        int y = tip_y + row;
        if (y < 0 || y >= d->height) continue;
        int x0 = tip_x - 1, w0 = span + 3;
        if (x0 < 0) { w0 += x0; x0 = 0; }
        if (x0 + w0 > d->width) w0 = d->width - x0;
        if (w0 > 0) fill_panel(d, x0, y, w0, 1, 10);
        int x1 = tip_x, w1 = span;
        if (x1 + w1 > d->width) w1 = d->width - x1;
        if (row > 0 && row < 29 && x1 >= 0 && w1 > 0) fill_panel(d, x1, y, w1, 1, 250);
    }
}

static void draw_progress(struct display *d, const char *title, int64_t position, int64_t duration) {
    if (d->prepared_i420 || d->last_i420) {
        if (d->finish_i420(d->planar, PLANAR_BYTES)) return;
        d->prepared_i420 = d->last_i420 = 0;
    }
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

enum { MENU_ITEMS = 11, MENU_ITEMS_INTRO = 12 };

struct btn_state {
    int fd;
    int rc_fd;
    int rc_init;
    int paused;
    int seek_delta; /* seconds */
    int64_t seek_last_tap_us;
    int seek_streak;
    int seek_streak_dir;
    int64_t seek_streak_us;
    int hold_seek_dir;           /* paused: +/- held -> repeating seek, growing step */
    int64_t hold_seek_start_us, hold_seek_next_us;
    int stream_control;
    int64_t seek_absolute_us; /* -1 when idle */
    int seek_notice;
    int64_t mode_down_us;
    int64_t alt_down_us;
    int mode_taps;
    int64_t mode_tap_deadline;
    int alt_taps;
    int64_t alt_tap_deadline;
    int menu_open;
    int64_t menu_activity_us;   /* last key press while the menu was open */
    int menu_cursor;
    int menu_intro;   /* layout fixed while the menu is open: SKIP INTRO row present */
    int64_t intro_start_ms;
    int64_t intro_end_ms;
    int64_t position_ms;
    int menu_edit_vol;
    int vol_changed;
    int ui_dirty;
    int resize_dirty;
    int64_t hud_until;
    char hud_text[32];
    int mode_chord;   /* +/- pressed while X is held: that X press is a modifier, not a tap */
};

static int intro_button_available(const struct btn_state *b) {
    int64_t pos = __atomic_load_n(&b->position_ms, __ATOMIC_RELAXED);
    return b->intro_start_ms >= 0 && b->intro_end_ms > b->intro_start_ms && pos < b->intro_end_ms;
}

static int menu_item_count(const struct btn_state *b) {
    /* While the menu is open its rows must not shift: if the intro ends under an open
     * menu, the SKIP INTRO row (index 10) would otherwise turn into EXIT PLAYER. */
    int intro = b->menu_open ? b->menu_intro : intro_button_available(b);
    return MENU_ITEMS + (intro ? 1 : 0);
}

static int step_seek_value(int cur, int dir) {
    static const int steps[] = {5, 10, 15, 30, 60, 600, 1200};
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
    clear_chroma(d, x - 3, y - 3, w + 6, h + 6);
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
    int count = menu_item_count(b);
    int w = 860, h = count == MENU_ITEMS_INTRO ? 744 : 692;
    int x = (d->width - w) / 2, y = (d->height - h) / 2;
    clear_chroma(d, x - 4, y - 4, w + 8, h + 8);
    fill_panel(d, x - 4, y - 4, w + 8, h + 8, 200);
    fill_panel(d, x, y, w, h, 22);
    draw_text(d, x + 36, y + 22, "XREAL MENU (2x X/ALT=CLOSE)", 30);
    fill_panel(d, x + 24, y + 58, w - 48, 3, 120);

    char lines[MENU_ITEMS_INTRO][40];
    snprintf(lines[0], sizeof(lines[0]), "DISTANCE: %.2f m", cfg->distance_cm / 100.0);
    snprintf(lines[1], sizeof(lines[1]), "RECENTER SCREEN");
    snprintf(lines[2], sizeof(lines[2]), "KEYS: %s", cfg->updown_mode ? "VOLUME" : "SEEK");
    snprintf(lines[3], sizeof(lines[3]), "VOLUME: %3d%%", cfg->volume);
    if (xreal_game == GAME_H264 && getenv("XREAL_STEAM_MENU"))
        snprintf(lines[4], sizeof(lines[4]), "SWITCH HOST / RE-PAIR");
    else if (g_live) snprintf(lines[4], sizeof(lines[4]), "AIRMOUSE: %s",
                         g_airmouse == 2 ? "AUTO-HIDE" : g_airmouse ? "ON" : "OFF");
    else if (cfg->seek_step >= 60) snprintf(lines[4], sizeof(lines[4]), "SEEK STEP: %d min", cfg->seek_step / 60);
    else snprintf(lines[4], sizeof(lines[4]), "SEEK STEP: %ds", cfg->seek_step);
    snprintf(lines[5], sizeof(lines[5]), "ASPECT: %s", cfg->stretch ? "STRETCH" : "FIT");
    snprintf(lines[6], sizeof(lines[6]), "AUDIO BOOST: +%d dB", cfg->audio_boost * 3);
    snprintf(lines[7], sizeof(lines[7]), "AUDIO DELAY: %+d ms",
             xreal_audio_on_phone() ? cfg->phone_delay_ms : cfg->audio_delay_ms);
    snprintf(lines[8], sizeof(lines[8]), "AUDIO MODE: %s", g_no_audio ? "N/A" : audio_mode_name(cfg->audio_mode));
    snprintf(lines[9], sizeof(lines[9]), "SOUND TO: %s", access(XR_PHONE_FLAG, F_OK) == 0 ? "PHONE" : "GLASSES");
    if (count == MENU_ITEMS_INTRO) {
        /* The native player's bitmap font is ASCII only. */
        snprintf(lines[10], sizeof(lines[10]), "SKIP INTRO");
        snprintf(lines[11], sizeof(lines[11]), "EXIT PLAYER");
    } else snprintf(lines[10], sizeof(lines[10]), "EXIT PLAYER");

    int row_y = y + 76;
    for (int i = 0; i < count; i++) {
        int row_h = (i == 3) ? 74 : 46;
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

        if (i == 3) {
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

static void airmouse_show(struct btn_state *b) {
    g_cursor_hidden = 0;
    g_cursor_activity = now_us();
    g_cursor_ready = 0;
    b->ui_dirty = 1;
}

static void airmouse_center(struct btn_state *b) {
    g_cursor_hidden = 0;
    g_cursor_activity = now_us();
    g_cursor_x = g_cursor_y = 5000;
    g_draw_x = g_draw_y = 5000;
    g_cursor_ready = 0;
    snprintf(b->hud_text, sizeof(b->hud_text), "CURSOR CENTRED");
    b->hud_until = now_us() + 1000000LL;
    b->ui_dirty = 1;
    puts("[airmouse] cursor centred");
    fflush(stdout);
}

static void toggle_pause(struct btn_state *b) {
    /* A mirrored app has no pause: stopping the reads would back the phone's stream up. */
    if (g_live) return;
    b->paused = !b->paused;
    printf("[btn] %s\n", b->paused ? "PAUSED" : "RESUMED");
    fflush(stdout);
}

#define MENU_IDLE_US 5000000LL

static void toggle_menu(struct btn_state *b, const char *button) {
    b->menu_open = !b->menu_open;
    if (b->menu_open) {
        b->menu_intro = intro_button_available(b);
        b->menu_cursor = (xreal_game == GAME_H264 && getenv("XREAL_STEAM_MENU")) ? 4 :
                         (b->menu_intro ? 10 : 0);
    }
    b->menu_activity_us = now_us();
    b->menu_edit_vol = 0;
    b->ui_dirty = 1;
    printf("[menu] %s (%s)\n", b->menu_open ? "OPEN" : "CLOSE", button);
    fflush(stdout);
}

static void handle_single_mode_tap(struct btn_state *b) {
    int count = menu_item_count(b);
    if (b->menu_cursor == 4 && xreal_game == GAME_H264 && getenv("XREAL_STEAM_MENU")) {
        pid_t parent = getppid();
        if (parent > 1) kill(parent, SIGUSR1);
        g_quit = 1;
    } else if (count == MENU_ITEMS_INTRO && b->menu_cursor == 10) {
        /* The intro may have ended while the menu was open: then just close the menu
         * instead of seeking back to its end. */
        if (intro_button_available(b)) {
            b->seek_absolute_us = b->intro_end_ms * 1000;
            b->seek_delta = 0;
            b->seek_notice = 2;
        }
        b->menu_open = 0;
        b->menu_edit_vol = 0;
    } else if (b->menu_cursor == 1) {
        xreal_imu_recenter(g_imu);
        g_audio_pose_reset = 1;
        int rfd = open("/tmp/pose_recenter", O_WRONLY | O_CREAT, 0644);
        if (rfd >= 0) close(rfd);
        b->menu_open = 0;
        b->menu_edit_vol = 0;
        snprintf(b->hud_text, sizeof(b->hud_text), "RECENTERED");
        b->hud_until = now_us() + 1200000LL;
        puts("[menu] RECENTERED");
    } else if (b->menu_cursor == count - 1) {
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

struct rc_udp_pkt {
    uint32_t magic;
    uint16_t code;
    uint16_t value;
};

static int rc_udp_open_player(void) {
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) return -1;
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    fcntl(s, F_SETFL, O_NONBLOCK);
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_port = htons(8770);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(s, (struct sockaddr *)&a, sizeof(a)) != 0) {
        close(s);
        return -1;
    }
    return s;
}

static int next_btn_event(struct btn_state *b, struct input_event_64 *ev) {
    if (b->fd >= 0 && read(b->fd, ev, sizeof(*ev)) == (ssize_t)sizeof(*ev)) return 1;
    if (!b->rc_init) {
        b->rc_init = 1;
        b->rc_fd = rc_udp_open_player();
    }
    struct rc_udp_pkt pkt;
    while (b->rc_fd >= 0 && recv(b->rc_fd, &pkt, sizeof(pkt), 0) == (ssize_t)sizeof(pkt)) {
        if (ntohl(pkt.magic) != 0x58524331u) continue;
        uint16_t code = ntohs(pkt.code);
        uint16_t val = ntohs(pkt.value);
        if (code == 0xFF10 && val >= 1 && val <= 1200) {
            g_cfg.seek_step = (int)val;
            if (val >= 60 && val % 60 == 0)
                snprintf(b->hud_text, sizeof(b->hud_text), "STEP %dm", (int)(val / 60));
            else if (val >= 60)
                snprintf(b->hud_text, sizeof(b->hud_text), "STEP %dm%ds", (int)(val / 60), (int)(val % 60));
            else
                snprintf(b->hud_text, sizeof(b->hud_text), "STEP %ds", (int)val);
            b->hud_until = now_us() + 1800000LL;
            b->ui_dirty = 1;
            continue;
        }
        memset(ev, 0, sizeof(*ev));
        ev->type = EV_KEY;
        ev->code = code;
        ev->value = (int32_t)val;
        return 1;
    }
    return 0;
}

static void format_seek_hud(char *buf, size_t cap, int delta) {
    int a = delta < 0 ? -delta : delta;
    const char *sign = delta < 0 ? "-" : "+";
    if (a >= 60) {
        int m = a / 60, s = a % 60;
        if (s == 0) snprintf(buf, cap, "SEEK %s%dm", sign, m);
        else snprintf(buf, cap, "SEEK %s%dm%ds", sign, m, s);
    } else {
        snprintf(buf, cap, "SEEK %s%ds", sign, a);
    }
}

static void queue_accelerated_seek(struct btn_state *b, int dir, int base_step, int64_t now) {
    if (b->seek_streak_dir == dir && now - b->seek_streak_us < 1500000LL) {
        b->seek_streak++;
    } else {
        b->seek_streak = 1;
        b->seek_streak_dir = dir;
    }
    b->seek_streak_us = now;

    int step = base_step;
    if (b->seek_streak == 2 && step < 30) step = 30;
    else if (b->seek_streak == 3 && step < 60) step = 60;
    else if (b->seek_streak == 4 && step < 120) step = 120;
    else if (b->seek_streak == 5 && step < 180) step = 180;
    else if (b->seek_streak >= 6 && step < 300) step = 300;

    b->seek_delta += dir * step;
    b->seek_last_tap_us = now;
    format_seek_hud(b->hud_text, sizeof(b->hud_text), b->seek_delta);
    b->hud_until = now + 1500000LL;
    b->ui_dirty = 1;
    printf("[btn] seek %+ds (streak=%d, total %+ds)\n", dir * step, b->seek_streak, b->seek_delta);
    fflush(stdout);
}

/* Paused scrubbing: one step per press, and while the key is held the step grows with
 * the hold time (10 s -> 30 s -> 1 min -> 2 min -> 5 min), repeating every 400 ms. */
static void hold_seek_step(struct btn_state *b, int64_t now) {
    int64_t held = now - b->hold_seek_start_us;
    int step = held < 1000000LL ? 10 : held < 2500000LL ? 30 : held < 4000000LL ? 60 :
               held < 6000000LL ? 120 : 300;
    b->seek_delta += b->hold_seek_dir * step;
    b->seek_last_tap_us = now;
    b->hold_seek_next_us = now + 400000LL;
    format_seek_hud(b->hud_text, sizeof(b->hud_text), b->seek_delta);
    b->hud_until = now + 1500000LL;
    b->ui_dirty = 1;
    printf("[btn] paused seek %+ds (held %lld ms, total %+ds)\n", b->hold_seek_dir * step,
           (long long)(held / 1000), b->seek_delta);
    fflush(stdout);
}

static void poll_buttons(struct btn_state *b) {
    struct stream_command command;
    while (b->stream_control >= 0 &&
           read(b->stream_control, &command, sizeof(command)) == (ssize_t)sizeof(command)) {
        switch (command.operation) {
        case STREAM_PAUSE: if (!g_live) b->paused = 1; break;
        case STREAM_RESUME: b->paused = 0; break;
        case STREAM_SEEK:
            if (!g_live && command.value >= 0 && command.value <= INT64_MAX / 1000) {
                b->seek_absolute_us = command.value * 1000;
                b->seek_delta = 0;
                b->seek_notice = command.reserved;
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
    /* The menu closes itself after 5 s without a key press (an edited value is kept). */
    if (b->menu_open && b->menu_activity_us && now_us() - b->menu_activity_us > MENU_IDLE_US) {
        if (b->menu_edit_vol) save_config();
        b->menu_open = 0;
        b->menu_edit_vol = 0;
        b->ui_dirty = 1;
        puts("[menu] CLOSE (idle 5 s)");
        fflush(stdout);
    }
    if (b->fd < 0 && b->rc_fd < 0 && b->rc_init) return;
    int64_t now = now_us();
    struct input_event_64 ev;
    while (next_btn_event(b, &ev)) {
        if (ev.type != EV_KEY) continue;
        now = now_us();
        if (b->menu_open) b->menu_activity_us = now;
        if ((ev.code == KEY_UP_CODE || ev.code == KEY_DOWN_CODE) && ev.value == 0) b->hold_seek_dir = 0;
        if (ev.code == KEY_MODE_CODE) {
            if (ev.value == 1) {
                b->mode_down_us = now;
                b->mode_chord = 0;
            } else if (ev.value == 0 && b->mode_down_us > 0) {
                int64_t held = now - b->mode_down_us;
                b->mode_down_us = 0;
                if (b->mode_chord) {
                    /* X was held for X + +/- seeking: no tap, no quit */
                    b->mode_chord = 0;
                } else if (g_airmouse && !b->menu_open && held >= 500000LL) {
                    /* AirMouse: hold the centre key to bring the cursor back. Quitting is
                     * ALT-hold only, so a slow click can never end the stream. */
                    b->mode_taps = 0;
                    airmouse_center(b);
                } else if (held >= 1200000LL && !g_airmouse) {
                    b->mode_taps = 0;
                    g_quit = 1;
                } else {
                    b->mode_taps++;
                    b->mode_tap_deadline = now + 380000LL;
                    if (b->mode_taps >= 3) {
                        b->mode_taps = 0;
                        b->mode_tap_deadline = 0;
                        if (!b->menu_open && g_airmouse) {
                            /* triple tap: hide / show the cursor (hold centres it) */
                            if (g_cursor_hidden) {
                                airmouse_show(b);
                            } else {
                                g_cursor_hidden = 1;
                                b->ui_dirty = 1;
                            }
                            snprintf(b->hud_text, sizeof(b->hud_text), g_cursor_hidden ? "CURSOR HIDDEN" : "CURSOR SHOWN");
                            b->hud_until = now + 1000000LL;
                            printf("[airmouse] cursor %s (triple tap)\n", g_cursor_hidden ? "hidden" : "shown");
                            fflush(stdout);
                        } else if (!b->menu_open) {
                            xreal_imu_recenter(g_imu);
                            g_audio_pose_reset = 1;
                            snprintf(b->hud_text, sizeof(b->hud_text), "RECENTERED");
                            b->hud_until = now + 1200000LL;
                            b->ui_dirty = 1;
                            puts("[btn] triple-tap recenter");
                            fflush(stdout);
                        }
                    }
                }
            }
        } else if ((ev.code == 0xFF03 || ev.code == 0xFF04) && (ev.value == 1 || ev.value == 2)) {
            /* Remote Left/Right: seek by configured seek_step (with hold/tap acceleration) */
            if (!b->menu_open && !g_live) {
                queue_accelerated_seek(b, ev.code == 0xFF03 ? 1 : -1, g_cfg.seek_step, now);
            }
        } else if ((ev.code == 0xFF05 || ev.code == 0xFF06) && (ev.value == 1 || ev.value == 2)) {
            /* Remote D-pad Up/Down: +/- 1 min seek in player (or navigate when menu is open) */
            int up = (ev.code == 0xFF05);
            if (b->menu_open) {
                if (ev.value == 1) {
                    int count = menu_item_count(b);
                    b->menu_cursor = (b->menu_cursor + (up ? count - 1 : 1)) % count;
                    b->ui_dirty = 1;
                }
            } else if (!g_live) {
                queue_accelerated_seek(b, up ? 1 : -1, 60, now);
            }
        } else if ((ev.code == KEY_UP_CODE || ev.code == KEY_DOWN_CODE) && ev.value == 1) {
            int up = (ev.code == KEY_UP_CODE);
            if (!b->menu_open && b->mode_down_us > 0 && !g_live) {
                /* X held + "+"/"-": seek, whatever KEYS says the buttons do alone */
                b->mode_chord = 1;
                queue_accelerated_seek(b, up ? 1 : -1, g_cfg.seek_step, now);
            } else if (b->menu_open) {
                if (b->menu_edit_vol) {
                    if (b->menu_cursor == 0) {
                        /* 2.00 m = full screen; every +0.10 m moves the virtual TV farther back. */
                        g_cfg.distance_cm += up ? 10 : -10;
                        if (g_cfg.distance_cm < 200) g_cfg.distance_cm = 200;
                        if (g_cfg.distance_cm > 600) g_cfg.distance_cm = 600;
                        b->ui_dirty = 1;
                        b->resize_dirty = 1;
                    } else if (b->menu_cursor == 2) {
                        g_cfg.updown_mode = !g_cfg.updown_mode;
                    } else if (b->menu_cursor == 3) {
                        g_cfg.volume += up ? 5 : -5;
                        if (g_cfg.volume < 0) g_cfg.volume = 0;
                        if (g_cfg.volume > 100) g_cfg.volume = 100;
                        b->vol_changed = 1;
                    } else if (b->menu_cursor == 4 && g_live) {
                        g_airmouse = (g_airmouse + 2) % 3;   /* AUTO -> ON -> OFF -> AUTO */
                        g_cursor_hidden = 0;
                        g_cursor_activity = 0;
                        g_cursor_ready = 0;
                        xreal_imu_keep_tracking(g_imu, g_airmouse != 0 || g_cfg.audio_mode == AUDIO_HEAD);
                    } else if (b->menu_cursor == 4) {
                        g_cfg.seek_step = step_seek_value(g_cfg.seek_step, up ? 1 : -1);
                    } else if (b->menu_cursor == 5) {
                        g_stretch = !g_stretch;
                        g_cfg.stretch = g_stretch;
                    } else if (b->menu_cursor == 6) {
                        g_cfg.audio_boost = (g_cfg.audio_boost + (up ? 1 : 4)) % 5;
                        b->vol_changed = 1;
                    } else if (b->menu_cursor == 7) {
                        int *delay = xreal_audio_on_phone() ? &g_cfg.phone_delay_ms : &g_cfg.audio_delay_ms;
                        *delay += up ? 50 : -50;
                        if (*delay < -1000) *delay = -1000;
                        if (*delay > 1000) *delay = 1000;
                        xreal_audio_set_delay_ms(g_cfg.audio_delay_ms);
                        b->vol_changed = 1;   /* sends it to the audio worker */
                        printf("[menu] audio delay %+d ms\n", *delay);
                    } else if (b->menu_cursor == 8 && !g_no_audio) {
                        g_cfg.audio_mode = (g_cfg.audio_mode + (up ? 1 : 3)) % 4;
                        g_audio_pose_reset = 1;
                        b->vol_changed = 1;
                    }
                    else if (b->menu_cursor == 9) {
                        /* one switch for the player, games and the Settings menu */
                        if (access(XR_PHONE_FLAG, F_OK) == 0) unlink(XR_PHONE_FLAG);
                        else {
                            int ffd = open(XR_PHONE_FLAG, O_CREAT | O_WRONLY, 0644);
                            if (ffd >= 0) close(ffd);
                        }
                    }
                    save_config();
                    b->ui_dirty = 1;
                } else {
                    int count = menu_item_count(b);
                    b->menu_cursor = (b->menu_cursor + (up ? count - 1 : 1)) % count;
                    b->ui_dirty = 1;
                }
            } else if (g_airmouse) {
                airmouse_at("scroll", up ? "/1" : "/-1");
            } else if (g_cfg.updown_mode == 1 && !(b->paused && !g_live)) {
                /* "+"/"-" = volume while playing; while paused they seek (rewind / fast-forward) */
                g_cfg.volume += up ? 5 : -5;
                if (g_cfg.volume < 0) g_cfg.volume = 0;
                if (g_cfg.volume > 100) g_cfg.volume = 100;
                b->vol_changed = 1;
                b->hud_text[0] = '\0';
                b->hud_until = now + 2500000LL;
                save_config();
                printf("[btn] volume %d%%\n", g_cfg.volume);
                fflush(stdout);
            } else if (!g_live && b->paused) {
                b->hold_seek_dir = up ? 1 : -1;
                b->hold_seek_start_us = now;
                hold_seek_step(b, now);
            } else if (!g_live) {
                queue_accelerated_seek(b, up ? 1 : -1, g_cfg.seek_step, now);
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
        /* No 6x X reboot here: a third tap is handled on release, so the count never
         * passes 3. The launcher reboots the glasses on a 3 s X hold instead. */
        if (taps == 1) {
            if (b->menu_open) handle_single_mode_tap(b);
            else if (g_airmouse && g_cursor_hidden) airmouse_show(b);   /* show, do not click */
            else if (g_airmouse) {
                g_cursor_activity = now_us();
                airmouse_at("tap", "");
            }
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
            if (g_airmouse && !b->menu_open) airmouse_send("back");
            else toggle_pause(b);
        } else if (taps == 2) {
            toggle_menu(b, "ALT");
        } else if (taps == 3 && !g_live) {
            /* Give the standalone watcher a chance to see a continued five-tap gesture. */
            puts("[btn] alt triple-click quit");
            fflush(stdout);
            g_quit = 1;
        }
    }
    if (b->hold_seek_dir) {
        if (!b->paused || b->menu_open || g_live || now - b->hold_seek_start_us > 20000000LL) b->hold_seek_dir = 0;
        else if (now >= b->hold_seek_next_us) hold_seek_step(b, now);
    }
    /* With AirMouse a long X hold recentres the cursor on release; quitting is ALT-hold only. */
    if ((b->mode_down_us > 0 && !b->mode_chord && !g_airmouse && (now - b->mode_down_us) >= 1200000LL) ||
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
    int buffer;   /* live direct mode: the display buffer this picture was converted into, else -1 */
};

/* Live direct mode: convert straight into the display buffer (no 4 MB compose copy, which
 * cost ~14 ms per 1080p frame). The cursor keeps the pixels it covers per buffer. */
static int g_direct;
enum { CURSOR_PATCH = 32 };
static struct {
    uint16_t pixels[CURSOR_PATCH * CURSOR_PATCH];
    int x, y, valid;
} g_patch[OSD_MAX_BUFFERS];
static int g_direct_rect[OSD_MAX_BUFFERS][4];
static int g_direct_dirty[OSD_MAX_BUFFERS];

static void save_cursor_patch(struct display *d, const struct video_image *image) {
    int b = d->current;
    int x = image->x + (int)(g_draw_x * image->width / 10000.0) - 2;
    int y = image->y + (int)(g_draw_y * image->height / 10000.0);
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x > d->width - CURSOR_PATCH) x = d->width - CURSOR_PATCH;
    if (y > d->height - CURSOR_PATCH) y = d->height - CURSOR_PATCH;
    const uint16_t *px = (const uint16_t *)display_pixels(d);
    for (int r = 0; r < CURSOR_PATCH; r++)
        memcpy(g_patch[b].pixels + r * CURSOR_PATCH, px + (size_t)(y + r) * d->width + x, CURSOR_PATCH * 2);
    g_patch[b].x = x;
    g_patch[b].y = y;
    g_patch[b].valid = 1;
}

static void restore_cursor_patch(struct display *d) {
    int b = d->current;
    uint16_t *px = (uint16_t *)display_pixels(d);
    for (int r = 0; r < CURSOR_PATCH; r++)
        memcpy(px + (size_t)(g_patch[b].y + r) * d->width + g_patch[b].x, g_patch[b].pixels + r * CURSOR_PATCH,
               CURSOR_PATCH * 2);
    g_patch[b].valid = 0;
}


struct sw_decode {
    pthread_t thread;
    pthread_mutex_t lock;
    pthread_cond_t wake;
    int started, stop, ready, eof, failed;
    AVFrame *frame;      /* the frame being decoded while the main loop works on the last one */
};

struct video {
    struct sw_decode sw;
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
    int decoded, draining, damaged, input_failed;
    int64_t origin_us;
    int prefetched; /* result of a decode_video() call made before the display was opened */
    int audio_stream_index;
    struct xreal_audio_worker *audio_sink;
};

static void forward_audio_packet(void *opaque, int64_t pts, const uint8_t *data, int size) {
    xreal_audio_feed_packet((struct xreal_audio_worker *)opaque, pts, data, size);
}
static int ten_bit_video(const AVCodecParameters *params) {
    return params->format == AV_PIX_FMT_YUV420P10 || params->format == AV_PIX_FMT_YUV422P10 ||
        params->format == AV_PIX_FMT_YUV420P12 ||
        (params->codec_id == AV_CODEC_ID_HEVC && params->profile == FF_PROFILE_HEVC_MAIN_10);
}

static void ask_decoder_size(int film_w, int film_h, int *w, int *h);
static int depth3d_enabled(void);
static int game_dp_mode(int pause);
static int ensure_decoder_memory(int width, int height);
static int g_dp_paused;   /* DP switched off for the decoder's memory: back on at the end */

/* Opens the film and finds its video stream; its index or -1. */
static int probe_video(struct video *v, const char *path) {
    for (int wide = 0;; wide = 1) {
        int result = xreal_open_media(&v->format, path, 0, wide);
        if (result < 0) {
            if (!g_quit) printf("Opening video input failed (%d)\n", result);
            return -1;
        }
        result = avformat_find_stream_info(v->format, NULL);
        if (result < 0) {
            if (!g_quit) printf("Reading video stream information failed (%d)\n", result);
            return -1;
        }
        int index = av_find_best_stream(v->format, AVMEDIA_TYPE_VIDEO, -1, -1, NULL, 0);
        if (index < 0) return -1;
        /* One second is too short for some HLS films (1168x656 at 1 Mbit/s with B-frames): no
         * picture size, so no hardware decoder, and 25 fps shown as 30. Look again, longer. */
        if (v->format->streams[index]->codecpar->width > 0 || wide || g_live || xreal_game || g_quit)
            return index;
        puts("Picture size not found yet: reading more of the film");
        avformat_close_input(&v->format);
    }
}

static int open_video(struct video *v, const char *path, int prefer_hardware, int reorder_depth,
                      int *stream_retry, struct xreal_audio_worker *audio_sink, int audio_track) {
    v->audio_stream_index = -1;
    v->audio_sink = NULL;
    int index = probe_video(v, path);
    if (index < 0) return -1;
    printf("[t %lld] video stream opened\n", (long long)(now_us() / 1000));
    const AVCodec *decoder = NULL;
    v->stream = v->format->streams[index];
    v->origin_us = v->format->start_time == AV_NOPTS_VALUE ? 0 : v->format->start_time;
    int audio_idx = -1;
    if (audio_sink && !g_audio_url && !g_no_audio && (!g_live || xreal_game == GAME_TS)) {
        if (audio_track < 0) {
            audio_idx = av_find_best_stream(v->format, AVMEDIA_TYPE_AUDIO, -1, -1, NULL, 0);
        } else {
            int rem = audio_track;
            for (unsigned i = 0; i < v->format->nb_streams; i++) {
                if (v->format->streams[i]->codecpar->codec_type != AVMEDIA_TYPE_AUDIO) continue;
                if (rem-- == 0) { audio_idx = (int)i; break; }
            }
        }
        if (audio_idx >= 0) {
            AVStream *ast = v->format->streams[audio_idx];
            AVCodecParameters *ap = ast->codecpar;
            int64_t start_us = ast->start_time != AV_NOPTS_VALUE
                ? av_rescale_q(ast->start_time, ast->time_base, AV_TIME_BASE_Q) - v->origin_us : 0;
            if (xreal_audio_attach_stream(audio_sink, (int)ap->codec_id, ap->sample_rate,
                                          ap->ch_layout.nb_channels, ast->time_base.num,
                                          ast->time_base.den, v->origin_us, start_us,
                                          ap->extradata, ap->extradata_size) == 0) {
                v->audio_stream_index = audio_idx;
                v->audio_sink = audio_sink;
            } else {
                audio_idx = -1;
            }
        }
    }
    if (xreal_game == GAME_TS && !g_no_audio && !v->audio_sink) {
        puts("[game] No embedded audio detected. Use --no-audio for video only.");
        return -1;
    }
    /* HLS opens every variant and audio rendition; keep only the chosen video (and
     * shared audio) streams so FFmpeg never downloads unused variants. */
    for (unsigned i = 0; i < v->format->nb_streams; i++)
        if ((int)i != index && (int)i != audio_idx) v->format->streams[i]->discard = AVDISCARD_ALL;
    AVCodecParameters *params = v->stream->codecpar;
    if (stream_retry && (params->width > OLED_WIDTH || params->height > OLED_HEIGHT)) {
        *stream_retry = STREAM_NEEDS_SCALE;
        return -1;
    }
    /* 10-bit pictures hang the hardware decoder and take ~170 ms of CPU each in software:
     * 1080p24 ran at 9.5 fps with every core at 1.92 GHz, 360p lost half its frames. The phone converts such a file
     * to 8-bit H.264 on its own hardware (the RETRY CODEC path), so ask for that. */
    if (stream_retry && v->format->duration > 0 &&
        ten_bit_video(params)) {
        puts("10-bit video: asking the phone to convert it");
        *stream_retry = STREAM_NEEDS_CODEC;
        return -1;
    }
    if (params->codec_id == AV_CODEC_ID_AV1) {
        /* FFmpeg 6's native AV1 decoder needs a hardware backend absent on this target. */
        decoder = avcodec_find_decoder_by_name("libdav1d");
        if (!decoder) decoder = avcodec_find_decoder_by_name("libaom-av1");
    } else {
        decoder = avcodec_find_decoder(params->codec_id);
    }
    v->frame = av_frame_alloc();
    if (!v->frame) return -1;
    pthread_mutex_init(&v->sw.lock, NULL);
    pthread_cond_init(&v->sw.wake, NULL);
    if (prefer_hardware) {
        if (!g_live) {
            int w, h;
            ask_decoder_size(v->stream->codecpar->width, v->stream->codecpar->height, &w, &h);
        }
        /* Before the decoder takes its share, and only once. Afterwards the memory was never
         * enough: every film waited up to two seconds for more, and the decoder had already
         * settled for copying the pictures. */
        static int memory_asked;
        if (!g_live && !memory_asked && (params->codec_id == AV_CODEC_ID_H264 || params->codec_id == AV_CODEC_ID_HEVC)) {
            memory_asked = 1;
            g_dp_paused = ensure_decoder_memory(params->width, params->height);
        }
        v->hardware_decoder = xreal_vdec_open(v->stream, reorder_depth);
        if (!v->hardware_decoder && g_dp_paused) {
            game_dp_mode(0);
            g_dp_paused = 0;
        }
        if (v->hardware_decoder) {
            if (v->audio_sink && v->audio_stream_index >= 0)
                xreal_vdec_set_audio_sink(v->hardware_decoder, v->audio_stream_index,
                                          forward_audio_packet, v->audio_sink);
            return 0;
        }
    }
    if (xreal_game_hevc) {
        /* Software HEVC is far too slow for a game. Fail at once: the receiver
         * then asks the host for H.264. */
        puts("[game] no hardware decoder for this HEVC stream");
        return -1;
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
    v->codec->thread_count = xreal_game == GAME_H264 ? 2 : 4;
    /* Frame threading, never slice threading. Measured at 1.92 GHz on the device
     * (bench, 4 threads): VP9 1080p is 25.8 ms/frame with frame threading and 140 ms
     * with slice, VP9 720p 13.6 against 25.8, H.264 1080p 23.0 against 56.8. The
     * default FRAME|SLICE lets the decoder pick slice for VP9, which is how 1080p
     * ended up at 30-50 ms and dropping frames. */
    v->codec->thread_type = FF_THREAD_FRAME;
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
    if (g_quit) __atomic_store_n(&xreal_io_abort, 1, __ATOMIC_RELAXED);   /* the decoder thread may sit in a network read */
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

static int decode_into(struct video *v, AVFrame *out) {
    while (1) {
        /* Damaged data costs a picture, not the film. */
        int result = avcodec_receive_frame(v->codec, out);
        if (result == 0) {
            v->damaged = 0;
            return 1;
        }
        if (result == AVERROR_EOF) return 0;
        if (result == AVERROR_INVALIDDATA && ++v->damaged < 1000) continue;
        if (result != AVERROR(EAGAIN)) return -1;
        if (v->draining) return 0;
        do {
            av_packet_unref(v->packet);
            result = av_read_frame(v->format, v->packet);
            if (result == 0 && v->audio_sink && v->packet->stream_index == v->audio_stream_index) {
                xreal_audio_feed_packet(v->audio_sink, v->packet->pts, v->packet->data, v->packet->size);
            }
        } while ((result == 0 && v->packet->stream_index != v->stream->index) ||
                 (result == AVERROR_INVALIDDATA && ++v->damaged < 1000));
        if (result < 0 && result != AVERROR_EOF) v->input_failed = 1;   /* show what was read before */
        v->draining = result < 0;
        result = avcodec_send_packet(v->codec, v->draining ? NULL : v->packet);
        if (result == AVERROR_INVALIDDATA && ++v->damaged < 1000) continue;
        if (result < 0 && result != AVERROR_EOF) return -1;
    }
}

static int decode_video(struct video *v) {
    if (v->prefetched) {
        int result = v->prefetched;
        v->prefetched = 0;
        return result;
    }
    if (v->hardware_decoder) return xreal_vdec_next(v->hardware_decoder, v->format, v->frame);
    return decode_into(v, v->frame);
}

/* Software decoding ran in the playback loop, so preparing the picture waited for the
 * next decode and vice versa: 31 ms of decode plus 8.6 ms of conversion per 1080p frame,
 * about 25 fps. The worker below decodes one frame ahead, which overlaps the two. */
static void *sw_decode_thread(void *opaque) {
    struct video *v = opaque;
    struct sw_decode *s = &v->sw;
    pthread_mutex_lock(&s->lock);
    while (!s->stop) {
        while (s->ready && !s->stop) pthread_cond_wait(&s->wake, &s->lock);
        if (s->stop) break;
        pthread_mutex_unlock(&s->lock);
        int result = decode_into(v, s->frame);
        pthread_mutex_lock(&s->lock);
        if (result > 0) s->ready = 1;
        else if (result == 0) s->eof = 1;
        else s->failed = 1;
        pthread_cond_broadcast(&s->wake);
        if (result <= 0) break;
    }
    pthread_mutex_unlock(&s->lock);
    return NULL;
}

static int sw_take(struct video *v, struct btn_state *buttons) {
    struct sw_decode *s = &v->sw;
    if (!s->started) {
        s->stop = s->ready = s->eof = s->failed = 0;
        if (!s->frame) s->frame = av_frame_alloc();
        if (!s->frame) return -1;
        if (pthread_create(&s->thread, NULL, sw_decode_thread, v) != 0) return -1;
        s->started = 1;
    }
    pthread_mutex_lock(&s->lock);
    while (!s->ready && !s->eof && !s->failed && !g_quit) {
        struct timespec until;
        clock_gettime(CLOCK_REALTIME, &until);
        until.tv_nsec += 30000000L;
        until.tv_sec += until.tv_nsec / 1000000000L;
        until.tv_nsec %= 1000000000L;
        pthread_cond_timedwait(&s->wake, &s->lock, &until);
        pthread_mutex_unlock(&s->lock);
        poll_buttons(buttons);
        pthread_mutex_lock(&s->lock);
    }
    int result;
    if (g_quit) {
        result = 0;
    } else if (s->ready) {
        AVFrame *swap = v->frame;
        v->frame = s->frame;
        s->frame = swap;
        s->ready = 0;
        pthread_cond_broadcast(&s->wake);   /* the worker starts the next frame at once */
        result = 1;
    } else {
        result = s->eof ? 0 : -1;
    }
    pthread_mutex_unlock(&s->lock);
    return result;
}

static void sw_stop(struct video *v) {
    struct sw_decode *s = &v->sw;
    if (!s->started) return;
    pthread_mutex_lock(&s->lock);
    s->stop = 1;
    pthread_cond_broadcast(&s->wake);
    pthread_mutex_unlock(&s->lock);
    pthread_join(s->thread, NULL);
    s->started = 0;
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

/* Virtual screen as in Pilot (pilot_default_config.json, flinger.normal): a canvas whose
 * size is a factor of the 50-degree diagonal FOV at the default 4 m depth; moving it
 * farther keeps its physical size, so it looks smaller (maintain_fov_on_depth_change =
 * false). The panel shows 50 degrees across its diagonal; closer than fills the panel is
 * clamped to full screen. Applies in every 3DoF mode, OFF included. */
static void screen_size(const struct display *d, int *w, int *h) {
    double depth = g_cfg.distance_cm / 100.0;
    if (depth < 2.0) depth = 2.0;
    /* 2.00 m = full screen; larger distance moves the virtual TV back with black borders. */
    double scale = 2.0 / depth;
    if (scale > 1.0) scale = 1.0;
    if (scale < 0.33) scale = 0.33;
    *w = ((int)(d->width * scale) + 8) & ~15;
    *h = ((int)(d->height * scale) + 1) & ~1;
    if (*w < 64) *w = 64;
    if (*h < 36) *h = 36;
    if (*w > d->width) *w = d->width;
    if (*h > d->height) *h = d->height;
}

/* Firmware optical calibration (direct-gdc-imu.md): IPD = 64.43 mm, fx = 2485.2 px.
 * Horizontal stereo disparity per eye: delta_x = (IPD/2) * fx / D = 80.06 / D_m.
 * Left eye shifts +delta_x (right), right eye shifts -delta_x (left). */
static int stereo_disparity_px(int distance_cm) {
    double depth_m = distance_cm / 100.0;
    if (depth_m < 1.0) depth_m = 1.0;
    if (depth_m > 10.0) depth_m = 10.0;
    return (int)(80.06 / depth_m + 0.5);
}

/* Size of the film itself: a picture the decoder already reduced has rounded sides. */
static void film_size(const struct video *v, int *w, int *h) {
    int own = v->hardware_decoder && !g_live && v->stream;
    *w = own ? v->stream->codecpar->width : v->frame->width;
    *h = own ? v->stream->codecpar->height : v->frame->height;
}

/* Picture size on the panel at the present DISTANCE; tells the decoder to deliver it. */
static void ask_decoder_size(int film_w, int film_h, int *w, int *h) {
    struct display panel = {.width = OLED_WIDTH, .height = OLED_HEIGHT};
    int vw, vh, x, y;
    screen_size(&panel, &vw, &vh);
    compute_fit_rect(film_w, film_h, vw, vh, g_stretch, &x, &y, w, h);
    *w &= ~15;
    *h &= ~1;
    /* Depth 3D leaves no memory for the full restart that undoes the reduction. */
    if (depth3d_enabled()) xreal_vdec_set_output(0, 0);
    else xreal_vdec_set_output(*w, *h);
}

/* The screen came closer than the decoder's reduced pictures allow: read them again. */
static int decoder_size_too_small(const struct video *v) {
    if (g_live || !v->hardware_decoder || !v->stream || !v->frame || v->frame->width <= 0) return 0;
    int film_w = v->stream->codecpar->width, film_h = v->stream->codecpar->height, w, h;
    if (v->frame->width >= film_w) return 0;
    ask_decoder_size(film_w, film_h, &w, &h);
    return w > v->frame->width;
}

static int prepare_video(struct video *v, struct display *d, struct video_image *image) {
    AVFrame *f = v->frame;
    int film_w, film_h;
    xreal_vdec_cpu_reads(v->hardware_decoder, f);
    film_size(v, &film_w, &film_h);
    if (d->planar) {
        d->prepared_i420 = d->last_i420 = 0;
        int vw=d->width,vh=d->height;
        if (!xreal_game) screen_size(d,&vw,&vh);
        compute_fit_rect(film_w,film_h,vw,vh,g_stretch,
                         &image->x,&image->y,&image->width,&image->height);
        image->x=((image->x+(d->width-vw)/2)&~1);
        image->y=((image->y+(d->height-vh)/2)&~1);
        image->width &= ~15; image->height &= ~1;
        if (image->width < 64 || image->height < 36) return -1;
        /* The compositor takes full range. Untouched video black (16) glows on the OLED.
         * Games keep their samples: their pictures can also bypass this copy. */
        int expand = d->compositor_yuv && !xreal_game && f->color_range != AVCOL_RANGE_JPEG &&
            f->format != AV_PIX_FMT_YUVJ420P;
        int luma_range = expand ? XREAL_RANGE_LUMA : XREAL_RANGE_KEEP;
        int chroma_range = expand ? XREAL_RANGE_CHROMA : XREAL_RANGE_KEEP;
        /* Clear borders and old overlays; video samples stay in their original
         * YUV representation instead of passing through 16-bit RGB. */
        if (image->width != OLED_WIDTH || image->height != OLED_HEIGHT) {
            memset(d->planar,d->compositor_yuv || f->color_range == AVCOL_RANGE_JPEG ||
                   f->format == AV_PIX_FMT_YUVJ420P ? 0 : 16,OLED_PIXELS);
            memset(d->planar+OLED_PIXELS,128,OLED_PIXELS/2);
        }
        if (d->prepare_i420 && image->width == OLED_WIDTH && image->height == OLED_HEIGHT &&
            !image->x && !image->y && xreal_copy_i420_1080(&v->fast_scaler, f, d->planar, expand))
            return 0;
        uint8_t *y=d->planar+(size_t)image->y*OLED_WIDTH+image->x;
        uint8_t *u=d->planar+OLED_PIXELS+(size_t)(image->y/2)*(OLED_WIDTH/2)+image->x/2;
        uint8_t *v_plane=u+OLED_PIXELS/4;
        if ((f->format != AV_PIX_FMT_YUV420P && f->format != AV_PIX_FMT_YUVJ420P) ||
            !xreal_scale_plane_range(&v->fast_scaler,f->data[0],f->linesize[0],f->width,f->height,
                                       y,OLED_WIDTH,image->width,image->height,luma_range) ||
            !xreal_scale_plane_range(&v->chroma_scaler,f->data[1],f->linesize[1],(f->width+1)/2,(f->height+1)/2,
                                       u,OLED_WIDTH/2,image->width/2,image->height/2,chroma_range) ||
            !xreal_scale_plane_range(&v->chroma_scaler,f->data[2],f->linesize[2],(f->width+1)/2,(f->height+1)/2,
                                       v_plane,OLED_WIDTH/2,image->width/2,image->height/2,chroma_range)) return -1;
        return 0;
    }

    int virt_w = d->width, virt_h = d->height;
    if (!xreal_game) screen_size(d, &virt_w, &virt_h);
    compute_fit_rect(film_w, film_h, virt_w, virt_h, g_stretch,
                     &image->x, &image->y, &image->width, &image->height);
    image->x += (d->width - virt_w) / 2;
    image->y += (d->height - virt_h) / 2;

    if (image->buffer >= 0) {
        int b = image->buffer;
        uint8_t *base = (uint8_t *)d->cached_pixels[b];
        int stride = (int)d->frames[b].plane_stride;
        int *rect = g_direct_rect[b];
        if (g_direct_dirty[b] || rect[0] != image->x || rect[1] != image->y ||
            rect[2] != image->width || rect[3] != image->height) {
            memset(base, 0, d->frame_bytes);   /* black borders & clear previous OSD overlay */
            rect[0] = image->x; rect[1] = image->y; rect[2] = image->width; rect[3] = image->height;
            g_direct_dirty[b] = 0;
        }
        g_patch[b].valid = 0;
        if (xreal_scale_yuv420_rgb565(&v->fast_scaler, f, (uint16_t *)(base + (size_t)image->y * stride + image->x * 2),
                                      stride, image->width, image->height)) return 0;
        puts("[live] direct conversion unavailable for this frame format; using the copy path");
        fflush(stdout);
        g_direct = 0;
        image->buffer = -1;
    }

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
        int tracking = g_imu && (p->config.dof_mode != XREAL_DOF_OFF || g_airmouse);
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
            /* AirMouse keeps the picture still: the head moves the cursor, not the screen. */
            if (tracking && !g_airmouse) xreal_imu_get_offset(g_imu, &dx, &dy);
            int cursor_moved = airmouse_update();
            {
                int64_t vp = vsync_period_us();
                /* one pose per refresh (two at 60 Hz pose rate), mid-interval like the frames */
                next_pose = vp ? vsync_slot(now + (d->pose_period_us > 12000 ? 2 : 1) * vp)
                               : now + d->pose_period_us;
            }
            if (redraw || dx != prev_dx || dy != prev_dy || cursor_moved) {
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

                int64_t t_compose = now_us();
                int overlay = progress || buttons.menu_open || hud;
                static int had_overlay;
                if (image->buffer >= 0 && had_overlay && !overlay)
                    airmouse_send("refresh");   /* a still screen keeps the menu's trace: ask for a frame */
                had_overlay = overlay;
                /* Per-eye stereo needs 4 buffers (dedicated ping-pong pair per eye: 0/1 for
                 * left, 2/3 for right) so we never overwrite a buffer VO is scanning out. */
                int stereo_dx = (image->buffer < 0 && !d->planar && d->num_buffers >= 4)
                    ? stereo_disparity_px(config.distance_cm) : 0;
                int rc = 0;
                if (stereo_dx > 0) {
                    static int stereo_parity;
                    int b_left = stereo_parity;
                    int b_right = 2 + stereo_parity;
                    stereo_parity ^= 1;
                    /* Left eye (send eye=1): shift right by +stereo_dx */
                    d->current = b_left;
                    compose_video(d, image, dx + stereo_dx, dy);
                    if (progress) draw_progress(d, p->title, position, duration);
                    if (buttons.menu_open) draw_menu(d, &buttons, &config);
                    else if (hud) draw_hud(d, &buttons, config.volume);
                    if (image->buffer >= 0 && overlay) g_direct_dirty[d->current] = 1;
                    int64_t t_flush = now_us();
                    g_st_compose += t_flush - t_compose;
                    flush_display_frame(d);
                    /* Right eye (send eye=0): shift left by -stereo_dx */
                    d->current = b_right;
                    int64_t t_c2 = now_us();
                    compose_video(d, image, dx - stereo_dx, dy);
                    if (progress) draw_progress(d, p->title, position, duration);
                    if (buttons.menu_open) draw_menu(d, &buttons, &config);
                    else if (hud) draw_hud(d, &buttons, config.volume);
                    if (image->buffer >= 0 && overlay) g_direct_dirty[d->current] = 1;
                    int64_t t_f2 = now_us();
                    g_st_compose += t_f2 - t_c2;
                    flush_display_frame(d);
                    int64_t t_show = now_us();
                    g_st_flush += (t_c2 - t_flush) + (t_show - t_f2);
                    int r_right = d->send(0, &d->frames[b_right]);
                    int r_left = d->send(1, &d->frames[b_left]);
                    if (r_right || r_left) {
                        printf("OLED stereo frame submission failed: right=%d left=%d\n", r_right, r_left);
                        rc = -1;
                    }
                    int64_t t_done = now_us();
                    g_st_show += t_done - t_show;
                    if (fresh) g_st_shown++; else g_st_poses++;
                } else {
                    if (image->buffer >= 0) {
                        /* direct: the picture already sits in its display buffer */
                        d->current = image->buffer;
                        if (!fresh && g_patch[d->current].valid) restore_cursor_patch(d);
                    } else {
                        d->current = (d->current + 1) % d->num_buffers;
                        /* Head motion shifts the prepared picture: a row copy, a few ms, instead of a
                         * per-pixel perspective warp (~50 ms per 1080p frame, ~20 Hz pose). */
                        compose_video(d, image, dx, dy);
                    }
                    g_st_compose += now_us() - t_compose;
                    if (progress) draw_progress(d, p->title, position, duration);
                    if (buttons.menu_open) draw_menu(d, &buttons, &config);
                    else if (hud) draw_hud(d, &buttons, config.volume);
                    if (image->buffer >= 0 && overlay) g_direct_dirty[d->current] = 1;
                    if (g_airmouse && !g_cursor_hidden && !buttons.menu_open) {
                        if (image->buffer >= 0) save_cursor_patch(d, image);
                        draw_cursor(d, image->x, image->y, image->width, image->height);
                    }
                    int64_t t_flush = now_us();
                    flush_display_frame(d);
                    int64_t t_show = now_us();
                    rc = show_frame(d);
                    int64_t t_done = now_us();
                    g_st_flush += t_show - t_flush;
                    g_st_show += t_done - t_show;
                    if (fresh) g_st_shown++; else g_st_poses++;
                }
                int64_t submitted_at = now_us();

                pthread_mutex_lock(&p->lock);
                if (rc != 0) {
                    __atomic_store_n(&p->failed, 1, __ATOMIC_RELEASE);
                    break;
                }
                render_budget = (3 * render_budget + submitted_at - now + 2000) / 4;
                if (fresh) {
                    int64_t cost = submitted_at - now;
                    if (cost > 4000) cost = 4000;
                    int64_t ema = __atomic_load_n(&g_present_cost_us, __ATOMIC_RELAXED);
                    __atomic_store_n(&g_present_cost_us, (7 * ema + cost) / 8, __ATOMIC_RELAXED);
                }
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
    vsync_start();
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
    /* Direct mode: the next picture is written into the other display buffer, so wait until
     * this one was submitted (the VO then switches away from the other one). */
    while ((g_direct ? p->submitted != p->requested : p->accepted != p->requested) &&
           !__atomic_load_n(&p->failed, __ATOMIC_ACQUIRE))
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
    int have_frame, hardware_decode_failed, input_lost, shared_audio, audio_channels;
    int stream_status, stream_width, stream_height, stream_seekable, stream_retry;
    int64_t stream_report_at, stream_position;
    int adaptive_cpu, cpu_step, cpu_floor;
    int game_step;            /* clock step of a running game, 0 = leave the clock alone */
    int game_skipped;
    int game_behind;          /* pictures in a row with the next one already waiting in the pipe */
    int64_t game_check_us, game_hold_until;
    int64_t cpu_headroom_since, cpu_hold_until;
    int prox_off, prox_paused, prox_override;
    int64_t prox_next_us, prox_off_since_us, prox_on_since_us;
    int menu_drawn; /* paused without a presenter: the menu is painted over the picture */
    int peek, peek_paused; /* see-through "peek": panel off + clear lenses, 2x tap left temple */
};

/* Measured on One Pro (hardware decoder, clock pinned): 1080p30 had 0 of 149 frames
 * late at 1272, 1008, 888, 792, 696, 600 and 504 MHz, 35 late at 408; 720p (scaled up
 * on the CPU) had 0 late at 600, 5 at 504. prepare+submit: 28 ms at 1272, 35 ms at
 * 792, 42 ms at 600. Steady playback settles at 792 MHz for 1080p and 600 MHz up to
 * 720p; start, seek, menu and 3DoF use the top step, and a late frame boosts again. */
static const char *const playback_frequencies[] = {
    "600000\n", "792000\n", "1008000\n", "1272000\n", "1584000\n", "1920000\n",
};
/* CPU_FAST is the top step the hardware decoder needs (1584). Software decoding of a
 * 1080p VP9 stream is the one case measured to want more: 25.8 ms/frame at 1920 against
 * 27-30 at 1584, which is 56 dropped frames instead of 23 over 12 s. */
enum { CPU_IDLE = 1, CPU_SPATIAL_STEREO = CPU_IDLE, CPU_SPATIAL_MULTI = 2, CPU_DEPTH = 2, CPU_GAME = 3, CPU_FAST = 4, CPU_SW_HD = 5 };

/* dpgdc also builds depth maps for player pictures. cpufreqd keeps 1008 MHz for that
 * mode, and it hands the clock over to the player during playback. */
static int depth3d_enabled(void) {
    FILE *f = fopen("/usrdata/xreal_launcher.conf", "r");
    if (!f) return 0;
    char line[128];
    int depth = 0;
    while (fgets(line, sizeof(line), f))
        if (starts_with(line, "depth3d=")) depth = (int)strtol(line + 8, NULL, 10);
    fclose(f);
    return depth > 0;
}

static int playback_cpu_floor(const struct playback *p) {
    int floor = p->cpu_floor;
    if (!g_no_audio && p->audio_channels && !p->buttons->paused &&
        (g_cfg.audio_mode == AUDIO_3D || g_cfg.audio_mode == AUDIO_HEAD)) {
        /* H.264 1080p30 with hardware decode: 792 MHz for stereo HRTF,
         * 1008 MHz for multichannel or unknown input. */
        int spatial_floor = p->audio_channels > 0 && p->audio_channels <= 2
            ? CPU_SPATIAL_STEREO : CPU_SPATIAL_MULTI;
        if (floor < spatial_floor) floor = spatial_floor;
    }
    return floor;
}

static void playback_cpu_step(struct playback *p, int step) {
    /* Never below the floor: the idle step (792 MHz) suits a picture the hardware decoder
     * produces anyway, while a software decode drops to a couple of frames per second. */
    int floor = playback_cpu_floor(p);
    if (step < floor) step = floor;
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

/* A missed frame needs more recovery time than ordinary startup.
 * Extend the hold during a burst, without accumulating delay per frame. */
static void playback_cpu_drop(struct playback *p) {
    if (!p->adaptive_cpu) return;
    int64_t now = now_us();
    p->cpu_hold_until = now + (now < p->cpu_hold_until ? 10000000LL : 5000000LL);
    boost_playback_cpu(p);
}

static void tune_playback_cpu(struct playback *p, int64_t due_us, int64_t interval) {
    if (!p->adaptive_cpu || !p->have_frame || p->paused_at_us) return;
    if (p->buttons->menu_open || (g_imu && g_cfg.dof_mode != XREAL_DOF_OFF)) {
        boost_playback_cpu(p);
        return;
    }
    int floor = playback_cpu_floor(p);
    if (p->cpu_step < floor) {
        playback_cpu_step(p, floor);
        return;
    }
    int64_t now = now_us();
    int64_t slack = due_us - now;
    if (slack < -interval / 8) {
        boost_playback_cpu(p);
    } else if (slack < 0) {
        p->cpu_headroom_since = 0;
    } else if (p->cpu_step > floor) {
        /* Change the limit during existing idle time, after two stable seconds. */
        if (!p->cpu_headroom_since) p->cpu_headroom_since = now;
        else if (now >= p->cpu_hold_until && now - p->cpu_headroom_since >= 2000000LL &&
                 slack >= (interval < 24000 ? interval / 2 : 12000) && slack >= interval / 3) {
            playback_cpu_step(p, p->cpu_step - 1);
            p->cpu_headroom_since = now;
        }
    }
}

/* A game starts at the top step (1920 MHz, 1000 mV). Once it runs, the decoder and the display
 * do the work without the CPU, so 1272 MHz (675 mV) shows the pictures just as early. Pictures
 * dropped because they came late bring the top step back for ten seconds; Depth 3D keeps it. */
static void tune_game_cpu(struct playback *p, int skipped) {
    int64_t now = now_us();
    if (!p->game_step) return;
    /* A player that keeps up has read all there is when a picture comes out. One that is
     * behind loses no pictures, it shows them late, so skipped ones alone do not tell. */
    int waiting = 0;
    if (ioctl(STDIN_FILENO, FIONREAD, &waiting) != 0) waiting = 0;
    p->game_behind = waiting > 64 ? p->game_behind + 1 : 0;
    int behind = p->game_check_us && p->game_behind >= 6;
    if (behind) p->game_hold_until = now + 10000000LL;
    if (now < p->game_check_us && !(behind && p->cpu_step != CPU_SW_HD)) return;
    if (!p->game_check_us) p->game_hold_until = now + 3000000LL;
    p->game_check_us = now + 1000000LL;
    /* One late picture is the network; several within a second may be the clock. */
    if (skipped - p->game_skipped >= 3) p->game_hold_until = now + 10000000LL;
    p->game_skipped = skipped;
    int step = now < p->game_hold_until || depth3d_enabled() ? CPU_SW_HD : p->game_step;
    if (step == p->cpu_step) return;
    if (set_cpu_max_freq(playback_frequencies[step], NULL, 0) != 0) {
        p->game_step = 0;
        return;
    }
    p->cpu_step = step;
    printf("[game] CPU limit %ld MHz\n", strtol(playback_frequencies[step], NULL, 10) / 1000);
    fflush(stdout);
}

static void report_stream(struct playback *p, int phase, int64_t now) {
    __atomic_store_n(&p->buttons->position_ms, p->stream_position / 1000, __ATOMIC_RELAXED);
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

/* Between pictures: keys and commands wake the player at once, so it need not look for
 * them every 3 ms. The cap keeps tap deadlines and the 25 Hz head pose on time. */
static void wait_for_playing_input(const struct btn_state *b, int timeout_ms) {
    static int64_t last_wake;
    struct pollfd inputs[] = {
        { .fd = b->stream_control, .events = POLLIN },
        { .fd = b->fd, .events = POLLIN },
        { .fd = b->rc_init ? b->rc_fd : -1, .events = POLLIN },
    };
    if (timeout_ms > 30) timeout_ms = 30;
    if (poll(inputs, sizeof(inputs) / sizeof(inputs[0]), timeout_ms) == 0) return;
    /* A closed input stays ready forever: never spin on it. */
    int64_t now = now_us();
    if (now - last_wake < 3000) usleep(3000);
    last_wake = now_us();
}

/* The launcher is the only owner of EC lens dimming and OLED brightness (camera ALS
 * included); the player only signals it:
 *   /tmp/xreal_peek       exists while peek wants see-through lenses;
 *   /tmp/xreal_lens_kick  touched after the panel came back on -> launcher re-applies. */
static void lens_signal_peek(int on) {
    if (on) {
        int fd = open("/tmp/xreal_peek", O_WRONLY | O_CREAT, 0644);
        if (fd >= 0) close(fd);
    } else {
        unlink("/tmp/xreal_peek");
    }
}

static void lens_kick(void) {
    int fd = open("/tmp/xreal_lens_kick", O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd >= 0) {
        (void)write(fd, "1\n", 2);
        close(fd);
    }
}

static int player_is_worn(void) {
    /* Test hook: keep the panel awake even when the capacitive sensor reads "removed". */
    const char *always = getenv("XREAL_WORN_ALWAYS");
    if (always && always[0] == '1') return 1;
    int fd = open("/dev/cap_sensor", O_RDWR);
    if (fd < 0) return -1;
    uint8_t state = 0;
    /* Only the cached state byte. The raw channel reads (0x80044903, 0x8004490b) wait for the
     * chip's ready interrupt without a timeout and hold the driver mutex meanwhile. When it
     * never comes, the launcher hangs on the same mutex and the lenses stay clear after the
     * glasses are put back on. Flapping is left to the delays in poll_proximity. */
    int rc = ioctl(fd, 0x80014901UL, &state);
    close(fd);
    if (rc != 0) return -1;
    if (state == 1) return 1;
    if (state == 2) return 0;
    return -1;
}

/* Temple-tap gestures published by phost in /dev/shm/xreal_pose (appended fields). */
struct tap_pose_shm {
    volatile uint32_t seq;
    volatile uint32_t valid;
    volatile uint64_t t_ns;
    volatile uint64_t mono_ns;
    volatile float q[4];
    volatile float pos[3];
    volatile uint64_t packets;
    volatile uint32_t tap_seq, tap_count, tap_side;
    volatile float tap_peak, tap_hx;
};

/* A blocking sensor ioctl must never stall presentation. This process has
 * one player; the worker owns its mapping and never touches playback state. */
struct wear_sample {
    int worn, uncertain;
    int64_t at, since;
};
static struct wear_sample wear_latest;
static pthread_mutex_t wear_lock = PTHREAD_MUTEX_INITIALIZER;

static int read_shared_pose(struct tap_pose_shm **mapping, int64_t *retry, float q[4], int64_t now) {
    struct tap_pose_shm *pose = *mapping;
    if (!pose) {
        if (now < *retry) return 0;
        *retry = now + 2000000;
        int fd = open("/dev/shm/xreal_pose", O_RDONLY);
        if (fd < 0) return 0;
        void *m = mmap(NULL, 4096, PROT_READ, MAP_SHARED, fd, 0);
        close(fd);
        if (m == MAP_FAILED) return 0;
        *mapping = pose = m;
    }
    for (int n = 0; n < 8; ++n) {
        uint32_t seq = pose->seq;
        __sync_synchronize();
        int valid = pose->valid;
        int64_t age = now - (int64_t)(pose->mono_ns / 1000);
        float norm = 0;
        for (int i = 0; i < 4; ++i) {
            q[i] = pose->q[i];
            norm += q[i]*q[i];
        }
        __sync_synchronize();
        if (!(seq & 1) && seq == pose->seq)
            return valid && age >= -10000 && age < 200000 && norm > .999f && norm < 1.001f;
    }
    return 0;
}

static int read_wear_pose(float q[4], int64_t now) {
    static struct tap_pose_shm *pose;
    static int64_t retry;
    return read_shared_pose(&pose, &retry, q, now);
}

/* Quaternion sign is arbitrary. Require a net rotation of about 6 degrees
 * and a settled final pose for the shorter delay. A shake often returns
 * to the starting pose, or is still moving at the decision point. */
static int pose_changed(const float *a, const float *b) {
    float dot = 0;
    for (int i = 0; i < 4; ++i) dot += a[i]*b[i];
    return dot > -.99863f && dot < .99863f;
}

static void *wear_worker(void *unused) {
    (void)unused;
    struct wear_sample s = {0};
    float base[4] = {0}, prev[4] = {0}, q[4];
    int have_base = 0, have_prev = 0;
    int64_t moving = 0;
    while (!g_quit) {
        int64_t start = now_us();
        int worn = player_is_worn();
        int64_t now = now_us();
        if (now - start > 250000) worn = -1;
        int valid = read_wear_pose(q, now);
        if (now - s.at > 350000 || worn < 0) {
            have_base = have_prev = 0;
            s.since = 0;
        }
        if (worn == 1) {
            s.since = 0;
            have_base = valid;
            if (valid) memcpy(base, q, sizeof(base));
        }
        if (valid && have_prev && pose_changed(prev, q)) moving = now;
        if (valid) memcpy(prev, q, sizeof(prev));
        have_prev = valid;
        if (worn == 0 && !s.since) s.since = now;
        s.uncertain = valid && have_base &&
            (!pose_changed(base, q) || now - moving < 300000);
        s.worn = worn;
        s.at = now;
        pthread_mutex_lock(&wear_lock);
        wear_latest = s;
        pthread_mutex_unlock(&wear_lock);
        usleep(100000);
    }
    return NULL;
}

static struct wear_sample get_wear_sample(int64_t now) {
    static int started;
    if (!started) {
        pthread_t thread;
        started = pthread_create(&thread, NULL, wear_worker, NULL) == 0;
    }
    pthread_mutex_lock(&wear_lock);
    struct wear_sample s = wear_latest;
    pthread_mutex_unlock(&wear_lock);
    if (!s.at || now - s.at > 250000) s.worn = -1;
    return s;
}

/* The panel comes back from power-save with only one eye's channel running. */
static void restore_eye_layers(struct playback *p) {
    if (!p->display || !g_vo_enable_layer) return;
    int failed = 0;
    for (int eye = 0; eye < 2; eye++) {
        int layer = display_layers[eye];
        int layer_rc = g_vo_enable_layer(layer);
        int chn_rc = g_vo_enable_chn ? g_vo_enable_chn(layer, 0) : -1;
        if (layer_rc != 0 || chn_rc != 0) {
            printf("[prox] eye %d restore failed: layer=%d channel=%d\n", eye, layer_rc, chn_rc);
            failed = 1;
        }
    }
    /* Keep both entries for close_display even if one enable call failed. */
    p->display->enabled = 2;
    if (!failed) puts("[prox] both eye layers re-enabled after power-save");
    fflush(stdout);
}

static void poll_proximity(struct playback *p, int64_t now) {
    if (now < p->prox_next_us) return;
    p->prox_next_us = now + 100000;
    struct wear_sample sample = get_wear_sample(now);
    int worn = sample.worn;
    if (worn != 1) p->prox_on_since_us = 0;
    if (worn == 1 && (p->prox_off || p->prox_paused || p->prox_override)) {
        if (!p->prox_on_since_us) p->prox_on_since_us = sample.at;
        if (sample.at - p->prox_on_since_us < 500000 && !(p->prox_paused && !p->buttons->paused))
            return;
    }
    if (worn < 0) {
        p->prox_off_since_us = 0;
        return;
    }

    /* Manual play after a false removal restores the screen and suppresses
     * another auto-pause until the sensor actually reports worn again. */
    if (worn == 1) p->prox_override = 0;
    else if (p->prox_paused && !p->buttons->paused) p->prox_override = 1;
    if (worn == 1 || p->prox_override) {
        int64_t away_us = p->prox_off_since_us ? now - p->prox_off_since_us : 0;
        p->prox_off_since_us = 0;
        int was_paused = p->prox_paused;
        if (was_paused) {
            p->prox_paused = 0;
            p->buttons->paused = 0;
        }
        if (p->prox_off) {
            p->prox_off = 0;
            if (p->adaptive_cpu) playback_cpu_step(p, CPU_FAST);
            if (g_disp_set_screen) (void)g_disp_set_screen(1);
            restore_eye_layers(p);
            if (p->peek) lens_signal_peek(0);
            lens_kick(); /* launcher: brightness + EC */
            if (p->peek) { /* the panel is back on: peek is over */
                p->peek = 0;
                if (p->peek_paused) p->buttons->paused = 0;
                p->peek_paused = 0;
            }
            printf("[prox] worn again after %.1f s: OLED on, EC restored%s\n",
                   (double)away_us / 1e6, was_paused ? ", playback unpaused" : "");
            fflush(stdout);
        }
    } else {
        p->prox_off_since_us = sample.since;
        int64_t away_us = sample.at - sample.since;
        if (!p->prox_off && away_us >= (int64_t)g_cfg.prox_screen_s * 1000000) {
            p->prox_off = 1;
            /* lenses: the launcher clears them itself on removal */
            if (g_disp_set_screen) (void)g_disp_set_screen(0);
            if (p->adaptive_cpu && set_cpu_max_freq("504000\n", NULL, 0) == 0)
                p->cpu_step = -1;
            printf("[prox] away %.1f s: OLED off, power-save (pause threshold %d s)\n",
                   (double)away_us / 1e6, g_cfg.prox_pause_s);
            fflush(stdout);
        }
        /* Pause independently of the longer display power-save threshold. */
        if (!p->prox_paused && g_cfg.prox_pause_s > 0 &&
            away_us >= (int64_t)g_cfg.prox_pause_s * 1000000 &&
            (!sample.uncertain || away_us >= 1500000)) {
            if (!p->buttons->paused && !g_live) {
                p->buttons->paused = 1;
                p->prox_paused = 1;
                printf("[prox] away %.1f s: playback paused (worn again resumes it)\n",
                       (double)away_us / 1e6);
                fflush(stdout);
            }
        }
    }
}

/* Headphones on the phone: an earbud taken out pauses the film, put back in resumes it. */
static void poll_headphones(struct playback *p) {
    int command = xreal_audio_take_remote();
    if (!command || g_live) return;
    if (command == 1) {
        p->prox_paused = 0;             /* putting the glasses back on must not start it */
        p->peek_paused = 0;
        p->buttons->paused = 1;
    } else if (p->prox_off_since_us && g_cfg.prox_pause_s > 0) {
        p->prox_paused = p->buttons->paused;    /* glasses are off: go on when they are worn */
    } else {
        p->buttons->paused = 0;
    }
    printf("[phone-audio] headphones: %s\n", command == 1 ? "pause" : "play");
    fflush(stdout);
}

/* Returns 1 for a new gesture. The first call only remembers the current sequence so a
 * gesture made before the player started is not replayed. */
static int poll_temple_tap(int64_t now, int *count, char *side) {
    static struct tap_pose_shm *sh;
    static int64_t next_open_us;
    static uint32_t last_seq;
    static int primed;
    if (!sh) {
        if (now < next_open_us) return 0;
        next_open_us = now + 2000000;
        int fd = open("/dev/shm/xreal_pose", O_RDONLY);
        if (fd < 0) return 0;
        void *m = mmap(NULL, 4096, PROT_READ, MAP_SHARED, fd, 0);
        close(fd);
        if (m == MAP_FAILED) return 0;
        sh = m;
    }
    uint32_t s1, s2, tseq, cnt, sd;
    int tries = 0;
    do {
        s1 = sh->seq;
        __sync_synchronize();
        tseq = sh->tap_seq;
        cnt = sh->tap_count;
        sd = sh->tap_side;
        __sync_synchronize();
        s2 = sh->seq;
    } while ((s1 != s2 || (s1 & 1)) && ++tries < 8);
    if (tries >= 8) return 0;
    if (!primed) { primed = 1; last_seq = tseq; return 0; }
    if (tseq == last_seq) return 0;
    last_seq = tseq;
    *count = (int)cnt;
    *side = (char)sd;
    return 1;
}

static void peek_set(struct playback *p, int on) {
    if (on == p->peek) return;
    if (on) {
        p->peek = 1;
        p->peek_paused = 0;
        if (!p->buttons->paused && !g_live) {
            p->buttons->paused = 1;
            p->peek_paused = 1;
        }
        lens_signal_peek(1); /* launcher clears the lenses */
        if (g_disp_set_screen) (void)g_disp_set_screen(0); /* black = see-through optics */
        puts("[peek] ON: OLED off, EC clear");
    } else {
        if (g_disp_set_screen) (void)g_disp_set_screen(1);
        restore_eye_layers(p);
        lens_signal_peek(0);
        lens_kick(); /* launcher: brightness + EC */
        if (p->peek_paused) p->buttons->paused = 0;
        p->peek = 0;
        p->peek_paused = 0;
        puts("[peek] OFF: OLED on, EC restored");
    }
    fflush(stdout);
}

/* 2x tap on the LEFT temple toggles peek while a video plays. Resuming playback with a
 * button while peeking also ends the peek (otherwise the film runs on a dark panel). */
static void poll_peek(struct playback *p, int64_t now) {
    int count = 0;
    char side = 0;
    if (poll_temple_tap(now, &count, &side)) {
        printf("[peek] temple tap %dx %c (worn=%d, enabled=%d)\n", count, side, !p->prox_off, g_cfg.peek);
        fflush(stdout);
        if (g_cfg.peek && count == 2 && side == 'L' && !p->prox_off) peek_set(p, !p->peek);
    }
    /* Not only when the peek paused the film itself: if the film was already paused
     * when the peek started, resuming it must bring the picture back too. */
    if (p->peek && !g_live && !p->buttons->paused) {
        p->peek_paused = 0;
        peek_set(p, 0);
    }
}

/* The audio worker is a separate process. Send quantized pose at most 25 Hz,
 * and only while head tracking is selected. Use raw IMU yaw so video FOLLOW
 * and OFF do not alter the sound anchor. */
static void update_spatial_audio(struct playback *p, int64_t now, int force) {
    static int64_t next_pose, pose_retry, missing_since;
    static struct tap_pose_shm *shared_pose;
    static float anchor;
    static int last_mode = -1, sent_mode = -1, last_yaw = 0, pose_source = 0;
    if (g_no_audio || p->audio.urgent < 0) return;
    int mode = g_cfg.audio_mode;
    if (mode != last_mode) {
        if (mode != AUDIO_HEAD && g_audio_imu) {
            xreal_imu_stop(g_audio_imu);
            g_audio_imu = NULL;
        }
        if (mode != AUDIO_HEAD && shared_pose) {
            munmap(shared_pose, 4096);
            shared_pose = NULL;
            pose_retry = 0;
        }
        xreal_imu_keep_tracking(g_imu, g_airmouse != 0 || mode == AUDIO_HEAD);
        g_audio_pose_reset = 1;
        missing_since = 0;
        pose_source = 0;
        last_mode = mode;
        force = 1;
    }
    if (mode != AUDIO_HEAD) {
        if ((force || sent_mode != mode) && xreal_audio_set_spatial(&p->audio, mode, 0) == 0)
            sent_mode = mode;
        return;
    }
    if (!force && now < next_pose) return;
    next_pose = now + 40000;
    uint64_t packets = 0;
    float yaw = 0, pitch = 0, q[4];
    int source = 0;
    /* The global pose daemon already processes the gyro; reuse its fresh
     * quaternion instead of creating another 1 kHz IMU consumer. */
    if (g_imu) {
        xreal_imu_get_stats(g_imu, &packets, &yaw, &pitch);
        if (packets) source = 1;
    } else if (read_shared_pose(&shared_pose, &pose_retry, q, now)) {
        double x = q[0], y = q[1], z = q[2], w = q[3];
        yaw = (float)(atan2(2*(w*y+x*z), 1-2*(x*x+y*y))*57.295779513);
        source = 2;
        missing_since = 0;
        if (g_audio_imu) {
            xreal_imu_stop(g_audio_imu);
            g_audio_imu = NULL;
        }
    } else {
        if (!missing_since) missing_since = now;
        if (!g_audio_imu && now-missing_since >= 500000) {
            g_audio_imu = xreal_imu_start();
            xreal_imu_keep_tracking(g_audio_imu, 1);
            missing_since = now + 2000000; /* retry slowly if the IMU is unavailable */
        }
        xreal_imu_get_stats(g_audio_imu, &packets, &yaw, &pitch);
        if (packets) source = 3;
    }
    if (source && source != pose_source) {
        anchor = yaw - last_yaw;
        pose_source = source;
        printf("[audio] head tracking: %s\n", source == 2 ? "shared pose" : "IMU");
        fflush(stdout);
    }
    if (source && g_audio_pose_reset) {
        anchor = yaw;
        g_audio_pose_reset = 0;
    }
    float relative = source && !g_audio_pose_reset ? yaw-anchor : (force ? 0 : last_yaw);
    while (relative > 180) relative -= 360;
    while (relative < -180) relative += 360;
    float delta = relative - (float)last_yaw;
    while (delta > 180) delta -= 360;
    while (delta < -180) delta += 360;
    int angle = (force || sent_mode != mode || delta >= 1.5f || delta <= -1.5f)
        ? (int)lround(relative) : last_yaw;
    if (angle > 180) angle -= 360;
    if (angle < -180) angle += 360;
    if (force || sent_mode != mode || angle != last_yaw) {
        if (xreal_audio_set_spatial(&p->audio, mode, angle) == 0) {
            sent_mode = mode;
            last_yaw = angle;
        }
    }
}

/* Return early for control requests, including seeks while paused. */
static int wait_for_position(struct playback *p, int64_t due_us) {
    struct video_presenter *presenter = &p->presenter;
    while (!g_quit) {
        if (__atomic_load_n(&presenter->failed, __ATOMIC_ACQUIRE)) return -1;
        poll_buttons(p->buttons);
        int64_t now = now_us();
        poll_proximity(p, now);
        poll_peek(p, now);
        poll_headphones(p);
        update_spatial_audio(p, now, p->buttons->vol_changed);
        int phase_changed = p->buttons->paused != (p->paused_at_us != 0);
        int ui_changed = p->buttons->ui_dirty || p->buttons->vol_changed || phase_changed;
        if (phase_changed) p->stream_report_at = 0;
        if (p->buttons->vol_changed) {
            p->buttons->vol_changed = 0;
            (void)audio_volume(&p->audio, g_cfg.volume);
            if (!g_no_audio) xreal_audio_set_gain(&p->audio, g_cfg.audio_boost);
            if (!g_no_audio) xreal_audio_send_delay(&p->audio, g_cfg.audio_delay_ms);
            if (!g_no_audio) xreal_audio_send_phone_delay(&p->audio, g_cfg.phone_delay_ms);
        }
        if (p->buttons->paused) {
            if (!p->paused_at_us) {
                p->paused_at_us = now;
                p->cpu_headroom_since = 0;
                /* Shared-demuxer audio cannot seek independently of video; keep its position. */
                int64_t audio_seek = (p->stream_seekable && !p->shared_audio) ? now - p->clock_us : -1;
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
        int menu_closed = p->menu_drawn && !p->buttons->menu_open;
        p->menu_drawn = !presenter->started && p->paused_at_us && p->buttons->menu_open;
        if (p->paused_at_us && (p->buttons->resize_dirty || menu_closed || (g_direct && ui_changed))) {
            p->buttons->resize_dirty = 0;
            return 2;
        }
        if (!p->paused_at_us) {
            int64_t position = now - p->clock_us;
            if (position >= due_us) return 1;
            int64_t rem = due_us - position;
            if (rem > 4000) wait_for_playing_input(p->buttons, (int)((rem - 1000) / 1000));
            else usleep(rem > 500 ? (useconds_t)(rem - 300) : 200);
            continue;
        }
        wait_for_paused_input(p, now_us());
    }
    return 0;
}

/* Without a presenter thread the playback loop draws the overlays itself. */
static int planar_ui(const struct playback *p, int64_t now) {
    return p->buttons->paused || now < p->progress_until || p->buttons->menu_open ||
        now < p->buttons->hud_until;
}

/* Call after the picture is in d->planar. */
static void draw_planar_ui(struct playback *p, struct display *d, int64_t pts, int64_t now) {
    if (p->buttons->paused || now < p->progress_until) draw_progress(d, p->title, pts, p->duration);
    if (p->buttons->menu_open) draw_menu(d, p->buttons, &g_cfg);
    else if (now < p->buttons->hud_until) draw_hud(d, p->buttons, g_cfg.volume);
    p->buttons->ui_dirty = 0;
}

struct planar_frame {
    struct video *video;
    struct display *display;
    struct video_image *image;
};

static int render_planar_frame(void *ctx, uint8_t *dst) {
    struct planar_frame *frame = ctx;
    xreal_vdec_cpu_reads(frame->video->hardware_decoder, frame->video->frame);
    if (xreal_game && xreal_copy_i420_1080(&frame->video->fast_scaler, frame->video->frame, dst, 0))
        return 0;
    struct display target = *frame->display;
    target.planar = dst;
    return prepare_video(frame->video, &target, frame->image);
}

/* The server or the network went away. FFmpeg reports it as an error or as an early end. */
static int input_lost(const struct video *v, int64_t position) {
    if (g_quit || g_live || !v->format) return 0;
    /* After a broken connection the demuxer reports an error at the real end too. */
    if (v->input_failed || xreal_vdec_input_failed(v->hardware_decoder))
        return v->format->duration <= 0 || position < v->format->duration - AV_TIME_BASE;
    /* The error of a read that worked the second time stays there: at the real end it means nothing. */
    const AVIOContext *pb = v->format->pb;
    return pb && pb->error < 0 && pb->error != AVERROR_EOF && v->format->duration > 0 &&
        position < v->format->duration - 5 * (int64_t)AV_TIME_BASE;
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

    /* fMP4/HLS from the phone's transcoder (a new init segment every 6 s) reports the
     * 90 kHz timescale as the frame rate: that read as a 60 fps source and every second
     * frame was dropped (30 -> 15 fps). Only believe 5..121 fps; 30 otherwise. */
    AVRational fps = v->stream->avg_frame_rate;
    if (fps.num <= 0 || fps.den <= 0 || fps.num > 121LL * fps.den || fps.num < 5LL * fps.den)
        fps = v->stream->r_frame_rate;
    if (fps.num <= 0 || fps.den <= 0 || fps.num > 121LL * fps.den || fps.num < 5LL * fps.den) {
        printf("Frame rate %d/%d is not plausible: assuming 30 fps\n", fps.num, fps.den);
        fps = (AVRational){30, 1};
    }
    int64_t interval = fps.num > 0 && fps.den > 0 ?
        av_rescale_q(1, av_inv_q(fps), AV_TIME_BASE_Q) : AV_TIME_BASE / 30;
    if (interval < 10000 || interval > AV_TIME_BASE) interval = AV_TIME_BASE / 30;
    /* A presented frame costs about 17 ms at the clock this box is pinned to (1584 MHz):
     * scaling to the panel plus handing it to the VO. That is the whole budget of a 60 Hz
     * source, so frames came and went at random. Presenting every second frame of a 50/60
     * stream gives each picture 33 ms and costs half the CPU; the decoded frame is simply
     * not converted. 60 fps material is rare here, so halve by default. */
    int present_stride = 1;
    double src_fps = fps.num > 0 && fps.den > 0 ? (double)fps.num / (double)fps.den : 0;
    /* Keep the live stream path's low-latency every-frame presentation intact. */
    if (!g_live && !d->compositor_yuv && src_fps > 34.0) present_stride = 2;
    const char *stride_env = getenv("XREAL_PRESENT_STRIDE");
    if (!g_live && stride_env && *stride_env) {
        int s = atoi(stride_env);
        if (s >= 1 && s <= 4) present_stride = s;
    }
    if (present_stride > 1) {
        printf("Presenting every %d%s frame of a %.2f fps source\n",
               present_stride, present_stride == 2 ? "nd" : "th", src_fps);
        fflush(stdout);
    }
    /* Compositor YUV needs ~5 ms of CPU per picture, so files up to 60 fps can leave the
     * top step too. Live input has no slack to measure and keeps its startup clock. */
    int compositor_file = d->compositor_yuv && !g_live;
    if (p->adaptive_cpu && g_live && xreal_game == GAME_H264 && v->hardware_decoder) {
        const char *step = getenv("XREAL_GAME_CPU");
        p->game_step = step ? (int)strtol(step, NULL, 10) : CPU_GAME;
        if (p->game_step < 0 || p->game_step > CPU_SW_HD) p->game_step = 0;
    }
    int64_t max_adaptive_fps = compositor_file ? 60 : 30;
    p->adaptive_cpu = p->adaptive_cpu && v->hardware_decoder && (!d->planar || compositor_file) &&
        fps.num > 0 && fps.den > 0 && (int64_t)fps.num <= (max_adaptive_fps + 1) * fps.den;
    p->cpu_floor = v->stream->codecpar->width <= 1280 && v->stream->codecpar->height <= 720 ? 0 : 1;
    if (compositor_file && (src_fps > 31.0 || depth3d_enabled())) p->cpu_floor = CPU_DEPTH;
    int audio_index = v->audio_stream_index;
    if (!g_no_audio && !g_audio_url && audio_index < 0)
        audio_index = av_find_best_stream(v->format, AVMEDIA_TYPE_AUDIO, -1, -1, NULL, 0);
    p->audio_channels = g_no_audio ? 0 : g_audio_url ? -1 : audio_index >= 0
        ? v->format->streams[audio_index]->codecpar->ch_layout.nb_channels : 0;
    if (audio_index >= 0 && !p->audio_channels && !g_no_audio) p->audio_channels = -1;
    /* The adaptive ladder above was measured with the hardware decoder, where even
     * 504 MHz kept 1080p30 on time. Software decoding lives on another planet: the
     * same 1080p H.264 needs 95 ms/frame at 504 MHz and 40 ms at 1584, VP9 1080p
     * 123 vs 48, VP9 720p 63 vs 22 (bench, 4 threads). The daemon leaves DP video
     * at 504, so pin the top step and never step down while decoding in software. */
    if (!v->hardware_decoder) {
        int step = v->stream->codecpar->width <= 1280 && v->stream->codecpar->height <= 720
            ? CPU_FAST : CPU_SW_HD;
        p->adaptive_cpu = 1;
        p->cpu_floor = step;
        playback_cpu_step(p, step);
    }
    if (p->adaptive_cpu && p->paused_at_us && g_cfg.dof_mode == XREAL_DOF_OFF)
        playback_cpu_step(p, CPU_IDLE);
    g_direct = g_live && d->rgb565 && d->num_buffers >= 4 &&
               access("/usrdata/opt/var/nodirect", F_OK) != 0;
    for (int i = 0; i < d->num_buffers; i++) if (!d->cached_pixels[i]) g_direct = 0;
    int (*submit_planes)(int (*)(void *, uint8_t *), void *) = NULL;
    if (d->compositor_yuv && g_live && xreal_game == GAME_H264 &&
        getenv("XREAL_STEAM_AU") && !getenv("XREAL_DISABLE_PLANES"))
        submit_planes = dlsym(RTLD_DEFAULT, "xreal_comp_render_i420");
    int scanout = submit_planes && g_stretch && !getenv("XREAL_DISABLE_SCANOUT");
    if (d->compositor_yuv && !g_live && !xreal_game && !getenv("XREAL_DISABLE_PLANES")) {
        d->finish_i420 = dlsym(RTLD_DEFAULT, "xreal_comp_finish_i420");
        if (d->finish_i420) d->prepare_i420 = dlsym(RTLD_DEFAULT, "xreal_comp_prepare_i420");
    }
    xreal_vdec_allow_live_drop(v->hardware_decoder, xreal_game == GAME_H264 && !g_direct);
    printf("[player] %s (%d display buffers)\n",
           g_direct ? "direct conversion into display buffers (no compose copy)" : "copy path",
           d->num_buffers);
    fflush(stdout);
    p->shared_audio = v->audio_sink != NULL;
    int64_t last_pts = -interval;
    int64_t next_hw_pts = 0;
    int64_t last_hw_pts = AV_NOPTS_VALUE;
    int64_t last_rendered_at = 0;
    int64_t seek_to = 0;
    int64_t dt_min = INT64_MAX, dt_max = 0, dt_sum = 0;
    int dt_count = 0, dt_spikes = 0;
    int shown = 0, dropped = 0, present_index = 0;
    int resharpen = 0;   /* the menu was open: DISTANCE may have changed */
    int result = 0, image_index = 0, paused_seek = 0, sync_stream_seek = 0, seek_notice = 0;

    while (!g_quit && (!p->end_us || now_us() < p->end_us)) {
        if (p->stream_status >= 0 && !p->stream_seekable) {
            p->buttons->seek_delta = 0;
            p->buttons->seek_absolute_us = -1;
            p->buttons->seek_notice = 0;
        }
        /* once per menu visit: a stream that cannot seek stays as it is */
        if (p->buttons->menu_open) resharpen = 1;
        else if (resharpen) {
            resharpen = 0;
            if (p->have_frame && !p->buttons->seek_delta && p->buttons->seek_absolute_us < 0 &&
                last_pts >= 0 && decoder_size_too_small(v)) p->buttons->seek_absolute_us = last_pts;
        }
        if (p->buttons->seek_delta || p->buttons->seek_absolute_us >= 0) {
            /* Coalesce rapid multi-tap seeks (~140 ms window) so multiple taps perform
             * ONE single hardware decoder reset + NFS seek instead of N resets. */
            if (p->buttons->seek_absolute_us < 0 && p->buttons->seek_delta != 0) {
                while (!g_quit && p->buttons->seek_absolute_us < 0 &&
                       now_us() - p->buttons->seek_last_tap_us < 140000LL) {
                    set_presenter_ui(&p->presenter, p->buttons);
                    usleep(15000);
                    poll_buttons(p->buttons);
                }
            }
            int is_relative = (p->buttons->seek_absolute_us < 0);
            int delta_sec = p->buttons->seek_delta;
            int64_t at = (p->paused_at_us ? p->paused_at_us : now_us()) - p->clock_us;
            int64_t target = !is_relative ? p->buttons->seek_absolute_us :
                at + (int64_t)delta_sec * (int64_t)AV_TIME_BASE;
            p->buttons->seek_delta = 0;
            p->buttons->seek_absolute_us = -1;
            int notice = p->buttons->seek_notice;
            p->buttons->seek_notice = 0;
            seek_notice = 0;
            if (target < 0) target = 0;
            if (duration > 0 && target >= duration) {
                target = duration > interval ? duration - interval : 0;
            }
            int64_t ts = av_rescale_q(target + v->origin_us, AV_TIME_BASE_Q, v->stream->time_base);
            boost_playback_cpu(p);
            /* Drain shared audio while joining the demux worker. Its packet pipe
             * can otherwise fill while audio is paused during a seek. */
            if (p->shared_audio && audio_update(&p->audio, now_us() - at, 1, -1) != 0)
                return -1;
            v->prefetched = 0;
            if (v->hardware_decoder && !g_live) {
                int w, h;
                ask_decoder_size(v->stream->codecpar->width, v->stream->codecpar->height, &w, &h);
            }
            if (v->hardware_decoder) xreal_vdec_prepare_seek(v->hardware_decoder);
            else sw_stop(v);   /* the worker owns the codec and the format context */
            /* Fast keyframe seek: forward interactive seeks use flag=0 (next keyframe >= target)
             * so wide GOPs never snap backwards; backward seeks use AVSEEK_FLAG_BACKWARD. */
            int seek_flags = (is_relative && delta_sec > 0) ? 0 : AVSEEK_FLAG_BACKWARD;
            int seek_ok = (av_seek_frame(v->format, v->stream->index, ts, seek_flags) == 0);
            int forward_fallback = !seek_ok && seek_flags == 0;
            if (forward_fallback) {
                seek_ok = (av_seek_frame(v->format, v->stream->index, ts, AVSEEK_FLAG_BACKWARD) == 0);
            }
            if (seek_ok) {
                __atomic_store_n(&p->presenter.next_video_us, 0, __ATOMIC_RELAXED);
                if (v->audio_sink) xreal_audio_flush_packets(v->audio_sink);
                if (v->hardware_decoder) {
                    if ((v->decoded || !g_live) && xreal_vdec_reset(v->hardware_decoder) != 0) return -1;
                    next_hw_pts = target;
                    last_hw_pts = AV_NOPTS_VALUE;
                } else {
                    avcodec_flush_buffers(v->codec);
                }
                v->draining = v->input_failed = 0;
                last_pts = target - interval;
                last_rendered_at = 0;
                /* For interactive relative seeks: display the VERY FIRST decoded keyframe
                 * immediately (desktop-fast seek, no 150-300 discarded frames!) and anchor
                 * audio + clock to that keyframe's exact pts via sync_stream_seek = 1. */
                seek_to = is_relative && !forward_fallback ? 0 : target;
                seek_notice = notice;
                paused_seek = p->paused_at_us != 0;
                sync_stream_seek = is_relative || p->shared_audio || p->stream_status >= 0;
                p->progress_until = now_us() + 3 * (int64_t)AV_TIME_BASE;
                p->clock_us = (p->paused_at_us ? p->paused_at_us : now_us()) - target;
                /* For relative keyframe seeks on standalone files, defer the audio seek
                 * until the first keyframe arrives (below) so we do ONE exact audio seek
                 * instead of two. */
                if (!is_relative || p->shared_audio) {
                    if (audio_update(&p->audio, p->clock_us,
                                           p->shared_audio || (!p->paused_at_us && !sync_stream_seek), target) != 0) {
                        puts("Cannot send seek to the XREAL audio worker");
                        return -1;
                    }
                }
            } else if (p->shared_audio &&
                       audio_update(&p->audio, p->clock_us, !p->paused_at_us,
                                    -1) != 0) {
                return -1;
            }
        }

        /* Live: a still app screen sends no frames for a long time. Keep the temple keys,
         * the menu and quitting alive meanwhile instead of blocking on the next picture
         * (single clicks and the long press were lost while the screen did not change). */
        if (g_live && p->have_frame && v->hardware_decoder && !v->prefetched) {
            while (!g_quit && !xreal_vdec_wait(v->hardware_decoder, xreal_game ? 8 : 30)) {
                if (p->end_us && now_us() >= p->end_us) {
                    __atomic_store_n(&xreal_io_abort, 1, __ATOMIC_RELAXED);
                    break;
                }
                if (wait_for_position(p, now_us() - p->clock_us + 1) < 0) return -1;
            }
            if (g_quit || (p->end_us && now_us() >= p->end_us)) break;
        }
        int64_t decode_start = now_us();
        /* Live screens and the hardware path keep their own pacing; only ordinary file
         * playback decodes one frame ahead in the worker. */
        if (!v->hardware_decoder && !g_live) result = sw_take(v, p->buttons);
        else result = decode_video(v);
        v->decode_us += now_us() - decode_start;
        if (result > 0) v->decoded++;
        if (result == 0 && !g_quit && !g_live && shown > 1 && p->stream_seekable && !input_lost(v, last_pts)) {
            /* The last picture stays while the sound ends. Rewinding from here used to close the
             * film, and so did the menu during a pause. */
            int64_t end = last_pts + interval;
            if (p->audio.control >= 0 && duration > end) end = duration;
            int waited;
            do waited = wait_for_position(p, end); while (waited == 2);
            if (waited < 0) return -1;
            if (!waited && !g_quit && (p->buttons->seek_delta || p->buttons->seek_absolute_us >= 0)) continue;
            break;
        }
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
        if (seek_notice == 1 || seek_notice == 2) {
            snprintf(p->buttons->hud_text, sizeof(p->buttons->hud_text), "%s",
                     seek_notice == 1 ? "AD SKIPPED" : "INTRO SKIPPED");
            p->buttons->hud_until = now_us() + 2500000LL;
            p->buttons->ui_dirty = 1;
            seek_notice = 0;
        }
        if (sync_stream_seek) {
            sync_stream_seek = 0;
            p->clock_us = (p->paused_at_us ? p->paused_at_us : now_us()) - pts;
            if (audio_update(&p->audio, p->clock_us, !p->paused_at_us,
                             p->shared_audio ? -1 : pts) != 0)
                return -1;
        }
        if (!p->have_frame) {
            /* Anchor playback clock after initial hardware decoder pre-buffering. */
            int64_t anchor = p->paused_at_us ? p->paused_at_us : now_us();
            p->clock_us = anchor - pts;
            p->progress_until = 0;
            if (max_secs > 0) p->end_us = anchor + max_secs * (int64_t)AV_TIME_BASE;
            if (audio_update(&p->audio, p->clock_us, !p->paused_at_us, -1) != 0) return -1;
        } else if (g_live && !p->shared_audio) {
            /* Live screen stream: show every frame as soon as it is decoded. */
            p->clock_us = now_us() - pts;
            tune_game_cpu(p, xreal_vdec_skipped(v->hardware_decoder));
        } else {
            /* The clock stands still in a pause: after a seek there the next pictures are not late. */
            int64_t now = p->paused_at_us ? p->paused_at_us : now_us();
            if (now - p->clock_us - pts > (int64_t)present_stride * 2 * interval &&
                now - last_rendered_at < (int64_t)present_stride * 2 * interval) {
                playback_cpu_drop(p);
                dropped++;
                last_pts = pts;
                continue;
            }
        }
        /* Halved presentation: the decoded frame is dropped before the expensive scale,
         * so a 60 fps stream costs the same CPU as a 30 fps one. */
        if (present_stride > 1 && (present_index++ % present_stride) != 0) {
            last_pts = pts;
            continue;
        }
        /* Scale the next frame while the presenter keeps tracking on the current image. */
        struct video_image *image = &v->images[image_index];
        static int direct_next;
        if (g_direct) direct_next = (direct_next + 1) % d->num_buffers;   /* never the one on screen */
        image->buffer = g_direct ? direct_next : -1;
        if (p->presenter.started && p->have_frame && !p->paused_at_us)
            __atomic_store_n(&p->presenter.next_video_us, vsync_slot(p->clock_us + pts - g_lead_us),
                             __ATOMIC_RELAXED);
        int64_t prepare_start = now_us();
        /* The compositor calls render_planar_frame before returning. The
         * decoder keeps the source valid until the next wait or decode. */
        int planes = submit_planes && !p->presenter.started && !planar_ui(p, prepare_start);
        if (!planes) {
            struct planar_frame movie = {v, d, image};
            d->prepared_i420 = d->prepare_i420 && !p->presenter.started && !planar_ui(p, prepare_start) &&
                !d->prepare_i420(render_planar_frame, &movie);
            if (!d->prepared_i420 && prepare_video(v, d, image) != 0) return -1;
        }
        v->prepare_us += now_us() - prepare_start;
        if (g_live) {
            static int64_t report_at, prep0, dec0, frames0;
            static int skipped0;
            int64_t t = now_us();
            if (!report_at) { report_at = t + 5000000; prep0 = v->prepare_us; dec0 = v->decode_us; frames0 = v->decoded;
                              skipped0 = xreal_vdec_skipped(v->hardware_decoder); }
            else if (t >= report_at) {
                double elapsed = (t - report_at + 5000000) / 1e6;
                double n = (double)(v->decoded - frames0), shown = (double)g_st_shown;
                int skipped = xreal_vdec_skipped(v->hardware_decoder);
                double w_read = 0, w_hw = 0, w_copy = 0;
                if (v->hardware_decoder) xreal_vdec_take_stats(v->hardware_decoder, &w_read, &w_hw, &w_copy);
                printf("[live] worker per picture: read %.1f, decoder %.1f, copy %.1f ms\n", w_read, w_hw, w_copy);
                printf("[live] %.1f fps in (+%.1f late dropped), %.1f shown, %lld cursor redraws | per frame: decode wait %.1f, "
                       "prepare %.1f, compose %.1f, flush %.1f, show %.1f ms\n",
                       n / elapsed, (skipped - skipped0) / elapsed, shown / elapsed, (long long)g_st_poses,
                       n ? (v->decode_us - dec0) / 1000.0 / n : 0, n ? (v->prepare_us - prep0) / 1000.0 / n : 0,
                       (shown + g_st_poses) ? g_st_compose / 1000.0 / (shown + g_st_poses) : 0,
                       (shown + g_st_poses) ? g_st_flush / 1000.0 / (shown + g_st_poses) : 0,
                       (shown + g_st_poses) ? g_st_show / 1000.0 / (shown + g_st_poses) : 0);
                fflush(stdout);
                g_st_compose = g_st_flush = g_st_show = g_st_shown = g_st_poses = 0;
                report_at = t + 5000000; prep0 = v->prepare_us; dec0 = v->decode_us; frames0 = v->decoded;
                skipped0 = skipped;
            }
        }
        if (p->have_frame && !paused_seek) {
            int resized = 0;
            for (;;) {
                tune_playback_cpu(p, p->clock_us + pts - g_lead_us, interval);
                /* with a presenter, hand the frame over mid-refresh (vsync_slot) */
                int64_t due = pts - g_lead_us;
                if (p->presenter.started) due = vsync_slot(p->clock_us + due) - p->clock_us;
                result = wait_for_position(p, due);
                if (result < 0) return -1;
                if (result == 2) {
                    /* Screen size / distance or overlay changed while paused: re-scale and show immediately. */
                    if (g_direct) {
                        direct_next = (direct_next + 1) % d->num_buffers;
                        image->buffer = direct_next;
                    }
                    if (prepare_video(v, d, image) != 0) return -1;
                    if (p->presenter.started) {
                        if (present_new_image(&p->presenter, image, p->buttons, last_pts,
                                              duration, p->progress_until) != 0) return -1;
                        image_index ^= 1;
                        image = &v->images[image_index];
                        if (g_direct) direct_next = (direct_next + 1) % d->num_buffers;
                        image->buffer = g_direct ? direct_next : -1;
                        resized = 1;
                    } else {
                        if (d->planar) draw_planar_ui(p, d, last_pts, now_us());
                        if (show_frame(d) != 0) return -1;
                        resized = 1;   /* the overlay is painted into this picture */
                    }
                    continue;
                }
                break;
            }
            if (result == 0) {
                if (!g_quit && (p->buttons->seek_delta || p->buttons->seek_absolute_us >= 0)) continue;
                break;
            }
            if (resized && prepare_video(v, d, image) != 0) return -1;
        }
        last_pts = pts;
        int64_t submit_begin = now_us();
        if (p->presenter.started) {
            int64_t next_video = p->paused_at_us ? 0 : vsync_slot(p->clock_us + pts + interval - g_lead_us);
            __atomic_store_n(&p->presenter.next_video_us, next_video, __ATOMIC_RELAXED);
            if (present_new_image(&p->presenter, image, p->buttons, pts,
                                  duration, p->progress_until) != 0) return -1;
            image_index ^= 1;
        } else {
            int overlay = planar_ui(p, submit_begin);
            struct planar_frame frame = {v, d, image};
            int published = scanout && planes && !overlay && xreal_vdec_publish(v->hardware_decoder, v->frame);
            if (!published && (!planes || overlay || submit_planes(render_planar_frame, &frame))) {
                if (planes && prepare_video(v, d, image) != 0) return -1;
                if (overlay) {
                    /* A key pressed while waiting: the prepared picture is in the compositor. */
                    if (d->prepared_i420 && prepare_video(v, d, image) != 0) return -1;
                    draw_planar_ui(p, d, pts, submit_begin);
                }
                if (show_frame(d) != 0) return -1;
            }
        }
        paused_seek = 0;
        int64_t submitted_at = now_us();
        if (p->have_frame && !p->paused_at_us && submitted_at - (p->clock_us + pts - g_lead_us) > interval / 4)
            boost_playback_cpu(p);
        if (!p->presenter.started) {
            v->submit_us += submitted_at - submit_begin;
            if (g_live) {
                g_st_show += submitted_at - submit_begin;
                g_st_shown++;
            }
        }
        if (last_rendered_at > 0) {
            int64_t dt = submitted_at - last_rendered_at;
            if (dt < dt_min) dt_min = dt;
            if (dt > dt_max) dt_max = dt;
            dt_sum += dt;
            dt_count++;
            int64_t expected = interval * present_stride;
            if (dt > expected + expected / 2) dt_spikes++;
        }
        last_rendered_at = submitted_at;
        if (!p->have_frame) { printf("[t %lld] first picture on screen\n", (long long)(now_us() / 1000)); fflush(stdout); }
        p->have_frame = 1;
        p->stream_position = pts >= 0 ? pts : 0;
        film_size(v, &p->stream_width, &p->stream_height);
        report_stream(p, p->paused_at_us ? STREAM_PAUSED : STREAM_PLAYING, submitted_at);
        shown++;
    }
    if (result <= 0 && input_lost(v, last_pts)) {
        printf("Reading the film stopped at %lld ms\n", (long long)(p->stream_position / 1000));
        fflush(stdout);
        sw_stop(v);
        p->input_lost = 1;
        return -1;
    }
    if (result < 0) {
        p->hardware_decode_failed = v->hardware_decoder != NULL;
        puts("Video decoder failed");
        return -1;
    }

    /* A still picture (JPG/PNG): one frame and no sound. The audio worker is started
     * for every file and no longer reports whether the file has audio, so ask the
     * container itself; otherwise a photo closed right after its first frame. */
    int no_audio = p->audio.control < 0 ||
                   (!g_audio_url && v->format &&
                    av_find_best_stream(v->format, AVMEDIA_TYPE_AUDIO, -1, -1, NULL, 0) < 0);
    if (!g_quit && shown == 1 && !dropped && no_audio) {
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
    if (!g_quit) sw_stop(v);
    if (shown && v->decoded && !d->planar)
        printf("Mean milliseconds: acquire %.1f, prepare %.1f, submit %.1f\n",
               v->decode_us / (1000.0 * v->decoded), v->prepare_us / (1000.0 * shown),
               v->submit_us / (1000.0 * shown));
    if (dt_count > 0)
        printf("Present interval (ms): min %.1f, avg %.1f, max %.1f, spikes(>1.5x) %d/%d\n",
               dt_min / 1000.0, dt_sum / (1000.0 * dt_count), dt_max / 1000.0, dt_spikes, dt_count);
    printf("Shown %d frames, dropped %d late frames.\n", shown, dropped + (g_live ? xreal_vdec_skipped(v->hardware_decoder) : 0));
    printf("Per frame: decode %.2f ms, prepare %.2f ms, submit %.2f ms (interval %.2f ms)\n",
           v->decoded ? v->decode_us / 1000.0 / v->decoded : 0.0,
           shown ? v->prepare_us / 1000.0 / shown : 0.0,
           shown ? v->submit_us / 1000.0 / shown : 0.0, interval / 1000.0);
    fflush(stdout);
    if (!g_quit && shown && !p->end_us && result == 0 && duration > 0 &&
        p->stream_position + 2 * interval >= duration) p->stream_position = duration;
    return shown || g_quit ? 0 : -1;
}

/* dpgdc releases its input pool after switching off DP. Only restore
 * a display which this player paused. Launcher-owned pauses stay intact. */
static int game_dp_mode(int pause) {
    int fd = open("/tmp/dp.mode", O_RDWR);
    if (fd < 0) return 0;
    char mode[8] = {0};
    int len = read(fd, mode, sizeof(mode) - 1);
    const char *before = pause ? "on\n" : "off\n";
    const char *after = pause ? "off\n" : "on\n";
    int changed = len == (int)strlen(before) && !strcmp(mode, before) &&
                  pwrite(fd, after, strlen(after), 0) == (ssize_t)strlen(after);
    if (changed && !pause) (void)ftruncate(fd, strlen(after));
    close(fd);
    if (changed && pause) usleep(400000);
    return changed;
}

static long mmz_remain_kb(void) {
    FILE *f = fopen("/proc/media-mem", "r");
    if (!f) return -1;
    char line[256];
    long kb = -1;
    while (fgets(line, sizeof(line), f)) {
        char *p = strstr(line, "remain=");
        if (p) { kb = strtol(p + 7, NULL, 10); break; }
    }
    fclose(f);
    return kb;
}

/* Hardware 1080p wants ~57 MB MMZ and then the display pool. While the host DP picture
 * is active, VB pool 6 (25 MB) holds that room; the launcher's /tmp/dp.mode handshake
 * makes dpgdc release it. Do the same from the player so a video started outside the
 * menu (portal, file manager) still gets the hardware decoder instead of software.
 * Returns 1 when this call paused a running DP (restore with game_dp_mode(0)). */
static int ensure_decoder_memory(int width, int height) {
    long need = (int64_t)width * height > 1280 * 720 ? 70000 : 44000;
    long free_kb = mmz_remain_kb();
    if (free_kb < 0 || free_kb >= need) return 0;
    printf("[player] MMZ free %ld KB < %ld KB for %dx%d: pausing DP for the decoder\n",
           free_kb, need, width, height);
    fflush(stdout);
    int paused = game_dp_mode(1);
    /* No transition means no pool release to wait for in the portal. */
    if (!paused && xreal_game == GAME_H264 && getenv("XREAL_STEAM_AU")) return 0;
    /* Steam's receiver holds DP off across changes of H.264 parameters.
     * With Depth 3D active the available pool settles near 60 MB. Check
     * the actual free memory twice before proceeding. Keep the original
     * two-second budget if it is still low or keeps changing. */
    int steam = xreal_game == GAME_H264 && getenv("XREAL_STEAM_AU");
    int step = steam ? 25000 : 100000, settled = 0;
    for (int elapsed = 0; elapsed < 2000000 && !g_quit; elapsed += step) {
        long previous = free_kb;
        free_kb = mmz_remain_kb();
        if (free_kb >= need) break;
        if (steam && elapsed && free_kb >= 60000 && free_kb == previous) break;
        /* Files: with Depth 3D on, 60 MB is all there is. Stop once it no longer grows. */
        settled = free_kb >= 50000 && free_kb == previous ? settled + 1 : 0;
        if (!steam && settled >= 3) break;
        usleep(step);
    }
    printf("[player] MMZ free after DP pause: %ld KB (need %ld KB)\n", free_kb, need);
    fflush(stdout);
    return paused;
}

/* In Steam, the parent can keep event0 open between H.264 decoders.
 * Acknowledge the grab on the reverse side of the video socket. Older
 * receivers provide no descriptor and use the original per-player grab. */
static int open_player_buttons(void) {
    const char *key = xreal_game == GAME_H264 && getenv("XREAL_STEAM_AU")
        ? getenv("XREAL_STEAM_BUTTONS") : NULL;
    int fd = -1, held = 0;
    if (key && (!strncmp(key, "held:", 5) || !strncmp(key, "open:", 5))) {
        char *end;
        long n = strtol(key + 5, &end, 10);
        if (!*end && n > 2 && n <= INT32_MAX) {
            int flags = fcntl((int)n, F_GETFL);
            if (flags >= 0 && (flags & O_NONBLOCK)) {
                fd = (int)n;
                held = key[0] == 'h';
            }
        }
    }
    int shared = fd >= 0;
    if (!shared) fd = open("/dev/input/event0", O_RDONLY | O_NONBLOCK);
    if (fd < 0) return -1;
    if (!held && ioctl(fd, EVIOCGRAB_REQ, 1) != 0) {
        close(fd);
        return -1;
    }
    if (shared) {
        struct input_event_64 events[16];
        for (int i=0; i<16 && read(fd, events, sizeof events)>0; ++i) {}
        (void)send(STDIN_FILENO, "K", 1, MSG_NOSIGNAL | MSG_DONTWAIT);
    }
    return fd;
}

#include "steam_menu.h"
int main(int argc, char **argv) {
    if (argc >= 2 && (!strcmp(argv[1], "--steam-menu") || !strcmp(argv[1], "--steam-auto") ||
                      !strcmp(argv[1], "--steam-pin"))) return steam_menu(argc, argv);
    printf("[t %lld] player start\n", (long long)(now_us() / 1000));
    load_config();
    xreal_audio_set_delay_ms(g_cfg.audio_delay_ms);
    xreal_audio_set_phone_delay_ms(g_cfg.phone_delay_ms);
    g_stretch = g_cfg.stretch;
    g_rgb565 = g_cfg.rgb565;

    int stream_control = -1, stream_status = -1, audio_track = -1, start_paused = 0, report_tracks = 0;
    int64_t start_ms = -1, intro_start_ms = -1, intro_end_ms = -1;
    int native_yuv = 0, hardware_decode = 1, reorder_depth = 1;
    g_live = getenv("XREAL_LIVE") && getenv("XREAL_LIVE")[0] == '1';
    g_airmouse = g_live ? 2 : 0;
    if (g_live && access("/usrdata/opt/var/nocache", F_OK) == 0) g_nocache = 1;
    g_vo_scale = getenv("XREAL_VO_SCALE") && getenv("XREAL_VO_SCALE")[0] == '1';
    if (g_live && ((getenv("XREAL_ZEROCOPY") && getenv("XREAL_ZEROCOPY")[0] == '1') ||
                   access("/usrdata/opt/var/zerocopy", F_OK) == 0)) {
        /* Decoder VB blocks can deadlock the firmware /dev/vo CUSE ioctl.
         * Submit only frames allocated by the display service. */
        puts("Zero-copy requested: using hardware decoding with display-owned buffers");
    }
    while (argc > 1) {
        if (strcmp(argv[1], "--vdec-probe") == 0) return xreal_vdec_probe();
        if (!strcmp(argv[1], "--game")) xreal_game = GAME_H264;
        else if (!strcmp(argv[1], "--game-hevc")) { xreal_game = GAME_H264; xreal_game_hevc = 1; }
        else if (!strcmp(argv[1], "--game-ts")) xreal_game = GAME_TS;
        else if (strcmp(argv[1], "--yuv") == 0) native_yuv = 1;
        else if (strcmp(argv[1], "--hwdecode") == 0) hardware_decode = 1;
        else if (strcmp(argv[1], "--swdecode") == 0) hardware_decode = 0;
        else if (strcmp(argv[1], "--reorder") == 0) reorder_depth = 4;
        else if (strcmp(argv[1], "--no-reorder") == 0) reorder_depth = 1;
        else if (strcmp(argv[1], "--stretch") == 0) g_stretch = 1;
        else if (strcmp(argv[1], "--nocache") == 0) g_nocache = 1;
        else if (strcmp(argv[1], "--rgb565") == 0) g_rgb565 = 1;
        else if (strcmp(argv[1], "--argb") == 0) g_rgb565 = 0;
        else if (strcmp(argv[1], "--pause-pilot") == 0) { /* Compatibility: now the default. */ }
        else if (strcmp(argv[1], "--start-paused") == 0) start_paused = 1;
        else if (strcmp(argv[1], "--report-audio") == 0) report_tracks = 1;
        else if (strcmp(argv[1], "--no-audio") == 0) g_no_audio = 1;
        else if (strcmp(argv[1], "--audio-mode") == 0 && argc > 2) {
            if (!strcmp(argv[2], "stereo")) g_cfg.audio_mode = AUDIO_STEREO;
            else if (!strcmp(argv[2], "3d")) g_cfg.audio_mode = AUDIO_3D;
            else if (!strcmp(argv[2], "head")) g_cfg.audio_mode = AUDIO_HEAD;
            else if (!strcmp(argv[2], "mute")) g_cfg.audio_mode = AUDIO_MUTE;
            else return 1;
            argc--; argv++;
        }
        else if (strcmp(argv[1], "--audio-url") == 0 && argc > 2) { g_audio_url = argv[2]; argv++; argc--; }
        else if (argc > 2 && (!strcmp(argv[1], "--control-fd") ||
                 !strcmp(argv[1], "--status-fd") || !strcmp(argv[1], "--start-ms") ||
                 !strcmp(argv[1], "--audio-track") || !strcmp(argv[1], "--intro-start-ms") ||
                 !strcmp(argv[1], "--intro-end-ms"))) {
            char *end;
            long value = strtol(argv[2], &end, 10);
            if (!argv[2][0] || *end || value < 0 || value > INT32_MAX) return 1;
            if (!strcmp(argv[1], "--control-fd")) stream_control = (int)value;
            else if (!strcmp(argv[1], "--status-fd")) stream_status = (int)value;
            else if (!strcmp(argv[1], "--audio-track")) audio_track = (int)value;
            else if (!strcmp(argv[1], "--intro-start-ms")) intro_start_ms = value;
            else if (!strcmp(argv[1], "--intro-end-ms")) intro_end_ms = value;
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
        puts("Usage: xreal_miniplay --demo [seconds] | xreal_miniplay [--game | --game-hevc | --game-ts] [--hwdecode] [--audio-mode stereo|3d|head|mute] [--argb] [--stretch] <media> [seconds]");
        return 1;
    }

    if (xreal_game) {
        if (start_paused || start_ms > 0 || g_audio_url || !strcmp(argv[1], "--demo")) {
            puts("Game input requires live video without seeks or a separate audio clock");
            return 1;
        }
        start_ms = -1;
        g_live = 1;
        g_airmouse = 0;
        if (xreal_game == GAME_H264) g_no_audio = 1;
        printf("[game] %s\n", xreal_game == GAME_TS ? "MPEG-TS shared timestamps" : xreal_game_hevc ? "Annex B HEVC video only" : "Annex B video only");
    }
    if (stream_control >= 0) {
        int flags = fcntl(stream_control, F_GETFL);
        if (flags < 0 || fcntl(stream_control, F_SETFL, flags | O_NONBLOCK) < 0) {
            puts("Cannot make the player control channel nonblocking");
            return 1;
        }
    }

    if (stream_status >= 0) {
        int flags = fcntl(stream_status, F_GETFL);
        if (flags < 0 || fcntl(stream_status, F_SETFL, flags | O_NONBLOCK) < 0) {
            puts("Cannot make the player status channel nonblocking");
            return 1;
        }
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
        .intro_start_ms = intro_start_ms,
        .intro_end_ms = intro_end_ms,
        .position_ms = start_ms > 0 ? start_ms : 0,
        .paused = start_paused,
    };
    const char *basename = strrchr(argv[1], '/');
    struct playback playback = {
        .buttons = &btn, .display = &display, .audio = {.control = -1, .urgent = -1, .pkt_fd = -1},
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
    int startup_step = xreal_game == GAME_H264 ? CPU_SW_HD : CPU_FAST;
    int boosted = (set_cpu_max_freq(playback_frequencies[startup_step], saved_freq, sizeof(saved_freq)) == 0);
    playback.adaptive_cpu = boosted;
    playback.cpu_step = startup_step;
    int restore_dp = xreal_game && game_dp_mode(1);
    if (unload_pilot_for_playback() < 0) goto cleanup;
    const char *prepare = "/usrdata/opt/bin/pilot-off.sh";
    if (hardware_decode && !demo && access(prepare, R_OK) == 0) {
        pid_t child = fork();
        if (child == 0) {
            execl("/bin/sh", "sh", prepare, (char *)NULL);
            _exit(127);
        }
        int rc = -1;
        if (child > 0) {
            while (waitpid(child, &rc, 0) < 0 && errno == EINTR) {}
        }
        if (rc != 0) puts("Could not prepare the decoder memory pool");
    }

    /* --audio-url: audio from its own stream (XREAL Cloud: the video is raw H.264) */
    if (g_audio_url) g_no_audio = 0;
    if (!demo && !g_no_audio && xreal_audio_start(&playback.audio, g_audio_url ? g_audio_url : argv[1],
                                                   g_audio_url ? -1 : audio_track) < 0) {
        puts("Cannot initialize the XREAL audio stream");
        goto cleanup;
    }
    if (!demo && !g_no_audio) xreal_audio_set_gain(&playback.audio, g_cfg.audio_boost);
    /* Fork IMU helper BEFORE open_display() only when 3DoF or AirMouse is enabled;
     * otherwise leave Pilot paused so it never consumes CPU during playback. */
    if (g_cfg.dof_mode != XREAL_DOF_OFF || g_airmouse) {
        g_imu = xreal_imu_start();
        if (g_imu) {
            xreal_imu_set_mode(g_imu, g_cfg.dof_mode);
            if (g_airmouse || g_cfg.audio_mode == AUDIO_HEAD) xreal_imu_keep_tracking(g_imu, 1);
            printf("3DoF active: mode=%s distance=%.2fm\n",
                   dof_mode_name(g_cfg.dof_mode), g_cfg.distance_cm / 100.0);
            fflush(stdout);
        }
    }
    update_spatial_audio(&playback, now_us(), 1);
    if (g_live && !xreal_game) airmouse_setup(argv[1]);
    if (!demo && open_video(&video, argv[1], hardware_decode, reorder_depth,
                            report_tracks ? &playback.stream_retry : NULL,
                            &playback.audio, audio_track) != 0) {
        printf("Cannot decode video from %s\n", playback.title);
        goto cleanup;
    }
    if (!demo && report_tracks && stream_status >= 0) report_audio_tracks(video.format, stream_status);
    int req_w = (!demo && video.stream) ? video.stream->codecpar->width : OLED_WIDTH;
    int req_h = (!demo && video.stream) ? video.stream->codecpar->height : OLED_HEIGHT;
    /* Free the DP input pool when MMZ is too tight for the hardware decoder. Files: open_video(). */
    if (!demo && g_live && video.hardware_decoder) g_dp_paused = ensure_decoder_memory(req_w, req_h);
    /* The hardware decoder allocates the rest of its MMZ (an 11.5 MB task buffer among
     * others) only when the first picture is decoded. Opening the display first put
     * its 8 MB pool into the free hole that task buffer needed, and 1080p High failed
     * with AR_ERR_VDEC_NOMEM at 64 MB free. Decode the first picture before the display
     * pool exists; the display then fits into what is left. play_video() shows it first. */
    if (g_quit) goto cleanup;
    if (!demo && video.hardware_decoder) video.prefetched = decode_video(&video);
    if (g_quit) goto cleanup;
    /* The hardware decoder allocates its frames from the same MMZ only after the
     * first packets: four 1080p display buffers left too little even for 576p. */
    int reserve_mmz = stream_control >= 0 || (!demo && video.hardware_decoder);
    /* Software decoding has no picture yet: go by the stream header. Without this it took
     * the YUV -> RGB565 -> YUV detour, ~50 ms per picture instead of ~5. */
    int decoded = !demo && video.prefetched > 0 && video.frame;
    int yuv_w = req_w, yuv_h = req_h;
    if (decoded) film_size(&video, &yuv_w, &yuv_h);
    int yuv_fmt = demo || !video.stream ? AV_PIX_FMT_NONE : decoded ? video.frame->format : video.stream->codecpar->format;
    if (!native_yuv && !demo && yuv_w >= 64 && yuv_w <= OLED_WIDTH && yuv_h >= 72 && yuv_h <= OLED_HEIGHT &&
        (yuv_fmt == AV_PIX_FMT_YUV420P || yuv_fmt == AV_PIX_FMT_YUVJ420P)) {
        int (*comp_active)(void) = dlsym(RTLD_DEFAULT,"xreal_comp_active");
        const char *opt=getenv("XREAL_NATIVE_YUV");
        native_yuv=comp_active && comp_active() && !(opt && opt[0]=='0');
    }
    if (open_display(&display, native_yuv && !demo, req_w, req_h, reserve_mmz) != 0) goto cleanup;

    btn.fd = open_player_buttons();
    if (btn.fd < 0) {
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
        int64_t opened_at = now_us();
        int result = play_video(&video, &display, &playback, max_secs);
        int losses = 0;
        while (result != 0 && !g_quit && !g_live) {
            int again = playback.input_lost;
            /* The decoder took the memory of the compositor buffers: nothing was shown yet.
             * Software decoding gives that memory back. */
            if (!again && !playback.have_frame && display.compositor_yuv && video.hardware_decoder)
                playback.hardware_decode_failed = 1;
            if (!again && !playback.hardware_decode_failed) break;
            int64_t resume = playback.have_frame && playback.stream_seekable
                ? playback.stream_position : initial_seek;
            /* A lost connection: go on in the same place with the same decoder, but not for ever
             * when it breaks again at once. */
            if (again && playback.have_frame && now_us() - opened_at > 30000000) losses = 0;
            if (again && ++losses > 5) break;
            int hardware = again && video.hardware_decoder;
            printf(again ? "Opening the film again at %lld ms\n" :
                   "Hardware decode failed; reopening in software at %lld ms\n",
                   (long long)(resume > 0 ? resume / 1000 : 0));
            fflush(stdout);
            int had_presenter = playback.presenter.started;
            stop_presenter(&playback.presenter);
            memset(&playback.presenter, 0, sizeof(playback.presenter));
            int opened = -1;
            int64_t give_up = now_us() + 60000000;
            for (int tries = 0; opened != 0 && (!tries || (again && now_us() < give_up)) && !g_quit; tries++) {
                for (int i = 0; tries && i < 20 && !g_quit; i++) {   /* a second, keys alive */
                    poll_buttons(&btn);
                    usleep(50000);
                }
                sw_stop(&video);
                av_frame_free(&video.sw.frame);
                close_video(&video);
                memset(&video, 0, sizeof(video));
                if (!g_no_audio) {
                    xreal_audio_stop(&playback.audio);
                    if (xreal_audio_start(&playback.audio, g_audio_url ? g_audio_url : argv[1],
                                          g_audio_url ? -1 : audio_track) < 0) goto cleanup;
                    xreal_audio_set_gain(&playback.audio, g_cfg.audio_boost);
                    xreal_audio_send_delay(&playback.audio, g_cfg.audio_delay_ms);
                    xreal_audio_send_phone_delay(&playback.audio, g_cfg.phone_delay_ms);
                    update_spatial_audio(&playback, now_us(), 1);
                }
                opened = open_video(&video, argv[1], hardware, reorder_depth,
                                    report_tracks ? &playback.stream_retry : NULL,
                                    &playback.audio, audio_track);
            }
            if (opened != 0) goto cleanup;
            /* A rewind asked for while waiting counts from the place where the film stopped. */
            if (btn.seek_absolute_us < 0) {
                btn.seek_absolute_us = resume;
                if (btn.seek_delta) {
                    btn.seek_absolute_us = (resume > 0 ? resume : 0) + btn.seek_delta * (int64_t)AV_TIME_BASE;
                    if (btn.seek_absolute_us < 0) btn.seek_absolute_us = 0;
                }
            }
            btn.seek_delta = 0;
            initial_seek = btn.seek_absolute_us;   /* lost again before the first picture */
            playback.have_frame = 0;
            playback.paused_at_us = 0;
            playback.stream_report_at = 0;
            playback.hardware_decode_failed = playback.input_lost = 0;
            if (had_presenter &&
                start_presenter(&playback.presenter, &display, playback.title) != 0) goto cleanup;
            opened_at = now_us();
            result = play_video(&video, &display, &playback, max_secs);
        }
        if (result != 0) goto cleanup;
    }
    status = 0;

cleanup:
    report_stream(&playback, g_quit ? STREAM_STOPPED : status ? STREAM_ERROR : STREAM_ENDED, now_us());
    stop_presenter(&playback.presenter);
    /* Quitting while the panel is off (glasses removed, peek) must not leave it dark. */
    if ((playback.prox_off || playback.peek) && g_disp_set_screen) {
        (void)g_disp_set_screen(1);
        restore_eye_layers(&playback);
        if (playback.peek) lens_signal_peek(0);
        lens_kick();
    }
    if (g_audio_imu) {
        xreal_imu_stop(g_audio_imu);
        g_audio_imu = NULL;
    }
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
    __atomic_store_n(&xreal_io_abort, 1, __ATOMIC_RELAXED);
    sw_stop(&video);
    av_frame_free(&video.sw.frame);
    close_display(&display);
    close_video(&video);
    if (!g_no_audio) xreal_audio_stop(&playback.audio);
    if (g_dp_paused) game_dp_mode(0);
    if (restore_dp) game_dp_mode(0);
    if (boosted && saved_freq[0]) {
        set_cpu_max_freq(saved_freq, NULL, 0);
    }
    fflush(stdout);
    _exit(g_quit ? 0 : status);
}
