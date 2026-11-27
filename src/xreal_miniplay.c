/*
 * xreal_miniplay — ultra-lightweight ARM64 video & image player for XREAL One Pro.
 *
 * Features:
 *   - Decodes MP4 / MKV / MOV / AVI / JPG / PNG via the glasses' built-in FFmpeg 6.x
 *     (/usrdata/pilot/bin/libavformat.so.60, libavcodec.so.60, libswscale.so.7, libavutil.so.58).
 *   - Renders directly onto both OLED eyes at 1920x1080 using the hardware OSD.
 *   - Temple button controls via /dev/input/event0 (gpio-keys, exclusive EVIOCGRAB):
 *       Center (KEY_MODE = 373, short press) : Pause / Resume
 *       Center (long press >= 1.2s) or 431   : Quit cleanly
 *       Up     (KEY_UP   = 103)              : Seek +10 s
 *       Down   (KEY_DOWN = 108)              : Seek -10 s
 */
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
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
#include "xreal_imu.h"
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
    uint32_t frame_bytes;
    int pool, num_buffers, allocated, enabled, current;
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
    if (d->pool >= 0) d->destroy_pool(d->pool);
    if (d->yuv_configured) d->configure_yuv(NULL);
    free(d->planar);
}

static int g_nocache = 0;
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
};

static struct player_config g_cfg = {
    .volume = 80, .seek_step = 10, .updown_mode = 0, .stretch = 0, .rgb565 = 1,
    .dof_mode = XREAL_DOF_FOLLOW, .screen_pct = 85,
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
        }
    }
}

static void save_config(void) {
    char buf[320];
    int len = snprintf(buf, sizeof(buf),
                       "# xreal_miniplay config\n"
                       "volume=%d\n"
                       "seek_step=%d\n"
                       "updown_mode=%s\n"
                       "stretch=%d\n"
                       "rgb565=%d\n"
                       "dof_mode=%s\n"
                       "screen_pct=%d\n",
                       g_cfg.volume, g_cfg.seek_step,
                       g_cfg.updown_mode ? "volume" : "seek",
                       g_cfg.stretch, g_cfg.rgb565,
                       g_cfg.dof_mode == XREAL_DOF_ANCHOR ? "anchor" :
                       (g_cfg.dof_mode == XREAL_DOF_FOLLOW ? "follow" : "off"),
                       g_cfg.screen_pct);
    if (len <= 0) return;
    int fd = open(CONFIG_PATH, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return;
    ssize_t wr = write(fd, buf, (size_t)len);
    (void)wr;
    close(fd);
}

static int open_display(struct display *d, int native_yuv, int req_w, int req_h) {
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

    (void)req_w;
    (void)req_h;
    int can_vo_scale = (set_layer_attr && set_layer_pos && enable_layer && set_chn_attr && enable_chn);
    d->width = OLED_WIDTH;
    d->height = OLED_HEIGHT;
    d->rgb565 = (g_rgb565 && can_vo_scale) ? 1 : 0;
    uint32_t osd_fmt = d->rgb565 ? OLED_RGB565_FORMAT : OLED_FORMAT;
    uint32_t bpp = d->rgb565 ? 2u : 4u;
    d->frame_bytes = (uint32_t)d->width * (uint32_t)d->height * bpp;

    /* Triple-buffer in RGB565 (3 * 3.95 MiB = 11.86 MiB) or 720p OSD;
     * keep 2 buffers for 1080p ARGB8888 to leave MMZ room for hardware VDEC. */
    d->num_buffers = (d->rgb565 || d->width <= 1280) ? OSD_MAX_BUFFERS : 2;
    struct display_pool_config config = {.block_size = d->frame_bytes, .block_count = (uint32_t)d->num_buffers};
    d->pool = create_pool(&config);
    if (d->pool < 0 && d->num_buffers > 2) {
        d->num_buffers = 2;
        config.block_count = 2;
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
        if (allocate(frame) != 0) {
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
    printf("OLED overlay ready: %dx%d %s on both eyes (buffers=%d, cached_mmz=%d/%d, osd90=%d/2)\n",
           d->width, d->height, d->rgb565 ? "RGB565" : "ARGB8888",
           d->num_buffers, cached_ok, d->num_buffers, high_fps_osd);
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

enum { MENU_ITEMS = 8 };

struct btn_state {
    int fd;
    int paused;
    int seek_delta; /* seconds */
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

static void draw_hud(struct display *d, const struct btn_state *b) {
    int w = 520, h = b->hud_text[0] ? 64 : 84;
    int x = (d->width - w) / 2, y = 44;
    fill_panel(d, x - 3, y - 3, w + 6, h + 6, 180);
    fill_panel(d, x, y, w, h, 24);
    if (b->hud_text[0]) {
        draw_text(d, x + 28, y + 20, b->hud_text, 20);
        return;
    }
    char label[32];
    snprintf(label, sizeof(label), "VOLUME: %d%%", g_cfg.volume);
    draw_text(d, x + 28, y + 16, label, 20);
    int bar_w = w - 56;
    fill_panel(d, x + 28, y + 54, bar_w, 12, 80);
    int filled = bar_w * g_cfg.volume / 100;
    if (filled > 0) fill_panel(d, x + 28, y + 54, filled, 12, 240);
}

static void draw_menu(struct display *d, const struct btn_state *b) {
    int w = 860, h = 576;
    int x = (d->width - w) / 2, y = (d->height - h) / 2;
    fill_panel(d, x - 4, y - 4, w + 8, h + 8, 200);
    fill_panel(d, x, y, w, h, 22);
    draw_text(d, x + 36, y + 22, "XREAL MENU (3x ALT=EXIT)", 30);
    fill_panel(d, x + 24, y + 58, w - 48, 3, 120);

    char lines[MENU_ITEMS][40];
    snprintf(lines[0], sizeof(lines[0]), "3DOF: %s", dof_mode_name(g_cfg.dof_mode));
    snprintf(lines[1], sizeof(lines[1]), "SCREEN SIZE: %d%%", g_cfg.screen_pct);
    snprintf(lines[2], sizeof(lines[2]), "RECENTER SCREEN");
    snprintf(lines[3], sizeof(lines[3]), "KEYS: %s", g_cfg.updown_mode ? "VOLUME" : "SEEK");
    snprintf(lines[4], sizeof(lines[4]), "VOLUME: %3d%%", g_cfg.volume);
    snprintf(lines[5], sizeof(lines[5]), "SEEK STEP: %ds", g_cfg.seek_step);
    snprintf(lines[6], sizeof(lines[6]), "ASPECT: %s", g_stretch ? "STRETCH" : "FIT");
    snprintf(lines[7], sizeof(lines[7]), "EXIT PLAYER");

    int row_y = y + 76;
    for (int i = 0; i < MENU_ITEMS; i++) {
        int row_h = (i == 4) ? 74 : 46;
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

        if (i == 4) {
            /* Visual volume slider bar with thumb knob */
            int sx = x + 60, sy = row_y + 42, sw = w - 120, sh = 14;
            fill_panel(d, sx, sy, sw, sh, editing ? 60 : 45);
            int filled = sw * g_cfg.volume / 100;
            if (filled > 0) fill_panel(d, sx, sy, filled, sh, editing ? 250 : 200);
            int thumb_x = sx + filled - 5;
            if (thumb_x < sx) thumb_x = sx;
            if (thumb_x > sx + sw - 10) thumb_x = sx + sw - 10;
            fill_panel(d, thumb_x, sy - 5, 10, sh + 10, 255);
        }
        row_y += row_h + 6;
    }
}

static void handle_single_mode_tap(struct btn_state *b) {
    if (!b->menu_open) {
        b->paused = !b->paused;
        printf("[btn] %s\n", b->paused ? "PAUSED" : "RESUMED");
        fflush(stdout);
        return;
    }
    if (b->menu_cursor == 2) {
        xreal_imu_recenter(g_imu);
        b->menu_open = 0;
        b->menu_edit_vol = 0;
        snprintf(b->hud_text, sizeof(b->hud_text), "RECENTERED");
        b->hud_until = now_us() + 1200000LL;
        puts("[menu] RECENTERED");
    } else if (b->menu_cursor == 7) {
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
                        b->menu_open = !b->menu_open;
                        b->menu_edit_vol = 0;
                        b->ui_dirty = 1;
                        printf("[menu] %s\n", b->menu_open ? "OPEN" : "CLOSE");
                        fflush(stdout);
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
                    } else if (b->menu_cursor == 3) {
                        g_cfg.updown_mode = !g_cfg.updown_mode;
                    } else if (b->menu_cursor == 4) {
                        g_cfg.volume += up ? 5 : -5;
                        if (g_cfg.volume < 0) g_cfg.volume = 0;
                        if (g_cfg.volume > 100) g_cfg.volume = 100;
                        b->vol_changed = 1;
                    } else if (b->menu_cursor == 5) {
                        g_cfg.seek_step = step_seek_value(g_cfg.seek_step, up ? 1 : -1);
                    } else if (b->menu_cursor == 6) {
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
                    if (b->alt_taps >= 3) {
                        b->alt_taps = 0;
                        b->alt_tap_deadline = 0;
                        printf("[btn] alt triple-click quit\n");
                        fflush(stdout);
                        g_quit = 1;
                    }
                }
            }
        }
    }
    if (b->mode_taps > 0 && now >= b->mode_tap_deadline) {
        int taps = b->mode_taps;
        b->mode_taps = 0;
        b->mode_tap_deadline = 0;
        if (taps == 1) {
            handle_single_mode_tap(b);
        } else if (taps == 2 && !b->menu_open) {
            xreal_imu_recenter(g_imu);
            snprintf(b->hud_text, sizeof(b->hud_text), "RECENTERED");
            b->hud_until = now + 1200000LL;
            b->ui_dirty = 1;
            puts("[btn] double-tap recenter");
            fflush(stdout);
        }
    }
    if (b->alt_taps > 0 && now >= b->alt_tap_deadline) {
        int taps = b->alt_taps;
        b->alt_taps = 0;
        b->alt_tap_deadline = 0;
        if (taps == 1) {
            b->menu_open = !b->menu_open;
            b->menu_edit_vol = 0;
            b->ui_dirty = 1;
            printf("[menu] %s (alt)\n", b->menu_open ? "OPEN" : "CLOSE");
            fflush(stdout);
        }
    }
    if ((b->mode_down_us > 0 && (now - b->mode_down_us) >= 1200000LL) ||
        (b->alt_down_us > 0 && (now - b->alt_down_us) >= 1200000LL)) {
        printf("[btn] long-press quit\n");
        fflush(stdout);
        g_quit = 1;
    }
}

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
    uint16_t *tmp_rgb565;
    size_t tmp_rgb565_cap;
    int64_t decode_us, prepare_us, submit_us;
    int decoded, draining;
    int64_t origin_us;
};

static int open_video(struct video *v, const char *path, int prefer_hardware, int reorder_depth) {
    if (avformat_open_input(&v->format, path, NULL, NULL) < 0 ||
        avformat_find_stream_info(v->format, NULL) < 0) return -1;
    const AVCodec *decoder = NULL;
    int index = av_find_best_stream(v->format, AVMEDIA_TYPE_VIDEO, -1, -1, &decoder, 0);
    if (index < 0) return -1;
    v->stream = v->format->streams[index];
    v->origin_us = v->format->start_time == AV_NOPTS_VALUE ? 0 : v->format->start_time;
    v->frame = av_frame_alloc();
    if (!v->frame) return -1;
    if (prefer_hardware) {
        v->hardware_decoder = xreal_vdec_open(v->stream, reorder_depth);
        if (v->hardware_decoder) return 0;
    }
    v->codec = avcodec_alloc_context3(decoder);
    v->packet = av_packet_alloc();
    if (!v->codec || !v->packet || !v->frame ||
        avcodec_parameters_to_context(v->codec, v->stream->codecpar) < 0) return -1;
    v->codec->thread_count = 4;
    return avcodec_open2(v->codec, decoder, NULL);
}

static void close_video(struct video *v) {
    xreal_vdec_close(v->hardware_decoder);
    sws_freeContext(v->scaler);
    xreal_scale_free(v->fast_scaler);
    xreal_scale_free(v->chroma_scaler);
    free(v->tmp_rgb565);
    av_frame_free(&v->frame);
    av_packet_free(&v->packet);
    avcodec_free_context(&v->codec);
    avformat_close_input(&v->format);
}

static int decode_video(struct video *v) {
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

static int prepare_video(struct video *v, struct display *d, const char *title,
                         int64_t position, int64_t duration, const struct btn_state *b) {
    AVFrame *f = v->frame;
    int64_t began = now_us();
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
        if (title) draw_progress(d, title, position, duration);
        return 0;
    }
    d->current = (d->current + 1) % d->num_buffers;
    int dof_active = (g_imu && g_cfg.dof_mode != XREAL_DOF_OFF);
    int virt_w = d->width, virt_h = d->height;
    int ox = 0, oy = 0;
    if (dof_active) {
        int pct = g_cfg.screen_pct;
        if (pct < 75 || pct > 100) pct = 85;
        virt_w = ((d->width * pct / 100) + 8) & ~15;
        virt_h = ((d->height * pct / 100) + 1) & ~1;
        if (virt_w > d->width) virt_w = d->width;
        if (virt_h > d->height) virt_h = d->height;
        xreal_imu_get_offset(g_imu, &ox, &oy);
    }
    int fit_x, fit_y, fit_w, fit_h;
    compute_fit_rect(f->width, f->height, virt_w, virt_h, g_stretch,
                     &fit_x, &fit_y, &fit_w, &fit_h);
    fit_x += (d->width - virt_w) / 2 + ox;
    fit_y += (d->height - virt_h) / 2 + oy;

    if (d->rgb565) {
        uint16_t *fb16 = (uint16_t *)display_pixels(d);
        int vx0 = fit_x < 0 ? 0 : (fit_x > d->width ? d->width : fit_x);
        int vx1 = fit_x + fit_w < 0 ? 0 : (fit_x + fit_w > d->width ? d->width : fit_x + fit_w);
        int vy0 = fit_y < 0 ? 0 : (fit_y > d->height ? d->height : fit_y);
        int vy1 = fit_y + fit_h < 0 ? 0 : (fit_y + fit_h > d->height ? d->height : fit_y + fit_h);

        if (vx0 >= vx1 || vy0 >= vy1) {
            memset(fb16, 0, (size_t)d->width * (size_t)d->height * 2);
        } else {
            if (vy0 > 0)
                memset(fb16, 0, (size_t)vy0 * (size_t)d->width * 2);
            if (vy1 < d->height)
                memset(fb16 + (size_t)vy1 * (size_t)d->width, 0,
                       (size_t)(d->height - vy1) * (size_t)d->width * 2);
            if (vx0 > 0 || vx1 < d->width) {
                int rw = d->width - vx1;
                for (int r = vy0; r < vy1; r++) {
                    uint16_t *line = fb16 + (size_t)r * (size_t)d->width;
                    if (vx0 > 0) memset(line, 0, (size_t)vx0 * 2);
                    if (rw > 0) memset(line + vx1, 0, (size_t)rw * 2);
                }
            }

            int scaled = 0;
            if (fit_x >= 0 && fit_y >= 0 && fit_x + fit_w <= d->width && fit_y + fit_h <= d->height) {
                uint16_t *sub16 = fb16 + (size_t)fit_y * (size_t)d->width + (size_t)fit_x;
                scaled = xreal_scale_yuv420_rgb565(&v->fast_scaler, f, sub16, d->width * 2, fit_w, fit_h);
            } else {
                scaled = xreal_scale_yuv420_rgb565_clipped(&v->fast_scaler, f, fb16, d->width, d->height,
                                                           fit_x, fit_y, fit_w, fit_h);
            }
            if (!scaled) {
                v->scaler = sws_getCachedContext(v->scaler, f->width, f->height, f->format,
                                                fit_w, fit_h, AV_PIX_FMT_RGB565LE,
                                                SWS_FAST_BILINEAR, NULL, NULL, NULL);
                if (!v->scaler) return -1;
                if (fit_x >= 0 && fit_y >= 0 && fit_x + fit_w <= d->width && fit_y + fit_h <= d->height) {
                    uint16_t *sub16 = fb16 + (size_t)fit_y * (size_t)d->width + (size_t)fit_x;
                    uint8_t *pixels[] = {(uint8_t *)sub16, NULL, NULL, NULL};
                    int strides[] = {d->width * 2, 0, 0, 0};
                    if (sws_scale(v->scaler, (const uint8_t *const *)f->data, f->linesize,
                                  0, f->height, pixels, strides) != fit_h) return -1;
                } else {
                    size_t need = (size_t)fit_w * (size_t)fit_h * 2;
                    if (need > v->tmp_rgb565_cap) {
                        uint16_t *nb = malloc(need);
                        if (!nb) return -1;
                        free(v->tmp_rgb565);
                        v->tmp_rgb565 = nb;
                        v->tmp_rgb565_cap = need;
                    }
                    uint8_t *pixels[] = {(uint8_t *)v->tmp_rgb565, NULL, NULL, NULL};
                    int strides[] = {fit_w * 2, 0, 0, 0};
                    if (sws_scale(v->scaler, (const uint8_t *const *)f->data, f->linesize,
                                  0, f->height, pixels, strides) != fit_h) return -1;
                    int src_x0 = vx0 - fit_x;
                    size_t copy_bytes = (size_t)(vx1 - vx0) * 2;
                    for (int r = vy0; r < vy1; r++) {
                        int sr = r - fit_y;
                        memcpy(fb16 + (size_t)r * (size_t)d->width + vx0,
                               v->tmp_rgb565 + (size_t)sr * (size_t)fit_w + src_x0,
                               copy_bytes);
                    }
                }
            }
        }
        if (title) draw_progress(d, title, position, duration);
        if (b && b->menu_open) draw_menu(d, b);
        else if (b && b->hud_until > now_us()) draw_hud(d, b);
        flush_display_frame(d);
        v->prepare_us += now_us() - began;
        return 0;
    }
    uint32_t *fb = display_pixels(d);
    if (fit_y > 0) {
        fill_rect(fb, d->width, 0, 0, d->width, fit_y, 0xFF000000u);
        fill_rect(fb, d->width, 0, fit_y + fit_h, d->width, d->height - fit_y - fit_h, 0xFF000000u);
    }
    if (fit_x > 0) {
        fill_rect(fb, d->width, 0, fit_y, fit_x, fit_h, 0xFF000000u);
        fill_rect(fb, d->width, fit_x + fit_w, fit_y, d->width - fit_x - fit_w, fit_h, 0xFF000000u);
    }
    uint8_t *sub_dst = (uint8_t *)(fb + (size_t)fit_y * (size_t)d->width + (size_t)fit_x);
    if (!xreal_scale_yuv420(&v->fast_scaler, f, sub_dst, d->width * 4, fit_w, fit_h)) {
        v->scaler = sws_getCachedContext(v->scaler, f->width, f->height, f->format,
                                        fit_w, fit_h, AV_PIX_FMT_BGRA,
                                        SWS_FAST_BILINEAR, NULL, NULL, NULL);
        if (!v->scaler) return -1;
        uint8_t *pixels[] = {sub_dst, NULL, NULL, NULL};
        int strides[] = {d->width * 4, 0, 0, 0};
        int rows = sws_scale(v->scaler, (const uint8_t *const *)f->data, f->linesize,
                             0, f->height, pixels, strides);
        if (rows != fit_h) return -1;
    }
    if (title) draw_progress(d, title, position, duration);
    if (b && b->menu_open) draw_menu(d, b);
    else if (b && b->hud_until > now_us()) draw_hud(d, b);
    flush_display_frame(d);
    v->prepare_us += now_us() - began;
    return 0;
}

struct playback {
    int64_t clock_us, paused_at_us, end_us;
    struct xreal_audio_worker audio;
    struct btn_state *buttons;
    struct display *display;
    const char *title;
    int64_t duration, progress_until;
    int have_frame;
};

/* Return early for control requests, including seeks while paused. */
static int wait_for_position(struct playback *p, int64_t due_us) {
    while (!g_quit) {
        poll_buttons(p->buttons);
        int64_t now = now_us();
        if (p->buttons->vol_changed) {
            p->buttons->vol_changed = 0;
            (void)xreal_audio_set_volume(&p->audio, p->clock_us, !p->paused_at_us, g_cfg.volume);
        }
        if (p->buttons->paused) {
            if (!p->paused_at_us || p->buttons->ui_dirty) {
                if (!p->paused_at_us) {
                    p->paused_at_us = now;
                    if (xreal_audio_update(&p->audio, p->clock_us, 0, -1) != 0) return -1;
                }
                p->buttons->ui_dirty = 0;
                if (p->have_frame) {
                    draw_progress(p->display, p->title, p->paused_at_us - p->clock_us, p->duration);
                    if (p->buttons->menu_open) draw_menu(p->display, p->buttons);
                    flush_display_frame(p->display);
                    if (show_frame(p->display) != 0) return -1;
                }
            }
        } else if (p->paused_at_us) {
            p->clock_us += now - p->paused_at_us;
            p->paused_at_us = 0;
            p->progress_until = now + 3 * (int64_t)AV_TIME_BASE;
            if (xreal_audio_set_volume(&p->audio, p->clock_us, 1, g_cfg.volume) != 0) return -1;
    if (xreal_audio_update(&p->audio, p->clock_us, 1, -1) != 0) return -1;
        }
        if (g_quit || (p->end_us && now >= p->end_us) || p->buttons->seek_delta) return 0;
        if (!p->paused_at_us) {
            int64_t position = now - p->clock_us;
            if (position >= due_us) return 1;
            int64_t rem = due_us - position;
            useconds_t slp = rem > 4000 ? 3000 : (rem > 500 ? (useconds_t)(rem - 300) : 200);
            usleep(slp);
            continue;
        }
        usleep(10000);
    }
    return 0;
}

static int play_video(struct video *v, struct display *d, struct playback *p, int max_secs) {
    int64_t duration = v->format->duration;
    int64_t start = now_us();
    p->clock_us = start;
    p->duration = duration;
    p->progress_until = 0;
    if (xreal_audio_set_volume(&p->audio, p->clock_us, 1, g_cfg.volume) != 0) return -1;
    if (xreal_audio_update(&p->audio, p->clock_us, 1, -1) != 0) return -1;
    p->end_us = max_secs > 0 ? start + max_secs * (int64_t)AV_TIME_BASE : 0;

    AVRational fps = v->stream->avg_frame_rate;
    int64_t interval = fps.num > 0 && fps.den > 0 ?
        av_rescale_q(1, av_inv_q(fps), AV_TIME_BASE_Q) : AV_TIME_BASE / 30;
    if (interval < 10000 || interval > AV_TIME_BASE) interval = AV_TIME_BASE / 30;
    int64_t last_pts = -interval;
    int64_t last_rendered_at = 0;
    int64_t seek_to = 0;
    int64_t dt_min = INT64_MAX, dt_max = 0, dt_sum = 0;
    int dt_count = 0, dt_spikes = 0;
    int shown = 0, dropped = 0;
    int result = 0;

    while (!g_quit && (!p->end_us || now_us() < p->end_us)) {
        if (p->buttons->seek_delta) {
            int64_t at = (p->paused_at_us ? p->paused_at_us : now_us()) - p->clock_us;
            int64_t target = at + p->buttons->seek_delta * (int64_t)AV_TIME_BASE;
            p->buttons->seek_delta = 0;
            if (target < 0) target = 0;
            if (duration > 0 && target >= duration) {
                target = duration > interval ? duration - interval : 0;
            }
            int64_t ts = av_rescale_q(target + v->origin_us, AV_TIME_BASE_Q, v->stream->time_base);
            if (v->hardware_decoder) xreal_vdec_prepare_seek(v->hardware_decoder);
            if (av_seek_frame(v->format, v->stream->index, ts, AVSEEK_FLAG_BACKWARD) == 0) {
                if (v->hardware_decoder) {
                    if (xreal_vdec_reset(v->hardware_decoder) != 0) return -1;
                } else {
                    avcodec_flush_buffers(v->codec);
                }
                v->draining = 0;
                last_pts = target - interval;
                last_rendered_at = 0;
                seek_to = target;
                p->progress_until = now_us() + 3 * (int64_t)AV_TIME_BASE;
                p->clock_us = (p->paused_at_us ? p->paused_at_us : now_us()) - target;
                if (xreal_audio_update(&p->audio, p->clock_us, !p->paused_at_us, target) != 0) {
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
            /* libxrlinux_codec returns decoded frames in display order, but echoes
             * input packet PTS in decode (B-frame) order, which causes 50 ms forward
             * jumps followed by dropping every B-frame. Pace monotonically by interval. */
            pts = p->have_frame ? last_pts + interval : seek_to;
        } else {
            pts = pts == AV_NOPTS_VALUE ? last_pts + interval :
                av_rescale_q(pts, v->stream->time_base, AV_TIME_BASE_Q) - v->origin_us;
        }
        if (pts < seek_to) continue;
        if (!p->have_frame) {
            /* Anchor playback clock after initial hardware decoder pre-buffering. */
            int64_t anchor = now_us();
            p->clock_us = anchor - pts;
            p->progress_until = 0;
            if (max_secs > 0) p->end_us = anchor + max_secs * (int64_t)AV_TIME_BASE;
            if (xreal_audio_set_volume(&p->audio, p->clock_us, 1, g_cfg.volume) != 0) return -1;
    if (xreal_audio_update(&p->audio, p->clock_us, 1, -1) != 0) return -1;
        } else {
            int64_t now = now_us();
            if (now - p->clock_us - pts > 2 * interval &&
                now - last_rendered_at < 2 * interval) {
                dropped++;
                last_pts = pts;
                continue;
            }
            if (d->num_buffers == 2 && last_rendered_at > 0 && g_guard_us > 0) {
                int64_t safe_at = last_rendered_at + g_guard_us;
                int64_t cur = now_us();
                if (safe_at > cur) {
                    int64_t w = safe_at - cur;
                    if (w > g_guard_us) w = g_guard_us;
                    usleep((useconds_t)w);
                }
            }
            /* Scale and compose into the spare buffer first: at the frame deadline
             * only the submit remains, so a slow scale cannot push the flip late. */
            const char *title = now < p->progress_until ? p->title : NULL;
            if (prepare_video(v, d, title, pts, duration, p->buttons) != 0) return -1;
            result = wait_for_position(p, pts - g_lead_us);
            if (result < 0) return -1;
            if (result == 0) {
                if (p->buttons->seek_delta && !g_quit) continue;
                break;
            }
        }
        last_pts = pts;
        if (!p->have_frame) {
            if (prepare_video(v, d, NULL, pts, duration, p->buttons) != 0) return -1;
        }
        int64_t submit_begin = now_us();
        if (show_frame(d) != 0) return -1;
        int64_t submitted_at = now_us();
        v->submit_us += submitted_at - submit_begin;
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
        shown++;
    }
    if (result < 0) {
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
    return shown || g_quit ? 0 : -1;
}

int main(int argc, char **argv) {
    load_config();
    g_stretch = g_cfg.stretch;
    g_rgb565 = g_cfg.rgb565;

    int native_yuv = 0, hardware_decode = 1, reorder_depth = 1, pause_pilot = 0;
    while (argc > 1) {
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
    struct btn_state btn = {.fd = -1};
    const char *basename = strrchr(argv[1], '/');
    struct playback playback = {
        .buttons = &btn, .display = &display, .audio.control = -1,
        .title = basename ? basename + 1 : argv[1],
    };
    int status = 1;
    char saved_freq[32] = {0};
    int boosted = (set_cpu_max_freq("1584000\n", saved_freq, sizeof(saved_freq)) == 0);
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

    if (!demo && xreal_audio_start(&playback.audio, argv[1]) < 0) {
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
    if (!demo && open_video(&video, argv[1], hardware_decode, reorder_depth) != 0) {
        printf("Cannot decode video from %s\n", argv[1]);
        goto cleanup;
    }
    int req_w = (!demo && video.stream) ? video.stream->codecpar->width : OLED_WIDTH;
    int req_h = (!demo && video.stream) ? video.stream->codecpar->height : OLED_HEIGHT;
    if (open_display(&display, native_yuv && !demo, req_w, req_h) != 0) goto cleanup;

    btn.fd = open("/dev/input/event0", O_RDONLY | O_NONBLOCK);
    if (btn.fd < 0 || ioctl(btn.fd, EVIOCGRAB_REQ, 1) != 0) {
        puts("Cannot grab the temple buttons on /dev/input/event0");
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
        printf("Playing %s (%dx%d -> %dx%d)\n", argv[1], video.stream->codecpar->width,
               video.stream->codecpar->height, OLED_WIDTH, OLED_HEIGHT);
        fflush(stdout);
        if (play_video(&video, &display, &playback, max_secs) != 0) goto cleanup;
    }
    status = 0;

cleanup:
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
    xreal_audio_stop(&playback.audio);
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
