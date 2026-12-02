#include <stdint.h>
#include <stddef.h>

/* Minimal libc/libdl/libm declarations for freestanding aarch64 glibc build. */
extern int printf(const char *fmt, ...);
extern int puts(const char *s);
extern int fflush(void *stream);
extern void *stdout;
extern void *memset(void *s, int c, size_t n);
extern void *memcpy(void *dst, const void *src, size_t n);
extern int strcmp(const char *a, const char *b);
extern long strtol(const char *s, char **end, int base);
extern double strtod(const char *s, char **end);
extern int usleep(unsigned int usec);
extern void *dlopen(const char *filename, int flags);
extern void *dlsym(void *handle, const char *symbol);
extern char *dlerror(void);
extern double sin(double x);
extern double cos(double x);

struct timespec {
    long tv_sec;
    long tv_nsec;
};
extern int clock_gettime(int clk_id, struct timespec *tp);

typedef void (*sighandler_t)(int);
extern sighandler_t signal(int signum, sighandler_t handler);

#define RTLD_NOW    0x0002
#define RTLD_LAZY   0x0001
#define RTLD_GLOBAL 0x0100
#define CLOCK_MONOTONIC 1
#define SIGINT  2
#define SIGTERM 15

#define OLED_W 1920
#define OLED_H 1080
#define MESH_COLS 61
#define MESH_ROWS 35
#define MESH_BYTES (MESH_COLS * MESH_ROWS * 8) /* 17080 bytes */
#define WARP_BYTES 85644
#define WEIGHT_BYTES 16384
#define YUV_Y_BYTES (OLED_W * OLED_H)
#define YUV_UV_BYTES ((OLED_W / 2) * (OLED_H / 2))
#define YUV_TOTAL_BYTES (YUV_Y_BYTES + 2 * YUV_UV_BYTES) /* 3110400 bytes */

typedef struct __attribute__((packed)) {
    uint32_t eye;              /* +0x00: 0 = left (gdc1), 1 = right (gdc0) */
    uint8_t  start_mode;       /* +0x04: 3 */
    uint32_t lines64_enable;   /* +0x05: 1 */
    uint8_t  bg_r;             /* +0x09: 0 (Y=0) */
    uint8_t  bg_g;             /* +0x0a: 128 (U=128) */
    uint8_t  bg_b;             /* +0x0b: 128 (V=128) */
    uint8_t  bg_a;             /* +0x0c: 0 */
    uint32_t warp_mode;        /* +0x0d: 0 (homography + mesh) */
    uint32_t warp_param2;      /* +0x11: 1 */
    uint32_t mesh_mode;        /* +0x15: 0 (32x32 grid) */
    uint32_t mesh_row_stride;  /* +0x19: 61 * 8 = 488 */
    uint32_t weight_stride;    /* +0x1d: 1 */
    uint64_t warp_phy_addr;    /* +0x21 */
    uint32_t warp_size;        /* +0x29 */
    uint64_t mesh_phy_addr;    /* +0x2d */
    uint32_t mesh_size;        /* +0x35 */
    uint64_t weight_phy_addr;  /* +0x39 */
    uint32_t weight_size;      /* +0x41 */
} NRGdcInitParam;

typedef struct __attribute__((packed)) {
    uint32_t eye;              /* +0x00: 0 = left, 1 = right */
    uint32_t pixel_format;     /* +0x04: 2 = YUV420p, 5 = RGB888 planar */
    uint32_t reserved0;        /* +0x08 */
    uint32_t width;            /* +0x0c */
    uint32_t height;           /* +0x10 */
    uint32_t stride[3];        /* +0x14 */
    uint32_t pad0;             /* +0x20 */
    uint64_t phy_addr[3];      /* +0x24 */
    uint64_t reserved1;        /* +0x3c */
    uint32_t plane_h[3];       /* +0x44 */
    uint8_t  reserved2[52];    /* +0x50..+0x83 */
    uint8_t  update_flag;      /* +0x84: 1 */
    uint32_t warp_mode;        /* +0x85: 0 */
    float    homography[9];    /* +0x89..+0xac: 3x3 row-major dst->src */
    uint8_t  reserved3[12];    /* +0xad..+0xb8 */
    uint64_t mesh_phy_addr;    /* +0xb9 */
    uint8_t  reserved4[44];    /* +0xc1..+0xec */
    uint8_t  bg_r;             /* +0xed: 0 */
    uint8_t  bg_g;             /* +0xee: 128 */
    uint8_t  bg_b;             /* +0xef: 128 */
    uint8_t  bg_a;             /* +0xf0: 0 */
} NRGdcProcessParam;

_Static_assert(sizeof(NRGdcInitParam) == 0x45, "NRGdcInitParam size must be 0x45");
_Static_assert(sizeof(NRGdcProcessParam) == 0xf1, "NRGdcProcessParam size must be 0xf1");

static volatile int g_stop = 0;
static void on_sig(int s) { (void)s; g_stop = 1; }

static int64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + (int64_t)ts.tv_nsec / 1000LL;
}

typedef int (*fn_config_t)(const uint32_t *cfg);
typedef int (*fn_sys_init_t)(void);
typedef int (*fn_mmz_alloc_t)(uint64_t *phy, void **vir, const char *name, const char *zone, uint32_t len);
typedef int (*fn_mmz_free_t)(uint64_t phy, void *vir);
typedef int (*fn_gdc_init_t)(const NRGdcInitParam *cfg);
typedef int (*fn_gdc_proc_t)(const NRGdcProcessParam *req, uint8_t need_reset);
typedef int (*fn_flush_cache_t)(uint64_t phy, void *vir, uint32_t len);

/* Build identity 32x32 grid mesh matching libnr_flinger.so GenMetadataForGDC @ 0xc88a4. */
static void fill_identity_mesh(float *mesh) {
    for (int r = 0; r < MESH_ROWS; r++) {
        float y = (r == 0) ? 0.0f : (float)(r * 32 - 1);
        for (int c = 0; c < MESH_COLS; c++) {
            float x = (c == 0) ? 0.0f : (float)(c * 32 - 1);
            int idx = (r * MESH_COLS + c) * 2;
            mesh[idx + 0] = x;
            mesh[idx + 1] = y;
        }
    }
}

/* Fill a bright YUV420p test pattern (color bars + border + grid + center crosshair). */
static void fill_yuv420_pattern(uint8_t *yuv, int phase) {
    static const uint8_t bars_y[8] = {235, 210, 170, 145, 106,  81,  41,  16};
    static const uint8_t bars_u[8] = {128,  16, 166,  54, 202,  90, 240, 128};
    static const uint8_t bars_v[8] = {128, 146,  16,  34, 222, 240, 110, 128};

    uint8_t *Y = yuv;
    uint8_t *U = yuv + YUV_Y_BYTES;
    uint8_t *V = U + YUV_UV_BYTES;

    for (int y = 0; y < OLED_H; y++) {
        uint8_t *row = Y + y * OLED_W;
        int is_border_y = (y < 12 || y >= OLED_H - 12);
        int is_grid_y = ((y % 120) == 0);
        int is_cross_y = (y >= OLED_H / 2 - 2 && y <= OLED_H / 2 + 2);
        for (int x = 0; x < OLED_W; x++) {
            int bar = (x * 8) / OLED_W;
            uint8_t luma = bars_y[bar];
            if (is_border_y || x < 12 || x >= OLED_W - 12) {
                luma = 235;
            } else if (is_cross_y || (x >= OLED_W / 2 - 2 && x <= OLED_W / 2 + 2)) {
                luma = 235;
            } else if (is_grid_y || (x % 120) == 0) {
                luma = 200;
            }
            if (y >= OLED_H - 80 && y < OLED_H - 40) {
                int bx = (phase * 16) % (OLED_W - 120);
                if (x >= bx && x < bx + 120) luma = 235;
            }
            row[x] = luma;
        }
    }
    for (int y = 0; y < OLED_H / 2; y++) {
        uint8_t *ru = U + y * (OLED_W / 2);
        uint8_t *rv = V + y * (OLED_W / 2);
        for (int x = 0; x < OLED_W / 2; x++) {
            int bar = (x * 8) / (OLED_W / 2);
            ru[x] = bars_u[bar];
            rv[x] = bars_v[bar];
        }
    }
}

/* Build dst->src 3x3 homography for scale s and translation (dx, dy) around screen center.
 * Forward:  x_dst = cx + s * (x_src - cx) + dx
 * Inverse:  x_src = (1/s) * x_dst + (cx - (cx + dx)/s)
 */
static void make_scale_shift_h(float h[9], float scale, float dx, float dy) {
    float inv_s = 1.0f / scale;
    float cx = (float)OLED_W * 0.5f;
    float cy = (float)OLED_H * 0.5f;
    h[0] = inv_s; h[1] = 0.0f;  h[2] = cx - (cx + dx) * inv_s;
    h[3] = 0.0f;  h[4] = inv_s; h[5] = cy - (cy + dy) * inv_s;
    h[6] = 0.0f;  h[7] = 0.0f;  h[8] = 1.0f;
}

int main(int argc, char **argv) {
    int secs = 5;
    int fps = 60;
    int do_config = 1;
    int direct = 0;
    int discard = 0;
    int no_reset = 0;
    int lines64 = 0;
    int animate = 1;
    float fixed_scale = 1.0f;
    float fixed_depth = 4.0f;
    uint32_t cfg_vals[3] = {4, 1, 0};

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--secs") == 0 && i + 1 < argc) {
            secs = (int)strtol(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--fps") == 0 && i + 1 < argc) {
            fps = (int)strtol(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--no-config") == 0) {
            do_config = 0;
        } else if (strcmp(argv[i], "--direct") == 0) {
            direct = 1;
            do_config = 0;
        } else if (strcmp(argv[i], "--discard") == 0) {
            discard = 1;
            direct = 1;
            do_config = 0;
        } else if (strcmp(argv[i], "--no-reset") == 0) {
            no_reset = 1;
        } else if (strcmp(argv[i], "--lines64") == 0) {
            lines64 = 1;
        } else if (strcmp(argv[i], "--scale") == 0 && i + 1 < argc) {
            fixed_scale = (float)strtod(argv[++i], NULL);
            animate = 0;
        } else if (strcmp(argv[i], "--depth") == 0 && i + 1 < argc) {
            fixed_depth = (float)strtod(argv[++i], NULL);
            animate = 0;
        } else if (strcmp(argv[i], "--cfg0") == 0 && i + 1 < argc) {
            cfg_vals[0] = (uint32_t)strtol(argv[++i], NULL, 10);
        }
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    void *lib = dlopen("/lib/libdisplayservice.so", RTLD_NOW | RTLD_GLOBAL);
    if (!lib) {
        printf("dlopen libdisplayservice failed: %s\n", dlerror());
        return 1;
    }

    fn_config_t      fn_cfg   = (fn_config_t)dlsym(lib, "NRDisplayConfigService");
    fn_sys_init_t    fn_sys   = (fn_sys_init_t)dlsym(lib, "AR_MPI_SYS_Init");
    fn_mmz_alloc_t   fn_alloc = (fn_mmz_alloc_t)dlsym(lib, "NRMmzAlloc");
    fn_mmz_free_t    fn_free  = (fn_mmz_free_t)dlsym(lib, "NRMmzFree");
    fn_gdc_init_t    fn_init  = (fn_gdc_init_t)dlsym(lib, "NRGdcInit");
    const char *proc_sym = discard ? "do_gdc_process_discard_on_busy"
                         : direct  ? "do_gdc_process"
                                   : "NRGdcProcess";
    fn_gdc_proc_t    fn_proc  = (fn_gdc_proc_t)dlsym(lib, proc_sym);

    void *hal = dlopen("/usr/lib/libhal_sys.so", RTLD_LAZY | RTLD_GLOBAL);
    fn_flush_cache_t fn_flush = hal ? (fn_flush_cache_t)dlsym(hal, "ar_hal_sys_mmz_flush_cache") : NULL;

    if (!fn_alloc || !fn_free || !fn_init || !fn_proc) {
        puts("Missing required symbols in libdisplayservice.so");
        return 2;
    }

    if (do_config && fn_cfg) {
        int rc = fn_cfg(cfg_vals);
        printf("NRDisplayConfigService({%u,%u,%u}) -> %d\n", cfg_vals[0], cfg_vals[1], cfg_vals[2], rc);
        fflush(stdout);
    } else if (fn_sys) {
        int rc = fn_sys();
        printf("AR_MPI_SYS_Init() -> %d\n", rc);
        fflush(stdout);
    }

    uint64_t mesh_phy[2] = {0}, warp_phy[2] = {0}, weight_phy[2] = {0}, yuv_phy = 0;
    void    *mesh_vir[2] = {0}, *warp_vir[2] = {0}, *weight_vir[2] = {0}, *yuv_vir = NULL;

    int rc = fn_alloc(&yuv_phy, &yuv_vir, "gdc_probe_yuv", NULL, YUV_TOTAL_BYTES);
    if (rc != 0 || !yuv_vir) {
        printf("NRMmzAlloc yuv failed: %d\n", rc);
        return 3;
    }
    fill_yuv420_pattern((uint8_t *)yuv_vir, 0);
    if (fn_flush) fn_flush(yuv_phy, yuv_vir, YUV_TOTAL_BYTES);

    for (int eye = 0; eye < 2; eye++) {
        const char *mname = eye == 0 ? "gdc_p_mesh0" : "gdc_p_mesh1";
        const char *wname = eye == 0 ? "gdc_p_warp0" : "gdc_p_warp1";
        const char *gname = eye == 0 ? "gdc_p_wght0" : "gdc_p_wght1";
        if (fn_alloc(&mesh_phy[eye],   &mesh_vir[eye],   mname, NULL, MESH_BYTES) != 0 ||
            fn_alloc(&warp_phy[eye],   &warp_vir[eye],   wname, NULL, WARP_BYTES) != 0 ||
            fn_alloc(&weight_phy[eye], &weight_vir[eye], gname, NULL, WEIGHT_BYTES) != 0) {
            printf("NRMmzAlloc failed for eye %d\n", eye);
            goto cleanup;
        }
        fill_identity_mesh((float *)mesh_vir[eye]);
        memset(warp_vir[eye], 0, WARP_BYTES);
        memset(weight_vir[eye], 0, WEIGHT_BYTES);
        if (fn_flush) {
            fn_flush(mesh_phy[eye], mesh_vir[eye], MESH_BYTES);
            fn_flush(warp_phy[eye], warp_vir[eye], WARP_BYTES);
            fn_flush(weight_phy[eye], weight_vir[eye], WEIGHT_BYTES);
        }

        NRGdcInitParam init_cfg;
        memset(&init_cfg, 0, sizeof(init_cfg));
        init_cfg.eye             = (uint32_t)eye;
        init_cfg.start_mode      = 3;
        init_cfg.lines64_enable  = (uint32_t)lines64;
        init_cfg.bg_r            = 0;
        init_cfg.bg_g            = 128;
        init_cfg.bg_b            = 128;
        init_cfg.warp_mode       = 0;
        init_cfg.warp_param2     = 1;
        init_cfg.mesh_mode       = 0;
        init_cfg.mesh_row_stride = MESH_COLS * 8;
        init_cfg.weight_stride   = 1;
        init_cfg.warp_phy_addr   = warp_phy[eye];
        init_cfg.warp_size       = WARP_BYTES;
        init_cfg.mesh_phy_addr   = mesh_phy[eye];
        init_cfg.mesh_size       = MESH_BYTES;
        init_cfg.weight_phy_addr = weight_phy[eye];
        init_cfg.weight_size     = WEIGHT_BYTES;

        rc = fn_init(&init_cfg);
        printf("NRGdcInit(eye=%d, mesh=0x%llx, warp=0x%llx, weight=0x%llx) -> %d\n",
               eye, (unsigned long long)mesh_phy[eye],
               (unsigned long long)warp_phy[eye],
               (unsigned long long)weight_phy[eye], rc);
        fflush(stdout);
        if (rc != 0) goto cleanup;
    }

    int total_frames = secs * fps;
    int64_t frame_us = 1000000LL / (fps > 0 ? fps : 60);
    int64_t min_us = 1000000000LL, max_us = 0, sum_us = 0;
    int ok_frames = 0, err_frames = 0;

    printf("Running GDC YUV420p hardware warp: %d frames @ %d fps (%s)\n",
           total_frames, fps, animate ? "animated scale+depth" : "fixed");
    fflush(stdout);

    int64_t t_start = now_us();
    for (int f = 0; f < total_frames && !g_stop; f++) {
        double phase = (double)f / (double)fps;
        float scale = animate ? (1.0f + 0.25f * (float)sin(phase * 1.5)) : fixed_scale;
        float depth = animate ? (4.0f + 2.5f * (float)cos(phase * 1.2)) : fixed_depth;
        if (depth < 1.0f) depth = 1.0f;
        /* Stereo disparity: +/- (IPD/2) * fx / depth, IPD=0.0644m, fx=2485px -> +/- 80.0 / depth */
        float disp = 80.0f / depth;

        int64_t t0 = now_us();
        int frame_err = 0;
        for (int eye = 0; eye < 2; eye++) {
            NRGdcProcessParam req;
            memset(&req, 0, sizeof(req));
            req.eye          = (uint32_t)eye;
            req.pixel_format = 2; /* YUV420p */
            req.width        = OLED_W;
            req.height       = OLED_H;
            req.stride[0]    = OLED_W;
            req.stride[1]    = OLED_W / 2;
            req.stride[2]    = OLED_W / 2;
            req.phy_addr[0]  = yuv_phy;
            req.phy_addr[1]  = yuv_phy + YUV_Y_BYTES;
            req.phy_addr[2]  = yuv_phy + YUV_Y_BYTES + YUV_UV_BYTES;
            req.plane_h[0]   = OLED_H;
            req.plane_h[1]   = OLED_H / 2;
            req.plane_h[2]   = OLED_H / 2;
            req.update_flag  = 1;
            req.warp_mode    = 0;
            req.mesh_phy_addr = mesh_phy[eye];
            req.bg_r = 0;
            req.bg_g = 128;
            req.bg_b = 128;

            float dx = (eye == 0) ? +disp : -disp;
            make_scale_shift_h(req.homography, scale, dx, 0.0f);

            int prc = fn_proc(&req, (!no_reset && f == 0) ? 1 : 0);
            if (prc != 0) {
                if (err_frames < 5) {
                    printf("frame %d eye %d NRGdcProcess -> %d\n", f, eye, prc);
                    fflush(stdout);
                }
                frame_err = 1;
            }
        }
        int64_t dt = now_us() - t0;
        if (frame_err) {
            err_frames++;
        } else {
            ok_frames++;
            if (dt < min_us) min_us = dt;
            if (dt > max_us) max_us = dt;
            sum_us += dt;
        }

        int64_t target = t_start + (int64_t)(f + 1) * frame_us;
        int64_t rem = target - now_us();
        if (rem > 500) usleep((unsigned int)rem);
    }

    if (ok_frames > 0) {
        printf("Done: ok=%d err=%d | GDC 2-eye latency: min=%lld us, avg=%lld us, max=%lld us\n",
               ok_frames, err_frames,
               (long long)min_us, (long long)(sum_us / ok_frames), (long long)max_us);
    } else {
        printf("Done: ok=0 err=%d\n", err_frames);
    }
    fflush(stdout);

cleanup:
    if (yuv_vir) fn_free(yuv_phy, yuv_vir);
    for (int eye = 0; eye < 2; eye++) {
        if (mesh_vir[eye])   fn_free(mesh_phy[eye],   mesh_vir[eye]);
        if (warp_vir[eye])   fn_free(warp_phy[eye],   warp_vir[eye]);
        if (weight_vir[eye]) fn_free(weight_phy[eye], weight_vir[eye]);
    }
    return err_frames > 0 && ok_frames == 0 ? 4 : 0;
}
