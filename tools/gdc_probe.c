#include <stdint.h>
#include <stddef.h>

extern int printf(const char *fmt, ...);
extern int puts(const char *s);
extern int fflush(void *stream);
extern void *stdout;
extern void *memset(void *s, int c, size_t n);
extern void *memcpy(void *dst, const void *src, size_t n);
extern int strcmp(const char *a, const char *b);
extern long strtol(const char *s, char **end, int base);
extern int usleep(unsigned int usec);
extern void *dlopen(const char *filename, int flags);
extern void *dlsym(void *handle, const char *symbol);
extern char *dlerror(void);
extern double sin(double x);
extern double cos(double x);

struct timespec { long tv_sec; long tv_nsec; };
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
#define MESH_BYTES (MESH_COLS * MESH_ROWS * 8) /* 17080 */
#define WARP_BYTES 85644
#define WEIGHT_BYTES 16384
#define YUV_Y_BYTES (OLED_W * OLED_H)
#define YUV_UV_BYTES ((OLED_W / 2) * (OLED_H / 2))
#define YUV_TOTAL_BYTES (YUV_Y_BYTES + 2 * YUV_UV_BYTES)

typedef struct __attribute__((packed)) {
    uint32_t eye;              /* +0x00: 0 = left (gdc1), 1 = right (gdc0) */
    uint8_t  start_mode;       /* +0x04: 3 */
    uint32_t lines64_enable;   /* +0x05: 0 or 1 */
    uint8_t  bg_r, bg_g, bg_b, bg_a;
    uint32_t warp_mode;        /* +0x0d: 0 */
    uint32_t warp_param2;      /* +0x11: 1 */
    uint32_t mesh_mode;        /* +0x15: 0 */
    uint32_t mesh_row_stride;  /* +0x19: 61*8 */
    uint32_t weight_stride;    /* +0x1d: 1 */
    uint64_t warp_phy_addr;    /* +0x21 */
    uint32_t warp_size;        /* +0x29 */
    uint64_t mesh_phy_addr;    /* +0x2d */
    uint32_t mesh_size;        /* +0x35 */
    uint64_t weight_phy_addr;  /* +0x39 */
    uint32_t weight_size;      /* +0x41 */
} NRGdcInitParam;

typedef struct __attribute__((packed)) {
    uint32_t eye;              /* +0x00 */
    uint32_t pixel_format;     /* +0x04: 2 = YUV420p */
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
    float    homography[9];    /* +0x89..+0xac */
    uint8_t  reserved3[12];    /* +0xad..+0xb8 */
    uint64_t mesh_phy_addr;    /* +0xb9 */
    uint8_t  reserved4[44];    /* +0xc1..+0xec */
    uint8_t  bg_r, bg_g, bg_b, bg_a;
} NRGdcProcessParam;

_Static_assert(sizeof(NRGdcInitParam) == 0x45, "NRGdcInitParam size");
_Static_assert(sizeof(NRGdcProcessParam) == 0xf1, "NRGdcProcessParam size");

typedef int (*fn_config_t)(const uint32_t *cfg);
typedef int (*fn_set_cb_t)(void (*cb)(int, int, void *));
typedef int (*fn_set_cb_en_t)(int en);
typedef int (*fn_mmz_alloc_t)(uint64_t *phy, void **vir, const char *name, const char *zone, uint32_t len);
typedef int (*fn_mmz_free_t)(uint64_t phy, void *vir);
typedef int (*fn_gdc_init_t)(const NRGdcInitParam *cfg);
typedef int (*fn_gdc_proc_t)(const NRGdcProcessParam *req, uint8_t need_reset);
typedef int (*fn_flush_cache_t)(uint64_t phy, void *vir, uint32_t len);

static volatile int g_stop = 0;
static volatile int g_ready = 0;
static volatile int g_cb_count = 0;
static volatile int g_ok_frames = 0;
static volatile int g_err_frames = 0;
static volatile int64_t g_sum_us = 0;
static volatile int64_t g_min_us = 1000000000LL;
static volatile int64_t g_max_us = 0;

static fn_gdc_proc_t g_fn_proc = NULL;
static uint64_t g_yuv_phy = 0;
static uint64_t g_mesh_phy[2] = {0, 0};

static void on_sig(int s) { (void)s; g_stop = 1; }

static int64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + (int64_t)ts.tv_nsec / 1000LL;
}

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

static void fill_yuv420_pattern(uint8_t *yuv) {
    static const uint8_t bars_y[8] = {235, 210, 170, 145, 106,  81,  41,  16};
    static const uint8_t bars_u[8] = {128,  16, 166,  54, 202,  90, 240, 128};
    static const uint8_t bars_v[8] = {128, 146,  16,  34, 222, 240, 110, 128};
    uint8_t *Y = yuv;
    uint8_t *U = yuv + YUV_Y_BYTES;
    uint8_t *V = U + YUV_UV_BYTES;
    for (int y = 0; y < OLED_H; y++) {
        uint8_t *row = Y + y * OLED_W;
        int border = (y < 12 || y >= OLED_H - 12);
        int cross = (y >= OLED_H / 2 - 2 && y <= OLED_H / 2 + 2);
        for (int x = 0; x < OLED_W; x++) {
            uint8_t luma = bars_y[(x * 8) / OLED_W];
            if (border || x < 12 || x >= OLED_W - 12 || cross ||
                (x >= OLED_W / 2 - 2 && x <= OLED_W / 2 + 2))
                luma = 235;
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

static void make_scale_shift_h(float h[9], float scale, float dx, float dy) {
    float inv_s = 1.0f / scale;
    float cx = (float)OLED_W * 0.5f;
    float cy = (float)OLED_H * 0.5f;
    h[0] = inv_s; h[1] = 0.0f;  h[2] = cx - (cx + dx) * inv_s;
    h[3] = 0.0f;  h[4] = inv_s; h[5] = cy - (cy + dy) * inv_s;
    h[6] = 0.0f;  h[7] = 0.0f;  h[8] = 1.0f;
}

/* Called by libdisplayservice.so on VO Vsync/line interrupt (matches test_libdisplayservice display_submit). */
static void on_vo_callback(int vo_id, int irq_mask, void *info) {
    (void)vo_id;
    (void)info;
    int cnt = ++g_cb_count;
    if (!g_ready || g_stop || !g_fn_proc) return;
    if ((irq_mask & 2) == 0) return; /* bit 1 = frame submit trigger, per test_libdisplayservice @ 0x40313c */

    double phase = (double)cnt / 120.0;
    float scale = 1.0f + 0.20f * (float)sin(phase * 1.5);
    float depth = 4.0f + 2.0f * (float)cos(phase * 1.2);
    float disp = 80.0f / depth;

    int64_t t0 = now_us();
    int err = 0;
    for (int eye = 0; eye < 2; eye++) {
        NRGdcProcessParam req;
        memset(&req, 0, sizeof(req));
        req.eye           = (uint32_t)eye;
        req.pixel_format  = 2; /* YUV420p */
        req.width         = OLED_W;
        req.height        = OLED_H;
        req.stride[0]     = OLED_W;
        req.stride[1]     = OLED_W / 2;
        req.stride[2]     = OLED_W / 2;
        req.phy_addr[0]   = g_yuv_phy;
        req.phy_addr[1]   = g_yuv_phy + YUV_Y_BYTES;
        req.phy_addr[2]   = g_yuv_phy + YUV_Y_BYTES + YUV_UV_BYTES;
        req.plane_h[0]    = OLED_H;
        req.plane_h[1]    = OLED_H / 2;
        req.plane_h[2]    = OLED_H / 2;
        req.update_flag   = 1;
        req.warp_mode     = 0;
        req.mesh_phy_addr = g_mesh_phy[eye];
        req.bg_r = 0; req.bg_g = 128; req.bg_b = 128;
        make_scale_shift_h(req.homography, scale, (eye == 0) ? +disp : -disp, 0.0f);
        if (g_fn_proc(&req, 0) != 0) err = 1;
    }
    int64_t dt = now_us() - t0;
    if (err) {
        g_err_frames++;
    } else {
        g_ok_frames++;
        g_sum_us += dt;
        if (dt < g_min_us) g_min_us = dt;
        if (dt > g_max_us) g_max_us = dt;
    }
}

int main(int argc, char **argv) {
    int secs = 5;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--secs") == 0 && i + 1 < argc)
            secs = (int)strtol(argv[++i], NULL, 10);
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    puts("gdc_probe: loading /lib/libdisplayservice.so...");
    fflush(stdout);
    void *lib = dlopen("/lib/libdisplayservice.so", RTLD_NOW | RTLD_GLOBAL);
    if (!lib) {
        printf("dlopen failed: %s\n", dlerror());
        return 1;
    }

    fn_set_cb_t    fn_cb    = (fn_set_cb_t)dlsym(lib, "NRDisplaySetCallback");
    fn_config_t    fn_cfg   = (fn_config_t)dlsym(lib, "NRDisplayConfigService");
    fn_set_cb_en_t fn_cben  = (fn_set_cb_en_t)dlsym(lib, "NRDisplaySetCallbackEnable");
    fn_mmz_alloc_t fn_alloc = (fn_mmz_alloc_t)dlsym(lib, "NRMmzAlloc");
    fn_mmz_free_t  fn_free  = (fn_mmz_free_t)dlsym(lib, "NRMmzFree");
    fn_gdc_init_t  fn_init  = (fn_gdc_init_t)dlsym(lib, "NRGdcInit");
    g_fn_proc               = (fn_gdc_proc_t)dlsym(lib, "NRGdcProcess");

    void *hal = dlopen("/usr/lib/libhal_sys.so", RTLD_LAZY | RTLD_GLOBAL);
    fn_flush_cache_t fn_flush = hal ? (fn_flush_cache_t)dlsym(hal, "ar_hal_sys_mmz_flush_cache") : NULL;

    if (!fn_cb || !fn_cfg || !fn_cben || !fn_alloc || !fn_free || !fn_init || !g_fn_proc) {
        puts("Missing required symbols");
        return 2;
    }

    uint64_t warp_phy[2] = {0}, weight_phy[2] = {0};
    void *mesh_vir[2] = {0}, *warp_vir[2] = {0}, *weight_vir[2] = {0}, *yuv_vir = NULL;

    if (fn_alloc(&g_yuv_phy, &yuv_vir, "gdc_p_yuv", NULL, YUV_TOTAL_BYTES) != 0) {
        puts("NRMmzAlloc yuv failed");
        return 3;
    }
    fill_yuv420_pattern((uint8_t *)yuv_vir);
    if (fn_flush) fn_flush(g_yuv_phy, yuv_vir, YUV_TOTAL_BYTES);

    for (int eye = 0; eye < 2; eye++) {
        if (fn_alloc(&g_mesh_phy[eye], &mesh_vir[eye], eye ? "gdc_m1" : "gdc_m0", NULL, MESH_BYTES) != 0 ||
            fn_alloc(&warp_phy[eye],   &warp_vir[eye], eye ? "gdc_w1" : "gdc_w0", NULL, WARP_BYTES) != 0 ||
            fn_alloc(&weight_phy[eye], &weight_vir[eye], eye ? "gdc_g1" : "gdc_g0", NULL, WEIGHT_BYTES) != 0) {
            puts("NRMmzAlloc eye buffers failed");
            goto cleanup;
        }
        fill_identity_mesh((float *)mesh_vir[eye]);
        memset(warp_vir[eye], 0, WARP_BYTES);
        memset(weight_vir[eye], 0, WEIGHT_BYTES);
        if (fn_flush) {
            fn_flush(g_mesh_phy[eye], mesh_vir[eye], MESH_BYTES);
            fn_flush(warp_phy[eye],   warp_vir[eye], WARP_BYTES);
            fn_flush(weight_phy[eye], weight_vir[eye], WEIGHT_BYTES);
        }
    }

    /* Exact sequence from vendor test_libdisplayservice @ 0x402a18..0x402ad0: */
    fn_cb(on_vo_callback);
    const uint32_t cfg[3] = {4, 1, 0};
    puts("gdc_probe: calling NRDisplayConfigService({4,1,0})...");
    fflush(stdout);
    int rc = fn_cfg(cfg);
    printf("NRDisplayConfigService -> %d\n", rc);
    fflush(stdout);
    if (rc != 0) goto cleanup;

    for (int eye = 0; eye < 2; eye++) {
        NRGdcInitParam init_cfg;
        memset(&init_cfg, 0, sizeof(init_cfg));
        init_cfg.eye             = (uint32_t)eye;
        init_cfg.start_mode      = 3;
        init_cfg.lines64_enable  = 0;
        init_cfg.bg_r = 0; init_cfg.bg_g = 128; init_cfg.bg_b = 128;
        init_cfg.warp_mode       = 0;
        init_cfg.warp_param2     = 1;
        init_cfg.mesh_mode       = 0;
        init_cfg.mesh_row_stride = MESH_COLS * 8;
        init_cfg.weight_stride   = 1;
        init_cfg.warp_phy_addr   = warp_phy[eye];
        init_cfg.warp_size       = WARP_BYTES;
        init_cfg.mesh_phy_addr   = g_mesh_phy[eye];
        init_cfg.mesh_size       = MESH_BYTES;
        init_cfg.weight_phy_addr = weight_phy[eye];
        init_cfg.weight_size     = WEIGHT_BYTES;
        rc = fn_init(&init_cfg);
        printf("NRGdcInit(eye=%d) -> %d\n", eye, rc);
        fflush(stdout);
        if (rc != 0) goto cleanup;
    }

    g_ready = 1;
    fn_cben(1);
    int64_t t0 = now_us();
    for (int s = 0; s < secs && !g_stop; s++) {
        usleep(1000000);
        int64_t el_ms = (now_us() - t0) / 1000;
        printf("[%ds] cb=%d ok=%d err=%d fps=%.1f\n",
               s + 1, g_cb_count, g_ok_frames, g_err_frames,
               el_ms > 0 ? (double)g_ok_frames * 1000.0 / (double)el_ms : 0.0);
        fflush(stdout);
    }
    g_ready = 0;
    fn_cben(0);

    if (g_ok_frames > 0) {
        printf("RESULT: ok=%d err=%d | 2-eye GDC latency: min=%lld us avg=%lld us max=%lld us\n",
               g_ok_frames, g_err_frames,
               (long long)g_min_us, (long long)(g_sum_us / g_ok_frames), (long long)g_max_us);
    }
    fflush(stdout);

cleanup:
    if (yuv_vir) fn_free(g_yuv_phy, yuv_vir);
    for (int eye = 0; eye < 2; eye++) {
        if (mesh_vir[eye])   fn_free(g_mesh_phy[eye], mesh_vir[eye]);
        if (warp_vir[eye])   fn_free(warp_phy[eye],   warp_vir[eye]);
        if (weight_vir[eye]) fn_free(weight_phy[eye], weight_vir[eye]);
    }
    return 0;
}
