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

struct timespec { long tv_sec; long tv_nsec; };
extern int clock_gettime(int clk_id, struct timespec *tp);

#define RTLD_NOW    0x0002
#define RTLD_LAZY   0x0001
#define RTLD_GLOBAL 0x0100
#define CLOCK_MONOTONIC 1

enum {
    OLED_W = 1920,
    OLED_H = 1080,
    FMT_RGB565 = 2,
    FMT_BGRA = 11,
    FMT_YUV420P = 23,
    YUV_BYTES = OLED_W * OLED_H * 3 / 2,
    RGB565_BYTES = OLED_W * OLED_H * 2,
};

struct display_frame {
    uint32_t width, height, format, stride, size, block, pool;
    uint8_t  driver_data0[0x5c - 0x1c];
    uint32_t plane_stride[3];
    uint8_t  driver_data1[0xf0 - 0x68];
    uint64_t phys_addr[3];
    uint8_t  driver_data2[0x120 - 0x108];
    void    *pixels[3];
    uint8_t  driver_data3[0x2a8 - 0x138];
};

struct display_pool_config {
    uint64_t block_size;
    uint32_t block_count;
    uint32_t remap_mode;
    char     mmz_name[24];
};

_Static_assert(offsetof(struct display_frame, plane_stride) == 0x5c, "plane_stride offset");
_Static_assert(offsetof(struct display_frame, phys_addr) == 0xf0, "phys_addr offset");
_Static_assert(offsetof(struct display_frame, pixels) == 0x120, "pixels offset");
_Static_assert(sizeof(struct display_frame) == 0x2a8, "frame size");
_Static_assert(sizeof(struct display_pool_config) == 40, "pool size");

static int64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + (int64_t)ts.tv_nsec / 1000LL;
}

static void fill_yuv_bars(uint8_t *buf, int frame_idx) {
    static const uint8_t by[8] = {235, 210, 170, 145, 106, 81, 41, 16};
    static const uint8_t bu[8] = {128, 16, 166, 54, 202, 90, 240, 128};
    static const uint8_t bv[8] = {128, 146, 16, 34, 222, 240, 110, 128};
    uint8_t *Y = buf;
    uint8_t *U = buf + OLED_W * OLED_H;
    uint8_t *V = U + (OLED_W / 2) * (OLED_H / 2);
    for (int y = 0; y < OLED_H; y++) {
        uint8_t *row = Y + y * OLED_W;
        for (int x = 0; x < OLED_W; x++) {
            uint8_t l = by[((x + frame_idx * 40) % OLED_W) * 8 / OLED_W];
            if (y < 10 || y >= OLED_H - 10 || x < 10 || x >= OLED_W - 10) l = 235;
            row[x] = l;
        }
    }
    for (int y = 0; y < OLED_H / 2; y++) {
        uint8_t *ru = U + y * (OLED_W / 2);
        uint8_t *rv = V + y * (OLED_W / 2);
        for (int x = 0; x < OLED_W / 2; x++) {
            int bar = (((x * 2 + frame_idx * 40) % OLED_W) * 8) / OLED_W;
            ru[x] = bu[bar];
            rv[x] = bv[bar];
        }
    }
}

static void fill_rgb565_bars(uint16_t *buf, int frame_idx) {
    static const uint16_t cols[8] = {
        0xFFFF, 0xFFE0, 0x07FF, 0x07E0, 0xF81F, 0xF800, 0x001F, 0x0000
    };
    for (int y = 0; y < OLED_H; y++) {
        uint16_t *row = buf + y * OLED_W;
        for (int x = 0; x < OLED_W; x++) {
            uint16_t c = cols[((x + frame_idx * 40) % OLED_W) * 8 / OLED_W];
            if (y < 10 || y >= OLED_H - 10 || x < 10 || x >= OLED_W - 10) c = 0xFFFF;
            row[x] = c;
        }
    }
}

int main(int argc, char **argv) {
    int use_yuv = 1;
    int secs = 3;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--rgb565") == 0) use_yuv = 0;
        else if (strcmp(argv[i], "--secs") == 0 && i + 1 < argc) secs = (int)strtol(argv[++i], NULL, 10);
    }

    void *lib = dlopen("/lib/libdisplayservice.so", RTLD_NOW | RTLD_GLOBAL);
    if (!lib) { printf("dlopen failed: %s\n", dlerror()); return 1; }

    int (*sys_init)(void) = dlsym(lib, "AR_MPI_SYS_Init");
    int (*create_pool)(struct display_pool_config *) = dlsym(lib, "AR_MPI_VB_CreatePool");
    int (*destroy_pool)(int) = dlsym(lib, "AR_MPI_VB_DestroyPool");
    int (*alloc_frame)(struct display_frame *) = dlsym(lib, "get_osd_vb_frame");
    int (*free_frame)(struct display_frame *) = dlsym(lib, "put_osd_vb_frame");
    int (*set_layer_attr)(int, const void *) = dlsym(lib, "AR_MPI_VO_SetVideoLayerAttr");
    int (*set_layer_pos)(int, const void *) = dlsym(lib, "AR_MPI_VO_SetVideoLayerPos");
    int (*set_buf_len)(int, uint32_t) = dlsym(lib, "AR_MPI_VO_SetDisplayBufLen");
    int (*enable_layer)(int) = dlsym(lib, "AR_MPI_VO_EnableVideoLayer");
    int (*disable_layer)(int) = dlsym(lib, "AR_MPI_VO_DisableVideoLayer");
    int (*set_chn_attr)(int, int, const void *) = dlsym(lib, "AR_MPI_VO_SetChnAttr");
    int (*enable_chn)(int, int) = dlsym(lib, "AR_MPI_VO_EnableChn");
    int (*disable_chn)(int, int) = dlsym(lib, "AR_MPI_VO_DisableChn");
    int (*send_osd)(int, struct display_frame *) = dlsym(lib, "send_frame_to_osd");

    if (!sys_init || !create_pool || !alloc_frame || !set_layer_attr || !send_osd || sys_init() != 0) {
        puts("MPI init failed");
        return 2;
    }

    uint32_t fmt = use_yuv ? FMT_YUV420P : FMT_RGB565;
    uint32_t fbytes = use_yuv ? YUV_BYTES : RGB565_BYTES;
    int nbuf = 3;
    struct display_pool_config pcfg = { .block_size = fbytes, .block_count = (uint32_t)nbuf };
    int pool = create_pool(&pcfg);
    if (pool < 0) { printf("CreatePool failed: %d\n", pool); return 3; }

    struct display_frame frames[3];
    for (int i = 0; i < nbuf; i++) {
        memset(&frames[i], 0, sizeof(frames[i]));
        frames[i].width = OLED_W;
        frames[i].height = OLED_H;
        frames[i].format = fmt;
        frames[i].stride = OLED_W;
        frames[i].size = fbytes;
        frames[i].pool = (uint32_t)pool;
        if (alloc_frame(&frames[i]) != 0 || !frames[i].pixels[0] || !frames[i].phys_addr[0]) {
            printf("alloc_frame %d failed (virt=%p phys=0x%llx)\n",
                   i, frames[i].pixels[0], (unsigned long long)frames[i].phys_addr[0]);
            return 4;
        }
        if (use_yuv) {
            uint32_t y_bytes = OLED_W * OLED_H;
            uint32_t uv_bytes = (OLED_W / 2) * (OLED_H / 2);
            frames[i].plane_stride[0] = OLED_W;
            frames[i].plane_stride[1] = OLED_W / 2;
            frames[i].plane_stride[2] = OLED_W / 2;
            frames[i].phys_addr[1] = frames[i].phys_addr[0] + y_bytes;
            frames[i].phys_addr[2] = frames[i].phys_addr[0] + y_bytes + uv_bytes;
            frames[i].pixels[1] = (uint8_t *)frames[i].pixels[0] + y_bytes;
            frames[i].pixels[2] = (uint8_t *)frames[i].pixels[0] + y_bytes + uv_bytes;
            fill_yuv_bars((uint8_t *)frames[i].pixels[0], i);
        } else {
            frames[i].plane_stride[0] = ((OLED_W * 2u) + 127u) & ~127u;
            fill_rgb565_bars((uint16_t *)frames[i].pixels[0], i);
        }
    }

    static const int layers[2] = {1, 17};
    for (int eye = 0; eye < 2; eye++) {
        int layer = layers[eye];
        disable_chn(layer, 0);
        disable_layer(layer);
        if (set_buf_len) set_buf_len(layer, 2);

        uint8_t attr[0x68] = {0};
        uint32_t w = OLED_W, h = OLED_H, one = 1;
        float fps = 120.0f;
        uint32_t stride = use_yuv ? w : ((w * 2u) + 127u) & ~127u;
        memcpy(attr + 0x08, &w, 4);
        memcpy(attr + 0x0c, &h, 4);
        memcpy(attr + 0x10, &w, 4);
        memcpy(attr + 0x14, &h, 4);
        memcpy(attr + 0x18, &fps, 4);
        memcpy(attr + 0x1c, &fmt, 4);
        memcpy(attr + 0x34, &stride, 4);
        memcpy(attr + 0x64, &one, 4);

        int32_t pos[2] = {0, 0};
        uint32_t chn[5] = {0, 0, 0, w, h};
        int r1 = set_layer_attr(layer, attr);
        int r2 = r1 == 0 ? set_layer_pos(layer, pos) : -1;
        int r3 = r2 == 0 ? enable_layer(layer) : -1;
        int r4 = r3 == 0 ? set_chn_attr(layer, 0, chn) : -1;
        int r5 = r4 == 0 ? enable_chn(layer, 0) : -1;
        printf("eye=%d layer=%d fmt=%u -> attr=%d pos=%d en=%d chn=%d ech=%d\n",
               eye, layer, fmt, r1, r2, r3, r4, r5);
        fflush(stdout);
        if (r5 != 0) goto cleanup;
    }

    int64_t t_start = now_us();
    int64_t t_end = t_start + (int64_t)secs * 1000000LL;
    int64_t min_us = 1000000000LL, max_us = 0, sum_us = 0;
    int sent = 0, errs = 0;

    while (now_us() < t_end) {
        int idx = sent % nbuf;
        int64_t t0 = now_us();
        int r0 = send_osd(0, &frames[idx]);
        int r1 = send_osd(1, &frames[idx]);
        int64_t dt = now_us() - t0;
        if (r0 == 0 && r1 == 0) {
            sent++;
            sum_us += dt;
            if (dt < min_us) min_us = dt;
            if (dt > max_us) max_us = dt;
        } else {
            errs++;
            if (errs <= 3) printf("send_osd err: r0=%d r1=%d\n", r0, r1);
            if (errs > 20) break;
        }
    }

    int64_t elapsed = now_us() - t_start;
    double real_fps = elapsed > 0 ? (double)sent * 1000000.0 / (double)elapsed : 0.0;
    printf("BENCH (%s): sent=%d errs=%d in %.2fs -> %.1f FPS | send_2eye: min=%lld avg=%lld max=%lld us\n",
           use_yuv ? "YUV420P" : "RGB565",
           sent, errs, (double)elapsed / 1e6, real_fps,
           (long long)min_us, sent ? (long long)(sum_us / sent) : 0LL, (long long)max_us);
    fflush(stdout);

cleanup:
    for (int eye = 0; eye < 2; eye++) {
        disable_chn(layers[eye], 0);
        disable_layer(layers[eye]);
    }
    for (int i = 0; i < nbuf; i++) free_frame(&frames[i]);
    destroy_pool(pool);
    return 0;
}
