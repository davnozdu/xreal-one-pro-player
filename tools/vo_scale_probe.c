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
struct timespec { long tv_sec; long tv_nsec; };
extern int clock_gettime(int clk_id, struct timespec *tp);
#define RTLD_NOW 2
#define RTLD_GLOBAL 0x100
enum { OW = 1920, OH = 1080, FMT_RGB565 = 2 };
struct display_frame {
    uint32_t width, height, format, stride, size, block, pool;
    uint8_t  d0[0x5c - 0x1c];
    uint32_t plane_stride[3];
    uint8_t  d1[0xf0 - 0x68];
    uint64_t phys_addr[3];
    uint8_t  d2[0x120 - 0x108];
    void    *pixels[3];
    uint8_t  d3[0x2a8 - 0x138];
};
struct display_pool_config { uint64_t block_size; uint32_t block_count; uint32_t remap_mode; char mmz_name[24]; };
static int64_t now_us(void) { struct timespec ts; clock_gettime(1, &ts); return ts.tv_sec * 1000000LL + ts.tv_nsec / 1000; }
/* Pattern: 8 colour bars, white 8px border, red cross in the middle, 120px grid. */
static void fill(uint16_t *buf, int w, int h, int stride_px) {
    static const uint16_t cols[8] = {0xFFFF,0xFFE0,0x07FF,0x07E0,0xF81F,0xF800,0x001F,0x4208};
    for (int y = 0; y < h; y++) {
        uint16_t *row = buf + (size_t)y * stride_px;
        for (int x = 0; x < w; x++) {
            uint16_t c = cols[x * 8 / w];
            if (x % 120 == 0 || y % 120 == 0) c = 0x0000;
            if (y < 8 || y >= h - 8 || x < 8 || x >= w - 8) c = 0xFFFF;
            if ((x >= w/2 - 4 && x < w/2 + 4) || (y >= h/2 - 4 && y < h/2 + 4)) c = 0xF800;
            row[x] = c;
        }
    }
}
static void dump(const char *tag, const uint8_t *p, int n) {
    printf("%s:", tag);
    for (int i = 0; i < n; i += 4) printf(" %u", *(const uint32_t *)(p + i));
    puts("");
}
int main(int argc, char **argv) {
    /* mode: chn = channel rect smaller; layer = layer disp rect smaller; frame = small frame into full chn */
    const char *mode = argc > 1 ? argv[1] : "chn";
    int tw = argc > 2 ? (int)strtol(argv[2], 0, 10) : 1280;
    int th = argc > 3 ? (int)strtol(argv[3], 0, 10) : 720;
    int secs = argc > 4 ? (int)strtol(argv[4], 0, 10) : 8;
    uint32_t memmode = argc > 5 ? (uint32_t)strtol(argv[5], 0, 10) : 0; /* attr+0x64: 0 DEFAULT, 1 LOW (no fusion) */
    void *lib = dlopen("/lib/libdisplayservice.so", RTLD_NOW | RTLD_GLOBAL);
    if (!lib) { printf("dlopen: %s\n", dlerror()); return 1; }
    int (*sys_init)(void) = dlsym(lib, "AR_MPI_SYS_Init");
    int (*create_pool)(struct display_pool_config *) = dlsym(lib, "AR_MPI_VB_CreatePool");
    int (*destroy_pool)(int) = dlsym(lib, "AR_MPI_VB_DestroyPool");
    int (*alloc_frame)(struct display_frame *) = dlsym(lib, "get_osd_vb_frame");
    int (*free_frame)(struct display_frame *) = dlsym(lib, "put_osd_vb_frame");
    int (*set_layer_attr)(int, const void *) = dlsym(lib, "AR_MPI_VO_SetVideoLayerAttr");
    int (*get_layer_attr)(int, void *) = dlsym(lib, "AR_MPI_VO_GetVideoLayerAttr");
    int (*set_layer_pos)(int, const void *) = dlsym(lib, "AR_MPI_VO_SetVideoLayerPos");
    int (*set_buf_len)(int, uint32_t) = dlsym(lib, "AR_MPI_VO_SetDisplayBufLen");
    int (*enable_layer)(int) = dlsym(lib, "AR_MPI_VO_EnableVideoLayer");
    int (*disable_layer)(int) = dlsym(lib, "AR_MPI_VO_DisableVideoLayer");
    int (*set_chn_attr)(int, int, const void *) = dlsym(lib, "AR_MPI_VO_SetChnAttr");
    int (*get_chn_attr)(int, int, void *) = dlsym(lib, "AR_MPI_VO_GetChnAttr");
    int (*enable_chn)(int, int) = dlsym(lib, "AR_MPI_VO_EnableChn");
    int (*disable_chn)(int, int) = dlsym(lib, "AR_MPI_VO_DisableChn");
    int (*send_osd)(int, struct display_frame *) = dlsym(lib, "send_frame_to_osd");
    if (!sys_init || sys_init() != 0) { puts("init failed"); return 2; }

    int small_frame = strcmp(mode, "frame") == 0;
    int fw = small_frame ? tw : OW, fh = small_frame ? th : OH;
    uint32_t fstride = ((uint32_t)fw * 2u + 127u) & ~127u;
    uint32_t fbytes = fstride * (uint32_t)fh;
    struct display_pool_config pc = { .block_size = fbytes, .block_count = 3 };
    int pool = create_pool(&pc);
    if (pool < 0) { printf("pool %d\n", pool); return 3; }
    struct display_frame fr[3];
    for (int i = 0; i < 3; i++) {
        memset(&fr[i], 0, sizeof fr[i]);
        fr[i].width = (uint32_t)fw; fr[i].height = (uint32_t)fh; fr[i].format = FMT_RGB565;
        fr[i].stride = (uint32_t)fw; fr[i].size = fbytes; fr[i].pool = (uint32_t)pool;
        if (alloc_frame(&fr[i]) != 0 || !fr[i].pixels[0]) { printf("alloc %d failed\n", i); return 4; }
        fr[i].plane_stride[0] = fstride;
        fill((uint16_t *)fr[i].pixels[0], fw, fh, (int)(fstride / 2));
    }
    printf("mode=%s target=%dx%d frame=%dx%d stride=%u\n", mode, tw, th, fw, fh, fstride);
    int lb = argc > 6 ? (int)strtol(argv[6], 0, 10) : 1;
    const int layers[2] = {lb, 16 + lb};
    printf("layers %d/%d\n", layers[0], layers[1]);
    int x = ((OW - tw) / 2) & ~1, y = ((OH - th) / 2) & ~1;
    int ok = 1;
    for (int e = 0; e < 2 && ok; e++) {
        int L = layers[e];
        printf("eye %d: reset layer\n", e); fflush(stdout);
        disable_chn(L, 0); disable_layer(L);
        if (set_buf_len) set_buf_len(L, 2);
        uint8_t a[0x68] = {0};
        uint32_t dx = 0, dy = 0, dw = OW, dh = OH, iw = OW, ih = OH, one = 1, fmt = FMT_RGB565;
        uint32_t lstride = ((uint32_t)OW * 2u + 127u) & ~127u;
        if (strcmp(mode, "layer") == 0) { dx = (uint32_t)x; dy = (uint32_t)y; dw = (uint32_t)tw; dh = (uint32_t)th; }
        if (strcmp(mode, "layerimg") == 0) { iw = (uint32_t)tw; ih = (uint32_t)th; lstride = ((uint32_t)tw * 2u + 127u) & ~127u; }
        float fps = 120.0f;
        memcpy(a + 0x00, &dx, 4); memcpy(a + 0x04, &dy, 4);
        memcpy(a + 0x08, &dw, 4); memcpy(a + 0x0c, &dh, 4);
        memcpy(a + 0x10, &iw, 4); memcpy(a + 0x14, &ih, 4);
        memcpy(a + 0x18, &fps, 4); memcpy(a + 0x1c, &fmt, 4);
        memcpy(a + 0x34, &lstride, 4); memcpy(a + 0x64, &memmode, 4); (void)one;
        int32_t pos[2] = {(int32_t)dx, (int32_t)dy};
        uint32_t chn[8] = {0, 0, 0, OW, OH, 0, 0, 0};
        if (strcmp(mode, "chn") == 0) { chn[1] = (uint32_t)x; chn[2] = (uint32_t)y; chn[3] = (uint32_t)tw; chn[4] = (uint32_t)th; }
        if (strcmp(mode, "layerimg") == 0) { chn[3] = (uint32_t)tw; chn[4] = (uint32_t)th; }
        printf("eye %d: set_layer_attr memmode=%u\n", e, memmode); fflush(stdout);
        int r1 = set_layer_attr(L, a);
        printf("  attr rc=0x%x\n", (unsigned)r1); fflush(stdout);
        int r2 = r1 == 0 ? set_layer_pos(L, pos) : -1;
        int r3 = r2 == 0 ? enable_layer(L) : -1;
        printf("  layer enabled rc=0x%x, set_chn\n", (unsigned)r3); fflush(stdout);
        int r4 = r3 == 0 ? set_chn_attr(L, 0, chn) : -1;
        int r5 = r4 == 0 ? enable_chn(L, 0) : -1;
        printf("eye %d layer %d: attr=0x%x pos=0x%x en=0x%x chn=0x%x ech=0x%x\n", e, L,
               (unsigned)r1, (unsigned)r2, (unsigned)r3, (unsigned)r4, (unsigned)r5);
        uint8_t ga[0x68] = {0}; uint8_t gc[32] = {0};
        if (get_layer_attr && get_layer_attr(L, ga) == 0) dump("  layer", ga, 0x40);
        if (get_chn_attr && get_chn_attr(L, 0, gc) == 0) dump("  chn", gc, 32);
        fflush(stdout);
        if (r5 != 0) ok = 0;
    }
    if (ok) {
        int64_t end = now_us() + secs * 1000000LL, next = now_us();
        int sent = 0, errs = 0; int64_t worst = 0;
        while (now_us() < end) {
            int64_t n = now_us(); if (next > n) usleep((unsigned)(next - n)); next += 16667;
            int i = sent % 3; int64_t t0 = now_us();
            int a0 = send_osd(0, &fr[i]), a1 = send_osd(1, &fr[i]);
            int64_t dt = now_us() - t0; if (dt > worst) worst = dt;
            if (sent == 0 && errs == 0) { printf("first send rc %d %d (%lld us)\n", a0, a1, (long long)dt); fflush(stdout); }
            if (a0 || a1) { if (++errs <= 3) printf("send err 0x%x 0x%x\n", (unsigned)a0, (unsigned)a1); if (errs > 30) break; }
            else sent++;
        }
        printf("sent=%d errs=%d worst_send=%lld us\n", sent, errs, (long long)worst);
    }
    for (int e = 0; e < 2; e++) { disable_chn(layers[e], 0); disable_layer(layers[e]); }
    for (int i = 0; i < 3; i++) free_frame(&fr[i]);
    destroy_pool(pool);
    fflush(stdout);
    return 0;
}
