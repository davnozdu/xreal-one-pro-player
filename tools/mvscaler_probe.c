#include <stdint.h>
#include <stddef.h>
extern int printf(const char *fmt, ...);
extern int puts(const char *s);
extern int fflush(void *stream);
extern void *stdout;
extern void *memset(void *s, int c, size_t n);
extern long strtol(const char *s, char **end, int base);
extern void *dlopen(const char *filename, int flags);
extern void *dlsym(void *handle, const char *symbol);
extern char *dlerror(void);
struct timespec { long tv_sec; long tv_nsec; };
extern int clock_gettime(int clk_id, struct timespec *tp);
static int64_t now_us(void) { struct timespec ts; clock_gettime(1, &ts); return ts.tv_sec * 1000000LL + ts.tv_nsec / 1000; }
static void put32(uint8_t *p, int off, uint32_t v) { *(uint32_t *)(p + off) = v; }
#define LOG(...) do { printf(__VA_ARGS__); fflush(stdout); } while (0)
int main(int argc, char **argv) {
    int sw = 1920, sh = 1080;
    int dw = argc > 1 ? (int)strtol(argv[1], 0, 10) : 1280;
    int dh = argc > 2 ? (int)strtol(argv[2], 0, 10) : 720;
    int fmt = argc > 3 ? (int)strtol(argv[3], 0, 10) : 4;
    int runs = argc > 4 ? (int)strtol(argv[4], 0, 10) : 10;
    void *ds = dlopen("/lib/libdisplayservice.so", 2 | 0x100);
    void *hal = dlopen("/usr/lib/libhal_mvscaler.so", 2 | 0x100);
    if (!hal) { LOG("dlopen hal: %s\n", dlerror()); return 1; }
    void *mv = dlopen("/usr/lib/libmpi_mvscaler.so", 2 | 0x100);
    if (!ds || !mv) { LOG("dlopen: %s\n", dlerror()); return 1; }
    int (*sys_init)(void) = dlsym(ds, "AR_MPI_SYS_Init");
    int (*mmz_alloc)(uint64_t *, void **, const char *, const char *, uint32_t) = dlsym(ds, "NRMmzAlloc");
    int (*mmz_free)(uint64_t, void *) = dlsym(ds, "NRMmzFree");
    int (*mv_init)(void) = dlsym(mv, "AR_MPI_MVSCALER_Init");
    int (*mv_exit)(void) = dlsym(mv, "AR_MPI_MVSCALER_Exit");
    int (*mv_crop)(void *) = dlsym(mv, "AR_MPI_MVSCALER_CropResize");
    if (!sys_init || !mmz_alloc || !mmz_free || !mv_init || !mv_exit || !mv_crop) { LOG("dlsym missing\n"); return 2; }
    LOG("sys_init rc=%d\n", sys_init());
    uint32_t sY = (uint32_t)sw * sh, dY = (uint32_t)dw * dh;
    uint64_t sp = 0, dp = 0; void *sv = 0, *dv = 0;
    int r1 = mmz_alloc(&sp, &sv, "mvs_src", 0, sY * 3 / 2);
    int r2 = mmz_alloc(&dp, &dv, "mvs_dst", 0, dY * 3 / 2);
    LOG("mmz src rc=%d phys=0x%llx  dst rc=%d phys=0x%llx\n", r1, (unsigned long long)sp, r2, (unsigned long long)dp);
    if (r1 || r2 || !sv || !dv) return 3;
    uint8_t *s = sv, *d = dv;
    /* Y: horizontal ramp x/8, U: vertical ramp, V: 200 */
    for (int y = 0; y < sh; y++) for (int x = 0; x < sw; x++) s[y * sw + x] = (uint8_t)(x / 8);
    for (int y = 0; y < sh / 2; y++) for (int x = 0; x < sw / 2; x++) { s[sY + y * (sw / 2) + x] = (uint8_t)(y / 3); s[sY + sY / 4 + y * (sw / 2) + x] = 200; }
    memset(d, 7, dY * 3 / 2);
    LOG("mv_init rc=%d\n", mv_init());
    static uint8_t p[0x400];
    memset(p, 0, sizeof p);
    put32(p, 0x04, 1); put32(p, 0x08, (uint32_t)fmt);
    put32(p, 0x10, (uint32_t)sw); put32(p, 0x14, (uint32_t)sh); put32(p, 0x18, (uint32_t)fmt);
    put32(p, 0x28, (uint32_t)sp); put32(p, 0x2c, (uint32_t)sw);
    put32(p, 0x38, (uint32_t)(sp + sY)); put32(p, 0x3c, (uint32_t)sw / 2);
    put32(p, 0x48, (uint32_t)(sp + sY + sY / 4)); put32(p, 0x4c, (uint32_t)sw / 2);
    put32(p, 0x60, 0); put32(p, 0x64, 0); put32(p, 0x68, (uint32_t)sw); put32(p, 0x6c, (uint32_t)sh);
    put32(p, 0x70, (uint32_t)dw); put32(p, 0x74, (uint32_t)dh); put32(p, 0x78, (uint32_t)fmt);
    put32(p, 0x88, (uint32_t)dp); put32(p, 0x8c, (uint32_t)dw);
    put32(p, 0x98, (uint32_t)(dp + dY)); put32(p, 0x9c, (uint32_t)dw / 2);
    put32(p, 0xa8, (uint32_t)(dp + dY + dY / 4)); put32(p, 0xac, (uint32_t)dw / 2);
    for (int i = 0; i < runs; i++) {
        LOG("run %d: calling CropResize\n", i);
        int64_t t0 = now_us();
        int rc = mv_crop(p);
        int64_t dt = now_us() - t0;
        LOG("run %d: rc=0x%x dt=%lld us\n", i, (unsigned)rc, (long long)dt);
        if (rc) break;
    }
    /* verify: dst Y at x' should be about (x'*sw/dw)/8; U row y' about (y'*sh/dh)/3 */
    int bad = 0, changed = 0;
    for (int x = 0; x < dw; x += dw / 16) {
        int got = d[(dh / 2) * dw + x], want = (x * sw / dw) / 8;
        if (got != 7) changed++;
        if (got - want > 3 || want - got > 3) bad++;
        LOG("Y[%d]=%d want~%d\n", x, got, want);
    }
    for (int y = 0; y < dh / 2; y += dh / 8) LOG("U row %d=%d want~%d  V=%d\n", y, d[dY + y * (dw / 2) + 10], (y * sh / dh) / 3, d[dY + dY / 4 + y * (dw / 2) + 10]);
    LOG("verify: changed=%d bad=%d\n", changed, bad);
    LOG("mv_exit rc=%d\n", mv_exit());
    mmz_free(sp, sv); mmz_free(dp, dv);
    return 0;
}
