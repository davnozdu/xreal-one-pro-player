/* The fast row expansion and stream parsing give the same bytes as the originals.
 * Runs on the glasses: compares with the vendor's own functions in libmpi_vdec.so. */
#include "../src/xreal_scale.c"
#include "../src/xreal_nal_fast.h"
#include <dlfcn.h>
#include <stdio.h>
#include <time.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>
static double ms(void) { struct timespec t; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t); return t.tv_sec * 1e3 + t.tv_nsec / 1e6; }
static void old_row(uint8_t *d, const uint8_t *s, int w, int r) { for (int x = 0; x + 16 <= w; x += 16) vst1q_u8(d + x, expand_range(vld1q_u8(s + x), r)); }
typedef int (*find_fn)(const uint8_t *, int, int *, int *);
typedef int (*rbsp_fn)(const uint8_t *, int *, uint8_t *, int *);
static int parse(find_fn find, rbsp_fn un, const char *name) {
    static uint8_t b[5000], o1[5000], o2[5000];
    int bad = 0, cut = 0, errors = 0;
    for (int n = 0; n < 60000; n++) {
        int size = 8 + rand() % (n % 5 ? 300 : 4000), dense = rand() % 4;
        for (int i = 0; i < size + 8; i++) b[i] = dense == 0 ? rand() % 5 : dense == 1 && rand() % 9 == 0 ? rand() % 4 : rand();
        if (rand() % 2) { b[0] = b[1] = b[2] = 0; b[3] = 1; }
        int s1 = 7, e1 = 7, s2 = 9, e2 = 9, r1 = find(b, size, &s1, &e1), r2 = nal_find_unit(b, size, &s2, &e2);
        if (r1 != r2 || s1 != s2 || e1 != e2) bad++;
        cut += r1 > 0;
        int n1 = size, n2 = size, m1 = rand() % 3 ? 5000 : rand() % size, m2 = m1;
        memset(o1, 0, size); memset(o2, 0, size);
        r1 = un(b, &n1, o1, &m1); r2 = nal_unescape(b, &n2, o2, &m2);
        if (r1 != r2 || (r1 >= 0 && (n1 != n2 || m1 != m2 || memcmp(o1, o2, r1)))) bad++;
        errors += r1 < 0;
    }
    /* like a film: real start code, random payload with escapes */
    int size = 200000; uint8_t *f = malloc(size + 8), *o = malloc(size + 8); int s, e, k, m;
    for (int i = 0; i < size; i++) f[i] = rand() | (i > 2 && !f[i - 1]);
    f[0] = f[1] = f[2] = 0; f[3] = 1;
    double t = ms(); for (int i = 0; i < 20; i++) { find(f, size, &s, &e); k = size - 4; m = size; un(f + 4, &k, o, &m); } double a = ms() - t;
    t = ms(); for (int i = 0; i < 20; i++) { nal_find_unit(f, size, &s, &e); k = size - 4; m = size; nal_unescape(f + 4, &k, o, &m); } double c = ms() - t;
    printf("%s: %d mismatches of 120000 (%d units, %d refused); 200 KB: %.2f -> %.2f ms\n", name, bad, cut, errors, a / 20, c / 20);
    return bad;
}
int main(void) {
    int bad = 0;
    uint8_t in[256 + 64], a[320], c[320];
    for (int r = XREAL_RANGE_LUMA; r <= XREAL_RANGE_CHROMA; r++) for (int w = 64; w <= 256; w += 16) {
        for (int i = 0; i < 256; i++) in[i] = i; old_row(a, in, w, r); copy_expanded(c, in, w, r); bad += !!memcmp(a, c, w); }
    for (int r = XREAL_RANGE_LUMA; r <= XREAL_RANGE_CHROMA; r++) { for (int i = 0; i < 256; i++) in[i] = i; old_row(a, in, 256, r); copy_expanded(c, in, 256, r); bad += !!memcmp(a, c, 256); }
    printf("expansion: %d mismatches\n", bad);
    dlopen("/lib/libdisplayservice.so", RTLD_NOW | RTLD_GLOBAL);
    void *v = dlopen("/usr/lib/libmpi_vdec.so", RTLD_LAZY), *y = dlopen("/usr/lib/libmpi_sys.so", RTLD_LAZY);
    if (!v || !y) { printf("%s\n", dlerror()); _exit(1); }
    bad += parse(dlsym(v, "h264_find_nal_unit"), dlsym(v, "h264_nal_to_rbsp"), "H.264");
    bad += parse(dlsym(v, "h265_find_nal_unit"), dlsym(v, "h265_nal_to_rbsp"), "HEVC");
    int (*init)(void) = dlsym(RTLD_DEFAULT, "AR_MPI_SYS_Init"); if (init) init();
    int (*al)(uint64_t *, void **, const char *, const char *, uint32_t) = dlsym(y, "AR_MPI_SYS_MmzAlloc"); int (*fr)(uint64_t, void *) = dlsym(y, "AR_MPI_SYS_MmzFree");
    uint64_t pa; void *d = 0; int n = 1920 * 1080 * 3 / 2; uint8_t *src = malloc(n * 4); memset(src, 90, n * 4);
    if (al(&pa, &d, "CompYUV", 0, n) == 0 && d) {
        double t = ms(); for (int i = 0; i < 12; i++) memcpy(d, src + (i & 3) * n, n); double m = (ms() - t) / 12, o, q;
        t = ms(); for (int i = 0; i < 12; i++) for (int l = 0; l < 1620; l++) old_row((uint8_t *)d + l * 1920, src + (i & 3) * n + l * 1920, 1920, l < 1080 ? XREAL_RANGE_LUMA : XREAL_RANGE_CHROMA); o = (ms() - t) / 12;
        t = ms(); for (int i = 0; i < 12; i++) for (int l = 0; l < 1620; l++) copy_expanded((uint8_t *)d + l * 1920, src + (i & 3) * n + l * 1920, 1920, l < 1080 ? XREAL_RANGE_LUMA : XREAL_RANGE_CHROMA); q = (ms() - t) / 12;
        printf("frame into display memory: memcpy %.1f, old expansion %.1f, new %.1f ms\n", m, o, q); fr(pa, d); }
    printf(bad ? "FAIL\n" : "OK\n"); fflush(stdout); _exit(bad != 0);
}
