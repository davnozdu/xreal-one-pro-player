/* cc -O2 -Isrc tests/spatial.c -o /tmp/spatial && /tmp/spatial */
#include <assert.h>
#include "xreal_spatial.h"

int main(void) {
    enum { N = 48000 };
    static int32_t one[N*2], chunks[N*2], swapped[N*2], mono[N*2];
    struct xreal_spatial a = {0}, b = {0}, c = {0}, d = {0};
    uint32_t seed = 1;
    for (int i = 0; i < N*2; ++i) {
        seed = seed*1664525u + 1013904223u;
        one[i] = chunks[i] = swapped[i^1] = (int32_t)seed;
        mono[i] = one[i & ~1];
    }
    spatial_render(&a, one, N, 2, 0, 1);
    spatial_render(&c, swapped, N, 2, 0, 1);
    spatial_render(&d, mono, N, 2, 0, 1);
    for (int i = 0; i < N;) {
        int n = 1 + i % 1024;
        if (n > N-i) n = N-i;
        spatial_render(&b, chunks+2*i, n, 2, 0, 1);
        i += n;
    }
    assert(!memcmp(one, chunks, sizeof(one)));
    int audible = 0;
    for (int i = 0; i < N*2; ++i) {
        assert(mono[i] == mono[i^1]);
        assert(one[i] == swapped[i^1]);
        assert(one[i] < 1911300000 && one[i] > -1911300000);
        audible |= one[i] != 0;
    }
    assert(audible);
}
