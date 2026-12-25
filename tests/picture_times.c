/* Times of decoded pictures (src/xreal_pts.h). Runs anywhere: cc -o t tests/picture_times.c && ./t
 * The decoder below behaves as the one in the glasses: it decodes in the order of sending, holds
 * DEPTH pictures back and names the packet decoded last. */
#include "../src/xreal_pts.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
enum { N = 4000, AHEAD = 12 };
static int order[N + 8], n;
static void film(int bframes) {      /* -1: rare B pictures */
    n = 0;
    for (int i = 0; i < N;) {        /* a P picture is sent before the B pictures shown before it */
        int b = bframes >= 0 ? bframes : rand() % 25 ? 0 : 1 + rand() % 3;
        int last = i + b < N ? i + b : N - 1;
        order[n++] = last;
        for (int k = i; k < last; k++) order[n++] = k;
        i = last + 1;
    }
}
int main(void) {
    for (int b = -1; b < 4; b++) for (int depth = 1; depth < 5; depth++) for (int none = 0; none < 2; none++) {
        film(b);
        struct pts_queue q = {0};
        int held[8], h = 0, in = 0, off = 0;
        int64_t last = -1;
        for (int i = 0; i < n + depth; i++) {
            while (in < n && in < i + AHEAD) {
                assert(pts_put(&q, none && order[in] % 7 == 3 ? PTS_NONE : order[in]));
                in++;
            }
            if (i < n) held[h++] = order[i];
            if (h <= depth && i < n) continue;
            int best = 0;
            for (int k = 1; k < h; k++) if (held[k] < held[best]) best = k;
            int shown = held[best];
            held[best] = held[--h];
            int name = order[i < n ? i : n - 1];
            int64_t time = pts_take(&q, none && name % 7 == 3 ? PTS_NONE : name);
            if (time == PTS_NONE || time <= last) time = last + 1;   /* as play_video() does */
            last = time;
            if (!none) assert(time == shown);
            if (llabs(time - shown) > off) off = (int)llabs(time - shown);
        }
        assert(off <= 2);
        if (none) printf("B %2d, depth %d, every 7th packet without a time: at most %d picture off\n", b, depth, off);
        else assert(!q.count);
    }
    struct pts_queue q = {0};
    for (int i = 0; i < PTS_ROOM; i++) assert(pts_put(&q, i == 7 ? PTS_NONE : i));
    assert(pts_put(&q, 500) && q.count == PTS_ROOM && !pts_put(&q, 501));
    puts("ok");
    return 0;
}
