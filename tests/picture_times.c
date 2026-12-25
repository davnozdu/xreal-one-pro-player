/* Times of decoded pictures (src/xreal_pts.h). Runs anywhere: cc -o t tests/picture_times.c && ./t */
#include "../src/xreal_pts.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
enum { N = 4000, DELAY = 4 };
/* OWN: the decoder names the picture's own packet. SENT: the next one in the order of sending.
 * ZERO: always 0. loss: one packet in so many gives no picture. none: every seventh has no time. */
enum { OWN, SENT, ZERO };
static int wrong, found, real, left, longest;
static void film(int bframes, int mode, int loss, int none, int seed) {
    static int64_t order[N + 8], time[N];
    static int dead[N];
    struct pts_queue q = {0};
    int n = 0, run = 0;
    srand((unsigned)seed);
    for (int i = 0; i < N;) {   /* a P picture is sent before the B pictures shown before it */
        int b = bframes >= 0 ? bframes : rand() % 25 ? 0 : 1 + rand() % 3;   /* -1: rare B pictures */
        int last = i + b < N ? i + b : N - 1;
        order[n++] = last;
        for (int k = i; k < last; k++) order[n++] = k;
        i = last + 1;
    }
    for (int i = 0; i < N; i++) {
        dead[i] = loss && i > 200 && rand() % loss == 0;
        time[i] = none && i % 7 == 3 ? PTS_NONE : i * 40 + 1000;
    }
    int in = 0, named = 0;
    wrong = found = real = longest = 0;
    for (int shown = 0; shown < N; shown++) {
        while (in < N && in < shown + DELAY + 4) assert(pts_put(&q, time[order[in++]]));
        if (dead[shown]) { real++; continue; }
        while (dead[order[named]]) named++;
        int64_t name = mode == OWN ? time[shown] : mode == SENT ? time[order[named]] : 0;
        named++;
        int lost;
        int64_t got = pts_take(&q, name, &lost);
        found += lost;
        run = got != time[shown] ? run + 1 : 0;
        wrong += run > 0;
        if (run > longest) longest = run;
    }
    left = q.count;
}
int main(void) {
    for (int b = -1; b < 4; b++) for (int mode = 0; mode < 3; mode++) for (int seed = 1; seed < 40; seed++) {
        film(b, mode, 0, 0, seed);
        assert(!wrong && !found && !left);
    }
    puts("whole films: every time right");
    for (int b = -1; b < 4; b++) for (int mode = 0; mode < 2; mode++) {
        int w = 0, l = 0, most = 0;
        for (int seed = 1; seed < 40; seed++) {
            film(b, mode, 100, 0, seed);
            w += wrong;
            if (longest > l) l = longest;
            if (left > most) most = left;
            assert(found + left == real);
        }
        printf("B %2d %s, 1 %% lost: %.2f %% of times wrong, %d in a row at most, %d left\n", b,
               mode ? "sent" : "own ", 100.0 * w / (39.0 * N), l, most);
        assert(most < 8 && l < 12);
    }
    for (int b = -1; b < 4; b++) {
        film(b, OWN, 0, 1, 1);
        assert(!wrong && !found && !left);
    }
    struct pts_queue q = {0};
    for (int i = 0; i < PTS_ROOM; i++) assert(pts_put(&q, i == 7 ? PTS_NONE : i));
    assert(pts_put(&q, 500) && q.count == PTS_ROOM && !pts_put(&q, 501));
    puts("ok");
    return 0;
}
