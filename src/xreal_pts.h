/* Which time belongs to a picture that comes out of the hardware decoder.
 * Pictures come out in display order, so each gets the smallest time still waiting. A packet
 * that gives no picture (damaged, or it refers to pictures before a seek) would leave its time
 * behind: every later picture then came too early, and the packet counted as "in the decoder"
 * until the end of the film. The decoder names a packet with each picture: the picture's own or,
 * depending on the stream, simply the next one in the order they were sent. Either way a packet
 * that was sent earlier AND is to be shown earlier than the named one will give no picture. */
#ifndef XREAL_PTS_H
#define XREAL_PTS_H
#include <stdint.h>

#define PTS_NONE INT64_MIN              /* AV_NOPTS_VALUE */
enum { PTS_ROOM = 120, PTS_TRUST = 16 };   /* trust: names in a row that made sense */

struct pts_queue {
    int64_t times[PTS_ROOM];            /* not given to a picture yet */
    int64_t sent[PTS_ROOM];             /* not named by the decoder yet, in the order of sending */
    int count, good;                    /* both lists have the same length */
};

static inline int64_t pts_cut(int64_t *list, int count, int at) {
    int64_t value = list[at];
    for (int i = at + 1; i < count; i++) list[i - 1] = list[i];
    return value;
}

static inline int pts_find(const int64_t *list, int count, int64_t value) {
    for (int i = 0; i < count; i++) if (list[i] == value) return i;
    return -1;
}

static inline int pts_smallest(const int64_t *list, int count) {
    int best = 0;
    for (int i = 1; i < count; i++)
        if (list[i] != PTS_NONE && (list[best] == PTS_NONE || list[i] < list[best])) best = i;
    return best;
}

/* A full list gives up packets without a time; 0 = no room, the decoder gives no pictures. */
static inline int pts_put(struct pts_queue *q, int64_t time) {
    if (q->count >= PTS_ROOM) {
        int a = pts_find(q->times, q->count, PTS_NONE);
        if (a < 0) return 0;
        int b = pts_find(q->sent, q->count, PTS_NONE);
        pts_cut(q->times, q->count, a);
        pts_cut(q->sent, q->count, b < 0 ? 0 : b);
        q->count--;
    }
    q->times[q->count] = q->sent[q->count] = time;
    q->count++;
    return 1;
}

/* The time of the next picture. *lost = packets found to have given none. */
static inline int64_t pts_take(struct pts_queue *q, int64_t named, int *lost) {
    *lost = 0;
    if (!q->count) return named;
    int at = pts_find(q->sent, q->count, named);
    if (at < 0) q->good = 0;
    else if (q->good < PTS_TRUST) q->good++;
    if (q->good == PTS_TRUST && named != PTS_NONE) {
        for (int i = 0; i < at;) {
            if (q->sent[i] == PTS_NONE || q->sent[i] >= named) { i++; continue; }
            int64_t gone = pts_cut(q->sent, q->count, i);
            int t = pts_find(q->times, q->count, gone);
            pts_cut(q->times, q->count, t >= 0 ? t : pts_smallest(q->times, q->count));
            q->count--;
            at--;
            ++*lost;
        }
    }
    pts_cut(q->sent, q->count, at < 0 ? 0 : at);
    /* A packet without a time: the player counts on from the picture before. */
    int none = named == PTS_NONE ? pts_find(q->times, q->count, PTS_NONE) : -1;
    int64_t time = pts_cut(q->times, q->count, none >= 0 ? none : pts_smallest(q->times, q->count));
    q->count--;
    return time != PTS_NONE ? time : named;
}
#endif
