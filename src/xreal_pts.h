/* Which time belongs to a picture that comes out of the hardware decoder.
 * Pictures come out in display order, so each gets the smallest time still waiting.
 * The decoder names a packet with each picture, but it is the one decoded last, not the
 * picture's own (seen on the glasses: with B pictures the first two or three packets are never
 * named, up to four without a declared reorder depth). So the names cannot tell which packet
 * gave no picture. Packets missing in the stream do no harm: every packet sent gives a picture. */
#ifndef XREAL_PTS_H
#define XREAL_PTS_H
#include <stdint.h>

#define PTS_NONE INT64_MIN              /* AV_NOPTS_VALUE */
enum { PTS_ROOM = 120 };

struct pts_queue {
    int64_t times[PTS_ROOM];            /* not given to a picture yet */
    int count;
};

static inline int pts_none(const struct pts_queue *q) {
    for (int i = 0; i < q->count; i++) if (q->times[i] == PTS_NONE) return i;
    return -1;
}

/* A full list gives up a packet without a time; 0 = no room, the decoder gives no pictures. */
static inline int pts_put(struct pts_queue *q, int64_t time) {
    if (q->count >= PTS_ROOM) {
        int none = pts_none(q);
        if (none < 0) return 0;
        q->times[none] = q->times[--q->count];
    }
    q->times[q->count++] = time;
    return 1;
}

/* The time of the next picture; named = what the decoder says. */
static inline int64_t pts_take(struct pts_queue *q, int64_t named) {
    if (!q->count) return named;
    /* Transport streams leave some packets without a time. Used up here one by one; the player
     * counts on from the picture before. */
    int best = named == PTS_NONE ? pts_none(q) : -1;
    if (best < 0) {
        best = 0;
        for (int i = 1; i < q->count; i++)
            if (q->times[i] != PTS_NONE && (q->times[best] == PTS_NONE || q->times[i] < q->times[best])) best = i;
    }
    int64_t time = q->times[best];
    q->times[best] = q->times[--q->count];
    return time != PTS_NONE ? time : named;
}
#endif
