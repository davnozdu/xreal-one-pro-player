#ifndef XREAL_AUDIO_H
#define XREAL_AUDIO_H

#include <stdint.h>
#include <sys/types.h>

struct xreal_audio_worker {
    pid_t pid;
    int control;
};

/* Returns 1 for an audio track, 0 for silent media, and -1 on failure. */
int xreal_audio_start(struct xreal_audio_worker *worker, const char *path);
int xreal_audio_update(const struct xreal_audio_worker *worker, int64_t clock_us,
                       int playing, int64_t seek_us);
int xreal_audio_set_volume(const struct xreal_audio_worker *worker, int64_t clock_us,
                           int playing, int volume);
void xreal_audio_stop(struct xreal_audio_worker *worker);

#endif
