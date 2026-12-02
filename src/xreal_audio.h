#ifndef XREAL_AUDIO_H
#define XREAL_AUDIO_H

#include <stdint.h>
#include <sys/types.h>

struct xreal_audio_worker {
    pid_t pid;
    int control, urgent;
    uint64_t generation;
    char dir[32];   /* the WAV clip folder, made by the parent so it can clean up after a kill */
};

/* Starts the worker without waiting for its network input. */
int xreal_audio_start(struct xreal_audio_worker *worker, const char *path, int track);
int xreal_audio_update(struct xreal_audio_worker *worker, int64_t clock_us,
                       int playing, int64_t seek_us);
int xreal_audio_set_volume(const struct xreal_audio_worker *worker, int volume);
void xreal_audio_prepare(const struct xreal_audio_worker *worker);
void xreal_audio_release_source(struct xreal_audio_worker *worker);
void xreal_audio_set_gain(const struct xreal_audio_worker *worker, int gain);
/* shifts the sound against the picture: + later, - earlier (continuous output only) */
void xreal_audio_set_delay_ms(int ms);
void xreal_audio_send_delay(const struct xreal_audio_worker *worker, int ms);
void xreal_audio_stop(struct xreal_audio_worker *worker);

#endif
