#ifndef XREAL_AUDIO_H
#define XREAL_AUDIO_H

#include <stdint.h>
#include <sys/types.h>

enum xreal_audio_mode { AUDIO_STEREO, AUDIO_3D, AUDIO_HEAD, AUDIO_MUTE };

int64_t xreal_audio_latency_us(void);

struct xreal_audio_worker {
    pid_t pid;
    int control, urgent, pkt_fd;
    uint64_t generation;
    uint32_t pkt_gen;
    char dir[32];   /* the WAV clip folder, made by the parent so it can clean up after a kill */
};

/* Starts the worker without waiting for its network input. */
int xreal_audio_start(struct xreal_audio_worker *worker, const char *path, int track);
/* Shared-demuxer mode (HLS): feed audio packets from the video demuxer so HLS/Plex
 * streams are opened and downloaded only once. */
int xreal_audio_attach_stream(struct xreal_audio_worker *worker,
                              int codec_id, int sample_rate, int channels,
                              int tb_num, int tb_den, int64_t origin_us,
                              int64_t start_us,
                              const uint8_t *extradata, int extradata_size);
void xreal_audio_feed_packet(struct xreal_audio_worker *worker,
                             int64_t pts, const uint8_t *data, int size);
void xreal_audio_flush_packets(struct xreal_audio_worker *worker);
int xreal_audio_update(struct xreal_audio_worker *worker, int64_t clock_us,
                       int playing, int64_t seek_us);
int xreal_audio_set_volume(const struct xreal_audio_worker *worker, int volume);
void xreal_audio_prepare(const struct xreal_audio_worker *worker);
void xreal_audio_release_source(struct xreal_audio_worker *worker);
void xreal_audio_set_gain(const struct xreal_audio_worker *worker, int gain);
/* shifts the sound against the picture: + later, - earlier (continuous output only) */
void xreal_audio_set_delay_ms(int ms);
void xreal_audio_send_delay(const struct xreal_audio_worker *worker, int ms);
/* sound over the phone (switch: XR_PHONE_FLAG); its delay is separate from the glasses' own */
int xreal_audio_on_phone(void);
/* 1 = pause, 2 = play asked for by the headphones since the last call, 0 = nothing */
int xreal_audio_take_remote(void);
void xreal_audio_set_phone_delay_ms(int ms);
void xreal_audio_send_phone_delay(const struct xreal_audio_worker *worker, int ms);
int xreal_audio_set_spatial(const struct xreal_audio_worker *worker, int mode, int yaw);
void xreal_audio_stop(struct xreal_audio_worker *worker);

#endif
