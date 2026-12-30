#ifndef XREAL_STREAM_IO_H
#define XREAL_STREAM_IO_H

#include <stdint.h>

enum { GAME_OFF, GAME_H264, GAME_TS };
extern int xreal_game;       /* GAME_H264: raw Annex B, HEVC when xreal_game_hevc is set */
extern int xreal_game_hevc;

/* Pipe ABI used by the native XREAL launcher. Each record fits in PIPE_BUF. */
enum { STREAM_PAUSE = 1, STREAM_RESUME, STREAM_SEEK, STREAM_VOLUME, STREAM_STOP, STREAM_AUDIO_MODE };
enum { STREAM_STARTING = 0, STREAM_PLAYING, STREAM_PAUSED, STREAM_ENDED, STREAM_STOPPED, STREAM_ERROR };
struct stream_command {
    int64_t value;
    int32_t operation;
    int32_t reserved;
};
struct stream_status {
    int64_t position_ms, duration_ms;
    int32_t phase, volume, width, height;
    int32_t seekable, reserved;
};
enum { STREAM_AUDIO_INFO = -1, STREAM_MAX_AUDIO_TRACKS = 32 };
enum { STREAM_AUDIO_MODE_SUPPORTED = 0x100, STREAM_WAITING_OLED = 0x200 };
/* Audio mode: bit 0 routes to the phone, bits 1–2 select PCM gain. */
enum { STREAM_NEEDS_SCALE = 1, STREAM_NEEDS_CODEC = 2 };
struct stream_audio_info {
    char language[8], title[24];
    int32_t ordinal, kind;
};
_Static_assert(sizeof(struct stream_command) == 16, "stream control ABI");
_Static_assert(sizeof(struct stream_status) == 40, "stream status ABI");
_Static_assert(sizeof(struct stream_audio_info) == sizeof(struct stream_status), "stream audio ABI");

#ifdef XREAL_MEDIA_INPUT
#include <stdlib.h>
#include <string.h>
#include <libavformat/avformat.h>
#include "xreal_annexb.h"
/* set by the player when it quits: blocked network reads (a live stream with its read
 * timeout off, a stalled server) give up at once instead of holding pthread_join */
extern volatile int xreal_io_abort;
static int xreal_io_interrupt(void *opaque) {
    (void)opaque;
    return __atomic_load_n(&xreal_io_abort, __ATOMIC_RELAXED);
}

/* wide: the second try, for a stream the short probe did not recognise. */
static inline int xreal_open_media(AVFormatContext **format, const char *path, int audio, int wide) {
    AVDictionary *options = 0;
    if (!*format) *format = avformat_alloc_context();
    if (*format) {
        if (!(*format)->interrupt_callback.callback)
            (*format)->interrupt_callback.callback = xreal_io_interrupt;
        /* Use container keyframe index (MKV Cues / MP4 stss) directly on seeks
         * instead of binary-searching bytes over NFS/SMB/HTTP. */
        (*format)->flags |= AVFMT_FLAG_FAST_SEEK;
    }
    if (!strncmp(path, "http://", 7) || !strncmp(path, "https://", 8)) {
        av_dict_set(&options, "rw_timeout", audio ? "6000000" : "12000000", 0);
        av_dict_set(&options, "reconnect", "1", 0);
        av_dict_set(&options, "reconnect_on_network_error", "1", 0);
        av_dict_set(&options, "reconnect_on_http_error", "502,503,504", 0);
        av_dict_set(&options, "reconnect_delay_max", "2", 0);
        av_dict_set(&options, "protocol_whitelist", "http,https,tcp,tls,crypto", 0);
        /* Avoid FFmpeg's 5 MB / 5 s default probe downloading multiple HLS segments before start. */
        av_dict_set(&options, "probesize", wide ? "5000000" : "524288", 0);
        av_dict_set(&options, "analyzeduration", wide ? "10000000" : "1000000", 0);
        av_dict_set(&options, "buffer_size", "262144", 0);
    } else {
        /* NFS/SMB/local files: cap FFmpeg's 5 MB / 5 s default probe for fast startup. */
        av_dict_set(&options, "probesize", wide ? "5000000" : "524288", 0);
        av_dict_set(&options, "analyzeduration", wide ? "10000000" : "1000000", 0);
    }
    const AVInputFormat *input = 0;
    const char *live = getenv("XREAL_LIVE");
    if (xreal_game == GAME_TS && !audio) {
        input = av_find_input_format("mpegts");
        av_dict_set(&options, "probesize", "131072", 0);
        av_dict_set(&options, "analyzeduration", "150000", 0);
        av_dict_set(&options, "max_delay", "0", 0);
    } else if ((xreal_game == GAME_H264 || (live && *live == '1')) && !audio) {
        /* Raw Annex-B H.264 (scrcpy raw_stream) over tcp://: short probe. No 'nobuffer':
         * it drops the probed packets, and with them SPS/PPS and the first IDR. */
        /* Steam already sends an AUD per frame. Read immediately instead
         * of waiting to fill the raw demuxer's fixed packet size. */
        int steam = xreal_game == GAME_H264 && getenv("XREAL_STEAM_AU");
        input = steam || xreal_game_hevc ? &annex_input : av_find_input_format("h264");
        if (!input) input = &annex_input;
        /* The stream starts with SPS/PPS + IDR; a still app screen sends little after that,
         * so a big probe kept the first picture (and the sound) waiting for screen changes. */
        av_dict_set(&options, "probesize", steam ? "32" : "32768", 0);
        av_dict_set(&options, "analyzeduration", "100000", 0);
        av_dict_set(&options, "framerate", "60", 0);
        /* A still app screen sends no frames for minutes; the 12 s read timeout ended the
         * player. The phone closes the stream when the session ends. */
        av_dict_set(&options, "rw_timeout", "0", 0);
    }
    if (live && *live == '1' && audio) {
        /* XREAL Cloud: Android's sound, raw PCM s16le 48 kHz stereo (".../audio") or AAC/ADTS
         * (".../audio.aac"); no probing wait before playback starts. */
        size_t n = strlen(path);
        int adts = n > 4 && !strcmp(path + n - 4, ".aac");
        input = av_find_input_format(adts ? "aac" : "s16le");
        if (!adts) {
            av_dict_set(&options, "sample_rate", "48000", 0);
            av_dict_set(&options, "ch_layout", "stereo", 0);
        }
        av_dict_set(&options, "probesize", "32768", 0);
        av_dict_set(&options, "analyzeduration", "0", 0);
        av_dict_set(&options, "rw_timeout", "0", 0);
    }
    int result = avformat_open_input(format, path, input, &options);
    av_dict_free(&options);
    return result;
}
#endif
#endif
