#include "xreal_audio.h"
#include "xreal_phone_audio.h"
#include "xreal_spatial.h"
#define XREAL_MEDIA_INPUT
#include "xreal_stream_io.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/mathematics.h>
#include <libavutil/mem.h>
#include <libswresample/swresample.h>

#include <dlfcn.h>

/* The firmware mixer accepts 48 kHz stereo 32-bit PCM WAV clips via /tmp.
 * Write each clip before its deadline. Preserve the original samples at
 * routine boundaries, and fade in only when resuming after a discontinuity. */
enum {
    RATE = 48000, CHANNELS = 2, CLIP_MS = 30000, CLIP_SAMPLES = RATE * CLIP_MS / 1000,
    STREAM_CLIP_SAMPLES = RATE * 10, LIVE_CLIP_SAMPLES = RATE * 3, FIRST_CLIP_SAMPLES = RATE / 2, SILENCE_SAMPLES = RATE / 50,
    CLIP_SLOTS = 2, AUDIO_LEAD_US = 25000, FADE_SAMPLES = RATE * 5 / 1000,
};

static const int g_gain_milli[] = {1000, 1413, 1995, 2818, 3981};   /* +0..+12 dB */

struct xreal_audio {
    AVFormatContext *format;
    AVCodecContext *codec;
    AVPacket *packet;
    AVFrame *frame;
    SwrContext *resampler;
    struct xreal_spatial spatial;
    int spatial_control, resample_channels;
    AVChannelLayout in_layout;        /* what the resampler was made for */
    int in_format, in_rate, damaged;
    AVStream *stream;
    AVStream *seek_stream;
    int (*play_wav)(const char *);
    int (*set_vol_pct)(int);
    int (*set_wav_vol)(int);
    uint8_t *pcm;
    unsigned pcm_capacity;
    int pcm_read, pcm_end, draining, finished, submitted;
    int streaming, seekable, first_clip, filled_samples, prepared_samples, prepared_slot, prepared_gain;
    int64_t skip_until_us, next_us, origin_us;
    int sample_remainder;
    pthread_mutex_t output_lock;
    uint64_t blocked_generation, output_generation;
    int audible, volume, muted, gain;
    /* continuous output through xreal_audiod (/tmp/xreal-audiod.sock), when it runs */
    int sink, sink_flush, use_sink, sink_fresh;
    /* the same stream over the phone (xreal_phone_audio.h): sink is the phone's socket then */
    struct xr_phone phone;
    int on_phone, settle, phone_volume, paused;
    int64_t due_us;                   /* when the next written sample has to be heard, from now */
    int32_t *history;                 /* what was sent last: after a pause the phone gets it again */
    int history_end, history_count;
    /* shared-demuxer packet pipe (HLS) */
    int pkt_fd, pipe_mode;
    uint32_t min_pkt_gen;
    AVRational pipe_tb;
    uint8_t *extradata_buf;
    unsigned extradata_cap;
    uint8_t *pkt_buf;
    unsigned pkt_cap;
    char directory[sizeof("/tmp/xreal-audio-XXXXXX")];
    char paths[CLIP_SLOTS][sizeof("/tmp/xreal-audio-XXXXXX/0.wav")];
    char silence[sizeof("/tmp/xreal-audio-XXXXXX/s.wav")];
    int32_t clip[CLIP_SAMPLES * CHANNELS];
};

enum { AUDIO_PKT_CONFIG = 0x58414346u, AUDIO_PKT_DATA = 0x5841504bu, AUDIO_MAX_EXTRADATA = 1024 };
struct audio_pipe_config {
    uint32_t magic;
    int32_t codec_id, sample_rate, channels;
    int32_t tb_num, tb_den, extradata_size;
    int64_t origin_us, start_us;
};
struct audio_pipe_packet {
    uint32_t magic;
    uint32_t size;
    uint32_t generation;
    uint32_t reserved;
    int64_t pts;
};

static void close_source(struct xreal_audio *a) {
    av_free(a->pcm);
    a->pcm = NULL;
    a->pcm_capacity = 0;
    swr_free(&a->resampler);
    memset(&a->spatial, 0, sizeof(a->spatial));
    av_frame_free(&a->frame);
    av_packet_free(&a->packet);
    if (a->codec && a->pipe_mode) {
        a->codec->extradata = NULL;
        a->codec->extradata_size = 0;
    }
    avcodec_free_context(&a->codec);
    avformat_close_input(&a->format);
    av_free(a->extradata_buf);
    a->extradata_buf = NULL;
    a->extradata_cap = 0;
    av_free(a->pkt_buf);
    a->pkt_buf = NULL;
    a->pkt_cap = 0;
    a->pipe_mode = 0;
}

static void close_audio(struct xreal_audio *a) {
    if (a->sink >= 0) close(a->sink);
    a->sink = -1;
    if (a->pkt_fd >= 0) close(a->pkt_fd);
    a->pkt_fd = -1;
    if (a->directory[0]) {
        for (int i = 0; i < CLIP_SLOTS; i++) unlink(a->paths[i]);
        unlink(a->silence);
        rmdir(a->directory);
    }
    close_source(a);
    free(a->history);
    if (__atomic_load_n(&a->phone.state, __ATOMIC_ACQUIRE) == 1) return;   /* its thread still writes there */
    xr_phone_cancel(&a->phone);
    free(a);
}

static int prepare_next_clip(struct xreal_audio *a, int budget, int finish_partial);
static int write_clip(const char *path, const int32_t *pcm, int samples, int gain);

static int read_exact(int fd, void *buffer, size_t size) {
    uint8_t *bytes = buffer;
    while (size > 0) {
        ssize_t got = read(fd, bytes, size);
        if (got < 0 && errno == EINTR) continue;
        if (got <= 0) return -1;
        bytes += got;
        size -= (size_t)got;
    }
    return 0;
}

static int64_t audio_now_us(void);

static int open_pipe_source(struct xreal_audio *a) {
    a->first_clip = 1;
    a->pcm_read = a->pcm_end = a->draining = a->finished = a->prepared_samples = 0;
    a->filled_samples = 0;
    a->skip_until_us = AV_NOPTS_VALUE;
    a->sample_remainder = 0;
    a->next_us = 0;
    struct audio_pipe_config cfg;
    if (read_exact(a->pkt_fd, &cfg, sizeof(cfg)) != 0 || cfg.magic != AUDIO_PKT_CONFIG ||
        cfg.extradata_size < 0 || cfg.extradata_size > AUDIO_MAX_EXTRADATA) return -1;
    if (cfg.extradata_size > 0) {
        av_fast_malloc(&a->extradata_buf, &a->extradata_cap,
                       (size_t)cfg.extradata_size + AV_INPUT_BUFFER_PADDING_SIZE);
        if (!a->extradata_buf ||
            read_exact(a->pkt_fd, a->extradata_buf, (size_t)cfg.extradata_size) != 0) goto fail;
        memset(a->extradata_buf + cfg.extradata_size, 0, AV_INPUT_BUFFER_PADDING_SIZE);
    }
    const AVCodec *decoder = avcodec_find_decoder((enum AVCodecID)cfg.codec_id);
    if (!decoder) goto fail;
    a->codec = avcodec_alloc_context3(decoder);
    a->frame = av_frame_alloc();
    if (!a->codec || !a->frame) goto fail;
    a->codec->sample_rate = cfg.sample_rate;
    a->codec->ch_layout = (AVChannelLayout){.order = AV_CHANNEL_ORDER_UNSPEC, .nb_channels = cfg.channels};
    if (cfg.extradata_size > 0) {
        a->codec->extradata = a->extradata_buf;
        a->codec->extradata_size = cfg.extradata_size;
    }
    a->pipe_mode = 1;
    if (avcodec_open2(a->codec, decoder, NULL) < 0) goto fail;
    a->seekable = 1;
    a->pipe_tb = (AVRational){cfg.tb_num > 0 ? cfg.tb_num : 1, cfg.tb_den > 0 ? cfg.tb_den : AV_TIME_BASE};
    a->origin_us = cfg.origin_us;
    a->sample_remainder = 0;
    a->next_us = cfg.start_us;
    printf("[t %lld] Audio ready: shared stream, 48 kHz stereo via XREAL audio service\n",
           (long long)(audio_now_us() / 1000));
    fflush(stdout);
    return 1;
fail:
    close_source(a);
    return -1;
}

static int open_source(struct xreal_audio *a, const char *path, int track) {
    a->first_clip = a->streaming;
    a->pcm_read = a->pcm_end = a->draining = a->finished = a->prepared_samples = 0;
    a->filled_samples = 0;
    a->skip_until_us = AV_NOPTS_VALUE;
    a->sample_remainder = 0;
    a->next_us = 0;
    int result = -1;
    if (xreal_open_media(&a->format, path, 1, 0) < 0) goto fail;
    /* MP4 and Matroska normally supply the codec configuration in the header.
     * Probe on demand below if the audio configuration is incomplete. */
    int header_ready = 0;
    for (unsigned i = 0; i < a->format->nb_streams; i++) {
        AVCodecParameters *params = a->format->streams[i]->codecpar;
        if (params->codec_type != AVMEDIA_TYPE_AUDIO) continue;
        if (!params->sample_rate || !params->ch_layout.nb_channels ||
            (params->codec_id == AV_CODEC_ID_AAC && params->extradata_size == 0)) {
            header_ready = 0;
            break;
        }
        header_ready = 1;
    }
    /* Always probe streaming sources (e.g. YouTube DASH fragmented MP4) so sidx/moof
     * indexes are loaded before av_seek_frame() runs; otherwise seeks scan from byte 0. */
    if ((!header_ready || a->streaming) && avformat_find_stream_info(a->format, NULL) < 0) goto fail;
    int hls = !strcmp(a->format->iformat->name, "hls");
    a->seekable = !(a->format->ctx_flags & AVFMTCTX_UNSEEKABLE) &&
        ((hls && a->format->duration > 0) ||
         (a->format->pb && (a->format->pb->seekable & AVIO_SEEKABLE_NORMAL)));
    const AVCodec *decoder = NULL;
    int index = AVERROR_STREAM_NOT_FOUND;
    if (track < 0) {
        index = av_find_best_stream(a->format, AVMEDIA_TYPE_AUDIO, -1, -1, &decoder, 0);
    } else {
        for (unsigned i = 0; i < a->format->nb_streams; i++) {
            AVCodecParameters *params = a->format->streams[i]->codecpar;
            if (params->codec_type != AVMEDIA_TYPE_AUDIO || track-- != 0) continue;
            decoder = avcodec_find_decoder(params->codec_id);
            if (decoder) index = (int)i;
            break;
        }
        if (index < 0) goto fail;
    }
    if (index == AVERROR_STREAM_NOT_FOUND) {
        result = 0;
        goto fail;
    }
    if (index < 0) goto fail;
    a->stream = a->format->streams[index];
    int video_index = av_find_best_stream(a->format, AVMEDIA_TYPE_VIDEO, -1, -1, NULL, 0);
    a->seek_stream = video_index >= 0 ? a->format->streams[video_index] : a->stream;
    /* The video has its own demuxer; here HLS would fetch every variant as well. */
    if (hls)
        for (unsigned i = 0; i < a->format->nb_streams; i++)
            if ((int)i != index) a->format->streams[i]->discard = AVDISCARD_ALL;
    a->origin_us = a->format->start_time == AV_NOPTS_VALUE ? 0 : a->format->start_time;
    if (a->stream->start_time != AV_NOPTS_VALUE) {
        a->next_us = av_rescale_q(a->stream->start_time, a->stream->time_base, AV_TIME_BASE_Q) - a->origin_us;
    }

    a->codec = avcodec_alloc_context3(decoder);
    a->packet = av_packet_alloc();
    a->frame = av_frame_alloc();
    if (!a->codec || !a->packet || !a->frame ||
        avcodec_parameters_to_context(a->codec, a->stream->codecpar) < 0 ||
        avcodec_open2(a->codec, decoder, NULL) < 0) goto fail;
    {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        printf("[t %lld] Audio ready: stream %d, 48 kHz stereo via XREAL audio service\n",
               (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000, index);
    }
    fflush(stdout);
    return 1;

fail:
    close_source(a);
    return result;
}

/* Headphones on the phone are 150-300 ms behind: hand the sound over this much earlier. The
 * phone keeps it and plays every sample at its time. */
#define PHONE_LEAD_US 800000
#define HISTORY_SAMPLES RATE          /* 1 s, more than the lead */

static int write_all(int fd, const void *buffer, size_t size);
static int refill_pcm(struct xreal_audio *a);

/* ---- continuous output (xreal_audiod) ------------------------------------------------ */
/* The glasses firmware plays WAV files only; xreal_audiod (with its audio_service shim)
 * turns one endless file into a stream. Writing PCM there removes the clip joints and makes
 * seeking clean. Without the daemon the player keeps using clips as before. */
#define SINK_PATH "/tmp/xreal-audiod.sock"

static int sink_connect(void) {
    int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return -1;
    struct sockaddr_un addr = {.sun_family = AF_UNIX};
    snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", SINK_PATH);
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        close(fd);
        return -1;
    }
    return fd;
}

/* close xreal_audiod cleanly while paused so it does not log producer underruns */
static void sink_close(struct xreal_audio *a) {
    if (a->sink >= 0) {
        close(a->sink);
        a->sink = -1;
    }
    a->sink_fresh = 0;
    if (a->on_phone) {
        a->on_phone = 0;
        a->settle = 1;
    }
}

/* Pause and seek: the glasses' stream is closed, the phone's stays open. It is the way the
 * headphones' play button comes back, and the phone keeps showing the paused film. */
static void sink_hold(struct xreal_audio *a) {
    if (a->on_phone && xr_phone_flush(a->sink, a->paused) == 0) a->sink_fresh = 1;
    else sink_close(a);
}

/* commands of the headphones, for the player process */
static int *g_remote;

/* returns -1 when the phone is gone */
static int phone_listen(struct xreal_audio *a) {
    int command = xr_phone_command(a->sink);
    if (command > 0 && g_remote) __atomic_store_n(g_remote, command, __ATOMIC_RELEASE);
    return command < 0 ? -1 : 0;
}

int xreal_audio_take_remote(void) {
    return g_remote ? __atomic_exchange_n(g_remote, 0, __ATOMIC_ACQ_REL) : 0;
}

/* drop what xreal_audiod still holds (seek, pause): it starts fresh on a new connection */
static void sink_reset(struct xreal_audio *a) {
    if (!a->use_sink) return;
    if (a->on_phone) {
        sink_close(a);
        xr_phone_lost(&a->phone);
        return;
    }
    if (a->sink >= 0) close(a->sink);
    a->history_count = 0;             /* the glasses play from here on */
    a->sink = sink_connect();
    a->sink_fresh = (a->sink >= 0);
    if (a->sink < 0) {
        a->use_sink = 0;
        puts("Audio: xreal_audiod went away, back to clips");
        fflush(stdout);
    }
}

/* user audio delay (player menu AUDIO DELAY): + plays the sound later, - earlier */
static int g_audio_delay_ms, g_phone_delay_ms;

int xreal_audio_on_phone(void) { return xr_phone_wanted(); }

void xreal_audio_set_phone_delay_ms(int ms) {
    __atomic_store_n(&g_phone_delay_ms, ms, __ATOMIC_RELAXED);
}

void xreal_audio_set_delay_ms(int ms) {
    __atomic_store_n(&g_audio_delay_ms, ms, __ATOMIC_RELAXED);
}


/* Default compensation for the configured 400 ms daemon buffer plus 60 ms
 * output allowance. Override with XREAL_AUDIO_LATENCY_MS or
 * /usrdata/opt/var/audio-latency-ms when calibrating the output path. */
#define SINK_LATENCY_MS 460
int64_t xreal_audio_latency_us(void) {
    static int64_t latency = -1;
    if (latency < 0) {
        long ms = SINK_LATENCY_MS;
        const char *env = getenv("XREAL_AUDIO_LATENCY_MS");
        if (env && *env) {
            ms = strtol(env, NULL, 10);
        } else {
            FILE *f = fopen("/usrdata/opt/var/audio-latency-ms", "r");
            if (f) {
                char line[16];
                if (fgets(line, sizeof(line), f)) {
                    long v = strtol(line, NULL, 10);
                    if (v >= 20 && v <= 3000) ms = v;
                }
                fclose(f);
            }
        }
        if (ms < 20 || ms > 3000) ms = SINK_LATENCY_MS;
        latency = (int64_t)ms * 1000LL;
    }
    return latency;
}

static int sink_write_silence(struct xreal_audio *a, int samples);

static int phone_send(struct xreal_audio *a, const int32_t *pcm, int samples) {
    int delay = __atomic_load_n(&g_phone_delay_ms, __ATOMIC_RELAXED);
    if (xr_phone_pcm(a->sink, pcm, samples, a->due_us + delay * 1000LL) != 0) return -1;
    a->due_us += (int64_t)samples * AV_TIME_BASE / RATE;
    return 0;
}

/* everything that leaves for the current output */
static int sink_put(struct xreal_audio *a, const int32_t *pcm, int samples) {
    if (!a->on_phone) return write_all(a->sink, pcm, (size_t)samples * CHANNELS * sizeof(int32_t));
    if (phone_send(a, pcm, samples) != 0) return -1;
    if (!a->history) a->history = malloc((size_t)HISTORY_SAMPLES * CHANNELS * sizeof(int32_t));
    for (int i = 0; a->history && i < samples; i++) {
        memcpy(a->history + (size_t)a->history_end * CHANNELS, pcm + (size_t)i * CHANNELS,
               CHANNELS * sizeof(int32_t));
        a->history_end = (a->history_end + 1) % HISTORY_SAMPLES;
        if (a->history_count < HISTORY_SAMPLES) a->history_count++;
    }
    return 0;
}

/* The phone dropped what it had not played yet when the film was paused. Send that part again
 * instead of leaving a hole as long as the lead. */
static int phone_replay(struct xreal_audio *a, int64_t lead_us) {
    int count = lead_us > 0 ? (int)(lead_us * RATE / AV_TIME_BASE) : 0;
    if (count > a->history_count) count = a->history_count;
    a->due_us = lead_us - (int64_t)count * AV_TIME_BASE / RATE;
    int at = (a->history_end + HISTORY_SAMPLES - count) % HISTORY_SAMPLES;
    while (count > 0) {
        int n = HISTORY_SAMPLES - at < count ? HISTORY_SAMPLES - at : count;
        if (phone_send(a, a->history + (size_t)at * CHANNELS, n) != 0) return -1;
        at = (at + n) % HISTORY_SAMPLES;
        count -= n;
    }
    return 0;
}

/* Which output plays now. 0 = nothing to write to yet. */
static int choose_output(struct xreal_audio *a) {
    if (__atomic_exchange_n(&a->sink_flush, 0, __ATOMIC_ACQ_REL)) sink_hold(a);
    int wanted = xr_phone_wanted();
    if (a->on_phone && !wanted) sink_close(a);
    if (a->on_phone && phone_listen(a) != 0) sink_reset(a);
    if (!wanted) {
        xr_phone_cancel(&a->phone);
    } else if (!a->on_phone) {
        int fd = xr_phone_poll(&a->phone);
        if (fd >= 0) {
            sink_close(a);
            a->sink = fd;
            a->on_phone = 1;
            a->settle = 0;
            a->sink_fresh = 1;
            a->audible = 0;
            a->phone_volume = -1;
        } else if (fd == -2 && (a->sink < 0 || a->sink_fresh)) {   /* nothing played here yet */
            return 0;
        }
    }
    if (a->on_phone) {
        int volume = __atomic_load_n(&a->volume, __ATOMIC_RELAXED);
        if (volume != a->phone_volume) {      /* same feel as the glasses' own volume */
            a->phone_volume = volume;
            if (xr_phone_volume(a->sink, volume * volume / 10) != 0) sink_reset(a);
        }
    }
    return 1;
}

static int sink_write(struct xreal_audio *a, const int32_t *pcm, int samples) {
    if ((__atomic_load_n(&a->spatial_control, __ATOMIC_RELAXED) & 3) == AUDIO_MUTE)
        return sink_write_silence(a, samples);
    int gain = __atomic_load_n(&a->gain, __ATOMIC_RELAXED);
    if (gain < 0) gain = 0;
    if (gain > 4) gain = 4;
    if (!gain) return sink_put(a, pcm, samples);
    int32_t out[1024];
    int64_t m = g_gain_milli[gain];
    const int64_t knee = 1610612736LL;            /* 0.75 full scale: soft limit above */
    for (int offset = 0; offset < samples * CHANNELS;) {
        int count = samples * CHANNELS - offset;
        if (count > 1024) count = 1024;
        for (int i = 0; i < count; i++) {
            int64_t s = (int64_t)pcm[offset + i] * m / 1000;
            int64_t mag = s < 0 ? -s : s;
            if (mag > knee) {                    /* compress the top quarter smoothly */
                int64_t over = mag - knee, room = 2147483647LL - knee;
                mag = knee + over * room / (over + room);
                s = s < 0 ? -mag : mag;
            }
            out[i] = (int32_t)s;
        }
        if (sink_put(a, out, count / CHANNELS) != 0) return -1;
        offset += count;
    }
    return 0;
}

static int64_t audio_now_us(void);

static int sink_write_silence(struct xreal_audio *a, int samples) {
    static const int32_t zeros[1024];
    while (samples > 0) {
        int chunk = samples > 512 ? 512 : samples;
        if (sink_put(a, zeros, chunk) != 0) return -1;
        samples -= chunk;
    }
    return 0;
}

/* Writes decoded PCM so that the sample for time T reaches the speaker at about T:
 * it is sent when the video clock is at T - latency (xreal_audiod + audio_service). */
/* diagnostics (touch /tmp/xreal-audio-debug): once a second, why audio is or is not sent */
static unsigned g_dbg_pkts, g_dbg_old, g_dbg_wait, g_dbg_written;
/* Keep fractional microseconds across arbitrary PCM writes and drops. */
static void advance_audio_clock(struct xreal_audio *a, int samples) {
    int64_t ticks = (int64_t)samples * AV_TIME_BASE + a->sample_remainder;
    a->next_us += ticks / RATE;
    a->sample_remainder = ticks % RATE;
}

static int tick_stream_inner(struct xreal_audio *a, int64_t clock_us);
static int tick_stream(struct xreal_audio *a, int64_t clock_us) {
    int r = tick_stream_inner(a, clock_us);
    static int64_t next_log;
    int64_t now = audio_now_us();
    if (now >= next_log) {
        next_log = now + 1000000;
        if (access("/tmp/xreal-audio-debug", F_OK) == 0) {
            int64_t position_us = now - clock_us;
            printf("[audio-dbg] pos %lld ms next %lld ms lead %lld ms sink %d pcm %d/%d fin %d drain %d "
                   "pkts %u old %u waits %u written %u mingen %u\n",
                   (long long)(position_us / 1000), (long long)(a->next_us / 1000),
                   (long long)((a->next_us - position_us) / 1000), a->sink, a->pcm_read, a->pcm_end,
                   a->finished, a->draining, g_dbg_pkts, g_dbg_old, g_dbg_wait, g_dbg_written,
                   a->min_pkt_gen);
            fflush(stdout);
        }
        g_dbg_pkts = g_dbg_old = g_dbg_wait = g_dbg_written = 0;
    }
    return r;
}

static int tick_stream_inner(struct xreal_audio *a, int64_t clock_us) {
    if (!choose_output(a)) return 0;
    int64_t position_us = audio_now_us() - clock_us;
    if (a->sink < 0) {
        /* back from the phone: what it was sent early is decoded already; the glasses join in
         * when the picture has caught up, or their stream would start with a hole */
        if (a->settle && a->next_us - position_us > xreal_audio_latency_us()) return 0;
        a->settle = 0;
        sink_reset(a);
        if (a->sink < 0) return 0;
    }
    if (a->sink_fresh && a->on_phone) {
        a->sink_fresh = 0;
        if (phone_replay(a, a->next_us - position_us) != 0) {
            sink_reset(a);
            return 0;
        }
    } else if (a->sink_fresh) {
        a->sink_fresh = 0;
        /* After pause/resume in shared-demuxer mode, next_us is already ~latency ahead of
         * position_us because the pre-pause audiod buffer was discarded. Pre-fill silence for
         * that lead so xreal_audiod starts with a full buffer and exact lip-sync. */
        int64_t lead_us = a->next_us - position_us;
        int64_t max_lead = xreal_audio_latency_us();
        if (lead_us > max_lead) lead_us = max_lead;
        if (lead_us > 10000) {
            int lead_samples = (int)(lead_us * RATE / AV_TIME_BASE);
            if (sink_write_silence(a, lead_samples) != 0) {
                sink_reset(a);
                return 0;
            }
        }
    }
    int64_t horizon = position_us + (a->on_phone ? PHONE_LEAD_US : xreal_audio_latency_us() -
                      (int64_t)__atomic_load_n(&g_audio_delay_ms, __ATOMIC_RELAXED) * 1000);
    for (int rounds = 0; rounds < 64; rounds++) {
        if (a->pcm_read == a->pcm_end) {
            if (a->finished) return 0;
            int result = refill_pcm(a);
            if (result < 0) return -1;
            if (result == 2) return 0;   /* waiting for packet from video demuxer */
            if (result == 0) {
                a->finished = 1;
                return 0;
            }
            continue;
        }
        if (a->next_us >= horizon) return 0;
        int available = a->pcm_end - a->pcm_read;
        int64_t late_us = (a->on_phone ? position_us - 500000 :   /* the phone sorts out the rest */
                           xreal_game == GAME_TS ? position_us - 30000 : horizon - 150000) - a->next_us;   /* far behind: drop, stay in sync */
        if (late_us > 0) {
            int drop = (int)(late_us * RATE / AV_TIME_BASE);
            if (drop > available) drop = available;
            if (drop < 1) drop = 1;
            a->pcm_read += drop;
            a->history_count = 0;
            advance_audio_clock(a, drop);
            continue;
        }
        int want = (int)((horizon - a->next_us) * RATE / AV_TIME_BASE) + 1;
        int count = available < want ? available : want;
        if (count > RATE / 50) count = RATE / 50;          /* 20 ms per write */
        a->due_us = a->next_us - (audio_now_us() - clock_us);     /* decoding above took a while */
        if (sink_write(a, (const int32_t *)(a->pcm + (size_t)a->pcm_read * CHANNELS * sizeof(int32_t)), count) != 0) {
            sink_reset(a);
            return 0;
        }
        if (!a->audible) {
            printf("Audio streaming to %s (latency %lld ms)\n", a->on_phone ? "the phone" : "xreal_audiod",
                   (long long)((a->on_phone ? PHONE_LEAD_US : xreal_audio_latency_us()) / 1000));
            fflush(stdout);
            a->audible = 1;
        }
        a->pcm_read += count;
        g_dbg_written += (unsigned)count;
        advance_audio_clock(a, count);
    }
    return 0;
}

static char g_worker_dir[sizeof("/tmp/xreal-audio-XXXXXX")];

static void remove_clip_dir(const char *dir) {
    if (!dir[0]) return;
    static const char *names[] = {"0.wav", "1.wav", "s.wav"};
    char path[64];
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        snprintf(path, sizeof(path), "%s/%s", dir, names[i]);
        unlink(path);
    }
    rmdir(dir);
}

static int open_output(struct xreal_audio *a) {
    if (!dlopen("libstdc++.so.6", RTLD_NOW | RTLD_GLOBAL)) return -1;
    void *library = dlopen("/lib/libaudio.so", RTLD_NOW | RTLD_GLOBAL);
    if (!library) return -1;
    a->play_wav = dlsym(library, "NRAudioPlayWavFile");
    a->set_vol_pct = dlsym(library, "NRAudioSetVolumePercentage");
    a->set_wav_vol = dlsym(library, "NRAudioPlayWavFileVol");
    if (!a->play_wav) return -1;
    a->sink = getenv("XREAL_AUDIO_CLIPS") ? -1 : sink_connect();
    a->use_sink = (a->sink >= 0);
    a->sink_fresh = (a->sink >= 0);
    printf("Audio output: %s\n", a->use_sink ? "continuous stream (xreal_audiod)" : "WAV clips");
    fflush(stdout);
    if (g_worker_dir[0]) {
        /* made by the parent (xreal_audio_start): it removes it even after a SIGKILL */
        memcpy(a->directory, g_worker_dir, sizeof(a->directory));
    } else {
        memcpy(a->directory, "/tmp/xreal-audio-XXXXXX", sizeof(a->directory));
        if (!mkdtemp(a->directory)) {
            a->directory[0] = '\0';
            return -1;
        }
    }
    for (int i = 0; i < CLIP_SLOTS; i++) {
        snprintf(a->paths[i], sizeof(a->paths[i]), "%s/%d.wav", a->directory, i);
    }
    if (a->use_sink) return 0; /* Pause and seek flush the socket directly. */
    static const int32_t silence[SILENCE_SAMPLES * CHANNELS];
    snprintf(a->silence, sizeof(a->silence), "%s/s.wav", a->directory);
    if (write_clip(a->silence, silence, SILENCE_SAMPLES, 0) != 0) return -1;
    return 0;
}

static int decode_audio(struct xreal_audio *a) {
    while (1) {
        int result = avcodec_receive_frame(a->codec, a->frame);
        if (result == 0) {
            a->damaged = 0;
            return 1;
        }
        if (result == AVERROR_EOF) return 0;
        /* A damaged packet is a short gap; as an error it ended the sound of the whole film. */
        if (result == AVERROR_INVALIDDATA && ++a->damaged < 1000) continue;
        if (result != AVERROR(EAGAIN)) return -1;
        if (a->draining) return 0;
        if (a->pipe_mode) {
            for (;;) {
                struct pollfd p = {.fd = a->pkt_fd, .events = POLLIN};
                int pr = poll(&p, 1, 10);
                if (pr == 0) { g_dbg_wait++; return 2; }
                if (pr < 0) {
                    if (errno == EINTR) continue;
                    return -1;
                }
                struct audio_pipe_packet hdr;
                if (read_exact(a->pkt_fd, &hdr, sizeof(hdr)) != 0) {
                    a->draining = 1;
                    result = avcodec_send_packet(a->codec, NULL);
                    if (result < 0 && result != AVERROR_EOF) return -1;
                    break;
                }
                if (hdr.magic != AUDIO_PKT_DATA || hdr.size > (4u << 20)) return -1;
                av_fast_malloc(&a->pkt_buf, &a->pkt_cap, hdr.size + AV_INPUT_BUFFER_PADDING_SIZE);
                if (!a->pkt_buf) return -1;
                if (hdr.size > 0 && read_exact(a->pkt_fd, a->pkt_buf, hdr.size) != 0) return -1;
                memset(a->pkt_buf + hdr.size, 0, AV_INPUT_BUFFER_PADDING_SIZE);
                g_dbg_pkts++;
                if (hdr.generation < a->min_pkt_gen) { g_dbg_old++; continue; }
                AVPacket pkt = {0};
                pkt.data = a->pkt_buf;
                pkt.size = (int)hdr.size;
                pkt.pts = hdr.pts;
                pkt.dts = hdr.pts;
                result = avcodec_send_packet(a->codec, &pkt);
                if (result < 0 && result != AVERROR_EOF && result != AVERROR(EAGAIN)) continue;
                break;
            }
            continue;
        }
        do {
            av_packet_unref(a->packet);
            result = av_read_frame(a->format, a->packet);
        } while ((result == 0 && a->packet->stream_index != a->stream->index) ||
                 (result == AVERROR_INVALIDDATA && ++a->damaged < 1000));
        a->draining = result < 0;
        if (result < 0 && result != AVERROR_EOF) return -1;
        result = avcodec_send_packet(a->codec, a->draining ? NULL : a->packet);
        if (result == AVERROR_INVALIDDATA && ++a->damaged < 1000) continue;
        if (result < 0 && result != AVERROR_EOF) return -1;
    }
}

static int refill_pcm(struct xreal_audio *a) {
    int result = decode_audio(a);
    if (result < 0 || result == 2) return result;
    int input_samples = result ? a->frame->nb_samples : 0;
    int control = __atomic_load_n(&a->spatial_control, __ATOMIC_RELAXED);
    int mode = control & 3;
    int spatial = mode == AUDIO_3D || mode == AUDIO_HEAD;
    int channels = result ? (spatial && a->frame->ch_layout.nb_channels > 2 ? 8 : 2) : a->resample_channels;
    /* Broadcasts switch between 5.1 and stereo: the old resampler would read channels that the
     * new frames do not have. */
    if (result && a->resampler && (channels != a->resample_channels || a->frame->format != a->in_format ||
                                   a->frame->sample_rate != a->in_rate ||
                                   av_channel_layout_compare(&a->frame->ch_layout, &a->in_layout))) {
        swr_free(&a->resampler);
    }
    if (!a->resampler) {
        if (!result) return 0;
        AVChannelLayout layout = channels == 8 ? (AVChannelLayout)AV_CHANNEL_LAYOUT_7POINT1 : (AVChannelLayout)AV_CHANNEL_LAYOUT_STEREO;
        a->resample_channels = channels;
        a->in_format = a->frame->format;
        a->in_rate = a->frame->sample_rate;
        if (av_channel_layout_copy(&a->in_layout, &a->frame->ch_layout) < 0) return -1;
        if (swr_alloc_set_opts2(&a->resampler, &layout, AV_SAMPLE_FMT_S32, RATE,
                               &a->frame->ch_layout, a->frame->format, a->frame->sample_rate,
                               0, NULL) < 0 || swr_init(a->resampler) < 0) return -1;
    }
    int capacity = swr_get_out_samples(a->resampler, input_samples);
    if (capacity <= 0) return capacity;
    av_fast_malloc(&a->pcm, &a->pcm_capacity, (size_t)capacity * channels * sizeof(int32_t));
    if (!a->pcm) return -1;
    uint8_t *planes[] = {a->pcm};
    const uint8_t **input = result ? (const uint8_t **)a->frame->extended_data : NULL;
    a->pcm_end = swr_convert(a->resampler, planes, capacity, input, input_samples);
    if (a->pcm_end < 0) return -1;
    if (spatial || channels == 8) {
        spatial_render(&a->spatial, (int32_t *)a->pcm, a->pcm_end, channels,
                       mode == AUDIO_HEAD && a->use_sink && !a->on_phone ? (control >> 2) - 180 : 0, mode == AUDIO_3D && channels == 2);
    } else if (a->spatial.ready) {
        memset(&a->spatial, 0, sizeof(a->spatial));
    }
    a->pcm_read = 0;
    /* Transport loss can leave a hole in the continuous sample count. */
    if (result && xreal_game == GAME_TS && a->pipe_mode && a->frame->pts != AV_NOPTS_VALUE) {
        int64_t start = av_rescale_q(a->frame->pts, a->pipe_tb, AV_TIME_BASE_Q) - a->origin_us;
        if (start - a->next_us > 40000 || start - a->next_us < -40000) {
            a->next_us = start;
            a->sample_remainder = 0;
            a->history_count = 0;
        }
    }
    if (result && a->skip_until_us != AV_NOPTS_VALUE) {
        int64_t pts = a->frame->best_effort_timestamp;
        if (pts != AV_NOPTS_VALUE) {
            AVRational tb = a->pipe_mode ? a->pipe_tb : a->stream->time_base;
            int64_t start = av_rescale_q(pts, tb, AV_TIME_BASE_Q) - a->origin_us;
            int64_t gap_us = a->skip_until_us - start;
            static int logged_skip;
            if (logged_skip < 4) {
                logged_skip++;
                printf("[audio] first PCM after seek: pts %lld ms, target %lld ms, gap %lld ms\n",
                       (long long)(start / 1000), (long long)(a->skip_until_us / 1000), (long long)(gap_us / 1000));
                fflush(stdout);
            }
            if (gap_us > 30 * (int64_t)AV_TIME_BASE) {
                /* A keyframe seek lands at most a GOP before the target. A much larger gap means
                 * the audio timestamps use another origin (resumed Plex/HLS transcodes): trimming
                 * up to the target would discard ALL audio. Play it and let the clock sync it. */
                printf("[audio] timestamps %lld s behind the seek target: not trimming\n", (long long)(gap_us / AV_TIME_BASE));
                fflush(stdout);
                a->skip_until_us = AV_NOPTS_VALUE;
                return result || a->pcm_end > 0;
            }
            if (gap_us < 0) {
                /* The audio starts after the target (HLS/Plex transcodes: seconds later). Its
                 * first sample is at `start`, not at the target: labelled with the target it
                 * counted as late forever and every sample was dropped (no sound at all). */
                a->sample_remainder = 0;
                a->next_us = start;
                a->skip_until_us = AV_NOPTS_VALUE;
                return result || a->pcm_end > 0;
            }
            int64_t skip = av_rescale_rnd(gap_us, RATE, AV_TIME_BASE, AV_ROUND_UP);
            if (skip >= a->pcm_end) {
                a->pcm_read = a->pcm_end;
                return 1;
            }
            if (skip > 0) a->pcm_read = (int)skip;
        }
        a->skip_until_us = AV_NOPTS_VALUE;
    }
    return result || a->pcm_end > 0;
}

static int write_all(int fd, const void *buffer, size_t size) {
    const uint8_t *bytes = buffer;
    while (size > 0) {
        ssize_t written = write(fd, bytes, size);
        if (written < 0 && errno == EINTR) continue;
        if (written <= 0) return -1;
        bytes += written;
        size -= (size_t)written;
    }
    return 0;
}

/* A paused worker can leave the packet pipe full. Wait in short intervals
 * so shutdown can join the decoder even when no reader is draining the pipe. */
static int write_packet_bytes(int fd, const void *buffer, size_t size) {
    const uint8_t *bytes = buffer;
    while (size && !xreal_io_interrupt(NULL)) {
        ssize_t written = write(fd, bytes, size);
        if (written > 0) {
            bytes += written;
            size -= (size_t)written;
        } else if (written < 0 && errno == EAGAIN) {
            struct pollfd output = {.fd = fd, .events = POLLOUT};
            if (poll(&output, 1, 30) < 0 && errno != EINTR) return -1;
        } else if (written >= 0 || errno != EINTR) {
            return -1;
        }
    }
    return size ? -1 : 0;
}

/* Control records are smaller than PIPE_BUF and are written atomically. */
static int write_audio_command(int fd, const void *record, size_t size) {
    if (write_all(fd, record, size) == 0) return 0;
    if (errno != EAGAIN) return -1;
    struct pollfd output = {.fd = fd, .events = POLLOUT};
    if (poll(&output, 1, 30) <= 0) return -1;
    return write_all(fd, record, size);
}

static void fade_in(int32_t *pcm, int samples) {
    int n = samples < FADE_SAMPLES ? samples : FADE_SAMPLES;
    for (int i = 0; i < n; i++) {
        pcm[i * 2] = (int32_t)((int64_t)pcm[i * 2] * i / n);
        pcm[i * 2 + 1] = (int32_t)((int64_t)pcm[i * 2 + 1] * i / n);
    }
}

static int prepare_next_clip(struct xreal_audio *a, int budget, int finish_partial) {
    if (a->prepared_samples > 0 || a->finished) return 0;
    int filled = a->filled_samples;
    int clip_samples = a->streaming ? (a->seekable ? STREAM_CLIP_SAMPLES : LIVE_CLIP_SAMPLES) : CLIP_SAMPLES;
    if (a->first_clip) clip_samples = FIRST_CLIP_SAMPLES;
    else if (finish_partial && filled >= FIRST_CLIP_SAMPLES) clip_samples = filled;
    int limit = filled + budget;
    if (limit > clip_samples) limit = clip_samples;
    while (filled < limit) {
        if (a->pcm_read == a->pcm_end) {
            int result = refill_pcm(a);
            if (result < 0) return -1;
            if (result == 2) break;
            if (result == 0) {
                a->finished = 1;
                break;
            }
            continue;
        }
        int count = a->pcm_end - a->pcm_read;
        if (count > limit - filled) count = limit - filled;
        memcpy(a->clip + filled * CHANNELS, a->pcm + a->pcm_read * CHANNELS * sizeof(int32_t),
               count * CHANNELS * sizeof(int32_t));
        a->pcm_read += count;
        filled += count;
    }
    a->filled_samples = filled;
    if (filled < clip_samples && !a->finished) return 0;
    if (!filled) return 0;
    if (a->first_clip && a->submitted > 0) fade_in(a->clip, filled);
    int slot = a->submitted % CLIP_SLOTS;
    int gain = __atomic_load_n(&a->gain, __ATOMIC_RELAXED);   /* boost: every source */
    if (write_clip(a->paths[slot], a->clip, filled, gain) != 0) return -1;
    a->prepared_samples = filled;
    a->prepared_slot = slot;
    a->prepared_gain = gain;
    a->filled_samples = 0;
    return 0;
}

static int write_clip(const char *path, const int32_t *pcm, int samples, int gain) {
    uint32_t size = (uint32_t)samples * CHANNELS * sizeof(int32_t);
    /* RIFF PCM header, little-endian on the target. */
    uint32_t header[] = {0x46464952, size + 36, 0x45564157, 0x20746d66,
                         16, 0x00020001, RATE, RATE * 8, 0x00200008, 0x61746164, size};
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0600);
    if (fd < 0) return -1;
    int result = write_all(fd, header, sizeof(header));
    if (result == 0 && !gain) {
        result = write_all(fd, pcm, size);
    } else if (result == 0) {
        int32_t amplified[1024];
        int multiplier = g_gain_milli[gain < 0 ? 0 : gain > 4 ? 4 : gain];
        for (int offset = 0; result == 0 && offset < samples * CHANNELS;) {
            int count = samples * CHANNELS - offset;
            if (count > 1024) count = 1024;
            for (int i = 0; i < count; i++) {
                int64_t sample = (int64_t)pcm[offset + i] * multiplier / 1000;
                amplified[i] = sample > INT32_MAX ? INT32_MAX :
                    sample < INT32_MIN ? INT32_MIN : (int32_t)sample;
            }
            result = write_all(fd, amplified, count * sizeof(*amplified));
            offset += count;
        }
    }
    if (close(fd) != 0) result = -1;
    return result;
}

static void set_output_volume(struct xreal_audio *a, int volume) {
    if (a->set_wav_vol) {
        (void)a->set_wav_vol(volume);
    } else if (a->set_vol_pct) {
        (void)a->set_vol_pct(volume);
    }
}

static int64_t audio_now_us(void);

static int tick_audio(struct xreal_audio *a, int64_t clock_us, uint64_t generation) {
    if (a->use_sink) {
        if (generation <= a->blocked_generation) return 0;   /* muted (pause/seek pending) */
        return tick_stream(a, clock_us);
    }
    int64_t position_us = audio_now_us() - clock_us;
    if (a->prepared_samples == 0 && !a->finished) {
        /* Avoid racing ahead of the video reader on the shared USB link. */
        int64_t prefetch_us = a->seekable ? 5000000 : 1500000;
        if (a->streaming && a->next_us - position_us > prefetch_us) return 0;
        int near_deadline = a->streaming && a->next_us - position_us <= 120000;
        if (prepare_next_clip(a, a->streaming ? RATE : CLIP_SAMPLES, near_deadline) != 0) return -1;
    }
    position_us = audio_now_us() - clock_us;
    if (a->prepared_samples == 0 || position_us + AUDIO_LEAD_US < a->next_us) return 0;
    int skip = 0;
    if (position_us - a->next_us > 50000) {
        int64_t late = (position_us - a->next_us) * RATE / AV_TIME_BASE;
        skip = late >= a->prepared_samples ? a->prepared_samples : (int)late;
    }
    if (skip == a->prepared_samples) {
        advance_audio_clock(a, skip);
        a->prepared_samples = 0;
        a->first_clip = 0;
        return 0;
    }
    int gain = __atomic_load_n(&a->gain, __ATOMIC_RELAXED);   /* boost: every source */
    int32_t *pcm = a->clip + skip * CHANNELS;
    int samples = a->prepared_samples - skip;
    if (skip || gain != a->prepared_gain) {
        if (skip) fade_in(pcm, samples);
        if (write_clip(a->paths[a->prepared_slot], pcm, samples, gain) != 0) return -1;
    }
    pthread_mutex_lock(&a->output_lock);
    if (generation <= a->blocked_generation) {
        pthread_mutex_unlock(&a->output_lock);
        return 0;
    }
    int result = a->play_wav(a->paths[a->prepared_slot]);
    if (result == 0) {
        if (a->muted || (__atomic_load_n(&a->spatial_control, __ATOMIC_RELAXED) & 3) == AUDIO_MUTE) {
            int mode = __atomic_load_n(&a->spatial_control, __ATOMIC_RELAXED) & 3;
            set_output_volume(a, mode == AUDIO_MUTE ? 0 : a->volume);
            a->muted = 0;
        }
        a->output_generation = generation;
        a->audible = 1;
    }
    pthread_mutex_unlock(&a->output_lock);
    if (result != 0) return -1;
    if (a->streaming || a->submitted == 0) {
        printf("Audio block at %lld ms, duration %d ms (clock %lld ms)\n",
               (long long)((a->next_us + (int64_t)skip * AV_TIME_BASE / RATE) / 1000),
               samples * 1000 / RATE,
               (long long)(position_us / 1000));
        fflush(stdout);
    }
    a->submitted++;
    a->first_clip = 0;
    advance_audio_clock(a, a->prepared_samples);
    a->prepared_samples = 0;
    if (a->finished) printf("Audio submitted %d clips\n", a->submitted);
    return 0;
}

static int seek_audio(struct xreal_audio *a, int64_t position_us, uint32_t pkt_gen) {
    if (!a) return 0;
    if (a->pipe_mode) {
        a->min_pkt_gen = pkt_gen;
        avcodec_flush_buffers(a->codec);
        swr_free(&a->resampler);
        memset(&a->spatial, 0, sizeof(a->spatial));
        a->pcm_read = a->pcm_end = a->draining = a->finished = a->prepared_samples = 0;
        a->filled_samples = 0;
        a->first_clip = 1;
        a->sample_remainder = 0;
        a->next_us = a->skip_until_us = position_us;
        a->history_count = 0;
        sink_hold(a);
        return 0;
    }
    /* Containers such as Matroska typically index video keyframes only. Seek
     * both demuxers through those cues, then trim audio up to the requested PTS. */
    int64_t timestamp = av_rescale_q(position_us + a->origin_us, AV_TIME_BASE_Q, a->seek_stream->time_base);
    if (av_seek_frame(a->format, a->seek_stream->index, timestamp, AVSEEK_FLAG_BACKWARD) < 0) return -1;
    avcodec_flush_buffers(a->codec);
    swr_free(&a->resampler);
    memset(&a->spatial, 0, sizeof(a->spatial));
    av_packet_unref(a->packet);
    a->pcm_read = a->pcm_end = a->draining = a->finished = a->prepared_samples = 0;
    a->filled_samples = 0;
    a->first_clip = 1;
    a->sample_remainder = 0;
    a->next_us = a->skip_until_us = position_us;
    a->history_count = 0;
    sink_hold(a);
    return 0;
}

struct audio_command {
    int64_t clock_us, seek_us;
    uint64_t generation;
    uint32_t pkt_gen;
    int playing, prepare, release_source;
};

struct audio_interrupt {
    uint64_t generation;
    int64_t requested_us;
    int volume; /* -2 = gain, -1 = silence, 0..100 = hardware volume % */
    int gain;
};

struct audio_output {
    struct xreal_audio *audio;
    int urgent, shutdown;
};

static int64_t audio_now_us(void) {
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return now.tv_sec * (int64_t)AV_TIME_BASE + now.tv_nsec / 1000;
}

/* Binder output stays responsive even when FFmpeg is waiting on a network read. */
static void *interrupt_output(void *opaque) {
    struct audio_output *output = opaque;
    struct xreal_audio *audio = output->audio;
    struct pollfd events[] = {{.fd = output->urgent, .events = POLLIN},
                              {.fd = output->shutdown, .events = POLLIN}};
    for (;;) {
        int ready = poll(events, 2, -1);
        if (ready < 0 && errno == EINTR) continue;
        struct audio_interrupt request = {.generation = UINT64_MAX, .volume = -1};
        int shutting_down = ready < 0 || events[1].revents ||
            read(output->urgent, &request, sizeof(request)) != sizeof(request);
        if (shutting_down) request = (struct audio_interrupt){.generation = UINT64_MAX, .volume = -1};
        if (request.volume == -2) {
            __atomic_store_n(&audio->gain, request.gain, __ATOMIC_RELAXED);
            continue;
        }
        if (request.volume == -4) {
            int old = __atomic_exchange_n(&audio->spatial_control, request.gain, __ATOMIC_RELAXED);
            if ((old & 3) != (request.gain & 3)) {
                static const char *names[] = {"stereo", "3D", "3D HEAD", "mute"};
                printf("[audio] mode %s\n", names[request.gain & 3]);
                fflush(stdout);
                if (!audio->use_sink && ((old & 3) == AUDIO_MUTE || (request.gain & 3) == AUDIO_MUTE)) {
                    pthread_mutex_lock(&audio->output_lock);
                    if (!audio->muted)
                        set_output_volume(audio, (request.gain & 3) == AUDIO_MUTE ? 0 : audio->volume);
                    pthread_mutex_unlock(&audio->output_lock);
                }
            }
            continue;
        }
        if (request.volume == -5) {
            xreal_audio_set_phone_delay_ms(request.gain);
            continue;
        }
        if (request.volume == -3) {   /* AUDIO DELAY from the player's menu (ms in .gain) */
            xreal_audio_set_delay_ms(request.gain);
            continue;
        }
        pthread_mutex_lock(&audio->output_lock);
        if (request.volume >= 0) {
            audio->volume = request.volume;
            int volume = !audio->use_sink && (__atomic_load_n(&audio->spatial_control, __ATOMIC_RELAXED) & 3) == AUDIO_MUTE
                ? 0 : request.volume;
            if (!audio->muted && audio->set_vol_pct && (volume == request.volume || !audio->set_wav_vol))
                (void)audio->set_vol_pct(volume);
            if (!audio->muted && audio->set_wav_vol) (void)audio->set_wav_vol(volume);
            pthread_mutex_unlock(&audio->output_lock);
            continue;
        }
        if (request.generation > audio->blocked_generation)
            audio->blocked_generation = request.generation;
        if (audio->use_sink) {
            /* stream: drop the buffered audio at once (the worker closes/reconnects) */
            __atomic_store_n(&audio->sink_flush, 1, __ATOMIC_RELEASE);
            pthread_mutex_unlock(&audio->output_lock);
            if (shutting_down) return NULL;
            continue;
        }
        if (audio->audible && audio->output_generation <= audio->blocked_generation) {
            set_output_volume(audio, 0);
            audio->muted = 1;
            if (audio->play_wav(audio->silence) == 0) audio->audible = 0;
            if (request.requested_us) {
                printf("Audio mute processed after %lld ms\n",
                       (long long)((audio_now_us() - request.requested_us) / 1000));
                fflush(stdout);
            }
        }
        pthread_mutex_unlock(&audio->output_lock);
        if (shutting_down) return NULL;
    }
}

static int run_worker(int control, int urgent, int pkt_fd, const char *path, int track) {
    struct xreal_audio *audio = calloc(1, sizeof(*audio));
    if (!audio) return 1;
    audio->streaming = !strncmp(path, "http://", 7) || !strncmp(path, "https://", 8);
    audio->volume = 80;
    audio->sink = -1;
    audio->pkt_fd = pkt_fd;

    int shutdown[2] = {-1, -1};
    pthread_t output_thread;
    struct audio_output output = {.audio = audio, .urgent = urgent};
    int lock_ready = pthread_mutex_init(&audio->output_lock, NULL) == 0;
    int output_ready = 0;
    if (lock_ready && open_output(audio) == 0 && pipe(shutdown) == 0) {
        output.shutdown = shutdown[0];
        output_ready = pthread_create(&output_thread, NULL, interrupt_output, &output) == 0;
    }
    struct audio_command command = {.seek_us = -1};
    /* [1]: the phone while paused, its play button has to wake us */
    struct pollfd events[2] = {{.fd = control, .events = POLLIN}, {.fd = -1, .events = POLLIN}};
#define event events[0]
    int opened = 0;
    int64_t retry_at = 0;
    while (output_ready) {
        /* A seek while paused: nobody else reads the packet pipe. Consume it up to the target,
         * or the decoder thread blocks on the full pipe, the picture of the target never
         * arrives and playback hangs for good. */
        int catch_up = opened && !command.playing && audio->pipe_mode && command.seek_us < 0 &&
            !audio->draining && audio->pcm_read == audio->pcm_end && audio->skip_until_us != AV_NOPTS_VALUE;
        events[1].fd = !command.playing && audio->on_phone ? audio->sink : -1;
        int ready = poll(events, 2, catch_up ? 0 : command.playing || command.prepare ? 4 : -1);
        if (ready < 0 && errno == EINTR) continue;
        if (ready < 0) break;
        if (events[1].fd >= 0 && events[1].revents) {
            if (phone_listen(audio) != 0) sink_reset(audio);
            if (!event.revents) continue;
        }
        if (ready > 0) {
            struct audio_command next;
            if (read(control, &next, sizeof(next)) != sizeof(next)) break;
            if (next.release_source && opened) {
                close_source(audio);
                opened = 0;
            }
            if (next.seek_us < 0 && !next.release_source) next.seek_us = command.seek_us;
            command = next;
            audio->paused = !command.playing;
            if (!command.playing && audio->use_sink && audio->sink >= 0) {
                sink_hold(audio);
                __atomic_store_n(&audio->sink_flush, 0, __ATOMIC_RELEASE);
            }
            if (poll(&event, 1, 0) > 0) continue;
        }
        int pipe_ready = 0;
        if (!opened && audio->pkt_fd >= 0) {
            struct pollfd pk = {.fd = audio->pkt_fd, .events = POLLIN};
            pipe_ready = poll(&pk, 1, 0) > 0 && (pk.revents & POLLIN);
        }
        if (catch_up && ready == 0) {
            if (refill_pcm(audio) < 0) break;
            continue;
        }
        if (!command.playing && !command.prepare && !((opened || pipe_ready) && command.seek_us >= 0)) continue;
        int64_t now = audio_now_us();
        if (now < retry_at) continue;
        if (!opened) {
            int result = pipe_ready ? open_pipe_source(audio) : open_source(audio, path, track);
            if (result == 0 || (result < 0 && (!audio->streaming || pipe_ready))) break;
            if (result < 0) {
                retry_at = audio_now_us() + 500000;
                continue;
            }
            opened = 1;
            if (!command.prepare && !audio->pipe_mode) {
                int64_t position = audio_now_us() - command.clock_us;
                if (!audio->seekable) {
                    audio->sample_remainder = 0;
                    audio->next_us = position > 0 ? position : 0;
                    /* live network audio: hold a jitter buffer before it reaches the speaker,
                     * or late packets leave gaps (heard as stutter) */
                    if (audio->use_sink && audio->streaming) {
                        const char *j = getenv("XREAL_AUDIO_JITTER_MS");
                        audio->next_us += (j && *j ? strtol(j, NULL, 10) : 200) * 1000LL;
                    }
                    command.seek_us = -1;
                } else if (command.seek_us < 0 && position > 1000000) {
                    command.seek_us = position;
                }
            }
            /* Process any pause/seek queued during the HTTP open before playing. */
            if (poll(&event, 1, 0) > 0) continue;
        }
        if (command.prepare) {
            command.prepare = 0;
            if (audio->use_sink) continue;          /* streaming needs no first clip */
            if (prepare_next_clip(audio, FIRST_CLIP_SAMPLES, 0) == 0) continue;
            close_source(audio);
            opened = 0;
            continue;
        }
        int failed = 0;
        if (command.seek_us >= 0) {
            failed = seek_audio(audio, command.seek_us, command.pkt_gen) != 0;
            command.seek_us = -1;
        }
        if (!failed) {
            int result = command.playing ? tick_audio(audio, command.clock_us, command.generation) :
                         audio->use_sink ? 0 : prepare_next_clip(audio, FIRST_CLIP_SAMPLES, 0);
            if (result == 0) continue;
        }
        if (audio->pipe_mode) break;
        puts("Audio interrupted; reopening source");
        fflush(stdout);
        if (!audio->streaming) break;
        close_source(audio);
        opened = 0;
        retry_at = audio_now_us() + 250000;
    }
    if (shutdown[1] >= 0) close(shutdown[1]);
    if (output_ready) pthread_join(output_thread, NULL);
    if (shutdown[0] >= 0) close(shutdown[0]);
    if (lock_ready) pthread_mutex_destroy(&audio->output_lock);
    close_audio(audio);
    return 0;
}

#undef event

void xreal_audio_stop(struct xreal_audio_worker *worker) {
    if (worker->pkt_fd >= 0) close(worker->pkt_fd);
    worker->pkt_fd = -1;
    if (worker->urgent >= 0) close(worker->urgent);
    worker->urgent = -1;
    if (worker->control >= 0) close(worker->control);
    worker->control = -1;
    if (worker->pid > 0) {
        int done = 0;
        for (int i = 0; i < 65 && !done; i++) {
            if (waitpid(worker->pid, NULL, WNOHANG) == worker->pid) done = 1;
            else usleep(10000);
        }
        if (!done) {
            kill(worker->pid, SIGKILL);
            while (waitpid(worker->pid, NULL, 0) < 0 && errno == EINTR) {}
        }
        worker->pid = 0;
    }
    /* /tmp is RAM: a killed worker must not leave its 30 s clips behind */
    remove_clip_dir(worker->dir);
    worker->dir[0] = '\0';
}

int xreal_audio_start(struct xreal_audio_worker *worker, const char *path, int track) {
    int control[2], urgent[2], pkt[2];
    if (pipe(control) != 0) return -1;
    if (pipe(urgent) != 0) {
        close(control[0]);
        close(control[1]);
        return -1;
    }
    if (pipe(pkt) != 0) {
        close(control[0]);
        close(control[1]);
        close(urgent[0]);
        close(urgent[1]);
        return -1;
    }
    /* Hold ~15 s of compressed AAC so the video demuxer never stalls on seek/prefetch. */
    /* Room for the decoder's lookahead even with PCM sound while nothing is read (pause). */
    if (fcntl(pkt[1], 1031 /* F_SETPIPE_SZ */, 1048576) < 0)
        (void)fcntl(pkt[1], 1031, 262144);
    memcpy(worker->dir, "/tmp/xreal-audio-XXXXXX", sizeof("/tmp/xreal-audio-XXXXXX"));
    if (!mkdtemp(worker->dir)) worker->dir[0] = '\0';
    memcpy(g_worker_dir, worker->dir, sizeof(g_worker_dir));
    if (!g_remote) {
        void *shared = mmap(NULL, sizeof(int), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
        if (shared != MAP_FAILED) g_remote = shared;
    }
    pid_t parent = getpid();
    pid_t pid = fork();
    if (pid == 0) {
        if (prctl(PR_SET_PDEATHSIG, (long)SIGKILL, 0L, 0L, 0L) != 0 || getppid() != parent) _exit(1);
        close(control[1]);
        close(urgent[1]);
        close(pkt[1]);
        int status = run_worker(control[0], urgent[0], pkt[0], path, track);
        fflush(stdout);
        _exit(status);
    }
    close(control[0]);
    close(urgent[0]);
    close(pkt[0]);
    worker->pid = pid;
    worker->control = control[1];
    worker->urgent = urgent[1];
    worker->pkt_fd = pkt[1];
    worker->pkt_gen = 0;
    if (pid < 0 || fcntl(control[1], F_SETFL, O_NONBLOCK) != 0 ||
        fcntl(urgent[1], F_SETFL, O_NONBLOCK) != 0 ||
        fcntl(pkt[1], F_SETFL, O_NONBLOCK) != 0) {
        xreal_audio_stop(worker);
        return -1;
    }
    return 1;
}

int xreal_audio_attach_stream(struct xreal_audio_worker *worker,
                              int codec_id, int sample_rate, int channels,
                              int tb_num, int tb_den, int64_t origin_us,
                              int64_t start_us,
                              const uint8_t *extradata, int extradata_size) {
    if (worker->pkt_fd < 0 || extradata_size < 0 || extradata_size > AUDIO_MAX_EXTRADATA) return -1;
    struct audio_pipe_config cfg = {
        .magic = AUDIO_PKT_CONFIG,
        .codec_id = codec_id,
        .sample_rate = sample_rate,
        .channels = channels,
        .tb_num = tb_num,
        .tb_den = tb_den,
        .extradata_size = extradata_size,
        .origin_us = origin_us,
        .start_us = start_us,
    };
    if (write_packet_bytes(worker->pkt_fd, &cfg, sizeof(cfg)) != 0 ||
        (extradata_size > 0 && write_packet_bytes(worker->pkt_fd, extradata, (size_t)extradata_size) != 0)) {
        close(worker->pkt_fd);
        worker->pkt_fd = -1;
        return -1;
    }
    return 0;
}

void xreal_audio_feed_packet(struct xreal_audio_worker *worker,
                             int64_t pts, const uint8_t *data, int size) {
    if (worker->pkt_fd < 0 || !data || size <= 0) return;
    struct audio_pipe_packet hdr = {
        .magic = AUDIO_PKT_DATA,
        .size = (uint32_t)size,
        .generation = __atomic_load_n(&worker->pkt_gen, __ATOMIC_ACQUIRE),
        .pts = pts,
    };
    if (write_packet_bytes(worker->pkt_fd, &hdr, sizeof(hdr)) != 0 ||
        write_packet_bytes(worker->pkt_fd, data, (size_t)size) != 0) {
        close(worker->pkt_fd);
        worker->pkt_fd = -1;
    }
}

void xreal_audio_flush_packets(struct xreal_audio_worker *worker) {
    __atomic_add_fetch(&worker->pkt_gen, 1, __ATOMIC_RELEASE);
}

/* The worker exits by itself when the file has no audio track. Pause and seek must
 * then keep working on the picture alone instead of ending playback. */
static int worker_gone(struct xreal_audio_worker *worker) {
    if (errno != EPIPE) return -1;
    puts("[audio] worker has finished: continuing without sound");
    fflush(stdout);
    close(worker->control);
    close(worker->urgent);
    worker->control = worker->urgent = -1;
    return 0;
}

int xreal_audio_update(struct xreal_audio_worker *worker, int64_t clock_us,
                       int playing, int64_t seek_us) {
    if (worker->control < 0) return 0;
    struct audio_command command = {
        .clock_us = clock_us,
        .seek_us = seek_us,
        .generation = ++worker->generation,
        .pkt_gen = __atomic_load_n(&worker->pkt_gen, __ATOMIC_ACQUIRE),
        .playing = playing,
    };
    if (!playing || seek_us >= 0) {
        struct audio_interrupt request = {.generation = command.generation - (playing != 0),
                                           .requested_us = audio_now_us(), .volume = -1};
        if (write_audio_command(worker->urgent, &request, sizeof(request)) != 0) return worker_gone(worker);
    }
    return write_audio_command(worker->control, &command, sizeof(command)) ? worker_gone(worker) : 0;
}

int xreal_audio_set_volume(const struct xreal_audio_worker *worker, int volume) {
    if (worker->urgent < 0) return 0;
    if (volume < 0) volume = 0;
    if (volume > 100) volume = 100;
    struct audio_interrupt request = {.volume = volume};
    (void)write_all(worker->urgent, &request, sizeof(request));
    return 0;
}

void xreal_audio_prepare(const struct xreal_audio_worker *worker) {
    if (worker->control < 0) return;
    struct audio_command command = {.seek_us = -1, .prepare = 1};
    (void)write_all(worker->control, &command, sizeof(command));
}

void xreal_audio_release_source(struct xreal_audio_worker *worker) {
    if (worker->control < 0) return;
    struct audio_command command = {.seek_us = -1, .release_source = 1,
                                    .generation = ++worker->generation};
    struct audio_interrupt request = {.generation = command.generation, .volume = -1};
    (void)write_all(worker->urgent, &request, sizeof(request));
    (void)write_all(worker->control, &command, sizeof(command));
}

/* the worker is its own process: a change from the menu goes over its urgent pipe */
void xreal_audio_send_delay(const struct xreal_audio_worker *worker, int ms) {
    if (worker->urgent < 0) return;
    struct audio_interrupt request = {.volume = -3, .gain = ms};
    (void)write_all(worker->urgent, &request, sizeof(request));
}

void xreal_audio_send_phone_delay(const struct xreal_audio_worker *worker, int ms) {
    if (worker->urgent < 0) return;
    struct audio_interrupt request = {.volume = -5, .gain = ms};
    (void)write_all(worker->urgent, &request, sizeof(request));
}

void xreal_audio_set_gain(const struct xreal_audio_worker *worker, int gain) {
    if (worker->urgent < 0 || gain < 0 || gain > 4) return;   /* the menu's 5 steps, +0..+12 dB */
    struct audio_interrupt request = {.volume = -2, .gain = gain};
    (void)write_all(worker->urgent, &request, sizeof(request));
}

int xreal_audio_set_spatial(const struct xreal_audio_worker *worker, int mode, int yaw) {
    if (worker->urgent < 0 || mode < AUDIO_STEREO || mode > AUDIO_MUTE) return -1;
    if (yaw < -180) yaw = -180;
    if (yaw > 180) yaw = 180;
    struct audio_interrupt request = {.volume = -4, .gain = ((yaw + 180) << 2) | mode};
    return write_all(worker->urgent, &request, sizeof(request));
}
