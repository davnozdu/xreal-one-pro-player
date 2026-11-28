#include "xreal_audio.h"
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
#include <sys/prctl.h>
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
 * Pre-encode and write the next clip ahead of time so trigger latency is <1 ms,
 * and apply a 5 ms micro-fade at clip boundaries to eliminate step clicks. */
enum {
    RATE = 48000, CHANNELS = 2, CLIP_MS = 30000, CLIP_SAMPLES = RATE * CLIP_MS / 1000,
    FIRST_CLIP_SAMPLES = RATE * 2, SILENCE_SAMPLES = RATE / 50,
    CLIP_SLOTS = 2, AUDIO_LEAD_US = 25000, FADE_SAMPLES = RATE * 5 / 1000,
};

struct xreal_audio {
    AVFormatContext *format;
    AVCodecContext *codec;
    AVPacket *packet;
    AVFrame *frame;
    SwrContext *resampler;
    AVStream *stream;
    AVStream *seek_stream;
    int (*play_wav)(const char *);
    int (*set_vol_pct)(int);
    int (*set_wav_vol)(int);
    uint8_t *pcm;
    unsigned pcm_capacity;
    int pcm_read, pcm_end, draining, finished, submitted;
    int streaming, first_clip, filled_samples, prepared_samples, prepared_slot;
    int64_t skip_until_us, next_us, origin_us;
    pthread_mutex_t output_lock;
    uint64_t blocked_generation, output_generation;
    int audible;
    char directory[sizeof("/tmp/xreal-audio-XXXXXX")];
    char paths[CLIP_SLOTS][sizeof("/tmp/xreal-audio-XXXXXX/0.wav")];
    char silence[sizeof("/tmp/xreal-audio-XXXXXX/s.wav")];
    int32_t clip[CLIP_SAMPLES * CHANNELS];
};

static void close_audio(struct xreal_audio *a) {
    if (!a) return;
    if (a->directory[0]) {
        for (int i = 0; i < CLIP_SLOTS; i++) unlink(a->paths[i]);
        unlink(a->silence);
        rmdir(a->directory);
    }
    av_free(a->pcm);
    swr_free(&a->resampler);
    av_frame_free(&a->frame);
    av_packet_free(&a->packet);
    avcodec_free_context(&a->codec);
    avformat_close_input(&a->format);
    free(a);
}

static int prepare_next_clip(struct xreal_audio *a, int budget);
static int write_clip(const char *path, const int32_t *pcm, int samples);

static int open_audio(struct xreal_audio **out, const char *path, int track) {
    struct xreal_audio *a = calloc(1, sizeof(*a));
    if (!a) return -1;
    int streaming = !strncmp(path, "http://", 7) || !strncmp(path, "https://", 8);
    a->streaming = a->first_clip = streaming;
    a->skip_until_us = AV_NOPTS_VALUE;
    int result = -1;
    if (xreal_open_media(&a->format, path) < 0 ||
        avformat_find_stream_info(a->format, NULL) < 0) goto fail;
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
    const AVChannelLayout stereo = AV_CHANNEL_LAYOUT_STEREO;
    if (swr_alloc_set_opts2(&a->resampler, &stereo, AV_SAMPLE_FMT_S32, RATE,
                           &a->codec->ch_layout, a->codec->sample_fmt, a->codec->sample_rate,
                           0, NULL) < 0 || swr_init(a->resampler) < 0) goto fail;

    if (!dlopen("libstdc++.so.6", RTLD_NOW | RTLD_GLOBAL)) goto fail;
    void *library = dlopen("/lib/libaudio.so", RTLD_NOW | RTLD_GLOBAL);
    if (!library) goto fail;
    a->play_wav = dlsym(library, "NRAudioPlayWavFile");
    a->set_vol_pct = dlsym(library, "NRAudioSetVolumePercentage");
    a->set_wav_vol = dlsym(library, "NRAudioPlayWavFileVol");
    if (!a->play_wav) goto fail;
    memcpy(a->directory, "/tmp/xreal-audio-XXXXXX", sizeof(a->directory));
    if (!mkdtemp(a->directory)) {
        a->directory[0] = '\0';
        goto fail;
    }
    for (int i = 0; i < CLIP_SLOTS; i++) {
        snprintf(a->paths[i], sizeof(a->paths[i]), "%s/%d.wav", a->directory, i);
    }
    static const int32_t silence[SILENCE_SAMPLES * CHANNELS];
    snprintf(a->silence, sizeof(a->silence), "%s/s.wav", a->directory);
    if (write_clip(a->silence, silence, SILENCE_SAMPLES) != 0) goto fail;
    printf("Audio ready: stream %d, 48 kHz stereo via XREAL audio service\n", index);
    fflush(stdout);
    if (!streaming) (void)prepare_next_clip(a, CLIP_SAMPLES);
    *out = a;
    return 1;

fail:
    close_audio(a);
    return result;
}

static int decode_audio(struct xreal_audio *a) {
    while (1) {
        int result = avcodec_receive_frame(a->codec, a->frame);
        if (result == 0) return 1;
        if (result == AVERROR_EOF) return 0;
        if (result != AVERROR(EAGAIN)) return -1;
        if (a->draining) return 0;
        do {
            av_packet_unref(a->packet);
            result = av_read_frame(a->format, a->packet);
        } while (result == 0 && a->packet->stream_index != a->stream->index);
        a->draining = result < 0;
        if (result < 0 && result != AVERROR_EOF) return -1;
        result = avcodec_send_packet(a->codec, a->draining ? NULL : a->packet);
        if (result < 0 && result != AVERROR_EOF) return -1;
    }
}

static int refill_pcm(struct xreal_audio *a) {
    int result = decode_audio(a);
    if (result < 0) return -1;
    int input_samples = result ? a->frame->nb_samples : 0;
    int capacity = swr_get_out_samples(a->resampler, input_samples);
    if (capacity <= 0) return capacity;
    av_fast_malloc(&a->pcm, &a->pcm_capacity, (size_t)capacity * CHANNELS * sizeof(int32_t));
    if (!a->pcm) return -1;
    uint8_t *planes[] = {a->pcm};
    const uint8_t **input = result ? (const uint8_t **)a->frame->extended_data : NULL;
    a->pcm_end = swr_convert(a->resampler, planes, capacity, input, input_samples);
    if (a->pcm_end < 0) return -1;
    a->pcm_read = 0;
    if (result && a->skip_until_us != AV_NOPTS_VALUE) {
        int64_t pts = a->frame->best_effort_timestamp;
        if (pts != AV_NOPTS_VALUE) {
            int64_t start = av_rescale_q(pts, a->stream->time_base, AV_TIME_BASE_Q) - a->origin_us;
            int64_t skip = av_rescale_rnd(a->skip_until_us - start, RATE, AV_TIME_BASE, AV_ROUND_UP);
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

static void apply_micro_fade(int32_t *pcm, int samples, int fade_in, int fade_out) {
    int n = FADE_SAMPLES;
    if (n * 2 > samples) n = samples / 2;
    if (n <= 0) return;
    if (fade_in) {
        for (int i = 0; i < n; i++) {
            int64_t gain = i;
            pcm[i * 2] = (int32_t)((int64_t)pcm[i * 2] * gain / n);
            pcm[i * 2 + 1] = (int32_t)((int64_t)pcm[i * 2 + 1] * gain / n);
        }
    }
    if (fade_out) {
        for (int i = 0; i < n; i++) {
            int idx = samples - 1 - i;
            int64_t gain = i;
            pcm[idx * 2] = (int32_t)((int64_t)pcm[idx * 2] * gain / n);
            pcm[idx * 2 + 1] = (int32_t)((int64_t)pcm[idx * 2 + 1] * gain / n);
        }
    }
}

static int prepare_next_clip(struct xreal_audio *a, int budget) {
    if (a->prepared_samples > 0 || a->finished) return 0;
    int filled = a->filled_samples;
    int clip_samples = a->first_clip ? FIRST_CLIP_SAMPLES : CLIP_SAMPLES;
    int limit = filled + budget;
    if (limit > clip_samples) limit = clip_samples;
    while (filled < limit) {
        if (a->pcm_read == a->pcm_end) {
            int result = refill_pcm(a);
            if (result < 0) return -1;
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
    apply_micro_fade(a->clip, filled, a->submitted > 0, !a->finished);
    int slot = a->submitted % CLIP_SLOTS;
    if (write_clip(a->paths[slot], a->clip, filled) != 0) return -1;
    a->prepared_samples = filled;
    a->prepared_slot = slot;
    a->filled_samples = 0;
    return 0;
}

static int write_clip(const char *path, const int32_t *pcm, int samples) {
    uint32_t size = (uint32_t)samples * CHANNELS * sizeof(int32_t);
    /* RIFF PCM header, little-endian on the target. */
    uint32_t header[] = {0x46464952, size + 36, 0x45564157, 0x20746d66,
                         16, 0x00020001, RATE, RATE * 8, 0x00200008, 0x61746164, size};
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0600);
    if (fd < 0) return -1;
    int result = write_all(fd, header, sizeof(header));
    if (result == 0) result = write_all(fd, pcm, size);
    if (close(fd) != 0) result = -1;
    return result;
}

static int tick_audio(struct xreal_audio *a, int64_t position_us, uint64_t generation) {
    if (!a) return 0;
    if (a->prepared_samples == 0 && !a->finished) {
        if (prepare_next_clip(a, a->streaming ? RATE : CLIP_SAMPLES) != 0) return -1;
    }
    if (a->prepared_samples == 0) return 0;
    if (position_us + AUDIO_LEAD_US < a->next_us) return 0;
    if (position_us - a->next_us > 50000) {
        int64_t skip = (position_us - a->next_us) * RATE / AV_TIME_BASE;
        if (skip >= a->prepared_samples) {
            a->next_us += (int64_t)a->prepared_samples * AV_TIME_BASE / RATE;
            a->prepared_samples = 0;
            return 0;
        }
        int32_t *pcm = a->clip + skip * CHANNELS;
        a->prepared_samples -= (int)skip;
        a->next_us += skip * AV_TIME_BASE / RATE;
        apply_micro_fade(pcm, a->prepared_samples, 1, 0);
        if (write_clip(a->paths[a->prepared_slot], pcm, a->prepared_samples) != 0) return -1;
    }
    pthread_mutex_lock(&a->output_lock);
    if (generation <= a->blocked_generation) {
        pthread_mutex_unlock(&a->output_lock);
        return 0;
    }
    int result = a->play_wav(a->paths[a->prepared_slot]);
    if (result == 0) {
        a->output_generation = generation;
        a->audible = 1;
    }
    pthread_mutex_unlock(&a->output_lock);
    if (result != 0) return -1;
    if (a->streaming || a->submitted == 0) {
        printf("Audio block at %lld ms, duration %d ms (clock %lld ms)\n",
               (long long)(a->next_us / 1000), a->prepared_samples * 1000 / RATE,
               (long long)(position_us / 1000));
        fflush(stdout);
    }
    a->submitted++;
    a->first_clip = 0;
    a->next_us += (int64_t)a->prepared_samples * AV_TIME_BASE / RATE;
    a->prepared_samples = 0;
    if (a->finished) printf("Audio submitted %d clips\n", a->submitted);
    return 0;
}

static int seek_audio(struct xreal_audio *a, int64_t position_us) {
    if (!a) return 0;
    /* Containers such as Matroska typically index video keyframes only. Seek
     * both demuxers through those cues, then trim audio up to the requested PTS. */
    int64_t timestamp = av_rescale_q(position_us + a->origin_us, AV_TIME_BASE_Q, a->seek_stream->time_base);
    if (av_seek_frame(a->format, a->seek_stream->index, timestamp, AVSEEK_FLAG_BACKWARD) < 0) return -1;
    avcodec_flush_buffers(a->codec);
    swr_close(a->resampler);
    if (swr_init(a->resampler) < 0) return -1;
    a->pcm_read = a->pcm_end = a->draining = a->finished = a->prepared_samples = 0;
    a->filled_samples = 0;
    a->first_clip = 1;
    a->next_us = a->skip_until_us = position_us;
    return 0;
}

struct audio_command {
    int64_t clock_us, seek_us;
    uint64_t generation;
    int playing;
};

struct audio_interrupt {
    uint64_t generation;
    int64_t requested_us;
    int volume; /* -1 = silence, 0..100 = set hardware volume % */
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
        pthread_mutex_lock(&audio->output_lock);
        if (request.volume >= 0) {
            if (audio->set_vol_pct) (void)audio->set_vol_pct(request.volume);
            if (audio->set_wav_vol) (void)audio->set_wav_vol(request.volume);
            pthread_mutex_unlock(&audio->output_lock);
            continue;
        }
        if (request.generation > audio->blocked_generation)
            audio->blocked_generation = request.generation;
        if (audio->audible && audio->output_generation <= audio->blocked_generation &&
            audio->play_wav(audio->silence) == 0) {
            audio->audible = 0;
            if (request.requested_us) {
                printf("Audio silence submitted after %lld ms\n",
                       (long long)((audio_now_us() - request.requested_us) / 1000));
                fflush(stdout);
            }
        }
        pthread_mutex_unlock(&audio->output_lock);
        if (shutting_down) return NULL;
    }
}

static int run_worker(int control, int urgent, int startup, const char *path, int track) {
    struct xreal_audio *audio = NULL;
    int result = open_audio(&audio, path, track);
    int shutdown[2] = {-1, -1};
    int lock_ready = 0, output_ready = 0;
    pthread_t output_thread;
    struct audio_output output = {.audio = audio, .urgent = urgent};
    if (result > 0) {
        lock_ready = pthread_mutex_init(&audio->output_lock, NULL) == 0;
        if (lock_ready && pipe(shutdown) == 0) {
            output.shutdown = shutdown[0];
            output_ready = pthread_create(&output_thread, NULL, interrupt_output, &output) == 0;
        }
        if (!output_ready) result = -1;
    }
    if (write_all(startup, &result, sizeof(result)) != 0) result = -1;
    close(startup);
    struct audio_command command = {0};
    struct pollfd event = {.fd = control, .events = POLLIN};
    int status = result < 0;
    while (result > 0) {
        int ready = poll(&event, 1, command.playing ? 4 : -1);
        if (ready < 0 && errno == EINTR) continue;
        if (ready < 0) {
            status = 1;
            break;
        }
        if (ready > 0) {
            if (read(control, &command, sizeof(command)) != sizeof(command)) break;
            if (command.seek_us >= 0) {
                if (seek_audio(audio, command.seek_us) != 0) {
                    puts("Cannot seek XREAL audio");
                    status = 1;
                    break;
                }
            }
        }
        if (command.playing && tick_audio(audio, audio_now_us() - command.clock_us, command.generation) != 0) {
            puts("XREAL audio stream failed");
            status = 1;
            break;
        }
    }
    if (shutdown[1] >= 0) close(shutdown[1]);
    if (output_ready) pthread_join(output_thread, NULL);
    if (shutdown[0] >= 0) close(shutdown[0]);
    if (lock_ready) pthread_mutex_destroy(&audio->output_lock);
    fflush(stdout);
    close_audio(audio);
    return status;
}

void xreal_audio_stop(struct xreal_audio_worker *worker) {
    if (worker->urgent >= 0) close(worker->urgent);
    worker->urgent = -1;
    if (worker->control >= 0) close(worker->control);
    worker->control = -1;
    if (worker->pid <= 0) return;
    for (int i = 0; i < 65; i++) {
        if (waitpid(worker->pid, NULL, WNOHANG) == worker->pid) {
            worker->pid = 0;
            return;
        }
        usleep(10000);
    }
    kill(worker->pid, SIGKILL);
    while (waitpid(worker->pid, NULL, 0) < 0 && errno == EINTR) {}
    worker->pid = 0;
}

int xreal_audio_start(struct xreal_audio_worker *worker, const char *path, int track) {
    int control[2], startup[2], urgent[2];
    if (pipe(control) != 0) return -1;
    if (pipe(startup) != 0) {
        close(control[0]);
        close(control[1]);
        return -1;
    }
    if (pipe(urgent) != 0) {
        close(control[0]);
        close(control[1]);
        close(startup[0]);
        close(startup[1]);
        return -1;
    }
    pid_t parent = getpid();
    pid_t pid = fork();
    if (pid == 0) {
        if (prctl(PR_SET_PDEATHSIG, (long)SIGKILL, 0L, 0L, 0L) != 0 || getppid() != parent) _exit(1);
        close(control[1]);
        close(startup[0]);
        close(urgent[1]);
        int status = run_worker(control[0], urgent[0], startup[1], path, track);
        fflush(stdout);
        _exit(status);
    }
    close(control[0]);
    close(startup[1]);
    close(urgent[0]);
    struct pollfd event = {.fd = startup[0], .events = POLLIN};
    int result = -1;
    int startup_ms = !strncmp(path, "http://", 7) || !strncmp(path, "https://", 8) ? 15000 : 3000;
    if (pid > 0 && poll(&event, 1, startup_ms) > 0) {
        if (read(startup[0], &result, sizeof(result)) != sizeof(result)) result = -1;
    }
    close(startup[0]);
    worker->pid = pid;
    worker->control = control[1];
    worker->urgent = urgent[1];
    if (result <= 0 || fcntl(control[1], F_SETFL, O_NONBLOCK) != 0 ||
        fcntl(urgent[1], F_SETFL, O_NONBLOCK) != 0) {
        xreal_audio_stop(worker);
        return result == 0 ? 0 : -1;
    }
    return 1;
}

int xreal_audio_update(struct xreal_audio_worker *worker, int64_t clock_us,
                       int playing, int64_t seek_us) {
    if (worker->control < 0) return 0;
    struct audio_command command = {.clock_us = clock_us, .seek_us = seek_us,
        .generation = ++worker->generation, .playing = playing};
    if (!playing || seek_us >= 0) {
        struct audio_interrupt request = {.generation = command.generation - (playing != 0),
                                           .requested_us = audio_now_us(), .volume = -1};
        if (write_all(worker->urgent, &request, sizeof(request)) != 0) return -1;
    }
    return write_all(worker->control, &command, sizeof(command));
}

int xreal_audio_set_volume(const struct xreal_audio_worker *worker, int volume) {
    if (worker->urgent < 0) return 0;
    if (volume < 0) volume = 0;
    if (volume > 100) volume = 100;
    struct audio_interrupt request = {.volume = volume};
    return write_all(worker->urgent, &request, sizeof(request));
}
