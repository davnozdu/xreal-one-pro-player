/*
 * xreal_miniplay — ultra-lightweight ARM64 video & image player for XREAL One Pro.
 *
 * Features:
 *   - Decodes MP4 / MKV / MOV / AVI / JPG / PNG via the glasses' built-in FFmpeg 6.x
 *     (/usrdata/pilot/bin/libavformat.so.60, libavcodec.so.60, libswscale.so.7, libavutil.so.58).
 *   - Renders directly onto both OLED eyes via /lib/libdisplayservice.so hardware OSD layer
 *     while Pilot stays running (tries 1920x1080 fullscreen first, falls back to 960x540).
 *   - Temple button controls via /dev/input/event0 (gpio-keys, exclusive EVIOCGRAB):
 *       Center (KEY_MODE = 373, short press) : Pause / Resume
 *       Center (long press >= 1.2s) or 431   : Quit cleanly
 *       Up     (KEY_UP   = 103)              : Seek +10 s
 *       Down   (KEY_DOWN = 108)              : Seek -10 s
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/avutil.h>
#include <libswscale/swscale.h>

extern void *dlopen(const char *filename, int flag);
extern void *dlsym(void *handle, const char *symbol);
extern char *dlerror(void);

/* Linux input_event (64-bit aarch64) */
struct input_event_64 {
    int64_t tv_sec;
    int64_t tv_usec;
    uint16_t type;
    uint16_t code;
    int32_t value;
};

#define EV_KEY 0x01
#define KEY_UP_CODE   103
#define KEY_DOWN_CODE 108
#define KEY_MODE_CODE 373
#define KEY_ALT_CODE  431
#define EVIOCGRAB_REQ 0x40044590UL

struct __attribute__((packed)) overlay_frame {
    uint32_t width;     /* +0x00 */
    uint32_t height;    /* +0x04 */
    uint32_t format;    /* +0x08: 3 -> PIXEL_FORMAT_ARGB_8888 (11) */
    uint64_t vir_addr;  /* +0x0c */
    uint32_t size;      /* +0x14 */
    void *priv;         /* +0x18 */
    uint8_t pad[64];
};

static volatile sig_atomic_t g_quit = 0;
static void on_sig(int sig) { (void)sig; g_quit = 1; }

static int64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000LL;
}

static void draw_pause_icon(uint32_t *px, int stride_px) {
    /* Crisp white "||" badge in top-left corner */
    for (int r = 20; r < 68; r++) {
        uint32_t *row = px + r * stride_px;
        for (int c = 20; c < 34; c++) row[c] = 0xFFFFFFFFu;
        for (int c = 44; c < 58; c++) row[c] = 0xFFFFFFFFu;
    }
}

static void render_argb_demo(uint32_t *px, int w, int stride_px, int h, int frame_idx) {
    static const uint32_t bars[8] = {
        0xFFFFFFFFu, 0xFFFFFF00u, 0xFF00FFFFu, 0xFF00FF00u,
        0xFFFF00FFu, 0xFFFF0000u, 0xFF0000FFu, 0xFF202020u,
    };
    int shift = (frame_idx * 10) % w;
    int bw = w / 8;
    int bx = (frame_idx * 14) % (w - 140);
    int by = (h / 3) + ((frame_idx * 6) % (h / 3));
    for (int r = 0; r < h; r++) {
        uint32_t *row = px + r * stride_px;
        int border = (r < 6 || r >= h - 6);
        int in_by = (r >= by && r < by + 90);
        for (int c = 0; c < w; c++) {
            if (border || c < 6 || c >= w - 6) row[c] = 0xFFFFFFFFu;
            else if (in_by && c >= bx && c < bx + 120) row[c] = 0xFFFFFFFFu;
            else row[c] = bars[(((c + shift) % w) / bw) & 7];
        }
    }
}

struct btn_state {
    int fd;
    int paused;
    int seek_delta; /* seconds: +10 or -10 */
    int64_t mode_down_us;
};

static void poll_buttons(struct btn_state *b) {
    if (b->fd < 0) return;
    struct input_event_64 ev;
    while (read(b->fd, &ev, sizeof(ev)) == (ssize_t)sizeof(ev)) {
        if (ev.type != EV_KEY) continue;
        if (ev.code == KEY_MODE_CODE) {
            if (ev.value == 1) {
                b->mode_down_us = now_us();
            } else if (ev.value == 0 && b->mode_down_us > 0) {
                int64_t held = now_us() - b->mode_down_us;
                b->mode_down_us = 0;
                if (held >= 1200000LL) {
                    g_quit = 1;
                } else {
                    b->paused = !b->paused;
                    printf("[btn] %s\n", b->paused ? "PAUSED" : "RESUMED");
                    fflush(stdout);
                }
            }
        } else if (ev.code == KEY_UP_CODE && ev.value == 1) {
            b->seek_delta += 10;
            printf("[btn] seek +10s\n");
            fflush(stdout);
        } else if (ev.code == KEY_DOWN_CODE && ev.value == 1) {
            b->seek_delta -= 10;
            printf("[btn] seek -10s\n");
            fflush(stdout);
        } else if (ev.code == KEY_ALT_CODE && ev.value == 1) {
            printf("[btn] quit\n");
            fflush(stdout);
            g_quit = 1;
        }
    }
    if (b->mode_down_us > 0 && (now_us() - b->mode_down_us) >= 1200000LL) {
        printf("[btn] long-press quit\n");
        fflush(stdout);
        g_quit = 1;
    }
}

int main(int argc, char **argv) {
    if (argc < 2) {
        printf("Usage:\n"
               "  xreal_miniplay --demo [secs]          Animated fullscreen test\n"
               "  xreal_miniplay <video_or_image> [sec] Play MP4/MKV/JPG/PNG on OLEDs\n"
               "Controls (temple buttons): Center=Pause, Hold Center=Quit, Up=+10s, Down=-10s\n");
        return 1;
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    void *h = dlopen("/lib/libdisplayservice.so", 1 | 256);
    if (!h) {
        printf("dlopen /lib/libdisplayservice.so failed: %s\n", dlerror());
        return 1;
    }
    int (*sys_init)(void) = (int (*)(void))dlsym(h, "AR_MPI_SYS_Init");
    int (*alloc_ov)(void *) = (int (*)(void *))dlsym(h, "NRDisplayAllocOverlayFrame");
    int (*dealloc_ov)(void *) = (int (*)(void *))dlsym(h, "NRDisplayDeallocOverlayFrame");
    int (*en_osd)(int, int, int, int, int, int) = (int (*)(int, int, int, int, int, int))dlsym(h, "enable_osd_vo_layer");
    int (*dis_osd)(int) = (int (*)(int))dlsym(h, "disable_osd_vo_layer");
    int (*send_osd)(int, void *) = (int (*)(int, void *))dlsym(h, "send_frame_to_osd");
    if (!alloc_ov || !en_osd || !send_osd) {
        printf("Required libdisplayservice symbols missing\n");
        return 1;
    }
    if (sys_init) sys_init();

    /* Try 1920x1080 fullscreen first, then 1280x720, then 960x540 */
    static const int cand[3][2] = {{1920, 1080}, {1280, 720}, {960, 540}};
    struct overlay_frame ov;
    int W = 0, H = 0, ox = 0, oy = 0, stride_px = 0;
    for (int k = 0; k < 3; k++) {
        memset(&ov, 0, sizeof(ov));
        ov.width = (uint32_t)cand[k][0];
        ov.height = (uint32_t)cand[k][1];
        ov.format = 3; /* -> PIXEL_FORMAT_ARGB_8888 (11) */
        if (alloc_ov(&ov) == 0 && ov.vir_addr && ov.priv) {
            int cw = cand[k][0], ch = cand[k][1];
            int cx = (1920 - cw) / 2, cy = (1080 - ch) / 2;
            if (en_osd(0, cx, cy, cw, ch, 11) == 0 && en_osd(1, cx, cy, cw, ch, 11) == 0) {
                W = cw; H = ch; ox = cx; oy = cy;
                stride_px = (int)(ov.size / (uint32_t)(H * 4));
                if (stride_px < W) stride_px = W;
                break;
            }
            if (dis_osd) { dis_osd(0); dis_osd(1); }
            if (dealloc_ov) dealloc_ov(&ov);
        }
    }
    if (W == 0) {
        printf("Failed to allocate/enable OSD overlay layer\n");
        return 1;
    }
    printf("OLED overlay ready: %dx%d at (%d,%d), stride=%d px\n", W, H, ox, oy, stride_px);
    fflush(stdout);

    /* Grab temple buttons exclusively so Pilot OSD doesn't steal presses */
    struct btn_state btn = {.fd = -1, .paused = 0, .seek_delta = 0, .mode_down_us = 0};
    btn.fd = open("/dev/input/event0", O_RDONLY | O_NONBLOCK);
    if (btn.fd >= 0) {
        (void)ioctl(btn.fd, EVIOCGRAB_REQ, 1);
    }

    uint32_t *fb = (uint32_t *)(uintptr_t)ov.vir_addr;
    memset(fb, 0, ov.size);

    if (strcmp(argv[1], "--demo") == 0) {
        int secs = (argc >= 3) ? (int)strtol(argv[2], NULL, 10) : 15;
        if (secs < 1) secs = 15;
        int i = 0;
        int64_t end_us = now_us() + (int64_t)secs * 1000000LL;
        while (!g_quit && now_us() < end_us) {
            poll_buttons(&btn);
            if (!btn.paused) {
                render_argb_demo(fb, W, stride_px, H, i++);
            } else {
                draw_pause_icon(fb, stride_px);
            }
            send_osd(0, ov.priv);
            send_osd(1, ov.priv);
            usleep(33333);
        }
    } else {
        int max_secs = (argc >= 3) ? (int)strtol(argv[2], NULL, 10) : 0;
        AVFormatContext *fmt = NULL;
        if (avformat_open_input(&fmt, argv[1], NULL, NULL) < 0) {
            printf("Cannot open media: %s\n", argv[1]);
            goto cleanup;
        }
        if (avformat_find_stream_info(fmt, NULL) < 0) {
            printf("Cannot find stream info\n");
            avformat_close_input(&fmt);
            goto cleanup;
        }
        int vidx = -1;
        for (unsigned i = 0; i < fmt->nb_streams; i++) {
            if (fmt->streams[i]->codecpar->codec_type == AVMEDIA_TYPE_VIDEO) {
                vidx = (int)i;
                break;
            }
        }
        if (vidx < 0) {
            printf("No video stream in %s\n", argv[1]);
            avformat_close_input(&fmt);
            goto cleanup;
        }
        AVStream *st = fmt->streams[vidx];
        const AVCodec *dec = avcodec_find_decoder(st->codecpar->codec_id);
        if (!dec) {
            printf("No decoder for codec_id=%d\n", (int)st->codecpar->codec_id);
            avformat_close_input(&fmt);
            goto cleanup;
        }
        AVCodecContext *cc = avcodec_alloc_context3(dec);
        avcodec_parameters_to_context(cc, st->codecpar);
        cc->thread_count = 4;
        if (avcodec_open2(cc, dec, NULL) < 0) {
            printf("avcodec_open2 failed\n");
            avcodec_free_context(&cc);
            avformat_close_input(&fmt);
            goto cleanup;
        }

        double fps = 30.0;
        if (st->avg_frame_rate.num > 0 && st->avg_frame_rate.den > 0)
            fps = (double)st->avg_frame_rate.num / (double)st->avg_frame_rate.den;
        if (fps < 1.0 || fps > 90.0) fps = 30.0;
        int64_t frame_us = (int64_t)(1000000.0 / fps);

        /* Fit video into WxH preserving aspect ratio */
        int dw = W, dh = H;
        if (cc->width > 0 && cc->height > 0) {
            if (cc->width * H > cc->height * W) {
                dw = W;
                dh = (cc->height * W) / cc->width;
            } else {
                dh = H;
                dw = (cc->width * H) / cc->height;
            }
            dw &= ~1; dh &= ~1;
        }
        int dx = (W - dw) / 2;
        int dy = (H - dh) / 2;
        printf("Playing %s (%dx%d -> %dx%d @ %.2f fps)\n", argv[1], cc->width, cc->height, dw, dh, fps);
        fflush(stdout);

        struct SwsContext *sws = sws_getContext(
            cc->width, cc->height, cc->pix_fmt,
            dw, dh, AV_PIX_FMT_BGRA, SWS_FAST_BILINEAR, NULL, NULL, NULL);
        AVPacket *pkt = av_packet_alloc();
        AVFrame *frm = av_frame_alloc();
        int64_t start_us = now_us();
        int64_t next_us = start_us;
        int frames_shown = 0;

        while (!g_quit && av_read_frame(fmt, pkt) >= 0) {
            if (max_secs > 0 && (now_us() - start_us) >= (int64_t)max_secs * 1000000LL) {
                av_packet_unref(pkt);
                break;
            }
            if (pkt->stream_index != vidx) {
                av_packet_unref(pkt);
                continue;
            }
            if (avcodec_send_packet(cc, pkt) == 0) {
                while (!g_quit && avcodec_receive_frame(cc, frm) == 0) {
                    poll_buttons(&btn);
                    if (btn.seek_delta != 0) {
                        double tb = (st->time_base.den > 0) ? ((double)st->time_base.num / st->time_base.den) : 0.001;
                        int64_t cur_pts = (frm->pts != AV_NOPTS_VALUE) ? frm->pts : 0;
                        int64_t target = cur_pts + (int64_t)((double)btn.seek_delta / tb);
                        if (target < 0) target = 0;
                        av_seek_frame(fmt, vidx, target, btn.seek_delta < 0 ? AVSEEK_FLAG_BACKWARD : 0);
                        avcodec_flush_buffers(cc);
                        btn.seek_delta = 0;
                        next_us = now_us();
                        break;
                    }
                    uint8_t *dst_data[4] = {(uint8_t *)(fb + dy * stride_px + dx), NULL, NULL, NULL};
                    int dst_linesize[4] = {stride_px * 4, 0, 0, 0};
                    if (sws) sws_scale(sws, (const uint8_t *const *)frm->data, frm->linesize, 0, cc->height, dst_data, dst_linesize);
                    send_osd(0, ov.priv);
                    send_osd(1, ov.priv);
                    frames_shown++;

                    while (!g_quit && btn.paused) {
                        draw_pause_icon(fb, stride_px);
                        send_osd(0, ov.priv);
                        send_osd(1, ov.priv);
                        usleep(50000);
                        poll_buttons(&btn);
                        next_us = now_us();
                    }

                    next_us += frame_us;
                    int64_t wait = next_us - now_us();
                    if (wait > 0 && wait < 200000) usleep((useconds_t)wait);
                    else if (wait < -200000) next_us = now_us();
                }
            }
            av_packet_unref(pkt);
        }

        /* If it was a single still image (JPG/PNG), hold it on screen until quit or timeout */
        if (frames_shown == 1 && !g_quit) {
            int hold_s = (max_secs > 0) ? max_secs : 15;
            int64_t hold_end = now_us() + (int64_t)hold_s * 1000000LL;
            while (!g_quit && now_us() < hold_end) {
                poll_buttons(&btn);
                send_osd(0, ov.priv);
                send_osd(1, ov.priv);
                usleep(50000);
            }
        }

        printf("Shown %d frames.\n", frames_shown);
        if (sws) sws_freeContext(sws);
        av_frame_free(&frm);
        av_packet_free(&pkt);
        avcodec_free_context(&cc);
        avformat_close_input(&fmt);
    }

cleanup:
    if (btn.fd >= 0) {
        (void)ioctl(btn.fd, EVIOCGRAB_REQ, 0);
        close(btn.fd);
    }
    if (dis_osd) { dis_osd(0); dis_osd(1); }
    if (dealloc_ov) dealloc_ov(&ov);
    return 0;
}
