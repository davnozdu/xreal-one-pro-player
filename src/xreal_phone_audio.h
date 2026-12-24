/* Sound over the phone: PCM goes through the USB tunnel to XREAL Stream, which plays it into the
 * headphones paired with the phone. The same file is used by MiniPlay (films: every block says when
 * it has to be heard) and by xreal_audiod (games and everything else: play at once); keep the two
 * copies identical.
 *
 * Way: SOCKS5 of xbulkd (127.0.0.1:1080) -> tunnel -> 127.0.0.1:8766 on the phone.
 * Wire, little-endian: "XRA1" + u32 0 -> the phone answers u8 status (0 = playing, 1 = no
 * headphones, other = error) + 3 x 0. Then blocks {u8 type, u8 0, u16 0, u32 bytes, i32 arg}:
 *   1 PCM     s16le stereo 48 kHz; arg = microseconds from now until its first sample is heard,
 *             XR_PHONE_ASAP = as soon as possible
 *   2 VOLUME  arg = 0..1000, no payload; acts at once, not behind the buffered sound
 *   3 FLUSH   arg = 1 paused, 0 playing (a seek), no payload: drop what has not been played yet
 * The phone sends single bytes back: 1 = pause, 2 = play (a button of the headphones, an earbud
 * taken out or put in, another app starting to play, a call).
 * Closing the connection silences the phone (end of the film). The phone closes it when the
 * headphones go away: the sound must come back to the glasses, not out of the phone's speaker. */
#ifndef XREAL_PHONE_AUDIO_H
#define XREAL_PHONE_AUDIO_H
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#ifndef XR_PHONE_FLAG
#define XR_PHONE_FLAG "/usrdata/opt/var/audio-phone"
#endif
#ifndef XR_PHONE_SOCKS_PORT
#define XR_PHONE_SOCKS_PORT 1080
#endif
#define XR_PHONE_PORT 8766
#define XR_PHONE_ASAP INT32_MIN
#define XR_PHONE_RETRY_US 3000000     /* headphones switched on later are picked up by themselves */
#ifdef MSG_NOSIGNAL
#define XR_PHONE_SEND MSG_NOSIGNAL
#else
#define XR_PHONE_SEND 0
#endif

struct xr_phone {
    int state;                        /* 0 idle, 1 dialling, 2 answer in fd (atomic) */
    int fd, failed;
    int64_t retry_at;
};

static __attribute__((unused)) int64_t xr_phone_now(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

/* the switch in the menus; looked up at most twice a second */
static __attribute__((unused)) int xr_phone_wanted(void) {
    static int64_t at;
    static int on;
    int64_t now = xr_phone_now();
    if (now >= at) {
        at = now + 500000;
        on = access(XR_PHONE_FLAG, F_OK) == 0;
    }
    return on;
}

static __attribute__((unused)) int xr_phone_put(int fd, const void *data, size_t size) {
    const uint8_t *p = data;
    while (size) {
        ssize_t n = send(fd, p, size, XR_PHONE_SEND);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return -1;
        p += n;
        size -= (size_t)n;
    }
    return 0;
}

static __attribute__((unused)) int xr_phone_get(int fd, void *data, size_t size) {
    uint8_t *p = data;
    while (size) {
        ssize_t n = recv(fd, p, size, 0);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return -1;
        p += n;
        size -= (size_t)n;
    }
    return 0;
}

/* blocks up to a few seconds: XREAL Stream may have to be started first */
static __attribute__((unused)) int xr_phone_dial(void) {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    (void)fcntl(fd, F_SETFD, FD_CLOEXEC);
    struct timeval wait = {.tv_sec = 4};
    (void)setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof(wait));
    (void)setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &wait, sizeof(wait));
#ifdef __APPLE__
    struct { uint8_t len, family; uint8_t port[2], addr[4], zero[8]; } to = {.family = AF_INET,
#else
    struct { uint16_t family; uint8_t port[2], addr[4], zero[8]; } to = {.family = AF_INET,
#endif
        .port = {XR_PHONE_SOCKS_PORT >> 8, XR_PHONE_SOCKS_PORT & 255}, .addr = {127, 0, 0, 1}};
    static const uint8_t greet[] = {5, 1, 0};
    static const uint8_t ask[] = {5, 1, 0, 1, 127, 0, 0, 1, XR_PHONE_PORT >> 8, XR_PHONE_PORT & 255};
    static const uint8_t hello[] = {'X', 'R', 'A', '1', 0, 0, 0, 0};
    uint8_t a[10];
    if (connect(fd, (struct sockaddr *)&to, sizeof(to)) != 0 ||
        xr_phone_put(fd, greet, sizeof(greet)) != 0 || xr_phone_get(fd, a, 2) != 0 || a[1] != 0 ||
        xr_phone_put(fd, ask, sizeof(ask)) != 0 || xr_phone_get(fd, a, 10) != 0 || a[1] != 0 ||
        xr_phone_put(fd, hello, sizeof(hello)) != 0 || xr_phone_get(fd, a, 4) != 0 || a[0] != 0) {
        close(fd);
        return -1;
    }
    /* a stalled tunnel must not hold the caller: 0.2 s, then the glasses take over */
    wait = (struct timeval){.tv_usec = 200000};
    (void)setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &wait, sizeof(wait));
    return fd;
}

static void *xr_phone_dialler(void *arg) {
    struct xr_phone *p = arg;
    p->fd = xr_phone_dial();
    __atomic_store_n(&p->state, 2, __ATOMIC_RELEASE);
    return NULL;
}

/* never blocks. >= 0: connected, the caller owns the socket; -1: play on the glasses for now
 * (call again); -2: first answer still pending, better stay silent than blare from the glasses */
static __attribute__((unused)) int xr_phone_poll(struct xr_phone *p) {
    int state = __atomic_load_n(&p->state, __ATOMIC_ACQUIRE);
    int64_t now = xr_phone_now();
    if (state == 2) {
        int fd = p->fd;
        __atomic_store_n(&p->state, 0, __ATOMIC_RELAXED);
        if (fd < 0 && !p->failed) printf("[phone-audio] no headphones on the phone or no tunnel: glasses\n");
        if (fd >= 0) printf("[phone-audio] playing over the phone\n");
        fflush(stdout);
        p->failed = fd < 0;
        p->retry_at = now + XR_PHONE_RETRY_US;
        return fd < 0 ? -1 : fd;
    }
    if (state == 0 && (!p->failed || now >= p->retry_at)) {
        pthread_t t;
        __atomic_store_n(&p->state, 1, __ATOMIC_RELAXED);
        if (pthread_create(&t, NULL, xr_phone_dialler, p) != 0) {
            __atomic_store_n(&p->state, 0, __ATOMIC_RELAXED);
            p->failed = 1;
            p->retry_at = now + XR_PHONE_RETRY_US;
        } else {
            (void)pthread_detach(t);
        }
    }
    return p->failed ? -1 : -2;
}

/* an answer nobody waits for any more (switched back to the glasses) */
static __attribute__((unused)) void xr_phone_cancel(struct xr_phone *p) {
    if (__atomic_load_n(&p->state, __ATOMIC_ACQUIRE) == 2) {
        if (p->fd >= 0) close(p->fd);
        __atomic_store_n(&p->state, 0, __ATOMIC_RELAXED);
    }
    p->failed = 0;
}

static __attribute__((unused)) void xr_phone_lost(struct xr_phone *p) {
    p->failed = 1;
    p->retry_at = xr_phone_now() + XR_PHONE_RETRY_US;
    printf("[phone-audio] the phone went away: glasses\n");
    fflush(stdout);
}

/* What the phone says: 1 = pause, 2 = play (the last one counts), 0 = nothing,
 * -1 = it hung up (headphones gone, app stopped, tunnel down) */
static __attribute__((unused)) int xr_phone_command(int fd) {
    int command = 0;
    for (;;) {
        uint8_t b;
        ssize_t n = recv(fd, &b, 1, MSG_DONTWAIT);
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return command;
        if (n <= 0) return -1;
        if (b == 1 || b == 2) command = b;
    }
}

static __attribute__((unused)) int xr_phone_block(int fd, int type, int32_t arg, const void *data, size_t size) {
    uint8_t h[12] = {(uint8_t)type};
    uint32_t n = (uint32_t)size;
    memcpy(h + 4, &n, 4);
    memcpy(h + 8, &arg, 4);
    return xr_phone_put(fd, h, sizeof(h)) != 0 || (size && xr_phone_put(fd, data, size) != 0) ? -1 : 0;
}

static __attribute__((unused)) int xr_phone_flush(int fd, int paused) { return xr_phone_block(fd, 3, paused, NULL, 0); }

static __attribute__((unused)) int xr_phone_volume(int fd, int permille) { return xr_phone_block(fd, 2, permille, NULL, 0); }

/* s32 stereo in, any number of frames */
static __attribute__((unused)) int xr_phone_pcm(int fd, const int32_t *pcm, int frames, int64_t due_us) {
    int16_t out[960 * 2];
    while (frames > 0) {
        int n = frames < 960 ? frames : 960;
        for (int i = 0; i < n * 2; i++) {
            int32_t s = pcm[i];
            out[i] = (int16_t)(s > INT32_MAX - 32768 ? 32767 : (s + 32768) >> 16);
        }
        if (xr_phone_block(fd, 1, (int32_t)due_us, out, (size_t)n * 4) != 0) return -1;
        if (due_us != XR_PHONE_ASAP) due_us += (int64_t)n * 1000000 / 48000;
        pcm += n * 2;
        frames -= n;
    }
    return 0;
}
#endif
