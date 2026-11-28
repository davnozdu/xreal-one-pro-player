#include "xreal_display_session.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/wait.h>
#include <unistd.h>

#define EC_GET_LEFT _IOW('e', 7, uint8_t)
#define EC_GET_RIGHT _IOW('e', 8, uint8_t)
#define EC_SET_LEFT _IOW('e', 2, uint8_t[2])
#define EC_SET_RIGHT _IOW('e', 3, uint8_t[2])
#define DP_GET_HPD _IOR('d', 5, int)
#define DP_SET_HPD _IOW('d', 6, int)
#define DP_FPS_PATH "/sys/devices/platform/soc/a0a0000.dp/dprx_video_attrs/fps"

/* XREAL One Pro /factory/ec_cfg.json: level 0, 0.1% transmittance. */
enum { DARKEST_DUTY = 253, LENS_COUNT = 2 };
enum { DP_SETTLE_MS = 500 };

static int read_duty(int fd, int side) {
    uint8_t duty = 0;
    return ioctl(fd, side == 0 ? EC_GET_LEFT : EC_GET_RIGHT, &duty) == 0 ? duty : -1;
}

static int set_duty(int fd, int side, int duty) {
    /* The One Pro factory profile uses the 33 Hz / 12 kHz clock. */
    uint8_t command[2] = {(uint8_t)duty, 1};
    return ioctl(fd, side == 0 ? EC_SET_LEFT : EC_SET_RIGHT, command) < 0 ? -1 : 0;
}

static int hold_dark(int fd) {
    for (int side = 0; side < LENS_COUNT; ++side) {
        int duty = read_duty(fd, side);
        if (duty < 0) return -1;
        if (duty != DARKEST_DUTY &&
            (set_duty(fd, side, DARKEST_DUTY) != 0 || read_duty(fd, side) != DARKEST_DUTY))
            return -1;
    }
    return 0;
}

static int incoming_video_active(void) {
    int fd = open(DP_FPS_PATH, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    char fps[16] = {0};
    ssize_t size = read(fd, fps, sizeof(fps) - 1);
    close(fd);
    return size > 0 && strtol(fps, NULL, 10) > 0;
}

static int wait_for_command(int fd, int timeout_ms) {
    struct pollfd control = {.fd = fd, .events = POLLIN};
    int rc;
    do {
        rc = poll(&control, 1, timeout_ms);
    } while (rc < 0 && errno == EINTR);
    return rc;
}

static void guard_display(int control, int notify) {
    /* Pipe closure restores the state even when the player dies without cleanup. */
    signal(SIGINT, SIG_IGN);
    signal(SIGTERM, SIG_IGN);
    signal(SIGHUP, SIG_IGN);
    signal(SIGPIPE, SIG_IGN);

    int fd = open("/dev/ec", O_RDWR | O_CLOEXEC);
    if (fd < 0) _exit(1);
    if (flock(fd, LOCK_EX | LOCK_NB) != 0) _exit(1);

    int saved[LENS_COUNT];
    for (int side = 0; side < LENS_COUNT; ++side) {
        saved[side] = read_duty(fd, side);
        if (saved[side] < 0) _exit(1);
    }

    int dp_fd = -1;
    int saved_hpd = 0;
    if (incoming_video_active()) {
        dp_fd = open("/dev/ar_dprx", O_RDWR | O_CLOEXEC);
        if (dp_fd < 0 || ioctl(dp_fd, DP_GET_HPD, &saved_hpd) != 0)
            _exit(1);
    }
    int success = hold_dark(fd) == 0;
    int changed_dp = 0;
    if (success && saved_hpd) {
        /* Repeated DP ioctls while HPD is low can hang this firmware. */
        int low = 0;
        changed_dp = ioctl(dp_fd, DP_SET_HPD, &low) == 0;
        success = changed_dp && wait_for_command(control, DP_SETTLE_MS) == 0;
        if (changed_dp) {
            static const char notice[] = "External DisplayPort input suppressed\n";
            (void)write(STDOUT_FILENO, notice, sizeof(notice) - 1);
        }
    }

    char ready = 1;
    success = success && write(notify, &ready, 1) == 1;
    close(notify);
    while (success) {
        int rc = wait_for_command(control, 250);
        if (rc > 0) break;
        /* Pilot may alter the duty automatically when DP disappears. */
        success = rc == 0 && hold_dark(fd) == 0;
    }

    if (changed_dp && ioctl(dp_fd, DP_SET_HPD, &saved_hpd) != 0) success = 0;
    if (dp_fd >= 0) close(dp_fd);
    for (int side = 0; side < LENS_COUNT; ++side) {
        if (read_duty(fd, side) != saved[side] &&
            (set_duty(fd, side, saved[side]) != 0 || read_duty(fd, side) != saved[side]))
            success = 0;
    }
    close(fd);
    _exit(success ? 0 : 1);
}

int xreal_display_session_start(struct xreal_display_session *session) {
    int control[2], notify[2];
    if (pipe(control) != 0) return -1;
    if (pipe(notify) != 0) {
        close(control[0]);
        close(control[1]);
        return -1;
    }
    pid_t child = fork();
    if (child == 0) {
        close(control[1]);
        close(notify[0]);
        guard_display(control[0], notify[1]);
    }
    close(control[0]);
    close(notify[1]);
    char ready = 0;
    ssize_t n = -1;
    if (child > 0) {
        do {
            n = read(notify[0], &ready, 1);
        } while (n < 0 && errno == EINTR);
    }
    close(notify[0]);
    session->child = child;
    session->control = control[1];
    if (n == 1 && ready) return 0;
    (void)xreal_display_session_stop(session);
    return -1;
}

int xreal_display_session_stop(struct xreal_display_session *session) {
    if (session->control < 0) return 0;
    close(session->control);
    session->control = -1;
    if (session->child <= 0) return 0;
    int status;
    pid_t waited;
    do {
        waited = waitpid(session->child, &status, 0);
    } while (waited < 0 && errno == EINTR);
    session->child = 0;
    return waited > 0 && WIFEXITED(status) && WEXITSTATUS(status) == 0 ? 0 : -1;
}
