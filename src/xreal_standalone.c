#include "xreal_display_session.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

enum { ALT_CODE = 431, TAP_COUNT = 5, TAP_GAP_MS = 650, MAX_TAP_MS = 450 };

static const char player_path[] = "/usr/bin/xreal_miniplay";
static volatile sig_atomic_t player_pid;
static volatile sig_atomic_t cancelled;

static void forward_signal(int sig) {
    cancelled = 1;
    if (player_pid > 0) kill(player_pid, sig);
}

static int64_t monotonic_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int alt_is_down(int fd) {
    uint8_t keys[KEY_MAX / 8 + 1] = {0};
    if (ioctl(fd, EVIOCGKEY(sizeof(keys)), keys) < 0) return -1;
    return !!(keys[ALT_CODE / 8] & (1u << (ALT_CODE % 8)));
}

/* Read only the key state. EVIOCGRAB still routes normal events to the player. */
static int watch_alt(int input, int *result) {
    int sample = alt_is_down(input);
    if (sample < 0) return -1;
    int stable = sample, taps = 0;
    int64_t changed_at = 0, pressed_at = -1, released_at = -1;
    while (!cancelled) {
        if (player_pid > 0) {
            int status;
            pid_t child = waitpid(player_pid, &status, WNOHANG);
            if (child > 0) {
                player_pid = 0;
                *result = WIFEXITED(status) ? WEXITSTATUS(status) : 1;
                printf("Player finished, status=%d. Still watching ALT.\n", *result);
                fflush(stdout);
            } else if (child < 0 && errno != EINTR) {
                player_pid = 0;
                *result = 1;
            }
        }

        int down = alt_is_down(input);
        if (down < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        int64_t now = monotonic_ms();
        if (down != sample) {
            sample = down;
            changed_at = now;
        }
        if (sample != stable && now - changed_at >= 15) {
            stable = sample;
            if (down) {
                if (released_at < 0 || now - released_at > TAP_GAP_MS) taps = 0;
                pressed_at = now;
            } else {
                if (pressed_at >= 0 && now - pressed_at <= MAX_TAP_MS) {
                    if (++taps == TAP_COUNT) return 1;
                } else {
                    taps = 0;
                }
                pressed_at = -1;
                released_at = now;
            }
        }
        usleep(12000);
    }
    return 0;
}

int main(int argc, char **argv) {
    const char *program = player_path;
    int watch_only = argc == 2 && strcmp(argv[1], "--watch-alt") == 0;
    if (argc > 1 && strcmp(argv[1], "--player") == 0) {
        if (argc < 4) {
            puts("Usage: xreal_standalone --player <path> <player arguments>");
            return 1;
        }
        program = argv[2];
        argv += 2;
        argc -= 2;
    }
    if (argc < 2) {
        puts("Usage: xreal_standalone [--player <path>] <player arguments> | --watch-alt");
        return 1;
    }
    signal(SIGINT, forward_signal);
    signal(SIGTERM, forward_signal);
    signal(SIGHUP, forward_signal);
    signal(SIGPIPE, SIG_IGN);

    int lock = open("/tmp/xreal-alt-watch.lock", O_CREAT | O_RDWR | O_CLOEXEC, 0600);
    if (lock < 0 || flock(lock, LOCK_EX | LOCK_NB) != 0) {
        puts("Cannot claim the ALT watcher");
        return 1;
    }
    int input = open("/dev/input/event0", O_RDONLY | O_CLOEXEC);
    if (input < 0 || alt_is_down(input) < 0) {
        puts("Cannot read the ALT button state");
        return 1;
    }
    struct xreal_display_session session = {.control = -1};
    if (!watch_only && xreal_display_session_start(&session) != 0) {
        puts("Cannot initialize standalone display controls");
        return 1;
    }
    int result = 0, handoff = !cancelled;
    if (handoff && !watch_only) {
        pid_t child = fork();
        if (child == 0) {
            close(session.control);
            argv[0] = (char *)program;
            execv(program, argv);
            puts("Cannot start the player");
            fflush(stdout);
            _exit(127);
        }
        if (child > 0) {
            player_pid = child;
            if (cancelled) kill(child, SIGTERM);
        } else {
            puts("Cannot fork the player");
            handoff = 0;
        }
    }

    int reboot = 0;
    if (handoff) {
        puts("Watching ALT: five quick taps restore external video");
        fflush(stdout);
        reboot = watch_alt(input, &result);
        if (reboot < 0) {
            puts("ALT watcher failed");
            result = 1;
        }
    } else if (!cancelled) {
        result = 1;
    }

    if (player_pid > 0) {
        kill(player_pid, SIGTERM);
        for (int attempt = 0; attempt < 20; ++attempt) {
            if (waitpid(player_pid, NULL, WNOHANG) > 0) break;
            usleep(50000);
        }
    }
    if (xreal_display_session_stop(&session) != 0) result = 1;
    if (reboot > 0) {
        puts("Five ALT taps: rebooting glasses to restore external video");
        fflush(stdout);
        execl("/bin/busybox", "busybox", "reboot", (char *)NULL);
        puts("Cannot reboot the glasses");
        result = 1;
    }
    close(input);
    close(lock);
    return result;
}
