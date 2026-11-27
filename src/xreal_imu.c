#include "xreal_imu.h"

#include <dlfcn.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

/*
 * XREAL One Pro 3DoF IMU client via /lib/libimu.so in an isolated helper process.
 *
 * Why a dedicated fork()ed helper process:
 *   libimu.so's client mode uses SIGALRM (setitimer) to poll pilot's SensorService
 *   over /dev/binder and delivers 1332-byte batches (0x34-byte header + 10x128-byte
 *   NRImuDataBsp packets) to NRImuSetCallback_EIS. Running libimu.so in a tiny
 *   child process keeps SIGALRM and Binder completely isolated from libdisplayservice
 *   and FFmpeg in the main player process, communicating via a lock-free shared-memory
 *   seqlock (<5 ns read latency, zero deadlocks).
 */

#define GYRO_SCALE_DPS (4000.0 / 8388608.0)
#define PX_PER_DEG     38.4f
#define FOLLOW_TAU_S   0.22f
#define FOLLOW_MAX_DEG 14.0f
#define ANCHOR_MAX_DEG 75.0f

struct imu_shm {
    volatile uint32_t seq;       /* even = consistent, odd = writer active */
    volatile int stop;
    volatile int ready;
    volatile uint64_t packets;
    volatile int cal_done;
    volatile double head_yaw;
    volatile double head_pitch;
    volatile int32_t dbg_raw[3];
    volatile double dbg_dps[3];
    volatile double dbg_bias[3];
    volatile uint64_t dbg_ts;
    volatile int dbg_batch_len;
};

struct xreal_imu {
    struct imu_shm *shm;
    pid_t child;
    int mode;

    double anchor_yaw;
    double anchor_pitch;
    double smooth_dx;
    double smooth_dy;
    int64_t last_render_us;

    int logged_first;
    int logged_cal;
};

/* Child-process-only state (touched only inside SIGALRM handler of helper process) */
static struct imu_shm *g_child_shm = NULL;
static uint64_t g_last_ts_ns = 0;
static int g_cal_count = 0;
static double g_cal_sum[3] = {0.0, 0.0, 0.0};
static double g_bias[3] = {0.0, 0.0, 0.0};
static int g_cal_done = 0;
static double g_head_yaw = 0.0;
static double g_head_pitch = 0.0;
static uint64_t g_packets = 0;

static int64_t imu_now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000LL;
}

static inline double dabs(double x) { return x < 0.0 ? -x : x; }

static inline double dclamp(double x, double lo, double hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static void process_one_bsp(const uint8_t *p) {
    if (p[0] != 2) return;

    uint32_t flags = 0;
    uint64_t ts_ns = 0;
    int32_t raw_gx = 0, raw_gy = 0, raw_gz = 0;
    memcpy(&ts_ns,  p + 0x05, 8);
    memcpy(&flags,  p + 0x15, 4);
    memcpy(&raw_gx, p + 0x19, 4);
    memcpy(&raw_gy, p + 0x1d, 4);
    memcpy(&raw_gz, p + 0x21, 4);

    if ((flags & 0x0b) != 0x0b) return;
    if (ts_ns == g_last_ts_ns) return; /* deduplicate repeated batch frames */

    double gx = (double)raw_gx * GYRO_SCALE_DPS;
    double gy = (double)raw_gy * GYRO_SCALE_DPS;
    double gz = (double)raw_gz * GYRO_SCALE_DPS;

    /* info_anglvel_matrix = [0,-1,0; 1,0,0; 0,0,1] */
    double rx = -gy;
    double ry =  gx;
    double rz =  gz;

    g_packets++;
    if (g_packets == 1 && g_child_shm) {
        g_child_shm->dbg_raw[0] = raw_gx;
        g_child_shm->dbg_raw[1] = raw_gy;
        g_child_shm->dbg_raw[2] = raw_gz;
        g_child_shm->dbg_dps[0] = rx;
        g_child_shm->dbg_dps[1] = ry;
        g_child_shm->dbg_dps[2] = rz;
        g_child_shm->dbg_ts = ts_ns;
    }

    double dt = 0.0;
    if (g_last_ts_ns > 0 && ts_ns > g_last_ts_ns) {
        dt = (double)(ts_ns - g_last_ts_ns) * 1e-9;
        if (dt > 0.05) dt = 0.0;
    }
    g_last_ts_ns = ts_ns;

    if (!g_cal_done) {
        if (dabs(rx) < 12.0 && dabs(ry) < 12.0 && dabs(rz) < 12.0) {
            g_cal_sum[0] += rx;
            g_cal_sum[1] += ry;
            g_cal_sum[2] += rz;
            g_cal_count++;
            if (g_cal_count >= 200) {
                g_bias[0] = g_cal_sum[0] / g_cal_count;
                g_bias[1] = g_cal_sum[1] / g_cal_count;
                g_bias[2] = g_cal_sum[2] / g_cal_count;
                g_cal_done = 1;
                if (g_child_shm) {
                    g_child_shm->dbg_bias[0] = g_bias[0];
                    g_child_shm->dbg_bias[1] = g_bias[1];
                    g_child_shm->dbg_bias[2] = g_bias[2];
                }
            }
        }
        return;
    }

    double cx = rx - g_bias[0];
    double cy = ry - g_bias[1];
    double cz = rz - g_bias[2];

    if (dabs(cx) < 1.2 && dabs(cy) < 1.2 && dabs(cz) < 1.2) {
        const double k = 0.0005;
        g_bias[0] += cx * k;
        g_bias[1] += cy * k;
        g_bias[2] += cz * k;
    }

    if (dabs(cx) < 0.12) cx = 0.0;
    if (dabs(cy) < 0.12) cy = 0.0;

    if (dt > 0.0) {
        g_head_pitch += cx * dt;
        g_head_yaw   += cy * dt;
    }
}

static void on_imu_batch_child(const void *data, int len) {
    struct imu_shm *shm = g_child_shm;
    if (!shm || !data || len < 128) return;

    if (shm->dbg_batch_len == 0) shm->dbg_batch_len = len;

    const uint8_t *buf = (const uint8_t *)data;
    if (len >= 0x34 + 128) {
        /* 1332-byte EIS batch: 0x34 header + up to 10 x 128-byte NRImuDataBsp */
        int count = (len - 0x34) / 128;
        if (count > 10) count = 10;
        for (int i = 0; i < count; i++) {
            process_one_bsp(buf + 0x34 + i * 128);
        }
    } else {
        /* Single 128-byte NRImuDataBsp */
        process_one_bsp(buf);
    }

    uint32_t s = __atomic_load_n(&shm->seq, __ATOMIC_RELAXED);
    __atomic_store_n(&shm->seq, s + 1, __ATOMIC_RELEASE);
    shm->packets = g_packets;
    shm->cal_done = g_cal_done;
    shm->head_yaw = g_head_yaw;
    shm->head_pitch = g_head_pitch;
    __atomic_store_n(&shm->seq, s + 2, __ATOMIC_RELEASE);
}

static void run_imu_child(struct imu_shm *shm) {
    g_child_shm = shm;
    signal(SIGINT, SIG_IGN);
    signal(SIGTERM, SIG_DFL);

    void *lib = dlopen("/lib/libimu.so", RTLD_LAZY);
    if (!lib) _exit(1);

    int (*set_cb_eis)(void (*)(const void *, int)) = dlsym(lib, "NRImuSetCallback_EIS");
    int (*set_cb)(void (*)(const void *, int))     = dlsym(lib, "NRImuSetCallback");
    int (*start)(void) = dlsym(lib, "NRImuStart");
    int (*stop)(void)  = dlsym(lib, "NRImuStop");
    if ((!set_cb_eis && !set_cb) || !start || !stop) _exit(2);

    if (set_cb_eis) set_cb_eis(on_imu_batch_child);
    if (set_cb)     set_cb(on_imu_batch_child);

    if (start() != 0) _exit(3);
    __atomic_store_n(&shm->ready, 1, __ATOMIC_RELEASE);

    while (!__atomic_load_n(&shm->stop, __ATOMIC_ACQUIRE)) {
        usleep(50000);
    }

    if (set_cb_eis) set_cb_eis(NULL);
    if (set_cb)     set_cb(NULL);
    stop();
    _exit(0);
}

static void read_shm_snapshot(struct xreal_imu *imu, uint64_t *packets, int *cal_done,
                              double *yaw, double *pitch) {
    struct imu_shm *shm = imu->shm;
    for (int tries = 0; tries < 8; tries++) {
        uint32_t s0 = __atomic_load_n(&shm->seq, __ATOMIC_ACQUIRE);
        if (s0 & 1u) continue;
        uint64_t p = shm->packets;
        int c = shm->cal_done;
        double y = shm->head_yaw;
        double pt = shm->head_pitch;
        uint32_t s1 = __atomic_load_n(&shm->seq, __ATOMIC_ACQUIRE);
        if (s0 == s1) {
            *packets = p;
            *cal_done = c;
            *yaw = y;
            *pitch = pt;
            return;
        }
    }
    *packets = shm->packets;
    *cal_done = shm->cal_done;
    *yaw = shm->head_yaw;
    *pitch = shm->head_pitch;
}

struct xreal_imu *xreal_imu_start(void) {
    struct imu_shm *shm = mmap(NULL, 4096, PROT_READ | PROT_WRITE,
                               MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (shm == MAP_FAILED) return NULL;
    memset(shm, 0, sizeof(*shm));

    pid_t pid = fork();
    if (pid < 0) {
        munmap(shm, 4096);
        return NULL;
    }
    if (pid == 0) {
        run_imu_child(shm);
        _exit(0);
    }

    /* Wait up to 500ms for child to connect to SensorService */
    for (int i = 0; i < 50; i++) {
        if (__atomic_load_n(&shm->ready, __ATOMIC_ACQUIRE)) break;
        int st = 0;
        if (waitpid(pid, &st, WNOHANG) == pid) {
            munmap(shm, 4096);
            puts("[imu] Helper exited during startup");
            fflush(stdout);
            return NULL;
        }
        usleep(10000);
    }

    struct xreal_imu *imu = calloc(1, sizeof(*imu));
    if (!imu) {
        kill(pid, SIGKILL);
        waitpid(pid, NULL, 0);
        munmap(shm, 4096);
        return NULL;
    }
    imu->shm = shm;
    imu->child = pid;
    imu->last_render_us = imu_now_us();
    printf("[imu] 3DoF IMU helper started (pid %d)\n", (int)pid);
    fflush(stdout);
    return imu;
}

void xreal_imu_stop(struct xreal_imu *imu) {
    if (!imu) return;
    if (imu->child > 0) {
        __atomic_store_n(&imu->shm->stop, 1, __ATOMIC_RELEASE);
        int exited = 0;
        for (int i = 0; i < 15; i++) {
            int st = 0;
            if (waitpid(imu->child, &st, WNOHANG) == imu->child) {
                exited = 1;
                break;
            }
            usleep(10000);
        }
        if (!exited) {
            kill(imu->child, SIGKILL);
            waitpid(imu->child, NULL, 0);
        }
    }
    if (imu->shm) munmap(imu->shm, 4096);
    free(imu);
}

void xreal_imu_set_mode(struct xreal_imu *imu, int mode) {
    if (!imu) return;
    uint64_t pkts = 0;
    int cal = 0;
    double yaw = 0.0, pitch = 0.0;
    read_shm_snapshot(imu, &pkts, &cal, &yaw, &pitch);
    imu->mode = mode;
    imu->anchor_yaw = yaw;
    imu->anchor_pitch = pitch;
    if (mode == XREAL_DOF_OFF) {
        imu->smooth_dx = 0.0;
        imu->smooth_dy = 0.0;
    }
}

void xreal_imu_recenter(struct xreal_imu *imu) {
    if (!imu) return;
    uint64_t pkts = 0;
    int cal = 0;
    double yaw = 0.0, pitch = 0.0;
    read_shm_snapshot(imu, &pkts, &cal, &yaw, &pitch);
    imu->anchor_yaw = yaw;
    imu->anchor_pitch = pitch;
}

void xreal_imu_get_offset(struct xreal_imu *imu, int *out_dx, int *out_dy) {
    if (!imu) {
        *out_dx = 0;
        *out_dy = 0;
        return;
    }
    int64_t now = imu_now_us();
    double dt = (double)(now - imu->last_render_us) * 1e-6;
    imu->last_render_us = now;
    if (dt < 0.0 || dt > 0.1) dt = 0.0167;

    uint64_t pkts = 0;
    int cal = 0;
    double head_yaw = 0.0, head_pitch = 0.0;
    read_shm_snapshot(imu, &pkts, &cal, &head_yaw, &head_pitch);

    if (!imu->logged_first && pkts > 0) {
        imu->logged_first = 1;
        printf("[imu] first batch_len=%d ts=%llu raw=(%d,%d,%d) dps=(%.2f,%.2f,%.2f)\n",
               imu->shm->dbg_batch_len, (unsigned long long)imu->shm->dbg_ts,
               imu->shm->dbg_raw[0], imu->shm->dbg_raw[1], imu->shm->dbg_raw[2],
               imu->shm->dbg_dps[0], imu->shm->dbg_dps[1], imu->shm->dbg_dps[2]);
        fflush(stdout);
    }
    if (!imu->logged_cal && cal) {
        imu->logged_cal = 1;
        imu->anchor_yaw = head_yaw;
        imu->anchor_pitch = head_pitch;
        printf("[imu] bias calibrated: (%.3f, %.3f, %.3f) dps\n",
               imu->shm->dbg_bias[0], imu->shm->dbg_bias[1], imu->shm->dbg_bias[2]);
        fflush(stdout);
    }

    if (imu->mode == XREAL_DOF_OFF || !cal) {
        imu->smooth_dx = 0.0;
        imu->smooth_dy = 0.0;
        *out_dx = 0;
        *out_dy = 0;
        return;
    }

    double dyaw = head_yaw - imu->anchor_yaw;
    double dpitch = head_pitch - imu->anchor_pitch;

    if (imu->mode == XREAL_DOF_FOLLOW) {
        double alpha = dt / (FOLLOW_TAU_S + dt);
        imu->anchor_yaw   += dyaw * alpha;
        imu->anchor_pitch += dpitch * alpha;
        dyaw   = dclamp(head_yaw - imu->anchor_yaw, -FOLLOW_MAX_DEG, FOLLOW_MAX_DEG);
        dpitch = dclamp(head_pitch - imu->anchor_pitch, -FOLLOW_MAX_DEG, FOLLOW_MAX_DEG);
    } else {
        dyaw   = dclamp(dyaw, -ANCHOR_MAX_DEG, ANCHOR_MAX_DEG);
        dpitch = dclamp(dpitch, -ANCHOR_MAX_DEG, ANCHOR_MAX_DEG);
    }

    double target_dx = -dyaw * (double)PX_PER_DEG;
    double target_dy =  dpitch * (double)PX_PER_DEG;

    double s_alpha = dt / (0.018 + dt);
    imu->smooth_dx += (target_dx - imu->smooth_dx) * s_alpha;
    imu->smooth_dy += (target_dy - imu->smooth_dy) * s_alpha;

    *out_dx = (int)(imu->smooth_dx >= 0.0 ? imu->smooth_dx + 0.5 : imu->smooth_dx - 0.5);
    *out_dy = (int)(imu->smooth_dy >= 0.0 ? imu->smooth_dy + 0.5 : imu->smooth_dy - 0.5);
}

void xreal_imu_get_stats(struct xreal_imu *imu, uint64_t *packets, float *yaw_deg, float *pitch_deg) {
    if (!imu) {
        if (packets) *packets = 0;
        if (yaw_deg) *yaw_deg = 0.0f;
        if (pitch_deg) *pitch_deg = 0.0f;
        return;
    }
    uint64_t pkts = 0;
    int cal = 0;
    double yaw = 0.0, pitch = 0.0;
    read_shm_snapshot(imu, &pkts, &cal, &yaw, &pitch);
    if (packets) *packets = pkts;
    if (yaw_deg) *yaw_deg = (float)yaw;
    if (pitch_deg) *pitch_deg = (float)pitch;
}
