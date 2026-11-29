#include "xreal_imu.h"

#include <dlfcn.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

/*
 * XREAL One Pro 3DoF IMU client via /lib/libimu.so in an isolated helper process.
 *
 * NRImuDataBsp 128-byte packet layout:
 *   +0x00 uint8_t  type  (2 = IMU)
 *   +0x05 uint64_t timestamp_ns
 *   +0x15 uint32_t flags (0x0b = accel+gyro+temp, 0x0f = +mag)
 *   +0x19 int32_t  gx, gy, gz (20-bit high-res signed << 4, +/-4000 dps at +/-2^23)
 *   +0x25 int32_t  ax, ay, az (20-bit high-res signed << 4, +/-32 g   at +/-2^23)
 */

#define GYRO_SCALE_DPS   (4000.0 / 8388608.0)
#define ACC_SCALE_G      (32.0   / 8388608.0)
#define PX_PER_DEG       36.0
#define FOLLOW_TAU_S     0.32
#define FOLLOW_GAIN      0.35
#define FOLLOW_MAX_DEG   7.0
#define FOLLOW_SMOOTH_S  0.10
#define PREDICT_S        0.02   /* упреждение, как error_delay в конфиге Pilot */
#define ANCHOR_MAX_DEG   60.0
#define ANCHOR_SMOOTH_S  0.015

struct imu_shm {
    volatile uint32_t seq;
    volatile int stop;
    volatile int ready;
    volatile int tracking;
    volatile int recenter;   /* 1 = пересчитать опорный вектор гравитации */
    volatile uint64_t packets;
    volatile double head_yaw;
    volatile double head_pitch;
    volatile int32_t dbg_raw[3];
    volatile double dbg_dps[3];
    volatile double dbg_acc[3];
    volatile double dbg_bias[3];
    volatile uint64_t dbg_ts;
    volatile int dbg_batch_len;
};

struct xreal_imu {
    struct imu_shm *shm;
    pid_t child;
    pthread_mutex_t lock;
    int mode;

    double anchor_yaw;
    double anchor_pitch;
    double smooth_dx;
    double smooth_dy;
    double filtered_dx;
    double filtered_dy;
    double filt_yaw, filt_pitch;   /* сглаженные углы от якоря, градусы */
    double prev_yaw, prev_pitch;
    int have_prev;
    int64_t last_render_us;
    int logged_first;
};

/* Child-process-only state */
static struct imu_shm *g_child_shm = NULL;
static uint64_t g_last_ts_ns = 0;
static double g_prev_g[3] = {0.0, 0.0, 0.0};
static int g_still_streak = 0;
static int g_bias_updates = 0;
static double g_bias[3] = {0.0, 0.0, 0.0};
static double g_head_yaw = 0.0;
static double g_acc_ref_deg = 0.0;
static int g_acc_ref_valid = 0;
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
    int32_t raw_ax = 0, raw_ay = 0, raw_az = 0;
    memcpy(&ts_ns,  p + 0x05, 8);
    memcpy(&flags,  p + 0x15, 4);
    memcpy(&raw_gx, p + 0x19, 4);
    memcpy(&raw_gy, p + 0x1d, 4);
    memcpy(&raw_gz, p + 0x21, 4);
    memcpy(&raw_ax, p + 0x25, 4);
    memcpy(&raw_ay, p + 0x29, 4);
    memcpy(&raw_az, p + 0x2d, 4);

    if ((flags & 0x0b) != 0x0b) return;
    if (ts_ns == g_last_ts_ns) return;

    double gx = (double)raw_gx * GYRO_SCALE_DPS;
    double gy = (double)raw_gy * GYRO_SCALE_DPS;
    double gz = (double)raw_gz * GYRO_SCALE_DPS;

    /* info_anglvel_matrix = [0,-1,0; 1,0,0; 0,0,1] */
    double rx = -gy;
    double ry =  gx;
    double rz =  gz;

    g_packets++;
    const double axf = -((double)raw_ay) * ACC_SCALE_G;
    const double ayf =  ((double)raw_ax) * ACC_SCALE_G;
    (void)ayf;
    const double azf =  ((double)raw_az) * ACC_SCALE_G;

    if (g_packets == 1 && g_child_shm) {
        double ax = (double)raw_ax * ACC_SCALE_G;
        double ay = (double)raw_ay * ACC_SCALE_G;
        double az = (double)raw_az * ACC_SCALE_G;
        g_child_shm->dbg_raw[0] = raw_gx;
        g_child_shm->dbg_raw[1] = raw_gy;
        g_child_shm->dbg_raw[2] = raw_gz;
        g_child_shm->dbg_dps[0] = rx;
        g_child_shm->dbg_dps[1] = ry;
        g_child_shm->dbg_dps[2] = rz;
        g_child_shm->dbg_acc[0] = -ay;
        g_child_shm->dbg_acc[1] =  ax;
        g_child_shm->dbg_acc[2] =  az;
        g_child_shm->dbg_ts = ts_ns;
    }

    double dt = 0.0;
    if (g_last_ts_ns > 0 && ts_ns > g_last_ts_ns) {
        dt = (double)(ts_ns - g_last_ts_ns) * 1e-9;
        if (dt > 0.05) dt = 0.0;
    }
    g_last_ts_ns = ts_ns;

    /* Strict stationary detection: only track gyro bias when truly still
     * (angular rate < 2.0 dps and sample-to-sample delta < 0.4 dps for >=40 samples). */
    double dg0 = dabs(rx - g_prev_g[0]);
    double dg1 = dabs(ry - g_prev_g[1]);
    double dg2 = dabs(rz - g_prev_g[2]);
    g_prev_g[0] = rx;
    g_prev_g[1] = ry;
    g_prev_g[2] = rz;

    if (dabs(rx) < 2.0 && dabs(ry) < 2.0 && dabs(rz) < 2.0 &&
        dg0 < 0.4 && dg1 < 0.4 && dg2 < 0.4) {
        g_still_streak++;
        if (g_still_streak >= 40) {
            double k = g_bias_updates < 100 ? 0.02 : 0.001;
            g_bias[0] = dclamp(g_bias[0] + (rx - g_bias[0]) * k, -2.5, 2.5);
            g_bias[1] = dclamp(g_bias[1] + (ry - g_bias[1]) * k, -2.5, 2.5);
            g_bias[2] = dclamp(g_bias[2] + (rz - g_bias[2]) * k, -2.5, 2.5);
            g_bias_updates++;
            if (g_child_shm) {
                g_child_shm->dbg_bias[0] = g_bias[0];
                g_child_shm->dbg_bias[1] = g_bias[1];
                g_child_shm->dbg_bias[2] = g_bias[2];
            }
        }
    } else {
        g_still_streak = 0;
    }

    /* Наклон по гравитации. Опорный вектор берём при первом пакете, поэтому
     * наклон корпуса IMU на плате на результат не влияет: важна только дельта. */
    if (__atomic_load_n(&g_child_shm->recenter, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&g_child_shm->recenter, 0, __ATOMIC_RELEASE);
        g_acc_ref_valid = 0;
        g_head_pitch = 0.0;
        g_head_yaw = 0.0;
        g_last_ts_ns = 0;
    }

    if (dt > 0.0) {
        const double acc_pitch_deg = atan2(axf, azf) * (180.0 / 3.14159265358979323846);
        if (!g_acc_ref_valid) {
            g_acc_ref_deg = acc_pitch_deg;
            g_acc_ref_valid = 1;
        }
        /* При движении акселерометр ловит ещё и линейное ускорение, поэтому
         * коррекцию даём только когда модуль близок к 1 g. */
        const double amag = sqrt(axf * axf + ayf * ayf + azf * azf);
        if (fabs(amag - 1.0) < 0.15) {
            const double alpha = 1.0 - exp(-dt / 0.35);
            const double drift = (acc_pitch_deg - g_acc_ref_deg) - g_head_pitch;
            g_head_pitch += drift * alpha;
        }
    }

    double cy = ry - g_bias[1];
    double cz = rz - g_bias[2];

    /* Micro-jitter deadzone */
    if (dabs(cy) < 0.18) cy = 0.0;
    if (dabs(cz) < 0.18) cz = 0.0;

    /* Measured gravity acc=(+0.52, 0.00, +0.81)g -> FLU frame (+X fwd, +Y left, +Z up):
     *   +cz = yaw left  (CCW from above)
     *   +cy = pitch down */
    if (dt > 0.0) {
        g_head_pitch += cy * dt;
        g_head_yaw   += cz * dt;
    }
}

static void on_imu_batch_child(const void *data, int len) {
    struct imu_shm *shm = g_child_shm;
    if (!shm || !data || len < 128 ||
        !__atomic_load_n(&shm->tracking, __ATOMIC_ACQUIRE)) return;

    if (shm->dbg_batch_len == 0) shm->dbg_batch_len = len;

    /* Отладка формата: дамп первых кадров BSP в файл (XREAL_IMU_DUMP=/path). */
    {
        static FILE *dump = NULL;
        static int dumped = 0;
        static int tried = 0;
        if (!tried) {
            tried = 1;
            const char *path = getenv("XREAL_IMU_DUMP");
            if (path) dump = fopen(path, "wb");
        }
        if (dump && dumped < 400) {
            const uint8_t *b = (const uint8_t *)data;
            size_t frame = 128;
            size_t off = (size_t)len >= 0x34 + 128 ? 0x34 : 0;
            size_t room = (size_t)len - off;
            while (dumped < 400 && room >= frame) {
                fwrite(b + off, 1, frame, dump);
                off += frame;
                room -= frame;
                dumped++;
            }
            if (dumped >= 400) { fflush(dump); fclose(dump); dump = NULL; }
        }
    }

    const uint8_t *buf = (const uint8_t *)data;
    if (len >= 0x34 + 128) {
        int count = (len - 0x34) / 128;
        if (count > 10) count = 10;
        for (int i = 0; i < count; i++) {
            process_one_bsp(buf + 0x34 + i * 128);
        }
    } else {
        process_one_bsp(buf);
    }

    uint32_t s = __atomic_load_n(&shm->seq, __ATOMIC_RELAXED);
    __atomic_store_n(&shm->seq, s + 1, __ATOMIC_RELEASE);
    shm->packets = g_packets;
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

    if (start() != 0) _exit(3);
    __atomic_store_n(&shm->ready, 1, __ATOMIC_RELEASE);

    int subscribed = 0;
    while (!__atomic_load_n(&shm->stop, __ATOMIC_ACQUIRE)) {
        int tracking = __atomic_load_n(&shm->tracking, __ATOMIC_ACQUIRE);
        if (tracking != subscribed) {
            void (*callback)(const void *, int) = tracking ? on_imu_batch_child : NULL;
            if (set_cb_eis) set_cb_eis(callback);
            if (set_cb) set_cb(callback);
            subscribed = tracking;
        }
        usleep(50000);
    }

    if (set_cb_eis) set_cb_eis(NULL);
    if (set_cb)     set_cb(NULL);
    stop();
    _exit(0);
}

static void read_shm_snapshot(struct xreal_imu *imu, uint64_t *packets,
                              double *yaw, double *pitch) {
    struct imu_shm *shm = imu->shm;
    for (int tries = 0; tries < 8; tries++) {
        uint32_t s0 = __atomic_load_n(&shm->seq, __ATOMIC_ACQUIRE);
        if (s0 & 1u) continue;
        uint64_t p = shm->packets;
        double y = shm->head_yaw;
        double pt = shm->head_pitch;
        uint32_t s1 = __atomic_load_n(&shm->seq, __ATOMIC_ACQUIRE);
        if (s0 == s1) {
            *packets = p;
            *yaw = y;
            *pitch = pt;
            return;
        }
    }
    *packets = shm->packets;
    *yaw = shm->head_yaw;
    *pitch = shm->head_pitch;
}

struct xreal_imu *xreal_imu_start(void) {
    struct imu_shm *shm = mmap(NULL, 4096, PROT_READ | PROT_WRITE,
                               MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (shm == MAP_FAILED) return NULL;
    memset(shm, 0, sizeof(*shm));

    pid_t parent = getpid();
    pid_t pid = fork();
    if (pid < 0) {
        munmap(shm, 4096);
        return NULL;
    }
    if (pid == 0) {
        if (prctl(PR_SET_PDEATHSIG, (long)SIGKILL, 0L, 0L, 0L) != 0 || getppid() != parent) _exit(1);
        run_imu_child(shm);
        _exit(0);
    }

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
    if (!imu || pthread_mutex_init(&imu->lock, NULL) != 0) {
        free(imu);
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
    if (imu->shm) {
        printf("[imu] final bias=(%.3f,%.3f,%.3f) dps\n",
               imu->shm->dbg_bias[0], imu->shm->dbg_bias[1], imu->shm->dbg_bias[2]);
        munmap(imu->shm, 4096);
    }
    pthread_mutex_destroy(&imu->lock);
    free(imu);
}

static void recenter_locked(struct xreal_imu *imu) {
    uint64_t pkts = 0;
    double yaw = 0.0, pitch = 0.0;
    read_shm_snapshot(imu, &pkts, &yaw, &pitch);
    imu->anchor_yaw = yaw;
    imu->anchor_pitch = pitch;
    imu->filtered_dx = imu->smooth_dx;
    imu->filtered_dy = imu->smooth_dy;
    imu->last_render_us = imu_now_us();
}

void xreal_imu_set_mode(struct xreal_imu *imu, int mode) {
    if (!imu) return;
    pthread_mutex_lock(&imu->lock);
    imu->mode = mode;
    if (mode == XREAL_DOF_OFF) {
        imu->smooth_dx = 0.0;
        imu->smooth_dy = 0.0;
    }
    recenter_locked(imu);
    __atomic_store_n(&imu->shm->recenter, 1, __ATOMIC_RELEASE);
    __atomic_store_n(&imu->shm->tracking, mode != XREAL_DOF_OFF, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&imu->lock);
}

void xreal_imu_recenter(struct xreal_imu *imu) {
    if (!imu) return;
    pthread_mutex_lock(&imu->lock);
    recenter_locked(imu);
    __atomic_store_n(&imu->shm->recenter, 1, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&imu->lock);
}

/* Keep small offsets linear and ease into the limit with a continuous slope. */
static double limit_follow(double angle) {
    double knee = FOLLOW_MAX_DEG / 2.0;
    double excess = dabs(angle) - knee;
    if (excess <= 0.0) return angle;
    double limited = FOLLOW_MAX_DEG - knee * (knee / (knee + excess));
    return angle < 0.0 ? -limited : limited;
}

void xreal_imu_get_offset(struct xreal_imu *imu, int *out_dx, int *out_dy) {
    if (!imu) {
        *out_dx = 0;
        *out_dy = 0;
        return;
    }
    pthread_mutex_lock(&imu->lock);
    int64_t now = imu_now_us();
    double dt = (double)(now - imu->last_render_us) * 1e-6;
    imu->last_render_us = now;

    uint64_t pkts = 0;
    double head_yaw = 0.0, head_pitch = 0.0;
    read_shm_snapshot(imu, &pkts, &head_yaw, &head_pitch);

    if (!imu->logged_first && pkts > 0) {
        imu->logged_first = 1;
        imu->anchor_yaw = head_yaw;
        imu->anchor_pitch = head_pitch;
        printf("[imu] first batch_len=%d ts=%llu dps=(%.2f,%.2f,%.2f) acc=(%.2f,%.2f,%.2f)g\n",
               imu->shm->dbg_batch_len, (unsigned long long)imu->shm->dbg_ts,
               imu->shm->dbg_dps[0], imu->shm->dbg_dps[1], imu->shm->dbg_dps[2],
               imu->shm->dbg_acc[0], imu->shm->dbg_acc[1], imu->shm->dbg_acc[2]);
        fflush(stdout);
    }

    if (imu->mode == XREAL_DOF_OFF || pkts == 0) {
        imu->smooth_dx = 0.0;
        imu->smooth_dy = 0.0;
        imu->filtered_dx = 0.0;
        imu->filtered_dy = 0.0;
        *out_dx = 0;
        *out_dy = 0;
        pthread_mutex_unlock(&imu->lock);
        return;
    }

    double dyaw = head_yaw - imu->anchor_yaw;
    double dpitch = head_pitch - imu->anchor_pitch;

    /* Упреждение: сглаживание добавляет задержку, поэтому цель берём с
     * небольшой добавкой по скорости поворота (Pilot делает то же через
     * dp.error_delay = 20 ms). */
    if (imu->have_prev && dt > 1e-4) {
        double vy = (head_yaw - imu->prev_yaw) / dt;
        double vp = (head_pitch - imu->prev_pitch) / dt;
        if (vy >  300.0) vy =  300.0;
        if (vy < -300.0) vy = -300.0;
        if (vp >  300.0) vp =  300.0;
        if (vp < -300.0) vp = -300.0;
        dyaw   += vy * PREDICT_S;
        dpitch += vp * PREDICT_S;
    }
    imu->prev_yaw = head_yaw;
    imu->prev_pitch = head_pitch;
    imu->have_prev = 1;
    double gain = 1.0;
    double smooth_tau = ANCHOR_SMOOTH_S;

    if (imu->mode == XREAL_DOF_FOLLOW) {
        /* Следуем за головой только пока она реально поворачивается: на месте
         * якорь заморожен, и картинка остаётся там, куда её увели. */
        static double prev_raw_yaw = 0.0, prev_raw_pitch = 0.0;
        static int have_raw = 0;
        double speed = 0.0;
        if (have_raw && dt > 1e-4) {
            double vy = (head_yaw - prev_raw_yaw) / dt;
            double vp = (head_pitch - prev_raw_pitch) / dt;
            speed = sqrt(vy * vy + vp * vp);
        }
        prev_raw_yaw = head_yaw;
        prev_raw_pitch = head_pitch;
        have_raw = 1;
        double decay = speed > 4.0 ? exp(-dt / FOLLOW_TAU_S) : 0.0;
        imu->anchor_yaw = head_yaw - dyaw * decay;
        imu->anchor_pitch = head_pitch - dpitch * decay;
        dyaw   = limit_follow(dyaw * decay);
        dpitch = limit_follow(dpitch * decay);
        gain = FOLLOW_GAIN;
        smooth_tau = FOLLOW_SMOOTH_S;
    } else {
        dyaw   = dclamp(dyaw, -ANCHOR_MAX_DEG, ANCHOR_MAX_DEG);
        dpitch = dclamp(dpitch, -ANCHOR_MAX_DEG, ANCHOR_MAX_DEG);
    }

    /* FLU frame: turning head left (+dyaw) shifts anchored image right (+dx);
     * nodding head down (+dpitch) shifts anchored image up (-dy). */
    double target_dx =  dyaw * PX_PER_DEG * gain;
    double target_dy = -dpitch * PX_PER_DEG * gain;

    /* Exact step of two cascaded low-pass stages for a held target. */
    double elapsed = dt / smooth_tau;
    double decay = exp(-elapsed);
    double cross = elapsed * decay;
    double error_x = imu->filtered_dx - target_dx;
    double error_y = imu->filtered_dy - target_dy;
    imu->smooth_dx = target_dx + (imu->smooth_dx - target_dx) * decay + error_x * cross;
    imu->smooth_dy = target_dy + (imu->smooth_dy - target_dy) * decay + error_y * cross;
    imu->filtered_dx = target_dx + error_x * decay;
    imu->filtered_dy = target_dy + error_y * decay;

    /* те же углы, но отдельным фильтром: по ним строится quad экрана */
    double decay_a = exp(-dt / smooth_tau);
    imu->filt_yaw   = dyaw   + (imu->filt_yaw   - dyaw)   * decay_a;
    imu->filt_pitch = dpitch + (imu->filt_pitch - dpitch) * decay_a;

    {
        static int64_t trace_ms = 0;
        if (now / 1000 - trace_ms >= 1000) {
            trace_ms = now / 1000;
            printf("[trace] yaw=%.1f pitch=%.1f filt=(%.1f,%.1f) dx=%.0f dy=%.0f pkts=%llu\n",
                   head_yaw, head_pitch, imu->filt_yaw, imu->filt_pitch,
                   imu->smooth_dx, imu->smooth_dy, (unsigned long long)pkts);
            fflush(stdout);
        }
    }

    *out_dx = (int)(imu->smooth_dx >= 0.0 ? imu->smooth_dx + 0.5 : imu->smooth_dx - 0.5);
    *out_dy = (int)(imu->smooth_dy >= 0.0 ? imu->smooth_dy + 0.5 : imu->smooth_dy - 0.5);
    pthread_mutex_unlock(&imu->lock);
}

void xreal_imu_get_angles(struct xreal_imu *imu, double *yaw_deg, double *pitch_deg) {
    if (!yaw_deg || !pitch_deg) return;
    if (!imu) {
        *yaw_deg = 0.0;
        *pitch_deg = 0.0;
        return;
    }
    pthread_mutex_lock(&imu->lock);
    *yaw_deg = imu->filt_yaw;
    *pitch_deg = imu->filt_pitch;
    pthread_mutex_unlock(&imu->lock);
}

void xreal_imu_get_stats(struct xreal_imu *imu, uint64_t *packets, float *yaw_deg, float *pitch_deg) {
    if (!imu) {
        if (packets) *packets = 0;
        if (yaw_deg) *yaw_deg = 0.0f;
        if (pitch_deg) *pitch_deg = 0.0f;
        return;
    }
    uint64_t pkts = 0;
    double yaw = 0.0, pitch = 0.0;
    read_shm_snapshot(imu, &pkts, &yaw, &pitch);
    if (packets) *packets = pkts;
    if (yaw_deg) *yaw_deg = (float)yaw;
    if (pitch_deg) *pitch_deg = (float)pitch;
}
