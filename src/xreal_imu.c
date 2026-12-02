#include "xreal_imu.h"

#include <dirent.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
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
#define PX_PER_DEG       41.2   /* 1101.5 px / tan(25 deg): 50 deg across the 1920x1080 diagonal */
#define ANCHOR_MAX_DEG   60.0

struct imu_shm {
    volatile uint32_t seq;
    volatile int stop;
    volatile int ready;
    volatile int tracking;
    volatile int recenter;   /* 1 = пересчитать опорный вектор гравитации */
    volatile uint64_t packets;
    volatile double head_yaw;
    volatile double head_pitch;
    volatile double yaw_rate, pitch_rate;   /* deg/s, low-passed at 1 kHz */
    volatile int64_t sample_us;             /* CLOCK_MONOTONIC when the angles were published */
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
    int keep_tracking;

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
static double g_bias[3] = {0.0, 0.0, 0.0};      /* dps, FLU body axes */
static int g_bias_valid = 0;
static double g_head_yaw = 0.0;                 /* deg, + = left */
static double g_head_pitch = 0.0;               /* deg, + = down */
static double g_yaw_rate = 0.0, g_pitch_rate = 0.0;
static uint64_t g_packets = 0;
/* Orientation world<-body (FLU world, Z up) and the filtered sensors. */
static double g_q[4] = {1.0, 0.0, 0.0, 0.0};
static int g_q_valid = 0;
static double g_gyro_lp[3], g_acc_lp[3];
static int g_lp_valid = 0;
static double g_ref_yaw = 0.0, g_ref_elev = 0.0;
static int g_ref_valid = 0;
/* Stationary window for gyro bias (Pilot AbsoluteStaticPeakPeakThreshold). */
#define STATIC_WINDOW 100
static double g_win_min[3], g_win_max[3], g_win_sum[3];
static int g_win_count = 0;

static int64_t imu_now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000LL;
}

static inline double dabs(double x) { return x < 0.0 ? -x : x; }

static inline double dclamp(double x, double lo, double hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

/*
 * Orientation filter with the constants of Pilot's 3DoF sensor fusion (libnr_perception
 * "SensorFusion", 1 kHz variant; see docs/pilot-3dof.md):
 *   - gyro and accelerometer low-pass at 50 Hz (Gyroscope/AccelerometerLowPassCutOffFrequencyHz);
 *   - no dead zone: every rate is integrated, in a quaternion, so yaw and pitch do not couple;
 *   - gyro bias is learned only in windows whose peak-to-peak rate is under 0.03 rad/s
 *     (AbsoluteStaticPeakPeakThreshold), slowly (InitialStateCovarianceGyroBias is tiny);
 *   - gravity corrects tilt only while |a| stays within 0.2 m/s^2 of 1 g (MaxAccelNormChange),
 *     weakly (EkfUpdateAccVariance_1/_2 >> gyro process noise), and not at all in fast motion.
 * Pilot runs an EKF; this is the same behaviour as a complementary filter.
 */
#define LPF_HZ             50.0
#define STATIC_PTP_DPS     (0.03 * 180.0 / 3.14159265358979323846)
#define GRAVITY_STILL_G    (0.2 / 9.81)
#define GRAVITY_MOVING_G   (0.5 / 9.81)
#define GRAVITY_TAU_STILL  1.0
#define GRAVITY_TAU_MOVING 4.0
#define BIAS_TAU_S         2.0

static void quat_normalize(double *q) {
    double n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (n <= 0.0) { q[0] = 1.0; q[1] = q[2] = q[3] = 0.0; return; }
    for (int i = 0; i < 4; i++) q[i] /= n;
}

/* v_world = R(q) * v_body */
static void quat_rotate(const double *q, const double *v, double *out) {
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    out[0] = (1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - w * z) * v[1] + 2 * (x * z + w * y) * v[2];
    out[1] = 2 * (x * y + w * z) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - w * x) * v[2];
    out[2] = 2 * (x * z - w * y) * v[0] + 2 * (y * z + w * x) * v[1] + (1 - 2 * (x * x + y * y)) * v[2];
}

/* Quaternion that turns the measured gravity direction (body) into world +Z. */
static void quat_from_gravity(const double *acc, double *q) {
    double n = sqrt(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    if (n < 1e-6) { q[0] = 1.0; q[1] = q[2] = q[3] = 0.0; return; }
    const double a[3] = {acc[0] / n, acc[1] / n, acc[2] / n};
    /* rotation a -> (0,0,1): axis a x z, angle acos(a.z) */
    double ax = a[1], ay = -a[0];
    double c = a[2];
    double half = sqrt((1.0 + c) * 0.5);
    if (half < 1e-6) { q[0] = 0.0; q[1] = 1.0; q[2] = q[3] = 0.0; return; }
    double k = 1.0 / (2.0 * half);
    q[0] = half; q[1] = ax * k; q[2] = ay * k; q[3] = 0.0;
    quat_normalize(q);
}

static void process_imu_sample(uint64_t ts_ns, int32_t raw_gx, int32_t raw_gy, int32_t raw_gz,
                               int32_t raw_ax, int32_t raw_ay, int32_t raw_az) {
    if (ts_ns == g_last_ts_ns) return;

    /* info_anglvel_matrix = [0,-1,0; 1,0,0; 0,0,1] -> FLU body (+X fwd, +Y left, +Z up). */
    const double gyro[3] = {
        -(double)raw_gy * GYRO_SCALE_DPS, (double)raw_gx * GYRO_SCALE_DPS, (double)raw_gz * GYRO_SCALE_DPS,
    };
    const double acc[3] = {
        -(double)raw_ay * ACC_SCALE_G, (double)raw_ax * ACC_SCALE_G, (double)raw_az * ACC_SCALE_G,
    };

    g_packets++;
    if (g_packets == 1 && g_child_shm) {
        g_child_shm->dbg_raw[0] = raw_gx;
        g_child_shm->dbg_raw[1] = raw_gy;
        g_child_shm->dbg_raw[2] = raw_gz;
        for (int i = 0; i < 3; i++) {
            g_child_shm->dbg_dps[i] = gyro[i];
            g_child_shm->dbg_acc[i] = acc[i];
        }
        g_child_shm->dbg_ts = ts_ns;
    }

    /* Recenter moves the player's anchor to the current angles; the angles themselves
     * must not jump, or the anchor taken a moment earlier would be stale. */
    if (__atomic_load_n(&g_child_shm->recenter, __ATOMIC_ACQUIRE))
        __atomic_store_n(&g_child_shm->recenter, 0, __ATOMIC_RELEASE);

    double dt = 0.0;
    if (g_last_ts_ns > 0 && ts_ns > g_last_ts_ns) {
        dt = (double)(ts_ns - g_last_ts_ns) * 1e-9;
        if (dt > 0.05) dt = 0.0;
    }
    g_last_ts_ns = ts_ns;

    if (!g_lp_valid) {
        for (int i = 0; i < 3; i++) { g_gyro_lp[i] = gyro[i]; g_acc_lp[i] = acc[i]; }
        g_lp_valid = 1;
    } else if (dt > 0.0) {
        const double k = 1.0 - exp(-2.0 * 3.14159265358979323846 * LPF_HZ * dt);
        for (int i = 0; i < 3; i++) {
            g_gyro_lp[i] += (gyro[i] - g_gyro_lp[i]) * k;
            g_acc_lp[i] += (acc[i] - g_acc_lp[i]) * k;
        }
    }

    /* Gyro bias from stationary windows. */
    if (g_win_count == 0) {
        for (int i = 0; i < 3; i++) g_win_min[i] = g_win_max[i] = g_win_sum[i] = 0.0;
    }
    for (int i = 0; i < 3; i++) {
        if (g_win_count == 0 || g_gyro_lp[i] < g_win_min[i]) g_win_min[i] = g_gyro_lp[i];
        if (g_win_count == 0 || g_gyro_lp[i] > g_win_max[i]) g_win_max[i] = g_gyro_lp[i];
        g_win_sum[i] += g_gyro_lp[i];
    }
    if (++g_win_count >= STATIC_WINDOW) {
        /* A steady turn also has a flat rate: the window mean must be near the bias too
         * (bias itself is clamped to +-5 dps; this unit reads ~2.9 dps at rest). */
        int still = 1;
        for (int i = 0; i < 3; i++) {
            double mean = g_win_sum[i] / STATIC_WINDOW;
            if (g_win_max[i] - g_win_min[i] > STATIC_PTP_DPS ||
                dabs(mean - (g_bias_valid ? g_bias[i] : 0.0)) > (g_bias_valid ? 1.0 : 5.0)) still = 0;
        }
        if (still) {
            const double window_s = dt > 0.0 ? dt * STATIC_WINDOW : 0.1;
            const double k = g_bias_valid ? 1.0 - exp(-window_s / BIAS_TAU_S) : 1.0;
            for (int i = 0; i < 3; i++) {
                double mean = g_win_sum[i] / STATIC_WINDOW;
                g_bias[i] = dclamp(g_bias[i] + (mean - g_bias[i]) * k, -5.0, 5.0);
            }
            g_bias_valid = 1;
            if (g_child_shm)
                for (int i = 0; i < 3; i++) g_child_shm->dbg_bias[i] = g_bias[i];
        }
        g_win_count = 0;
    }

    if (!g_q_valid) {
        quat_from_gravity(g_acc_lp, g_q);
        g_q_valid = 1;
    }

    if (dt > 0.0) {
        const double rad = 3.14159265358979323846 / 180.0;
        double w[3] = {
            (g_gyro_lp[0] - g_bias[0]) * rad, (g_gyro_lp[1] - g_bias[1]) * rad, (g_gyro_lp[2] - g_bias[2]) * rad,
        };

        /* Gravity correction: compare measured "up" (body) with the up predicted by q. */
        const double an = sqrt(g_acc_lp[0] * g_acc_lp[0] + g_acc_lp[1] * g_acc_lp[1] + g_acc_lp[2] * g_acc_lp[2]);
        const double norm_err = dabs(an - 1.0);
        double tau = norm_err < GRAVITY_STILL_G ? GRAVITY_TAU_STILL :
                     norm_err < GRAVITY_MOVING_G ? GRAVITY_TAU_MOVING : 0.0;
        if (tau > 0.0 && an > 1e-6) {
            const double qc[4] = {g_q[0], -g_q[1], -g_q[2], -g_q[3]};
            const double up_world[3] = {0.0, 0.0, 1.0};
            double up_pred[3];
            quat_rotate(qc, up_world, up_pred);           /* world up in body frame */
            const double m[3] = {g_acc_lp[0] / an, g_acc_lp[1] / an, g_acc_lp[2] / an};
            /* error = m x up_pred: the rotation that brings the prediction onto the measurement */
            const double e[3] = {
                m[1] * up_pred[2] - m[2] * up_pred[1],
                m[2] * up_pred[0] - m[0] * up_pred[2],
                m[0] * up_pred[1] - m[1] * up_pred[0],
            };
            const double kp = 1.0 / tau;
            for (int i = 0; i < 3; i++) w[i] += kp * e[i];
        }

        /* q <- q * exp(w dt / 2) */
        const double hx = 0.5 * w[0] * dt, hy = 0.5 * w[1] * dt, hz = 0.5 * w[2] * dt;
        const double q0 = g_q[0], q1 = g_q[1], q2 = g_q[2], q3 = g_q[3];
        g_q[0] = q0 - q1 * hx - q2 * hy - q3 * hz;
        g_q[1] = q1 + q0 * hx + q2 * hz - q3 * hy;
        g_q[2] = q2 + q0 * hy - q1 * hz + q3 * hx;
        g_q[3] = q3 + q0 * hz + q1 * hy - q2 * hx;
        quat_normalize(g_q);
    }

    /* Heading and elevation of the body forward axis. The IMU is mounted tilted, so
     * both are taken relative to the recenter pose: only changes matter. */
    const double fwd_body[3] = {1.0, 0.0, 0.0};
    double f[3];
    quat_rotate(g_q, fwd_body, f);
    const double deg = 180.0 / 3.14159265358979323846;
    const double yaw = atan2(f[1], f[0]) * deg;
    const double elev = atan2(f[2], sqrt(f[0] * f[0] + f[1] * f[1])) * deg; /* asin is not in the libm stubs */
    if (!g_ref_valid) {
        g_ref_yaw = yaw;
        g_ref_elev = elev;
        g_ref_valid = 1;
    }
    double dyaw = yaw - g_ref_yaw;
    while (dyaw > 180.0) dyaw -= 360.0;
    while (dyaw < -180.0) dyaw += 360.0;
    const double new_pitch = -(elev - g_ref_elev);
    if (dt > 0.0) {
        /* Rates for extrapolating to the display time: the angles reach the player in
         * batches of ~10 samples, so their age varies by 0-10 ms. */
        double ry = dyaw - g_head_yaw;
        if (ry > 180.0) ry -= 360.0;
        if (ry < -180.0) ry += 360.0;
        const double k = 1.0 - exp(-2.0 * 3.14159265358979323846 * 30.0 * dt);
        g_yaw_rate += (ry / dt - g_yaw_rate) * k;
        g_pitch_rate += ((new_pitch - g_head_pitch) / dt - g_pitch_rate) * k;
    }
    g_head_yaw = dyaw;
    g_head_pitch = new_pitch;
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
    process_imu_sample(ts_ns, raw_gx, raw_gy, raw_gz, raw_ax, raw_ay, raw_az);
}

static void publish_shm(struct imu_shm *shm) {
    uint32_t s = __atomic_load_n(&shm->seq, __ATOMIC_RELAXED);
    __atomic_store_n(&shm->seq, s + 1, __ATOMIC_RELEASE);
    shm->packets = g_packets;
    shm->head_yaw = g_head_yaw;
    shm->head_pitch = g_head_pitch;
    shm->yaw_rate = g_yaw_rate;
    shm->pitch_rate = g_pitch_rate;
    shm->sample_us = imu_now_us();
    __atomic_store_n(&shm->seq, s + 2, __ATOMIC_RELEASE);
}

/* Seed initial gyro bias from the glasses' online temperature calibration table
 * (/usrdata/online_calibration/gyro_bias_drift_normal.json, rad/s in sensor frame). */
static void load_online_gyro_bias(struct imu_shm *shm) {
    FILE *f = fopen("/usrdata/online_calibration/gyro_bias_drift_normal.json", "r");
    if (!f) return;
    char *buf = malloc(65536);
    if (!buf) { fclose(f); return; }
    size_t n = 0;
    while (n + 1 < 65536 && fgets(buf + n, (int)(65536 - n), f)) n += strlen(buf + n);
    fclose(f);
    buf[n] = '\0';

    double best_diff = 1e9, best_b[3] = {0.0, 0.0, 0.0};
    int found = 0;
    const char *p = buf;
    while ((p = strstr(p, "\"bias\":[")) != NULL) {
        p += 8;
        char *e1 = NULL, *e2 = NULL, *e3 = NULL;
        double b0 = strtod(p, &e1);
        if (!e1 || *e1 != ',') continue;
        double b1 = strtod(e1 + 1, &e2);
        if (!e2 || *e2 != ',') continue;
        double b2 = strtod(e2 + 1, &e3);
        const char *tp = strstr(e3 ? e3 : p, "\"temp\":");
        if (!tp) break;
        double temp = strtod(tp + 7, NULL);
        double diff = dabs(temp - 32.0);
        if (diff < best_diff) {
            best_diff = diff;
            best_b[0] = b0; best_b[1] = b1; best_b[2] = b2;
            found = 1;
        }
        p = tp + 7;
    }
    free(buf);
    if (found) {
        const double deg = 180.0 / 3.14159265358979323846;
        /* sensor -> FLU: (-by, bx, bz) */
        g_bias[0] = dclamp(-best_b[1] * deg, -5.0, 5.0);
        g_bias[1] = dclamp( best_b[0] * deg, -5.0, 5.0);
        g_bias[2] = dclamp( best_b[2] * deg, -5.0, 5.0);
        if (shm) {
            for (int i = 0; i < 3; i++) shm->dbg_bias[i] = g_bias[i];
        }
    }
}

/* Returns pilot pid if found; sets *stopped = 1 if pilot is in 'T' (SIGSTOP). */
static pid_t find_pilot_state(int *stopped) {
    *stopped = 0;
    DIR *d = opendir("/proc");
    if (!d) return 0;
    struct dirent *e;
    pid_t found = 0;
    while ((e = readdir(d)) != NULL) {
        if (e->d_name[0] < '1' || e->d_name[0] > '9') continue;
        char path[64], comm[32] = "";
        snprintf(path, sizeof(path), "/proc/%.20s/comm", e->d_name);
        FILE *f = fopen(path, "r");
        if (!f) continue;
        int match = fgets(comm, sizeof(comm), f) && strcmp(comm, "pilot\n") == 0;
        fclose(f);
        if (!match) continue;
        found = (pid_t)strtol(e->d_name, NULL, 10);
        snprintf(path, sizeof(path), "/proc/%.20s/stat", e->d_name);
        f = fopen(path, "r");
        if (f) {
            char statline[256] = "";
            if (fgets(statline, sizeof(statline), f)) {
                char *rp = strrchr(statline, ')');
                if (rp && rp[1] == ' ' && (rp[2] == 'T' || rp[2] == 't' || rp[2] == 'Z'))
                    *stopped = 1;
            }
            fclose(f);
        }
        break;
    }
    closedir(d);
    return found;
}

static void write_sysfs(const char *dir, const char *rel, const char *val) {
    char path[256];
    snprintf(path, sizeof(path), "%s/%s", dir, rel);
    int fd = open(path, O_WRONLY);
    if (fd < 0) return;
    ssize_t wr = write(fd, val, strlen(val));
    (void)wr;
    close(fd);
}

/* Direct ICM-45686 Linux IIO High-Res FIFO reader (800 Hz, 32-byte packets).
 * Used when pilot is stopped (SIGSTOP) or absent so 3DoF works without Binder. */
static int run_direct_iio(struct imu_shm *shm) {
    char dev_name[64] = "";
    DIR *d = opendir("/sys/bus/iio/devices");
    if (d) {
        struct dirent *e;
        while ((e = readdir(d)) != NULL) {
            if (!strncmp(e->d_name, "icm45600_", 9)) {
                snprintf(dev_name, sizeof(dev_name), "%s", e->d_name);
                break;
            }
        }
        closedir(d);
    }
    if (!dev_name[0]) return -1;

    char sys_dir[160], dev_path[128], en_path[200];
    snprintf(sys_dir, sizeof(sys_dir), "/sys/bus/iio/devices/%s", dev_name);
    snprintf(dev_path, sizeof(dev_path), "/dev/%s", dev_name);
    snprintf(en_path, sizeof(en_path), "%s/buffer/enable", sys_dir);

    int already_enabled = 0;
    {
        FILE *ef = fopen(en_path, "r");
        if (ef) {
            char line[16] = "";
            if (fgets(line, sizeof(line), ef) && line[0] == '1') already_enabled = 1;
            fclose(ef);
        }
    }
    if (!already_enabled) {
        write_sysfs(sys_dir, "in_accel_enable", "0");
        write_sysfs(sys_dir, "in_anglvel_enable", "0");
        write_sysfs(sys_dir, "scan_elements/in_accel_en", "1");
        write_sysfs(sys_dir, "buffer/length", "2048");
        write_sysfs(sys_dir, "buffer/enable", "1");
        write_sysfs(sys_dir, "misc_batchmode_timeout", "0");
        write_sysfs(sys_dir, "in_high_res_mode", "1");
        write_sysfs(sys_dir, "in_accel_scale", "4");
        write_sysfs(sys_dir, "in_accel_rate", "800");
        write_sysfs(sys_dir, "in_accel_enable", "1");
        write_sysfs(sys_dir, "in_anglvel_scale", "4");
        write_sysfs(sys_dir, "in_anglvel_rate", "800");
        write_sysfs(sys_dir, "in_anglvel_enable", "1");
    }

    int fd = open(dev_path, O_RDONLY | O_NONBLOCK);
    if (fd < 0) return -1;
    printf("[imu] direct IIO backend ready: %s (already_enabled=%d)\n", dev_path, already_enabled);
    fflush(stdout);
    __atomic_store_n(&shm->ready, 1, __ATOMIC_RELEASE);

    uint8_t buf[4096];
    size_t carry = 0;
    struct pollfd pfd = {.fd = fd, .events = POLLIN};
    while (!__atomic_load_n(&shm->stop, __ATOMIC_ACQUIRE)) {
        int r = poll(&pfd, 1, 20);
        if (r <= 0) continue;
        ssize_t n = read(fd, buf + carry, sizeof(buf) - carry);
        if (n <= 0) continue;
        size_t total = carry + (size_t)n;
        int tracking = __atomic_load_n(&shm->tracking, __ATOMIC_ACQUIRE);
        if (shm->dbg_batch_len == 0) shm->dbg_batch_len = (int)n;
        size_t off = 0;
        int got_sample = 0;
        while (off + 2 <= total) {
            uint16_t hdr = (uint16_t)buf[off] | ((uint16_t)buf[off + 1] << 8);
            size_t pkt_len = hdr == 3 ? 32 : (hdr == 1 || hdr == 2) ? 24 : (hdr == 0x11 || hdr == 0x12) ? 8 : 0;
            if (pkt_len == 0) { off++; continue; }
            if (off + pkt_len > total) break;
            if (hdr == 3 && tracking) {
                const uint8_t *p = buf + off;
                int32_t ax = ((int32_t)(int8_t)p[5]  << 16) | ((int32_t)p[6]  << 8) | (p[21] & 0xF0);
                int32_t ay = ((int32_t)(int8_t)p[7]  << 16) | ((int32_t)p[8]  << 8) | (p[22] & 0xF0);
                int32_t az = ((int32_t)(int8_t)p[9]  << 16) | ((int32_t)p[10] << 8) | (p[23] & 0xF0);
                int32_t gx = ((int32_t)(int8_t)p[11] << 16) | ((int32_t)p[12] << 8) | ((p[21] & 0x0F) << 4);
                int32_t gy = ((int32_t)(int8_t)p[13] << 16) | ((int32_t)p[14] << 8) | ((p[22] & 0x0F) << 4);
                int32_t gz = ((int32_t)(int8_t)p[15] << 16) | ((int32_t)p[16] << 8) | ((p[23] & 0x0F) << 4);
                uint64_t ts_ns = 0;
                memcpy(&ts_ns, p + 24, 8);
                process_imu_sample(ts_ns, gx, gy, gz, ax, ay, az);
                got_sample = 1;
            }
            off += pkt_len;
        }
        carry = total - off;
        if (carry > 0 && off > 0) memmove(buf, buf + off, carry);
        if (carry >= sizeof(buf)) carry = 0;
        if (got_sample) publish_shm(shm);
    }
    close(fd);
    return 0;
}

static void on_imu_batch_child(const void *data, int len) {
    struct imu_shm *shm = g_child_shm;
    if (!shm || !data || len < 128 ||
        !__atomic_load_n(&shm->tracking, __ATOMIC_ACQUIRE)) return;

    if (shm->dbg_batch_len == 0) shm->dbg_batch_len = len;

    /* Отладка формата: пишем каждый вызов колбэка с длиной, чтобы увидеть
     * все типы пакетов (а не только 128-байтные кадры BSP). */
    {
        static FILE *dump = NULL;
        static int dumped = 0;
        static int tried = 0;
        if (!tried) {
            tried = 1;
            const char *path = getenv("XREAL_IMU_DUMP");
            if (path) dump = fopen(path, "wb");
        }
        if (dump && dumped < 300) {
            uint8_t hdr[2] = { (uint8_t)(len & 0xff), (uint8_t)((len >> 8) & 0xff) };
            fwrite(hdr, 1, 2, dump);
            fwrite(data, 1, (size_t)len, dump);
            dumped++;
            if (dumped >= 300) { fflush(dump); fclose(dump); dump = NULL; }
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

    publish_shm(shm);
}

static void run_imu_child(struct imu_shm *shm) {
    g_child_shm = shm;
    signal(SIGINT, SIG_IGN);
    signal(SIGTERM, SIG_DFL);
    load_online_gyro_bias(shm);

    int pilot_stopped = 0;
    pid_t pilot_pid = find_pilot_state(&pilot_stopped);
    pid_t resumed_pilot = 0;
    if (pilot_pid <= 0 || pilot_stopped) {
        if (run_direct_iio(shm) == 0) _exit(0);
        /* Pilot holds /dev/icm45600_* open while SIGSTOPped (EBUSY). Temporarily
         * resume pilot so libimu.so receives live 1 kHz IMU, then re-stop on exit. */
        if (pilot_pid > 0 && pilot_stopped && kill(pilot_pid, SIGCONT) == 0) {
            resumed_pilot = pilot_pid;
            printf("[imu] resumed stopped pilot (pid %d) for live IMU\n", (int)pilot_pid);
            fflush(stdout);
            usleep(100000);
        }
    }

    void *lib = dlopen("/lib/libimu.so", RTLD_LAZY);
    if (!lib) {
        if (resumed_pilot > 0) kill(resumed_pilot, SIGSTOP);
        _exit(1);
    }

    int (*set_cb_eis)(void (*)(const void *, int)) = dlsym(lib, "NRImuSetCallback_EIS");
    int (*set_cb)(void (*)(const void *, int))     = dlsym(lib, "NRImuSetCallback");
    int (*start)(void) = dlsym(lib, "NRImuStart");
    int (*stop)(void)  = dlsym(lib, "NRImuStop");
    if ((!set_cb_eis && !set_cb) || !start || !stop) {
        if (resumed_pilot > 0) kill(resumed_pilot, SIGSTOP);
        _exit(2);
    }

    if (start() != 0) {
        if (resumed_pilot > 0) kill(resumed_pilot, SIGSTOP);
        _exit(3);
    }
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
    if (resumed_pilot > 0) kill(resumed_pilot, SIGSTOP);
    _exit(0);
}

static void read_shm_full(struct xreal_imu *imu, uint64_t *packets, double *yaw, double *pitch,
                          double *yaw_rate, double *pitch_rate, int64_t *sample_us) {
    struct imu_shm *shm = imu->shm;
    for (int tries = 0; tries < 8; tries++) {
        uint32_t s0 = __atomic_load_n(&shm->seq, __ATOMIC_ACQUIRE);
        if (s0 & 1u) continue;
        uint64_t p = shm->packets;
        double y = shm->head_yaw, pt = shm->head_pitch, yr = shm->yaw_rate, pr = shm->pitch_rate;
        int64_t t = shm->sample_us;
        uint32_t s1 = __atomic_load_n(&shm->seq, __ATOMIC_ACQUIRE);
        if (s0 == s1) {
            *packets = p; *yaw = y; *pitch = pt; *yaw_rate = yr; *pitch_rate = pr; *sample_us = t;
            return;
        }
    }
    *packets = shm->packets; *yaw = shm->head_yaw; *pitch = shm->head_pitch;
    *yaw_rate = shm->yaw_rate; *pitch_rate = shm->pitch_rate; *sample_us = shm->sample_us;
}

static void read_shm_snapshot(struct xreal_imu *imu, uint64_t *packets, double *yaw, double *pitch) {
    double yr, pr;
    int64_t t;
    read_shm_full(imu, packets, yaw, pitch, &yr, &pr, &t);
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
    __atomic_store_n(&imu->shm->tracking, imu->keep_tracking || mode != XREAL_DOF_OFF, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&imu->lock);
}

void xreal_imu_get_rates(struct xreal_imu *imu, double *yaw_rate, double *pitch_rate) {
    uint64_t packets;
    double yaw, pitch;
    int64_t sample_us;
    *yaw_rate = *pitch_rate = 0;
    if (imu) read_shm_full(imu, &packets, &yaw, &pitch, yaw_rate, pitch_rate, &sample_us);
}

void xreal_imu_keep_tracking(struct xreal_imu *imu, int on) {
    if (!imu) return;
    pthread_mutex_lock(&imu->lock);
    imu->keep_tracking = on;
    __atomic_store_n(&imu->shm->tracking, on || imu->mode != XREAL_DOF_OFF, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&imu->lock);
}

void xreal_imu_recenter(struct xreal_imu *imu) {
    if (!imu) return;
    pthread_mutex_lock(&imu->lock);
    recenter_locked(imu);
    __atomic_store_n(&imu->shm->recenter, 1, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&imu->lock);
}

/* Pilot: osd.follow_rotation_degree_threshold = 5 degrees. Inside it the screen stays
 * put in the world; beyond it the screen is pulled along so the offset settles back to
 * the threshold. No speed threshold: the old one switched following on and off on slow,
 * noisy turns, which showed as shaking. */
#define FOLLOW_THRESHOLD_DEG 5.0
#define FOLLOW_PULL_S        0.25
/* Display latency the pose is predicted over (scan-out of the next 60 Hz frame). */
#define POSE_LEAD_S          0.012

void xreal_imu_get_offset(struct xreal_imu *imu, int *out_dx, int *out_dy) {
    if (!imu) {
        *out_dx = 0;
        *out_dy = 0;
        return;
    }
    pthread_mutex_lock(&imu->lock);
    int64_t now = imu_now_us();
    double dt = (double)(now - imu->last_render_us) * 1e-6;
    if (dt < 0.0 || dt > 0.25) dt = 0.0;
    imu->last_render_us = now;

    uint64_t pkts = 0;
    double head_yaw = 0.0, head_pitch = 0.0, yaw_rate = 0.0, pitch_rate = 0.0;
    int64_t sample_us = 0;
    read_shm_full(imu, &pkts, &head_yaw, &head_pitch, &yaw_rate, &pitch_rate, &sample_us);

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
        imu->smooth_dx = imu->smooth_dy = 0.0;
        *out_dx = 0;
        *out_dy = 0;
        pthread_mutex_unlock(&imu->lock);
        return;
    }

    /* Angles as of the display time, not as of the last batch. */
    double lead = sample_us > 0 ? (double)(now - sample_us) * 1e-6 : 0.0;
    if (lead < 0.0) lead = 0.0;
    if (lead > 0.05) lead = 0.05;
    lead += POSE_LEAD_S;
    const double yaw_now = head_yaw + yaw_rate * lead;
    const double pitch_now = head_pitch + pitch_rate * lead;

    double dyaw = yaw_now - imu->anchor_yaw;
    double dpitch = pitch_now - imu->anchor_pitch;
    while (dyaw > 180.0) dyaw -= 360.0;
    while (dyaw < -180.0) dyaw += 360.0;

    if (imu->mode == XREAL_DOF_FOLLOW) {
        const double mag = sqrt(dyaw * dyaw + dpitch * dpitch);
        if (mag > FOLLOW_THRESHOLD_DEG && dt > 0.0) {
            const double excess = mag - FOLLOW_THRESHOLD_DEG;
            const double pull = excess * (1.0 - exp(-dt / FOLLOW_PULL_S));
            imu->anchor_yaw += dyaw / mag * pull;
            imu->anchor_pitch += dpitch / mag * pull;
            dyaw = yaw_now - imu->anchor_yaw;
            dpitch = pitch_now - imu->anchor_pitch;
        }
    } else {
        dyaw = dclamp(dyaw, -ANCHOR_MAX_DEG, ANCHOR_MAX_DEG);
        dpitch = dclamp(dpitch, -ANCHOR_MAX_DEG, ANCHOR_MAX_DEG);
    }

    /* FLU frame: turning head left (+dyaw) shifts the world-fixed image right (+dx);
     * nodding head down (+dpitch) shifts it up (-dy). */
    imu->smooth_dx = dyaw * PX_PER_DEG;
    imu->smooth_dy = -dpitch * PX_PER_DEG;
    imu->filt_yaw = dyaw;
    imu->filt_pitch = dpitch;

    {
        static int64_t trace_ms = 0;
        if (now / 1000 - trace_ms >= 1000) {
            trace_ms = now / 1000;
            printf("[trace] yaw=%.1f pitch=%.1f rate=(%.1f,%.1f) age=%.1fms dx=%.0f dy=%.0f bias=(%.2f,%.2f,%.2f) pkts=%llu\n",
                   head_yaw, head_pitch, yaw_rate, pitch_rate, (lead - POSE_LEAD_S) * 1000.0,
                   imu->smooth_dx, imu->smooth_dy, imu->shm->dbg_bias[0], imu->shm->dbg_bias[1],
                   imu->shm->dbg_bias[2], (unsigned long long)pkts);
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
