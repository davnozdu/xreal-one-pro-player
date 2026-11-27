#include "xreal_imu.h"

#include <dlfcn.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/*
 * XREAL One Pro IMU client via /lib/libimu.so (Binder client to pilot's SensorService).
 *
 * NRImuDataBsp 128-byte packet layout (decoded from /lib/libimu.so):
 *   +0x00 uint8_t  type  (2 = IMU packet)
 *   +0x01 uint32_t seq
 *   +0x05 uint64_t timestamp_ns
 *   +0x0d uint64_t hw_ts
 *   +0x15 uint32_t flags (0x0b = accel+gyro+temp, 0x0f = +mag)
 *   +0x19 int32_t  gx    (20-bit high-res signed << 4, full-scale +/-4000 dps at +/-2^23)
 *   +0x1d int32_t  gy
 *   +0x21 int32_t  gz
 *
 * /sys/bus/iio/devices/icm45600_1_0/info_anglvel_matrix = 0,-1,0, 1,0,0, 0,0,1
 * XREAL One Pro FOV ~50 deg horizontal -> ~38.4 px/deg at 1920px width.
 */

#define GYRO_SCALE_DPS (4000.0 / 8388608.0)
#define PX_PER_DEG     38.4f
#define FOLLOW_TAU_S   0.22f   /* Smooth Follow lag time constant (seconds) */
#define FOLLOW_MAX_DEG 14.0f   /* Max Smooth Follow lag angle */
#define ANCHOR_MAX_DEG 75.0f   /* Max Anchor excursion before soft clamp */

struct xreal_imu {
    void *lib;
    int (*set_cb)(void (*cb)(const void *, int));
    int (*start)(void);
    int (*stop)(void);

    pthread_mutex_t lock;
    int running;
    int mode;

    uint64_t packets;
    uint64_t last_ts_ns;

    /* Auto bias calibration (in deg/s) */
    int cal_count;
    double cal_sum[3];
    double bias[3];
    int cal_done;

    /* Integrated head angles in degrees */
    double head_yaw;
    double head_pitch;

    /* Virtual screen anchor angles in degrees */
    double anchor_yaw;
    double anchor_pitch;

    /* Smoothed rendered offset in pixels */
    double smooth_dx;
    double smooth_dy;
    int64_t last_render_us;

    int logged_samples;
};

static struct xreal_imu *g_imu_instance = NULL;

static int64_t imu_now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000LL;
}

static inline double dabs(double x) { return x < 0.0 ? -x : x; }

static inline double dclamp(double x, double lo, double hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static void on_imu_packet(const void *data, int len) {
    struct xreal_imu *imu = g_imu_instance;
    if (!imu || !data || len < 0x30) return;

    const uint8_t *p = (const uint8_t *)data;
    if (p[0] != 2) return;

    uint32_t flags = 0;
    uint64_t ts_ns = 0;
    int32_t raw_gx = 0, raw_gy = 0, raw_gz = 0;
    memcpy(&ts_ns,  p + 0x05, 8);
    memcpy(&flags,  p + 0x15, 4);
    memcpy(&raw_gx, p + 0x19, 4);
    memcpy(&raw_gy, p + 0x1d, 4);
    memcpy(&raw_gz, p + 0x21, 4);

    /* Only process IMU packets that contain gyro data (flags 0x0b or 0x0f). */
    if ((flags & 0x0b) != 0x0b) return;

    double gx = (double)raw_gx * GYRO_SCALE_DPS;
    double gy = (double)raw_gy * GYRO_SCALE_DPS;
    double gz = (double)raw_gz * GYRO_SCALE_DPS;

    /* Apply info_anglvel_matrix = [0,-1,0; 1,0,0; 0,0,1] -> sensor frame:
     *   mx = -gy, my = gx, mz = gz
     * On XREAL One Pro glasses:
     *   mx = pitch (nodding up/down)
     *   my = yaw   (turning head left/right)
     *   mz = roll  (tilting head)
     * We will log the first 3 packets for axis verification. */
    double rx = -gy;
    double ry =  gx;
    double rz =  gz;

    pthread_mutex_lock(&imu->lock);
    imu->packets++;

    if (imu->logged_samples < 3 && (imu->packets == 1 || imu->packets == 100 || imu->packets == 200)) {
        printf("[imu] pkt=%llu ts=%llu raw=(%d,%d,%d) dps=(%.2f,%.2f,%.2f)\n",
               (unsigned long long)imu->packets, (unsigned long long)ts_ns,
               raw_gx, raw_gy, raw_gz, rx, ry, rz);
        fflush(stdout);
        imu->logged_samples++;
    }

    double dt = 0.0;
    if (imu->last_ts_ns > 0 && ts_ns > imu->last_ts_ns) {
        dt = (double)(ts_ns - imu->last_ts_ns) * 1e-9;
        if (dt > 0.05) dt = 0.0;
    }
    imu->last_ts_ns = ts_ns;

    /* Initial gyro zero-bias calibration (first ~240 samples = ~0.3s at 800 Hz). */
    if (!imu->cal_done) {
        if (dabs(rx) < 12.0 && dabs(ry) < 12.0 && dabs(rz) < 12.0) {
            imu->cal_sum[0] += rx;
            imu->cal_sum[1] += ry;
            imu->cal_sum[2] += rz;
            imu->cal_count++;
            if (imu->cal_count >= 240) {
                imu->bias[0] = imu->cal_sum[0] / imu->cal_count;
                imu->bias[1] = imu->cal_sum[1] / imu->cal_count;
                imu->bias[2] = imu->cal_sum[2] / imu->cal_count;
                imu->cal_done = 1;
                printf("[imu] bias calibrated: (%.3f, %.3f, %.3f) dps\n",
                       imu->bias[0], imu->bias[1], imu->bias[2]);
                fflush(stdout);
            }
        }
        pthread_mutex_unlock(&imu->lock);
        return;
    }

    double cx = rx - imu->bias[0];
    double cy = ry - imu->bias[1];
    double cz = rz - imu->bias[2];

    /* Slow adaptive bias tracking when stationary to prevent long-term drift. */
    if (dabs(cx) < 1.2 && dabs(cy) < 1.2 && dabs(cz) < 1.2) {
        const double k = 0.0005;
        imu->bias[0] += cx * k;
        imu->bias[1] += cy * k;
        imu->bias[2] += cz * k;
    }

    /* Deadzone for micro-noise suppression */
    if (dabs(cx) < 0.12) cx = 0.0;
    if (dabs(cy) < 0.12) cy = 0.0;

    if (dt > 0.0) {
        /* Pitch (nod up/down) and Yaw (turn left/right) */
        imu->head_pitch += cx * dt;
        imu->head_yaw   += cy * dt;
    }

    pthread_mutex_unlock(&imu->lock);
}

struct xreal_imu *xreal_imu_start(void) {
    struct xreal_imu *imu = calloc(1, sizeof(*imu));
    if (!imu) return NULL;
    if (pthread_mutex_init(&imu->lock, NULL) != 0) {
        free(imu);
        return NULL;
    }

    imu->lib = dlopen("/lib/libimu.so", RTLD_LAZY);
    if (!imu->lib) {
        printf("[imu] Cannot load /lib/libimu.so: %s\n", dlerror());
        fflush(stdout);
        pthread_mutex_destroy(&imu->lock);
        free(imu);
        return NULL;
    }

    imu->set_cb = dlsym(imu->lib, "NRImuSetCallback");
    imu->start  = dlsym(imu->lib, "NRImuStart");
    imu->stop   = dlsym(imu->lib, "NRImuStop");
    if (!imu->set_cb || !imu->start || !imu->stop) {
        puts("[imu] Missing NRImu symbols in libimu.so");
        fflush(stdout);
        pthread_mutex_destroy(&imu->lock);
        free(imu);
        return NULL;
    }

    g_imu_instance = imu;
    imu->set_cb(on_imu_packet);
    int rc = imu->start();
    if (rc != 0) {
        printf("[imu] NRImuStart failed rc=%d\n", rc);
        fflush(stdout);
        imu->set_cb(NULL);
        g_imu_instance = NULL;
        pthread_mutex_destroy(&imu->lock);
        free(imu);
        return NULL;
    }
    imu->running = 1;
    imu->last_render_us = imu_now_us();
    puts("[imu] 3DoF IMU stream started via libimu.so");
    fflush(stdout);
    return imu;
}

void xreal_imu_stop(struct xreal_imu *imu) {
    if (!imu) return;
    if (imu->running) {
        imu->set_cb(NULL);
        imu->stop();
        imu->running = 0;
    }
    g_imu_instance = NULL;
    pthread_mutex_destroy(&imu->lock);
    free(imu);
}

void xreal_imu_set_mode(struct xreal_imu *imu, int mode) {
    if (!imu) return;
    pthread_mutex_lock(&imu->lock);
    imu->mode = mode;
    imu->anchor_yaw = imu->head_yaw;
    imu->anchor_pitch = imu->head_pitch;
    if (mode == XREAL_DOF_OFF) {
        imu->smooth_dx = 0.0;
        imu->smooth_dy = 0.0;
    }
    pthread_mutex_unlock(&imu->lock);
}

void xreal_imu_recenter(struct xreal_imu *imu) {
    if (!imu) return;
    pthread_mutex_lock(&imu->lock);
    imu->anchor_yaw = imu->head_yaw;
    imu->anchor_pitch = imu->head_pitch;
    pthread_mutex_unlock(&imu->lock);
}

void xreal_imu_get_offset(struct xreal_imu *imu, int *out_dx, int *out_dy) {
    if (!imu) {
        *out_dx = 0;
        *out_dy = 0;
        return;
    }
    int64_t now = imu_now_us();
    pthread_mutex_lock(&imu->lock);
    double dt = (double)(now - imu->last_render_us) * 1e-6;
    imu->last_render_us = now;
    if (dt < 0.0 || dt > 0.1) dt = 0.0167;

    if (imu->mode == XREAL_DOF_OFF || !imu->cal_done) {
        imu->smooth_dx = 0.0;
        imu->smooth_dy = 0.0;
        *out_dx = 0;
        *out_dy = 0;
        pthread_mutex_unlock(&imu->lock);
        return;
    }

    double dyaw = imu->head_yaw - imu->anchor_yaw;
    double dpitch = imu->head_pitch - imu->anchor_pitch;

    if (imu->mode == XREAL_DOF_FOLLOW) {
        /* Smooth Follow: anchor smoothly catches up to head orientation. */
        double alpha = dt / (FOLLOW_TAU_S + dt);
        imu->anchor_yaw   += dyaw * alpha;
        imu->anchor_pitch += dpitch * alpha;
        dyaw   = dclamp(imu->head_yaw - imu->anchor_yaw, -FOLLOW_MAX_DEG, FOLLOW_MAX_DEG);
        dpitch = dclamp(imu->head_pitch - imu->anchor_pitch, -FOLLOW_MAX_DEG, FOLLOW_MAX_DEG);
    } else {
        /* Spatial Anchor: keep anchor fixed in world space. */
        dyaw   = dclamp(dyaw, -ANCHOR_MAX_DEG, ANCHOR_MAX_DEG);
        dpitch = dclamp(dpitch, -ANCHOR_MAX_DEG, ANCHOR_MAX_DEG);
    }

    /* Turning head right (+yaw) shifts anchored image left (-dx);
     * pitching head up (+pitch) shifts anchored image down (+dy). */
    double target_dx = -dyaw * (double)PX_PER_DEG;
    double target_dy =  dpitch * (double)PX_PER_DEG;

    /* Light high-frequency smoothing (tau ~18ms) for silky 60fps sub-frame glide. */
    double s_alpha = dt / (0.018 + dt);
    imu->smooth_dx += (target_dx - imu->smooth_dx) * s_alpha;
    imu->smooth_dy += (target_dy - imu->smooth_dy) * s_alpha;

    *out_dx = (int)(imu->smooth_dx >= 0.0 ? imu->smooth_dx + 0.5 : imu->smooth_dx - 0.5);
    *out_dy = (int)(imu->smooth_dy >= 0.0 ? imu->smooth_dy + 0.5 : imu->smooth_dy - 0.5);
    pthread_mutex_unlock(&imu->lock);
}

void xreal_imu_get_stats(struct xreal_imu *imu, uint64_t *packets, float *yaw_deg, float *pitch_deg) {
    if (!imu) {
        if (packets) *packets = 0;
        if (yaw_deg) *yaw_deg = 0.0f;
        if (pitch_deg) *pitch_deg = 0.0f;
        return;
    }
    pthread_mutex_lock(&imu->lock);
    if (packets) *packets = imu->packets;
    if (yaw_deg) *yaw_deg = (float)imu->head_yaw;
    if (pitch_deg) *pitch_deg = (float)imu->head_pitch;
    pthread_mutex_unlock(&imu->lock);
}
