#ifndef XREAL_IMU_H
#define XREAL_IMU_H

#include <stdint.h>

enum xreal_dof_mode {
    XREAL_DOF_OFF = 0,
    XREAL_DOF_FOLLOW = 1,
    XREAL_DOF_ANCHOR = 2,
};

struct xreal_imu;

/* Start reading live IMU gyro data from /lib/libimu.so (requires pilot alive).
 * Returns NULL if libimu.so is unavailable or fails to start. */
struct xreal_imu *xreal_imu_start(void);

/* Stop IMU callbacks and free resources. */
void xreal_imu_stop(struct xreal_imu *imu);

/* Set 3DoF mode (OFF / FOLLOW / ANCHOR). Automatically recenters on mode change. */
void xreal_imu_set_mode(struct xreal_imu *imu, int mode);

/* Smoothed head rates in deg/s (+yaw = left, +pitch = down). */
void xreal_imu_get_rates(struct xreal_imu *imu, double *yaw_rate, double *pitch_rate);
/* Keep reading the gyro even with 3DoF OFF (AirMouse needs the head angles). */
void xreal_imu_keep_tracking(struct xreal_imu *imu, int on);
/* Recenter the virtual screen to current head orientation. */
void xreal_imu_recenter(struct xreal_imu *imu);

/* Step filter to current time and output pixel offset (dx, dy) for a 1920x1080 display.
 * Positive dx shifts screen right, positive dy shifts screen down. */
/* Сглаженные углы поворота головы от якоря, в градусах (+yaw = влево,
 * +pitch = вниз). Нужны для перспективного квада экрана. */
void xreal_imu_get_angles(struct xreal_imu *imu, double *yaw_deg, double *pitch_deg);

void xreal_imu_get_offset(struct xreal_imu *imu, int *out_dx, int *out_dy);

/* Diagnostic stats: total packets received, current head yaw/pitch in degrees. */
void xreal_imu_get_stats(struct xreal_imu *imu, uint64_t *packets, float *yaw_deg, float *pitch_deg);

#endif
