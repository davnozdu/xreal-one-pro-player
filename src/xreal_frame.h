/* xreal_frame.h - app frames for the Pilot-free compositor (dpgdc).
 * An app renders YUV420P 1920x1080 into its own MMZ buffers and publishes the physical
 * addresses here; dpgdc feeds them to the GDC (same warp as DP: 3DoF follow, distance).
 * Seqlock: seq odd while the writer updates the fields. active=0 or a dead pid = no app. */
#ifndef XREAL_FRAME_H
#define XREAL_FRAME_H
#include <stdint.h>
#define XREAL_FRAME_SHM "/dev/shm/xreal_frame"
#define XREAL_FRAME_MAGIC 0x31465258u /* "XRF1" */
struct xreal_frame_shm {
    uint32_t magic;
    volatile uint32_t seq;
    volatile int32_t pid;
    volatile uint32_t active;
    volatile uint32_t w, h, stride_y, stride_c;
    volatile uint32_t pa_y, pa_u, pa_v, frame;
    volatile uint32_t fmt;   /* GDC input format code (+0x08 of the process block); 0 = YUV420P (2) */
};
#endif
