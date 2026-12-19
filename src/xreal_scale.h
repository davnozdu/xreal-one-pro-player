#ifndef XREAL_SCALE_H
#define XREAL_SCALE_H

#include <libavutil/frame.h>

struct xreal_scale;

int xreal_scale_yuv420(struct xreal_scale **scaler, const AVFrame *frame,
                       uint8_t *pixels, int dst_stride, int width, int height);
int xreal_scale_yuv420_rgb565(struct xreal_scale **scaler, const AVFrame *frame,
                              uint16_t *pixels, int dst_stride_bytes, int width, int height);
int xreal_scale_yuv420_rgb565_clipped(struct xreal_scale **scaler, const AVFrame *frame,
                                      uint16_t *fb, int fb_w, int fb_h,
                                      int dst_x, int dst_y, int dst_w, int dst_h);
int xreal_scale_plane(struct xreal_scale **scaler, const uint8_t *source, int stride,
                      int source_width, int source_height, uint8_t *destination,
                      int width, int height);
int xreal_scale_plane_strided(struct xreal_scale **scaler, const uint8_t *source, int stride,
                              int source_width, int source_height, uint8_t *destination,
                              int dst_stride, int width, int height);
void xreal_scale_free(struct xreal_scale *scaler);

#endif
