#ifndef XREAL_SCALE_H
#define XREAL_SCALE_H

#include <libavutil/frame.h>

struct xreal_scale;

int xreal_scale_yuv420(struct xreal_scale **scaler, const AVFrame *frame,
                       uint8_t *pixels, int dst_stride, int width, int height);
int xreal_scale_yuv420_planar(struct xreal_scale **y_scaler, struct xreal_scale **uv_scaler,
                              const AVFrame *frame, uint8_t *dst_y, int dst_y_stride,
                              uint8_t *dst_u, uint8_t *dst_v, int dst_uv_stride,
                              int width, int height);
int xreal_scale_plane(struct xreal_scale **scaler, const uint8_t *source, int stride,
                      int source_width, int source_height, uint8_t *destination,
                      int width, int height);
void xreal_scale_free(struct xreal_scale *scaler);

#endif
