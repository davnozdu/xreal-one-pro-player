#ifndef XREAL_WARP_H
#define XREAL_WARP_H

#include <stdint.h>

/* Perspective warp of a rectangular image into a quadrilateral.
 *
 * This is the piece Pilot has and a plain memcpy does not: the virtual screen is
 * a plane at some distance, so turning the head projects its corners unevenly
 * (near edge wider, far edge narrower) instead of shifting the whole rectangle.
 *
 * q = {x0,y0, x1,y1, x2,y2, x3,y3} - top-left, top-right, bottom-right,
 * bottom-left corners in destination pixels. Everything outside the quad is
 * filled with black.
 */
void warp_quad(uint8_t *dst, int dst_w, int dst_h, int bpp,
               const uint8_t *src, int src_w, int src_h, int src_stride,
               const double q[8]);

#endif
