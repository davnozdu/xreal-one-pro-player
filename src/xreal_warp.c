/* Perspective (quad) warp for the virtual screen.
 *
 * Pilot builds a quad at osd_quad_distance (0.98 m in its config) and warps the
 * picture onto it with DoQuadWarp; our player used to memcpy the rectangle, so
 * the picture could only slide, never turn.
 *
 * Inner loop, per destination row:
 *   1) intersect the row with the four quad edges to get the span inside,
 *   2) interpolate 1/w, u/w and v/w linearly along that span - for a plane these
 *      are exact, so the keystone stays correct,
 *   3) one reciprocal and one nearest sample per pixel.
 * No per-pixel matrix math and no second scanning pass over the bounding box. */

#include "xreal_warp.h"

#include <math.h>
#include <string.h>

/* Homography of the unit square onto the quad, as a 3x3 matrix. */
static void square_to_quad(const double q[8], double m[3][3]) {
    const double x0 = q[0], y0 = q[1];
    const double x1 = q[2], y1 = q[3];
    const double x2 = q[4], y2 = q[5];
    const double x3 = q[6], y3 = q[7];

    const double dx1 = x1 - x2, dx2 = x3 - x2;
    const double dy1 = y1 - y2, dy2 = y3 - y2;
    const double sx = x0 - x1 + x2 - x3;
    const double sy = y0 - y1 + y2 - y3;

    double a13 = 0.0, a23 = 0.0;
    if (fabs(sx) > 1e-9 || fabs(sy) > 1e-9) {
        const double den = dx1 * dy2 - dx2 * dy1;
        if (fabs(den) > 1e-12) {
            a13 = (sx * dy2 - dx2 * sy) / den;
            a23 = (dx1 * sy - sx * dy1) / den;
        }
    }

    m[0][0] = x1 - x0 + a13 * x1;
    m[0][1] = x3 - x0 + a23 * x3;
    m[0][2] = x0;
    m[1][0] = y1 - y0 + a13 * y1;
    m[1][1] = y3 - y0 + a23 * y3;
    m[1][2] = y0;
    m[2][0] = a13;
    m[2][1] = a23;
    m[2][2] = 1.0;
}

static int invert3(const double in[3][3], double out[3][3]) {
    const double a = in[0][0], b = in[0][1], c = in[0][2];
    const double d = in[1][0], e = in[1][1], f = in[1][2];
    const double g = in[2][0], h = in[2][1], i = in[2][2];

    const double A =  (e * i - f * h);
    const double B = -(d * i - f * g);
    const double C =  (d * h - e * g);
    const double det = a * A + b * B + c * C;
    if (fabs(det) < 1e-12) return -1;

    const double inv = 1.0 / det;
    out[0][0] = A * inv;
    out[0][1] = -(b * i - c * h) * inv;
    out[0][2] =  (b * f - c * e) * inv;
    out[1][0] = B * inv;
    out[1][1] =  (a * i - c * g) * inv;
    out[1][2] = -(a * f - c * d) * inv;
    out[2][0] = C * inv;
    out[2][1] = -(a * h - b * g) * inv;
    out[2][2] =  (a * e - b * d) * inv;
    return 0;
}

/* Span of the row y inside the convex quad: min and max x of the crossings. */
static int row_span(const double q[8], double y, double *x_min, double *x_max) {
    double lo = 1e30, hi = -1e30;
    for (int i = 0; i < 4; i++) {
        const double ax = q[i * 2], ay = q[i * 2 + 1];
        const int j = (i + 1) & 3;
        const double bx = q[j * 2], by = q[j * 2 + 1];
        if ((ay <= y && by > y) || (by <= y && ay > y)) {
            const double t = (y - ay) / (by - ay);
            const double x = ax + (bx - ax) * t;
            if (x < lo) lo = x;
            if (x > hi) hi = x;
        }
    }
    if (hi < lo) return 0;
    *x_min = lo;
    *x_max = hi;
    return 1;
}

void warp_quad(uint8_t *dst, int dst_w, int dst_h, int bpp,
               const uint8_t *src, int src_w, int src_h, int src_stride,
               const double q[8]) {
    if (!dst || !src || dst_w <= 0 || dst_h <= 0 || src_w <= 0 || src_h <= 0) return;

    memset(dst, 0, (size_t)dst_w * (size_t)dst_h * (size_t)bpp);

    double m[3][3];
    square_to_quad(q, m);
    double inv[3][3];
    if (invert3(m, inv) != 0) return;

    /* dest -> (u,v): u = (A*x + B*y + C) / (G*x + H*y + I) */
    const double A = inv[0][0], B = inv[0][1], C = inv[0][2];
    const double D = inv[1][0], E = inv[1][1], F = inv[1][2];
    const double G = inv[2][0], H = inv[2][1], I = inv[2][2];

    double top = q[1], bottom = q[1];
    for (int i = 1; i < 4; i++) {
        if (q[i * 2 + 1] < top) top = q[i * 2 + 1];
        if (q[i * 2 + 1] > bottom) bottom = q[i * 2 + 1];
    }
    int y_start = (int)ceil(top);
    int y_end = (int)floor(bottom);
    if (y_start < 0) y_start = 0;
    if (y_end > dst_h - 1) y_end = dst_h - 1;

    const size_t row_bytes = (size_t)dst_w * (size_t)bpp;
    const double sw = (double)src_w, sh = (double)src_h;

    for (int y = y_start; y <= y_end; y++) {
        const double yf = (double)y + 0.5;
        double lo = 0.0, hi = 0.0;
        if (!row_span(q, yf, &lo, &hi)) continue;

        int xa = (int)ceil(lo - 0.5);
        int xb = (int)floor(hi - 0.5);
        if (xa < 0) xa = 0;
        if (xb > dst_w - 1) xb = dst_w - 1;
        if (xa > xb) continue;

        /* For a plane 1/w, u/w and v/w are linear along the row. */
        const double xaf = (double)xa + 0.5, xbf = (double)xb + 0.5;
        const double wa = G * xaf + H * yf + I;
        const double wb = G * xbf + H * yf + I;
        if (fabs(wa) < 1e-6 || fabs(wb) < 1e-6) continue;

        const double iwa = 1.0 / wa, iwb = 1.0 / wb;
        const double uwa = (A * xaf + B * yf + C) * iwa;
        const double uwb = (A * xbf + B * yf + C) * iwb;
        const double vwa = (D * xaf + E * yf + F) * iwa;
        const double vwb = (D * xbf + E * yf + F) * iwb;

        const double n = (double)(xb - xa);
        const double step_iw = n > 0.0 ? (iwb - iwa) / n : 0.0;
        const double step_uw = n > 0.0 ? (uwb - uwa) / n : 0.0;
        const double step_vw = n > 0.0 ? (vwb - vwa) / n : 0.0;

        uint8_t *drow = dst + (size_t)y * row_bytes;
        double iw = iwa, uw = uwa, vw = vwa;
        for (int x = xa; x <= xb; x++) {
            const double u = uw / iw;
            const double v = vw / iw;
            int sx = (int)(u * sw);
            int sy = (int)(v * sh);
            if (sx < 0) sx = 0;
            if (sx >= src_w) sx = src_w - 1;
            if (sy < 0) sy = 0;
            if (sy >= src_h) sy = src_h - 1;

            const uint8_t *s = src + (size_t)sy * (size_t)src_stride + (size_t)sx * (size_t)bpp;
            uint8_t *d = drow + (size_t)x * (size_t)bpp;
            if (bpp == 2) {
                *(uint16_t *)d = *(const uint16_t *)s;
            } else {
                d[0] = s[0];
                d[1] = s[1];
                d[2] = s[2];
                d[3] = s[3];
            }
            iw += step_iw;
            uw += step_uw;
            vw += step_vw;
        }
    }
}
