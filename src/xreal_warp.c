/* Perspective (quad) warp for the virtual screen.
 *
 * Pilot builds a quad at osd_quad_distance (0.98 m in its config) and warps the
 * picture onto it with DoQuadWarp; our player used to memcpy the rectangle, so
 * the picture could only slide, never turn. Here the rectangle is mapped onto a
 * quadrilateral with a true homography: the row is walked with incremental
 * numerators/denominator (one division per pixel, no per-pixel matrix math). */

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
    const double den = dx1 * dy2 - dx2 * dy1;
    if (fabs(sx) > 1e-9 || fabs(sy) > 1e-9) {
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

void warp_quad(uint8_t *dst, int dst_w, int dst_h, int bpp,
               const uint8_t *src, int src_w, int src_h, int src_stride,
               const double q[8]) {
    if (!dst || !src || dst_w <= 0 || dst_h <= 0 || src_w <= 0 || src_h <= 0) return;

    memset(dst, 0, (size_t)dst_w * (size_t)dst_h * (size_t)bpp);

    double m[3][3];
    square_to_quad(q, m);
    double inv[3][3];
    if (invert3(m, inv) != 0) return;

    /* dest -> (u,v) numerators: u = (A*x + B*y + C) / (G*x + H*y + I) */
    const double A = inv[0][0], B = inv[0][1], C = inv[0][2];
    const double D = inv[1][0], E = inv[1][1], F = inv[1][2];
    const double G = inv[2][0], H = inv[2][1], I = inv[2][2];

    int bb_top = dst_h, bb_bottom = -1, bb_left = dst_w, bb_right = -1;
    for (int i = 0; i < 4; i++) {
        int x = (int)lround(q[i * 2]), y = (int)lround(q[i * 2 + 1]);
        if (y < bb_top) bb_top = y;
        if (y > bb_bottom) bb_bottom = y;
        if (x < bb_left) bb_left = x;
        if (x > bb_right) bb_right = x;
    }
    if (bb_top < 0) bb_top = 0;
    if (bb_left < 0) bb_left = 0;
    if (bb_bottom >= dst_h) bb_bottom = dst_h - 1;
    if (bb_right >= dst_w) bb_right = dst_w - 1;
    if (bb_top > bb_bottom || bb_left > bb_right) return;

    const int row_bytes = dst_w * bpp;

    for (int y = bb_top; y <= bb_bottom; y++) {
        const double yf = (double)y + 0.5;
        double num_u = B * yf + C + A * ((double)bb_left + 0.5);
        double num_v = E * yf + F + D * ((double)bb_left + 0.5);
        double den   = H * yf + I + G * ((double)bb_left + 0.5);

        int first = -1, last = -1;
        for (int x = bb_left; x <= bb_right; x++) {
            if (fabs(den) > 1e-9) {
                const double u = num_u / den;
                const double v = num_v / den;
                if (u >= 0.0 && u < 1.0 && v >= 0.0 && v < 1.0) {
                    if (first < 0) first = x;
                    last = x;
                }
            }
            num_u += A;
            num_v += D;
            den += G;
        }
        if (first < 0) continue;

        /* second pass over the inside span only */
        const double x0f = (double)first + 0.5;
        num_u = A * x0f + B * yf + C;
        num_v = D * x0f + E * yf + F;
        den   = G * x0f + H * yf + I;

        uint8_t *drow = dst + (size_t)y * (size_t)row_bytes;
        for (int x = first; x <= last; x++) {
            const double invden = 1.0 / den;
            int sx = (int)(num_u * invden * (double)src_w);
            int sy = (int)(num_v * invden * (double)src_h);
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
            num_u += A;
            num_v += D;
            den += G;
        }
    }
}
