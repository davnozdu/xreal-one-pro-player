#ifndef XREAL_NAL_FAST_H
#define XREAL_NAL_FAST_H
/* libmpi_vdec.so walks through every byte of the stream twice before the hardware gets it:
 * once for start codes, once to drop the emulation bytes, one byte at a time (15 % of the
 * player's CPU at 10 Mbit/s). These do the same 32 bytes at a time and give the same
 * results; the library finds them first because it calls its own copies through the PLT. */
#include <arm_neon.h>
#include <stdint.h>

static inline int nal_has_zero(const uint8_t *p) {
    return vminvq_u8(vminq_u8(vld1q_u8(p), vld1q_u8(p + 16))) == 0;
}

/* Finds the first unit: *start after its start code, *end at the next one. Returns its size,
 * 0 without a start code, -1 when it runs to the end of the buffer (*end = size). */
static int nal_find_unit(const uint8_t *b, int size, int *start, int *end) {
    int i = 0;
    *start = *end = 0;
    for (;;) {
        if (!b[i] && !b[i + 1] && (b[i + 2] == 1 || (!b[i + 2] && b[i + 3] == 1))) break;
        i++;
        while (i + 36 <= size && !nal_has_zero(b + i)) i += 32;
        if (i + 4 >= size) return 0;
    }
    if (b[i + 2] != 1) i++;
    *start = i += 3;
    for (;;) {
        if (!b[i] && !b[i + 1] && b[i + 2] <= 1) {
            *end = i;
            return i - *start;
        }
        i++;
        while (i + 35 <= size && !nal_has_zero(b + i)) i += 32;
        if (i + 3 >= size) {
            *end = size;
            return -1;
        }
    }
}

/* Copies a unit without its emulation prevention bytes. *nal_size becomes the bytes read,
 * *rbsp_size (room on entry) the bytes written. Returns the latter, -1 for a bad unit. */
static int nal_unescape(const uint8_t *nal, int *nal_size, uint8_t *rbsp, int *rbsp_size) {
    int size = *nal_size, room = *rbsp_size, i = 0, j = 0, zeros = 0;
    while (i < size) {
        while (i + 32 <= size && j + 32 <= room) {
            uint8x16_t a = vld1q_u8(nal + i), c = vld1q_u8(nal + i + 16);
            if (vminvq_u8(vminq_u8(a, c)) == 0) break;
            vst1q_u8(rbsp + j, a);
            vst1q_u8(rbsp + j + 16, c);
            i += 32;
            j += 32;
            zeros = 0;
        }
        /* up to the end of this block one by one */
        for (int stop = i + 32 < size ? i + 32 : size; i < stop;) {
            if (j >= room) return -1;
            uint8_t v = nal[i++];
            rbsp[j++] = v;
            if (v) {
                zeros = 0;
                continue;
            }
            if (++zeros != 2 || i >= size) continue;
            if (nal[i] <= 2) return -1;
            if (nal[i] != 3) continue;
            if (i == size - 1) goto done;   /* a trailing 03 is left unread */
            if (nal[i + 1] > 3) return -1;
            i++;
            zeros = 0;
        }
    }
done:
    *nal_size = i;
    *rbsp_size = j;
    return j;
}
#endif
