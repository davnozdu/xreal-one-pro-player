#ifndef XREAL_HEVC_H
#define XREAL_HEVC_H
/* The few HEVC header fields the hardware decoder path needs. */
#include <stdint.h>
#include <string.h>

struct hevc_bits { const uint8_t *p, *end; int zeros, left; uint8_t cur; int bad; };

static inline int hevc_bit(struct hevc_bits *b) {
    if (!b->left) {
        if (b->p < b->end && b->zeros >= 2 && *b->p == 3) { b->p++; b->zeros = 0; }   /* emulation prevention */
        if (b->p >= b->end) { b->bad = 1; return 0; }
        b->cur = *b->p++;
        b->zeros = b->cur ? 0 : b->zeros + 1;
        b->left = 8;
    }
    return b->cur >> --b->left & 1;
}

static inline uint32_t hevc_u(struct hevc_bits *b, int n) {
    uint32_t v = 0;
    while (n-- > 0) v = v << 1 | (uint32_t)hevc_bit(b);
    return v;
}

static inline uint32_t hevc_ue(struct hevc_bits *b) {
    int n = 0;
    while (!b->bad && n < 31 && !hevc_bit(b)) n++;
    return (1u << n) - 1 + hevc_u(b, n);
}

struct hevc_sps { int width, height, chroma, depth, pictures, reorder; };

/* sps points after the two NAL header bytes. Returns 0 when everything was read. */
static inline int hevc_parse_sps(const uint8_t *sps, uint32_t size, struct hevc_sps *out) {
    struct hevc_bits b = {.p = sps, .end = sps + size};
    int sub[8] = {0};
    hevc_u(&b, 4);
    int layers = (int)hevc_u(&b, 3);
    hevc_u(&b, 1);
    hevc_u(&b, 32); hevc_u(&b, 32); hevc_u(&b, 32);   /* general profile, tier, level */
    if (layers > 6) return -1;
    for (int i = 0; i < layers; i++) sub[i] = (int)hevc_u(&b, 2);
    if (layers) hevc_u(&b, 2 * (8 - layers));
    for (int i = 0; i < layers; i++) {
        if (sub[i] & 2) { hevc_u(&b, 32); hevc_u(&b, 32); hevc_u(&b, 24); }
        if (sub[i] & 1) hevc_u(&b, 8);
    }
    hevc_ue(&b);
    out->chroma = (int)hevc_ue(&b);
    if (out->chroma == 3) hevc_u(&b, 1);
    out->width = (int)hevc_ue(&b);
    out->height = (int)hevc_ue(&b);
    if (hevc_u(&b, 1)) for (int i = 0; i < 4; i++) hevc_ue(&b);
    int luma = (int)hevc_ue(&b), chroma = (int)hevc_ue(&b);
    out->depth = 8 + (luma > chroma ? luma : chroma);
    hevc_ue(&b);
    int all = (int)hevc_u(&b, 1);
    out->pictures = out->reorder = 0;
    for (int i = all ? 0 : layers; i <= layers; i++) {
        int pictures = (int)hevc_ue(&b) + 1, reorder = (int)hevc_ue(&b);
        hevc_ue(&b);
        if (pictures > out->pictures) out->pictures = pictures;
        if (reorder > out->reorder) out->reorder = reorder;
    }
    return b.bad || out->pictures > 16 ? -1 : 0;
}

/* Next NAL of an Annex B buffer: its first byte, or NULL. */
static inline const uint8_t *hevc_next_nal(const uint8_t *p, const uint8_t *end) {
    for (; p + 4 < end; p++) if (!p[0] && !p[1] && p[2] == 1) return p + 3;
    return NULL;
}

static inline int hevc_find_sps(const uint8_t *data, uint32_t size, struct hevc_sps *out) {
    const uint8_t *end = data + size;
    for (const uint8_t *n = data ? hevc_next_nal(data, end) : NULL; n; n = hevc_next_nal(n, end))
        if ((n[0] >> 1 & 63) == 33) return hevc_parse_sps(n + 2, (uint32_t)(end - n - 2), out);
    return -1;
}

/* Type of the first picture NAL (0..31), or -1. */
static inline int hevc_picture_type(const uint8_t *data, uint32_t size) {
    const uint8_t *end = data + size;
    for (const uint8_t *n = hevc_next_nal(data, end); n; n = hevc_next_nal(n, end))
        if ((n[0] >> 1 & 63) < 32) return n[0] >> 1 & 63;
    return -1;
}

/* Bytes before the first picture NAL: parameter sets, delimiter and SEI. */
static inline int hevc_headers_length(const uint8_t *data, uint32_t size) {
    const uint8_t *end = data + size;
    for (const uint8_t *n = hevc_next_nal(data, end); n; n = hevc_next_nal(n, end))
        if ((n[0] >> 1 & 63) < 32) return (int)(n - 3 - data);
    return -1;
}

/* Which access units to feed after a start or a seek: begin at a random access picture and
 * leave out its RASL pictures. They refer to pictures before it, the decoder skips them,
 * and every skipped one would stay counted as "in the decoder". */
enum { HEVC_RUN = 0, HEVC_WAIT_KEY = 1, HEVC_SKIP_RASL = 2 };
static inline int hevc_keep_packet(int *state, int type) {
    if (*state == HEVC_RUN || type < 0) return *state != HEVC_WAIT_KEY;
    int key = type >= 16 && type <= 23;
    if (*state == HEVC_WAIT_KEY) {
        if (!key) return 0;
        *state = type == 19 || type == 20 ? HEVC_RUN : HEVC_SKIP_RASL;
        return 1;
    }
    if (key) *state = HEVC_RUN;
    return type != 8 && type != 9;
}
#endif
