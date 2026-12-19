#pragma once
/* H.264 SPS rewrite for low-latency decoding of game streams.
 *
 * Without VUI bitstream_restriction a decoder has to assume that pictures can be
 * reordered and may keep up to MaxDpbFrames pictures (4 at 1080p level 4.x) before
 * it outputs the first one; every picture then reaches the screen that many frames
 * late. Game streams carry no B-frames, so declaring max_num_reorder_frames = 0 and
 * max_dec_frame_buffering = max_num_ref_frames is true for them. Moonlight patches
 * the SPS the same way for the same reason.
 *
 * The rewrite copies every bit up to the restriction and changes nothing else.
 * Anything it does not parse (an unknown profile layout, a truncated NAL) leaves
 * the SPS as it was. */
#include <stddef.h>
#include <stdint.h>
#include <string.h>

struct sps_bits {
    const uint8_t *data;   /* RBSP: emulation prevention bytes removed */
    size_t size, pos;      /* in bits */
    int error;
};

static inline unsigned sps_u(struct sps_bits *b, int n) {
    unsigned v = 0;
    for (int i = 0; i < n; i++) {
        if (b->pos >= b->size) { b->error = 1; return 0; }
        v = (v << 1) | ((b->data[b->pos >> 3] >> (7 - (b->pos & 7))) & 1);
        b->pos++;
    }
    return v;
}

static inline uint32_t sps_ue(struct sps_bits *b) {
    int zeros = 0;
    while (!sps_u(b, 1)) {
        if (b->error || ++zeros > 31) { b->error = 1; return 0; }
    }
    if (!zeros) return 0;
    return (uint32_t)(((uint64_t)1 << zeros) - 1 + sps_u(b, zeros));
}

static inline void sps_se(struct sps_bits *b) { (void)sps_ue(b); }

static inline void sps_skip_scaling_list(struct sps_bits *b, int size) {
    int last = 8, next = 8;
    for (int j = 0; j < size && !b->error; j++) {
        if (next) {
            uint32_t code = sps_ue(b);
            int delta = (code & 1) ? (int)((code + 1) / 2) : -(int)(code / 2);
            next = (last + delta + 256) % 256;
        }
        last = next ? next : last;
    }
}

static inline void sps_skip_hrd(struct sps_bits *b) {
    uint32_t count = sps_ue(b);
    if (count > 31) { b->error = 1; return; }
    sps_u(b, 8);   /* bit_rate_scale, cpb_size_scale */
    for (uint32_t i = 0; i <= count && !b->error; i++) {
        sps_ue(b);
        sps_ue(b);
        sps_u(b, 1);
    }
    sps_u(b, 20);   /* four 5-bit length fields */
}

struct sps_writer {
    uint8_t *data;
    size_t cap, pos;   /* pos in bits */
    int error;
};

static inline void sps_put(struct sps_writer *w, uint32_t v, int n) {
    for (int i = n - 1; i >= 0; i--) {
        if ((w->pos >> 3) >= w->cap) { w->error = 1; return; }
        uint8_t *byte = &w->data[w->pos >> 3];
        if (!(w->pos & 7)) *byte = 0;
        if ((v >> i) & 1) *byte |= (uint8_t)(0x80 >> (w->pos & 7));
        w->pos++;
    }
}

static inline void sps_put_ue(struct sps_writer *w, uint32_t v) {
    uint64_t x = (uint64_t)v + 1;
    int bits = 0;
    while ((x >> bits) > 1) bits++;
    sps_put(w, 0, bits);
    sps_put(w, (uint32_t)x, bits + 1);
}

struct sps_low_delay {
    int profile, level, refs, poc_type;
    int had_vui, had_restriction, reorder, dec_buffering;   /* as received; -1 = absent */
};

/* nal: SPS NAL unit without its start code (first byte is the NAL header).
 * Returns the length of the rewritten NAL in out, 0 when the SPS already allows
 * low-delay output (or cannot be read), -1 if out is too small. */
static inline int sps_fix_low_delay(const uint8_t *nal, size_t len, uint8_t *out, size_t cap,
                                    struct sps_low_delay *info) {
    memset(info, 0, sizeof(*info));
    info->reorder = info->dec_buffering = -1;
    if (len < 4 || len > 512 || (nal[0] & 0x1f) != 7) return 0;
    uint8_t rbsp[512];
    size_t n = 0;
    for (size_t i = 1, zeros = 0; i < len; i++) {
        if (zeros >= 2 && nal[i] == 3) { zeros = 0; continue; }
        zeros = nal[i] ? 0 : zeros + 1;
        rbsp[n++] = nal[i];
    }
    struct sps_bits b = {rbsp, n * 8, 0, 0};
    int profile = (int)sps_u(&b, 8);
    sps_u(&b, 8);
    info->level = (int)sps_u(&b, 8);
    info->profile = profile;
    sps_ue(&b);
    if (profile == 100 || profile == 110 || profile == 122 || profile == 244 || profile == 44 ||
        profile == 83 || profile == 86 || profile == 118 || profile == 128 || profile == 138 ||
        profile == 139 || profile == 134 || profile == 135) {
        uint32_t chroma = sps_ue(&b);
        if (chroma == 3) sps_u(&b, 1);
        sps_ue(&b);
        sps_ue(&b);
        sps_u(&b, 1);
        if (sps_u(&b, 1)) {
            for (int i = 0; i < (chroma != 3 ? 8 : 12) && !b.error; i++)
                if (sps_u(&b, 1)) sps_skip_scaling_list(&b, i < 6 ? 16 : 64);
        }
    }
    sps_ue(&b);   /* log2_max_frame_num_minus4 */
    uint32_t poc = sps_ue(&b);
    info->poc_type = (int)poc;
    if (poc == 0) {
        sps_ue(&b);
    } else if (poc == 1) {
        sps_u(&b, 1);
        sps_se(&b);
        sps_se(&b);
        uint32_t cycle = sps_ue(&b);
        if (cycle > 255) return 0;
        for (uint32_t i = 0; i < cycle && !b.error; i++) sps_se(&b);
    }
    uint32_t refs = sps_ue(&b);
    info->refs = (int)refs;
    sps_u(&b, 1);
    sps_ue(&b);
    sps_ue(&b);
    if (!sps_u(&b, 1)) sps_u(&b, 1);
    sps_u(&b, 1);
    if (sps_u(&b, 1)) {
        sps_ue(&b);
        sps_ue(&b);
        sps_ue(&b);
        sps_ue(&b);
    }
    if (b.error || refs > 16) return 0;

    size_t copy_bits;   /* bits of the RBSP kept as they are */
    int add_vui;
    size_t vui_flag = b.pos;
    if (!sps_u(&b, 1)) {
        copy_bits = vui_flag;
        add_vui = 1;
    } else {
        info->had_vui = 1;
        if (sps_u(&b, 1) && sps_u(&b, 8) == 255) sps_u(&b, 32);
        if (sps_u(&b, 1)) sps_u(&b, 1);
        if (sps_u(&b, 1)) {
            sps_u(&b, 4);
            if (sps_u(&b, 1)) sps_u(&b, 24);
        }
        if (sps_u(&b, 1)) {
            sps_ue(&b);
            sps_ue(&b);
        }
        if (sps_u(&b, 1)) sps_u(&b, 32), sps_u(&b, 32), sps_u(&b, 1);
        int nal_hrd = (int)sps_u(&b, 1);
        if (nal_hrd) sps_skip_hrd(&b);
        int vcl_hrd = (int)sps_u(&b, 1);
        if (vcl_hrd) sps_skip_hrd(&b);
        if (nal_hrd || vcl_hrd) sps_u(&b, 1);
        sps_u(&b, 1);   /* pic_struct_present_flag */
        copy_bits = b.pos;
        add_vui = 0;
        if (sps_u(&b, 1)) {
            info->had_restriction = 1;
            sps_u(&b, 1);
            sps_ue(&b);
            sps_ue(&b);
            sps_ue(&b);
            sps_ue(&b);
            info->reorder = (int)sps_ue(&b);
            info->dec_buffering = (int)sps_ue(&b);
        }
        if (b.error) return 0;
    }
    uint32_t buffering = refs ? refs : 1;
    /* A stream that declares reordering may have B-frames: leave it alone. */
    if (info->had_restriction &&
        (info->reorder != 0 || (uint32_t)info->dec_buffering <= buffering)) return 0;

    uint8_t rbsp_out[600];
    struct sps_writer w = {rbsp_out, sizeof(rbsp_out), 0, 0};
    for (size_t i = 0; i < copy_bits; i++)
        sps_put(&w, (rbsp[i >> 3] >> (7 - (i & 7))) & 1, 1);
    if (add_vui) {
        sps_put(&w, 1, 1);   /* vui_parameters_present_flag */
        sps_put(&w, 0, 8);   /* aspect, overscan, signal, chroma loc, timing, NAL HRD, VCL HRD, pic_struct */
    }
    sps_put(&w, 1, 1);       /* bitstream_restriction_flag */
    sps_put(&w, 1, 1);       /* motion_vectors_over_pic_boundaries_flag */
    sps_put_ue(&w, 0);       /* max_bytes_per_pic_denom: no limit */
    sps_put_ue(&w, 0);       /* max_bits_per_mb_denom: no limit */
    sps_put_ue(&w, 15);      /* log2_max_mv_length_horizontal */
    sps_put_ue(&w, 15);      /* log2_max_mv_length_vertical */
    sps_put_ue(&w, 0);       /* max_num_reorder_frames */
    sps_put_ue(&w, buffering);
    sps_put(&w, 1, 1);       /* rbsp_stop_one_bit */
    while (w.pos & 7) sps_put(&w, 0, 1);
    if (w.error) return 0;

    size_t bytes = w.pos >> 3, o = 0;
    if (cap < 1 + bytes * 3 / 2 + 2) return -1;
    out[o++] = nal[0];
    for (size_t i = 0, zeros = 0; i < bytes; i++) {
        if (zeros >= 2 && rbsp_out[i] <= 3) {
            out[o++] = 3;
            zeros = 0;
        }
        out[o++] = rbsp_out[i];
        zeros = rbsp_out[i] ? 0 : zeros + 1;
    }
    return (int)o;
}
