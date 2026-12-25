#ifndef XREAL_VDEC_H
#define XREAL_VDEC_H
#include <stdint.h>

#include <libavformat/avformat.h>

struct xreal_vdec;
int xreal_vdec_publish(struct xreal_vdec *d, const AVFrame *frame);

void xreal_vdec_cpu_reads(struct xreal_vdec *d, const AVFrame *frame);

struct xreal_vdec *xreal_vdec_open(AVStream *stream, int reorder_depth);
typedef void (*xreal_audio_pkt_cb)(void *opaque, int64_t pts, const uint8_t *data, int size);
void xreal_vdec_set_audio_sink(struct xreal_vdec *decoder, int stream_index,
                               xreal_audio_pkt_cb cb, void *opaque);
int xreal_vdec_probe(void);
/* Zero-copy (XREAL_ZEROCOPY): the decoder's own output buffer, held until released. */
struct xreal_raw_frame {
    uint8_t hw[56];            /* struct decoder_frame, opaque here */
    uint64_t phys[3];
    uint8_t *virt[3];
    uint32_t stride[3];
    int width, height, format, valid;
};
int xreal_vdec_next_raw(struct xreal_vdec *decoder, AVFormatContext *format, struct xreal_raw_frame *out);
void xreal_vdec_release_raw(struct xreal_vdec *decoder, struct xreal_raw_frame *frame);
/* 1 when a picture (or the end) is ready, 0 after timeout_ms without one. */
int xreal_vdec_wait(struct xreal_vdec *decoder, int timeout_ms);
int xreal_vdec_next(struct xreal_vdec *decoder, AVFormatContext *format, AVFrame *frame);
void xreal_vdec_prepare_seek(struct xreal_vdec *decoder);
int xreal_vdec_reset(struct xreal_vdec *decoder);
/* Live mode: pictures dropped so far because a newer one was ready (present-latest). */
void xreal_vdec_allow_live_drop(struct xreal_vdec *decoder, int allow);
int xreal_vdec_skipped(const struct xreal_vdec *decoder);
/* The source could not be read: the decoder itself is fine. */
int xreal_vdec_input_failed(const struct xreal_vdec *decoder);
/* Live: per-picture averages since the last call (worker: network read, decoder, copy). */
void xreal_vdec_take_stats(struct xreal_vdec *decoder, double *read_ms, double *hw_ms, double *copy_ms);
/* Files: the size wanted from the decoder from the next start or seek on; 0 = as coded. */
void xreal_vdec_set_output(int width, int height);
void xreal_vdec_close(struct xreal_vdec *decoder);

#endif
