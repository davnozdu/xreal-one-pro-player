#ifndef XREAL_VDEC_H
#define XREAL_VDEC_H

#include <libavformat/avformat.h>

struct xreal_vdec;

struct xreal_vdec *xreal_vdec_open(AVStream *stream, int reorder_depth);
int xreal_vdec_probe(void);
/* 1 when a picture (or the end) is ready, 0 after timeout_ms without one. */
int xreal_vdec_wait(struct xreal_vdec *decoder, int timeout_ms);
int xreal_vdec_next(struct xreal_vdec *decoder, AVFormatContext *format, AVFrame *frame);
void xreal_vdec_prepare_seek(struct xreal_vdec *decoder);
int xreal_vdec_reset(struct xreal_vdec *decoder);
void xreal_vdec_close(struct xreal_vdec *decoder);

#endif
