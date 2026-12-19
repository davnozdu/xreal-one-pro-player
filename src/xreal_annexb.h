#pragma once
#include <poll.h>
#include <stdlib.h>
#include <string.h>
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>

/* FFmpeg 6 on One Pro includes the AVC parser but some builds omit the raw
 * demuxer. Preserve arbitrary socket boundaries and flush the final AU. */
struct annex_reader {
    AVCodecParserContext *parser;
    AVCodecContext *codec;
    int pos, len, eof;
    int fd;   /* pipe:N input, -1 for any other source */
    uint8_t bytes[16384 + AV_INPUT_BUFFER_PADDING_SIZE];
};

static int annex_close(AVFormatContext *f) {
    struct annex_reader *r = f->priv_data;
    if (r->parser) av_parser_close(r->parser);
    r->parser = NULL;
    avcodec_free_context(&r->codec);
    return 0;
}

static int annex_header(AVFormatContext *f) {
    struct annex_reader *r = f->priv_data;
    AVStream *s = avformat_new_stream(f, NULL);
    if (!s) return AVERROR(ENOMEM);
    s->codecpar->codec_type = AVMEDIA_TYPE_VIDEO;
    s->codecpar->codec_id = AV_CODEC_ID_H264;
    s->time_base = (AVRational){1, 90000};
    s->avg_frame_rate = s->r_frame_rate = (AVRational){60, 1};
    r->parser = av_parser_init(AV_CODEC_ID_H264);
    r->codec = avcodec_alloc_context3(NULL);
    if (!r->parser || !r->codec) {
        annex_close(f);
        return AVERROR_INVALIDDATA;
    }
    r->codec->codec_id = AV_CODEC_ID_H264;
    r->codec->codec_type = AVMEDIA_TYPE_VIDEO;
    /* Same rule as FFmpeg's pipe protocol: "pipe:" or a bad number means stdin. */
    r->fd = -1;
    if (f->url && !strncmp(f->url, "pipe:", 5)) {
        char *end;
        long fd = strtol(f->url + 5, &end, 10);
        r->fd = (end == f->url + 5 || *end || fd < 0 || fd > 65535) ? 0 : (int)fd;
    }
    return 0;
}

/* AVFMT_FLAG_NONBLOCK: true when the next read cannot wait for the sender.
 * Sources other than a pipe count as ready and keep the blocking behaviour. */
static int annex_input_ready(AVFormatContext *f) {
    struct annex_reader *r = f->priv_data;
    AVIOContext *pb = f->pb;
    if (!pb || pb->eof_reached || pb->error || r->fd < 0) return 1;
    if (pb->buf_ptr < pb->buf_end) return 1;
    struct pollfd p = {.fd = r->fd, .events = POLLIN};
    return poll(&p, 1, 0) != 0;   /* data, hang-up or an error the read reports */
}

static int annex_packet(AVFormatContext *f, AVPacket *pkt) {
    struct annex_reader *r = f->priv_data;
    for (;;) {
        if (r->eof) return AVERROR_EOF;
        if (r->pos == r->len) {
            /* The parser keeps a partial access unit between calls, so stopping
             * here loses nothing. */
            if ((f->flags & AVFMT_FLAG_NONBLOCK) && !annex_input_ready(f)) return AVERROR(EAGAIN);
            int n = avio_read_partial(f->pb, r->bytes, 16384);
            if (n < 0 && n != AVERROR_EOF) return n;
            r->pos = 0;
            r->len = n > 0 ? n : 0;
            r->eof = n <= 0;
            memset(r->bytes + r->len, 0, AV_INPUT_BUFFER_PADDING_SIZE);
        }
        uint8_t *frame = NULL;
        int size = 0;
        int used = av_parser_parse2(r->parser, r->codec, &frame, &size,
                                    r->bytes + r->pos, r->len - r->pos,
                                    AV_NOPTS_VALUE, AV_NOPTS_VALUE, -1);
        if (used < 0) return used;
        r->pos += used;
        if (!size) {
            if (r->eof) return AVERROR_EOF;
            if (!used) return AVERROR_INVALIDDATA;
            continue;
        }
        int rc = av_new_packet(pkt, size);
        if (rc < 0) return rc;
        memcpy(pkt->data, frame, size);
        pkt->stream_index = 0;
        pkt->duration = 1500;
        if (r->parser->key_frame == 1) pkt->flags |= AV_PKT_FLAG_KEY;
        return 0;
    }
}

static const AVInputFormat annex_input = {
    .name = "h264", .long_name = "Live Annex B", .flags = AVFMT_NOTIMESTAMPS,
    .priv_data_size = sizeof(struct annex_reader), .read_header = annex_header,
    .read_packet = annex_packet, .read_close = annex_close
};
