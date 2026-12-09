/*
 * A WAV stream (ffmpeg -f wav), as a source of sound for an emulated
 * sound input
 *
 * RIFF/WAVE with 16-bit PCM, any rate, one or more channels (the first
 * two are used). The data chunk's size is ignored: a writer that cannot
 * seek back leaves it wrong, so the data goes on until the stream ends.
 * Resampling is linear.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "qemu/error-report.h"
#include "hw/audio/wav-stream.h"

#define WAV_IDLE_MS     500

enum {
    WAV_RIFF,                   /* "RIFF" size "WAVE" */
    WAV_CHUNK,                  /* id size */
    WAV_FMT,
    WAV_SKIP,
    WAV_DATA,
    WAV_BAD,                    /* not a format we take: wait for a pause */
};

struct WavStream {
    WavStreamFrame *frame;
    void *opaque;
    uint32_t out_rate;

    int state;
    uint8_t hdr[64];
    size_t hdr_len, hdr_want;
    uint32_t skip;
    bool have_fmt;

    uint32_t in_rate;
    unsigned channels;
    uint8_t sample[16];         /* a frame across feeds */
    size_t sample_len;

    int16_t prev_l, prev_r;
    uint32_t step, pos;         /* in input samples, 16.16 */
    int64_t last_byte_ms;
};

WavStream *wav_stream_new(WavStreamFrame *frame, void *opaque)
{
    WavStream *s = g_new0(WavStream, 1);

    s->frame = frame;
    s->opaque = opaque;
    s->out_rate = 44100;
    wav_stream_reset(s);
    return s;
}

void wav_stream_free(WavStream *s)
{
    g_free(s);
}

void wav_stream_reset(WavStream *s)
{
    s->state = WAV_RIFF;
    s->hdr_len = 0;
    s->hdr_want = 12;
    s->have_fmt = false;
    s->sample_len = 0;
    s->prev_l = s->prev_r = 0;
    s->pos = 0;
}

static void wav_stream_set_step(WavStream *s)
{
    if (s->in_rate && s->out_rate) {
        s->step = ((uint64_t)s->in_rate << 16) / s->out_rate;
    }
}

void wav_stream_set_rate(WavStream *s, uint32_t rate)
{
    s->out_rate = rate;
    wav_stream_set_step(s);
}

/* one input frame: out go the frames that fall before it */
static void wav_stream_input(WavStream *s, int16_t l, int16_t r)
{
    while (s->step && s->pos < 0x10000) {
        int f = s->pos;

        s->frame(s->opaque,
                 s->prev_l + (int)(((int64_t)(l - s->prev_l) * f) >> 16),
                 s->prev_r + (int)(((int64_t)(r - s->prev_r) * f) >> 16));
        s->pos += s->step;
    }
    s->pos -= 0x10000;
    s->prev_l = l;
    s->prev_r = r;
}

static bool wav_stream_fmt(WavStream *s)
{
    uint16_t tag = lduw_le_p(s->hdr);
    unsigned channels = lduw_le_p(s->hdr + 2);
    uint32_t rate = ldl_le_p(s->hdr + 4);
    unsigned bits = lduw_le_p(s->hdr + 14);

    if ((tag != 1 && tag != 0xfffe) || bits != 16 || !channels ||
        channels > 8 || rate < 1000 || rate > 384000) {
        warn_report("wav stream: only 16-bit PCM is taken (format %u, "
                    "%u bits, %u channels, %u Hz); use -c:a pcm_s16le",
                    tag, bits, channels, rate);
        return false;
    }
    s->channels = channels;
    s->in_rate = rate;
    s->have_fmt = true;
    wav_stream_set_step(s);
    s->pos = 0;
    return true;
}

/* a header part is complete */
static void wav_stream_header(WavStream *s)
{
    uint32_t size;

    switch (s->state) {
    case WAV_RIFF:
        if (memcmp(s->hdr, "RIFF", 4) || memcmp(s->hdr + 8, "WAVE", 4)) {
            /* not yet: slide along */
            memmove(s->hdr, s->hdr + 1, 11);
            s->hdr_len = 11;
            return;
        }
        s->state = WAV_CHUNK;
        s->hdr_want = 8;
        break;
    case WAV_CHUNK:
        size = ldl_le_p(s->hdr + 4);
        if (!memcmp(s->hdr, "data", 4)) {
            s->state = s->have_fmt ? WAV_DATA : WAV_BAD;
        } else if (!memcmp(s->hdr, "fmt ", 4) && size >= 16) {
            s->state = WAV_FMT;
            s->hdr_want = 16;
            s->skip = size - 16 + (size & 1);
        } else {
            s->state = WAV_SKIP;
            s->skip = size + (size & 1);
        }
        break;
    case WAV_FMT:
        if (!wav_stream_fmt(s)) {
            s->state = WAV_BAD;
            break;
        }
        s->state = WAV_SKIP;
        break;
    }
    s->hdr_len = 0;
}

void wav_stream_feed(WavStream *s, const uint8_t *buf, size_t len)
{
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_REALTIME);
    size_t n, fsize;

    if (s->state != WAV_RIFF && now - s->last_byte_ms > WAV_IDLE_MS) {
        wav_stream_reset(s);
    }
    s->last_byte_ms = now;

    while (len) {
        switch (s->state) {
        case WAV_BAD:
            return;
        case WAV_SKIP:
            n = MIN(len, s->skip);
            s->skip -= n;
            buf += n;
            len -= n;
            if (!s->skip) {
                s->state = WAV_CHUNK;
                s->hdr_want = 8;
                s->hdr_len = 0;
            }
            break;
        case WAV_DATA:
            fsize = 2 * s->channels;
            n = MIN(len, fsize - s->sample_len);
            memcpy(s->sample + s->sample_len, buf, n);
            s->sample_len += n;
            buf += n;
            len -= n;
            if (s->sample_len == fsize) {
                int16_t l = lduw_le_p(s->sample);
                int16_t r = s->channels > 1 ? lduw_le_p(s->sample + 2) : l;

                wav_stream_input(s, l, r);
                s->sample_len = 0;
            }
            break;
        default:
            n = MIN(len, s->hdr_want - s->hdr_len);
            memcpy(s->hdr + s->hdr_len, buf, n);
            s->hdr_len += n;
            buf += n;
            len -= n;
            if (s->hdr_len == s->hdr_want) {
                wav_stream_header(s);
            }
            break;
        }
    }
}
