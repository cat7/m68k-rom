/*
 * A WAV stream (ffmpeg -f wav), as a source of sound for an emulated
 * sound input
 *
 * The bytes come in pieces of any size. The samples are resampled to the
 * rate set with wav_stream_set_rate() and handed out as stereo frames. A
 * stream that stops for half a second (its writer has gone) is expected
 * to start again with a header.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_AUDIO_WAV_STREAM_H
#define HW_AUDIO_WAV_STREAM_H

typedef struct WavStream WavStream;
typedef void WavStreamFrame(void *opaque, int16_t l, int16_t r);

WavStream *wav_stream_new(WavStreamFrame *frame, void *opaque);
void wav_stream_free(WavStream *s);

/* Start over: the next bytes are a new stream's header */
void wav_stream_reset(WavStream *s);

/* The rate the frames go out at */
void wav_stream_set_rate(WavStream *s, uint32_t rate);

void wav_stream_feed(WavStream *s, const uint8_t *buf, size_t len);

#endif
