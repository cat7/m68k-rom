/*
 * A YUV4MPEG2 stream (ffmpeg -f yuv4mpegpipe), as a source of video
 * frames for an emulated video input
 *
 * The bytes come in pieces of any size; each complete frame replaces the
 * last one. A stream that stops for half a second (its writer has gone)
 * is expected to start again with a header.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_Y4M_H
#define HW_DISPLAY_Y4M_H

typedef struct Y4MStream Y4MStream;

Y4MStream *y4m_new(void);
void y4m_free(Y4MStream *s);

/* Start over: the next bytes are a new stream's header */
void y4m_reset(Y4MStream *s);

void y4m_feed(Y4MStream *s, const uint8_t *buf, size_t len);

/* A frame came less than a second ago */
bool y4m_signal(Y4MStream *s);

/*
 * The newest frame, cropped to 4:3 and scaled to @w x @h, as 0x00RRGGBB
 * pixels. False when there is none.
 */
bool y4m_grab(Y4MStream *s, uint32_t *dst, int w, int h);

#endif
