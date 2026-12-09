/*
 * A YUV4MPEG2 stream (ffmpeg -f yuv4mpegpipe), as a source of video
 * frames for an emulated video input
 *
 * The stream is a text header line ("YUV4MPEG2 W640 H480 F30000:1001 ...
 * C420jpeg"), then frames: a line starting with "FRAME" and the Y, U and
 * V planes, 8 bits per sample. 4:2:0, 4:2:2, 4:4:4 and mono ("Cmono")
 * are understood; colours are BT.601, limited range unless the header
 * says XCOLORRANGE=FULL.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "qemu/error-report.h"
#include "hw/display/y4m.h"

#define Y4M_MAX_DIM     4096
#define Y4M_IDLE_MS     500     /* a pause this long ends the stream */
#define Y4M_SIGNAL_MS   1000

enum {
    Y4M_HEADER,                 /* looking for "YUV4MPEG2" */
    Y4M_FRAME_LINE,             /* looking for "FRAME" */
    Y4M_DATA,                   /* a frame's planes */
};

struct Y4MStream {
    int state;
    char line[512];
    size_t line_len;

    int w, h;
    int cw, ch;                 /* the chroma planes, 0 for mono */
    bool full_range;
    size_t frame_size;
    uint8_t *data;
    size_t have;

    uint32_t *rgb;              /* the newest frame, w x h */
    bool have_frame;
    int64_t last_byte_ms;
    int64_t last_frame_ms;
};

Y4MStream *y4m_new(void)
{
    return g_new0(Y4MStream, 1);
}

void y4m_free(Y4MStream *s)
{
    if (s) {
        g_free(s->data);
        g_free(s->rgb);
        g_free(s);
    }
}

void y4m_reset(Y4MStream *s)
{
    s->state = Y4M_HEADER;
    s->line_len = 0;
    s->have = 0;
}

static bool y4m_parse_header(Y4MStream *s, char *line)
{
    int w = 0, h = 0, cw, ch;
    bool mono = false, full = false;
    const char *chroma = "420";
    char **tags = g_strsplit(line, " ", -1);
    int i;

    for (i = 1; tags[i]; i++) {
        const char *t = tags[i];

        switch (t[0]) {
        case 'W':
            w = atoi(t + 1);
            break;
        case 'H':
            h = atoi(t + 1);
            break;
        case 'C':
            chroma = t + 1;
            break;
        case 'X':
            if (!strcmp(t + 1, "COLORRANGE=FULL")) {
                full = true;
            }
            break;
        }
    }
    if (w < 2 || h < 2 || w > Y4M_MAX_DIM || h > Y4M_MAX_DIM) {
        warn_report("y4m: unusable picture size %dx%d", w, h);
        g_strfreev(tags);
        return false;
    }
    if (!strcmp(chroma, "420") || !strcmp(chroma, "420jpeg") ||
        !strcmp(chroma, "420mpeg2") || !strcmp(chroma, "420paldv")) {
        cw = (w + 1) / 2;
        ch = (h + 1) / 2;
    } else if (!strcmp(chroma, "422")) {
        cw = (w + 1) / 2;
        ch = h;
    } else if (!strcmp(chroma, "444")) {
        cw = w;
        ch = h;
    } else if (!strcmp(chroma, "mono")) {
        cw = ch = 0;
        mono = true;
    } else {
        warn_report("y4m: colour format C%s is not supported, "
                    "use -pix_fmt yuv420p", chroma);
        g_strfreev(tags);
        return false;
    }
    g_strfreev(tags);

    s->full_range = full;
    if (s->w != w || s->h != h || s->cw != cw || s->ch != ch || !s->data) {
        s->w = w;
        s->h = h;
        s->cw = mono ? 0 : cw;
        s->ch = mono ? 0 : ch;
        s->frame_size = (size_t)w * h + 2 * (size_t)s->cw * s->ch;
        g_free(s->data);
        g_free(s->rgb);
        s->data = g_malloc(s->frame_size);
        s->rgb = g_new0(uint32_t, w * h);
        s->have_frame = false;
    }
    return true;
}

static uint8_t clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/* the planes, now complete, into RGB */
static void y4m_convert(Y4MStream *s)
{
    const uint8_t *yp = s->data;
    const uint8_t *up = yp + (size_t)s->w * s->h;
    const uint8_t *vp = up + (size_t)s->cw * s->ch;
    uint32_t *d = s->rgb;
    int x, y, c, u, v, r, g, b;

    for (y = 0; y < s->h; y++) {
        int cy = s->ch ? y * s->ch / s->h : 0;

        for (x = 0; x < s->w; x++) {
            c = yp[y * s->w + x];
            if (s->cw) {
                int cx = x * s->cw / s->w;

                u = up[cy * s->cw + cx] - 128;
                v = vp[cy * s->cw + cx] - 128;
            } else {
                u = v = 0;
            }
            if (s->full_range) {
                r = c + ((359 * v) >> 8);
                g = c - ((88 * u + 183 * v) >> 8);
                b = c + ((454 * u) >> 8);
            } else {
                c = 298 * (c - 16);
                r = (c + 409 * v + 128) >> 8;
                g = (c - 100 * u - 208 * v + 128) >> 8;
                b = (c + 516 * u + 128) >> 8;
            }
            *d++ = clamp8(r) << 16 | clamp8(g) << 8 | clamp8(b);
        }
    }
    s->have_frame = true;
    s->last_frame_ms = qemu_clock_get_ms(QEMU_CLOCK_REALTIME);
}

/* a whole line has come, in the header or frame line states */
static void y4m_line(Y4MStream *s)
{
    char *line = s->line;

    line[s->line_len] = 0;
    s->line_len = 0;
    if (g_str_has_prefix(line, "YUV4MPEG2")) {
        s->state = y4m_parse_header(s, line) ? Y4M_FRAME_LINE : Y4M_HEADER;
    } else if (s->state == Y4M_FRAME_LINE && g_str_has_prefix(line, "FRAME")) {
        s->have = 0;
        s->state = Y4M_DATA;
    } else {
        /* lost: wait for the next header */
        s->state = Y4M_HEADER;
    }
}

void y4m_feed(Y4MStream *s, const uint8_t *buf, size_t len)
{
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_REALTIME);
    size_t n;

    if (s->state != Y4M_HEADER && now - s->last_byte_ms > Y4M_IDLE_MS) {
        /* a new writer starts with its header */
        y4m_reset(s);
    }
    s->last_byte_ms = now;

    while (len) {
        if (s->state == Y4M_DATA) {
            n = MIN(len, s->frame_size - s->have);
            memcpy(s->data + s->have, buf, n);
            s->have += n;
            buf += n;
            len -= n;
            if (s->have == s->frame_size) {
                y4m_convert(s);
                s->state = Y4M_FRAME_LINE;
            }
            continue;
        }
        if (*buf == '\n') {
            y4m_line(s);
        } else if (s->line_len < sizeof(s->line) - 1) {
            s->line[s->line_len++] = *buf;
        } else {
            /* no line this long here */
            s->line_len = 0;
            s->state = Y4M_HEADER;
        }
        buf++;
        len--;
    }
}

bool y4m_signal(Y4MStream *s)
{
    return s->have_frame &&
           qemu_clock_get_ms(QEMU_CLOCK_REALTIME) - s->last_frame_ms <
           Y4M_SIGNAL_MS;
}

bool y4m_grab(Y4MStream *s, uint32_t *dst, int w, int h)
{
    int x, y, cw, ch, x0, y0;
    const uint32_t *row;

    if (!s->have_frame) {
        return false;
    }
    /* the middle 4:3 of the picture */
    cw = s->w;
    ch = s->h;
    if (cw * 3 > ch * 4) {
        cw = ch * 4 / 3;
    } else {
        ch = cw * 3 / 4;
    }
    x0 = (s->w - cw) / 2;
    y0 = (s->h - ch) / 2;
    for (y = 0; y < h; y++) {
        row = s->rgb + (y0 + y * ch / h) * s->w + x0;
        for (x = 0; x < w; x++) {
            *dst++ = row[x * cw / w];
        }
    }
    return true;
}
