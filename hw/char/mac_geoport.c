/*
 * Apple GeoPort Telecom Adapter on the modem port of a Quadra 840AV, and
 * a phone line behind it
 *
 * The adapter (the "pod") is a phone line interface whose modem is
 * software: Apple's GeoPort drivers stream the line's samples through the
 * SCC, and on the 840AV the DSP3210 does the modem's work.
 *
 * - DTR rising wakes the adapter, which answers with its ID packet: sync
 *   A5 5A, the ID 0001 (the original adapter), a mode word (4: 4-byte
 *   frames, a sample each way at 8 kHz) and the sum of the four bytes less
 *   one. The driver reads it by DMA or by polling RR0, so the packet goes
 *   out 1 ms after the receiver switches to DMA, or at the first poll.
 * - A5 from the Mac, while the adapter is awake, starts the stream: 32000
 *   bytes a second each way, clocked by the adapter, which runs on the
 *   Mac's sound frames; DTR falling ends it.
 * - The Mac sends 5A, then frames of a control word and a sample, 16-bit
 *   big-endian. Every 80th word has bit 15 set: then bit 0 is the hook
 *   relay. The adapter sends frames of a status word (all clear) and the
 *   line's sample; bit 0 of the sample is the ring detector, pulses at
 *   twice the ring's 20 Hz, which the driver times.
 * - The adapter tells the 840AV it is there on the DSP's BIO3 pin.
 *
 * The line behind it reaches the lines of other emulators (QEMU or Snow,
 * the protocol is the same): those on this computer through a small
 * exchange on 127.0.0.1, UDP ports 47360-47375, and those on other
 * computers through a phone book that gives a number dialled the address
 * of a line, which may take calls on a UDP port of its own. Calls come in
 * only from this computer and from the book's addresses.
 *
 * The datagrams: "SnwL", a kind (1 call, 2 accept, 3 audio, 4 hang up),
 * and for audio a sequence number (32-bit LE) and 16-bit LE samples: the
 * datagram's 40 (5 ms), then those of the two datagrams before it, so up
 * to two lost in a row are made up from the next.
 *
 * Ported from the same author's GeoPort emulation in Snow.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "qemu/error-report.h"
#include "qemu/sockets.h"
#include "qemu/thread.h"
#include "system/reset.h"
#include "hw/char/mac_geoport.h"

#include <math.h>

#define STREAM_RATE     32000       /* bytes a second, each way */
#define STREAM_STEP_NS  (NANOSECONDS_PER_SECOND / STREAM_RATE)
#define RX_ROOM         4           /* the receiver holds a frame */
#define TX_CREDIT_MAX   64          /* until the Mac's DMA streams */
#define TX_CREDIT_LATE  STREAM_RATE /* a second of catching up */
#define TICK_NS         (500 * SCALE_US)
/* how far the stream may run ahead of the DSP */
#define STREAM_LEAD_NS  (500 * SCALE_US)
/*
 * The stream's first byte comes this long after the Mac's A5: the driver
 * sets up its DMA right after sending it, and a byte that came before
 * that would be taken by the receiver's interrupt, which nothing handles
 */
#define STREAM_START_NS (2 * SCALE_MS)

/*
 * Bytes of the stream in a sound frame, each way: 80 frames of 4 bytes.
 * They run FRAME_PHASE bytes behind the frames: the DSP refills the block
 * the PSC's DMA sends from at each frame, and this far behind the DMA
 * never takes a block the DSP is still writing.
 */
#define FRAME_BYTES     320
/*
 * Where in a frame the receive blocks switch: 9 ms in. The DSP reads the
 * block done before the frame, mostly at once, but busy (training a modem)
 * up to some 7.5 ms in; and the switch must still come before the next
 * frame, though the adapter's tick may be half a millisecond late.
 */
#define RX_SWITCH_AT    288
/*
 * The transmit blocks switch just after a frame begins: the DSP writes the
 * next block anywhere in the frame, as soon as the modem code gets to it,
 * so the DMA sends the block of the frame before while the DSP fills the
 * other. Its switches come this much after the receiver's, in the next
 * frame.
 */
#define TX_SWITCH_AFTER (FRAME_BYTES - RX_SWITCH_AT)
#define FRAME_PHASE     160

#define LINE_RATE       8000
/* samples of delay on a call, 120 ms, for the two ends run in bursts */
#define LINE_DELAY      960
#define LINE_INBOX_MAX  4000
/* a far end with nothing for this long is gone or stopped */
#define LINE_WAIT       (2 * LINE_RATE)

#define EXCHANGE_FIRST  47360
#define EXCHANGE_PORTS  16
#define DATAGRAM_SAMPLES 40
#define REDUNDANCY      2
#define LOST_FILL_MAX   (50 * DATAGRAM_SAMPLES)

#define MSG_CALL        1
#define MSG_ACCEPT      2
#define MSG_AUDIO       3
#define MSG_HANGUP      4

#define CONTROL_WORD    0x8000
#define CONTROL_OFF_HOOK 0x0001
#define RING_PULSE      (LINE_RATE / 40)
#define RING_GIVE_UP    (9 * LINE_RATE)

#define GEOPORT_BIO     0x08

#define MAX_TARGETS     8
#define MAX_SIGNALS     8
#define MAX_DIGITS      64

static const uint8_t magic[4] = { 'S', 'n', 'w', 'L' };

/* --- the phone book ---------------------------------------------------- */

/*
 * A text file, a number and an address (host:port) a line, # starts a
 * comment. It is read again at each dial and each call that comes in, so
 * it may be changed while the Mac runs; the addresses are looked up on a
 * thread of their own, as that may take a while.
 */
typedef struct BookEntry {
    char *digits;
    char *address;
    struct sockaddr_in addrs[MAX_TARGETS];
    int naddrs;
} BookEntry;

typedef struct Book {
    char *path;
    QemuMutex lock;
    GPtrArray *entries;         /* of BookEntry, under lock */
    time_t mtime;
    off_t size;
    bool loading;
} Book;

/* what of a number a modem dials: its digits, *, # and A to D */
static char *dialled_digits(const char *number)
{
    GString *s = g_string_new(NULL);

    for (; *number; number++) {
        if (g_ascii_isdigit(*number) || strchr("*#ABCD", *number)) {
            g_string_append_c(s, *number);
        }
    }
    return g_string_free(s, false);
}

static void book_entry_free(gpointer p)
{
    BookEntry *e = p;

    g_free(e->digits);
    g_free(e->address);
    g_free(e);
}

/* the IPv4 addresses of host:port */
static int resolve(const char *address, struct sockaddr_in *out, int max)
{
    g_autofree char *host = g_strdup(address);
    char *colon = strrchr(host, ':');
    struct addrinfo hints = { .ai_family = AF_INET, .ai_socktype = SOCK_DGRAM };
    struct addrinfo *res, *ai;
    int n = 0, err;

    if (!colon || colon == host) {
        warn_report("GeoPort line: %s is no host:port", address);
        return 0;
    }
    *colon = 0;
    err = getaddrinfo(host, colon + 1, &hints, &res);
    if (err) {
        warn_report("GeoPort line: %s not found: %s", address,
                    gai_strerror(err));
        return 0;
    }
    for (ai = res; ai && n < max; ai = ai->ai_next) {
        if (ai->ai_family == AF_INET) {
            memcpy(&out[n++], ai->ai_addr, sizeof(struct sockaddr_in));
        }
    }
    freeaddrinfo(res);
    return n;
}

static void *book_load_thread(void *opaque)
{
    Book *b = opaque;
    g_autofree char *text = NULL;
    g_auto(GStrv) lines = NULL;
    GPtrArray *entries = g_ptr_array_new_with_free_func(book_entry_free);
    int i;

    if (!g_file_get_contents(b->path, &text, NULL, NULL)) {
        warn_report("GeoPort line: can't read the phone book %s", b->path);
    } else {
        lines = g_strsplit(text, "\n", -1);
    }
    for (i = 0; lines && lines[i]; i++) {
        g_auto(GStrv) words = NULL;
        char *hash = strchr(lines[i], '#');
        BookEntry *e;

        if (hash) {
            *hash = 0;
        }
        words = g_strsplit_set(g_strstrip(lines[i]), " \t", -1);
        /* the number, then the address: the last word */
        if (!words[0] || !*words[0]) {
            continue;
        }
        e = g_new0(BookEntry, 1);
        e->digits = dialled_digits(words[0]);
        e->address = g_strdup(words[g_strv_length(words) - 1]);
        if (!*e->digits || g_strv_length(words) < 2) {
            warn_report("GeoPort line: phone book line \"%s\" is no number "
                        "and address", lines[i]);
            book_entry_free(e);
            continue;
        }
        e->naddrs = resolve(e->address, e->addrs, MAX_TARGETS);
        g_ptr_array_add(entries, e);
    }
    qemu_mutex_lock(&b->lock);
    g_ptr_array_unref(b->entries);
    b->entries = entries;
    b->loading = false;
    qemu_mutex_unlock(&b->lock);
    return NULL;
}

/* reads the book again if the file changed */
static void book_refresh(Book *b)
{
    QemuThread thread;
    struct stat st;

    if (!b->path || stat(b->path, &st) < 0) {
        return;
    }
    qemu_mutex_lock(&b->lock);
    if (b->loading || (st.st_mtime == b->mtime && st.st_size == b->size)) {
        qemu_mutex_unlock(&b->lock);
        return;
    }
    b->mtime = st.st_mtime;
    b->size = st.st_size;
    b->loading = true;
    qemu_mutex_unlock(&b->lock);
    qemu_thread_create(&thread, "geoport-book", book_load_thread, b,
                       QEMU_THREAD_DETACHED);
}

/* the addresses of the book's entry for what was dialled; false if none */
static bool book_lookup(Book *b, const char *dialled, char **address,
                        struct sockaddr_in *addrs, int *naddrs)
{
    bool found = false;
    guint i;

    if (!*dialled) {
        return false;
    }
    qemu_mutex_lock(&b->lock);
    for (i = 0; i < b->entries->len; i++) {
        BookEntry *e = g_ptr_array_index(b->entries, i);

        if (!strcmp(e->digits, dialled)) {
            *address = g_strdup(e->address);
            memcpy(addrs, e->addrs, sizeof(e->addrs[0]) * e->naddrs);
            *naddrs = e->naddrs;
            found = true;
            break;
        }
    }
    qemu_mutex_unlock(&b->lock);
    return found;
}

/* whether a call may come from that address: one of the book's */
static bool book_admits(Book *b, const struct sockaddr_in *from)
{
    bool found = false;
    guint i;
    int j;

    qemu_mutex_lock(&b->lock);
    for (i = 0; i < b->entries->len && !found; i++) {
        BookEntry *e = g_ptr_array_index(b->entries, i);

        for (j = 0; j < e->naddrs; j++) {
            if (e->addrs[j].sin_addr.s_addr == from->sin_addr.s_addr) {
                found = true;
            }
        }
    }
    qemu_mutex_unlock(&b->lock);
    return found;
}

/* --- the exchange ------------------------------------------------------ */

typedef enum {
    SIG_CALL, SIG_ACCEPT, SIG_HANGUP,
} SignalKind;

typedef struct Signal {
    SignalKind kind;
    struct sockaddr_in from;
    bool net;
} Signal;

#define SOCK_NONE   (-1)        /* not bound yet */
#define SOCK_FAILED (-2)

typedef struct Exchange {
    Book *book;
    uint16_t listen_port;
    int sock;                   /* on 127.0.0.1, an exchange port */
    int net;                    /* on all interfaces, for other computers */
    uint16_t sock_port, net_port;
    bool has_peer, peer_net;
    struct sockaddr_in peer;
    /* the addresses of the book's number being called, while it rings */
    bool has_target;
    struct sockaddr_in target[MAX_TARGETS];
    int ntarget;
    /* samples from the far end */
    int16_t inbox[LINE_INBOX_MAX];
    int in_head, in_count;
    bool primed;
    uint32_t starved;
    int16_t outbox[DATAGRAM_SAMPLES];
    int nout;
    /* the samples of the last datagrams sent, the latest first */
    int16_t sent[REDUNDANCY][DATAGRAM_SAMPLES];
    int nsent;
    uint32_t tx_seq;
    bool has_rx_seq;
    uint32_t rx_seq;
    uint64_t lost;
    uint64_t starved_total, rx_datagrams, tx_datagrams;
    bool dropped_warned;
    Signal signals[MAX_SIGNALS];
    int nsignals;
} Exchange;

static bool is_loopback(const struct sockaddr_in *a)
{
    return (ntohl(a->sin_addr.s_addr) >> 24) == 127;
}

static bool same_addr(const struct sockaddr_in *a, const struct sockaddr_in *b)
{
    return a->sin_addr.s_addr == b->sin_addr.s_addr && a->sin_port == b->sin_port;
}

static const char *addr_str(const struct sockaddr_in *a, char *buf, size_t n)
{
    char ip[INET_ADDRSTRLEN];

    inet_ntop(AF_INET, &a->sin_addr, ip, sizeof(ip));
    snprintf(buf, n, "%s:%u", ip, ntohs(a->sin_port));
    return buf;
}

static int udp_bind(uint32_t ip, uint16_t port, uint16_t *bound)
{
    struct sockaddr_in a = { .sin_family = AF_INET };
    socklen_t len = sizeof(a);
    int fd = qemu_socket(AF_INET, SOCK_DGRAM, 0);

    if (fd < 0) {
        return -1;
    }
    a.sin_addr.s_addr = htonl(ip);
    a.sin_port = htons(port);
    if (bind(fd, (struct sockaddr *)&a, sizeof(a)) < 0 ||
        !qemu_set_blocking(fd, false, NULL) ||
        getsockname(fd, (struct sockaddr *)&a, &len) < 0) {
        close(fd);
        return -1;
    }
    *bound = ntohs(a.sin_port);
    return fd;
}

static bool exchange_port(uint16_t p)
{
    return p >= EXCHANGE_FIRST && p < EXCHANGE_FIRST + EXCHANGE_PORTS;
}

static int ex_socket(Exchange *ex)
{
    int p;

    if (ex->sock == SOCK_NONE) {
        ex->sock = SOCK_FAILED;
        for (p = EXCHANGE_FIRST; p < EXCHANGE_FIRST + EXCHANGE_PORTS; p++) {
            int fd = udp_bind(INADDR_LOOPBACK, p, &ex->sock_port);

            if (fd >= 0) {
                ex->sock = fd;
                info_report("GeoPort line: on the exchange at 127.0.0.1:%u",
                            ex->sock_port);
                break;
            }
        }
        if (ex->sock == SOCK_FAILED) {
            warn_report("GeoPort line: no exchange port free");
        }
    }
    return ex->sock;
}

/* the socket for other computers: on the listen port, or any to call out */
static int ex_net_socket(Exchange *ex)
{
    uint16_t port = ex->listen_port;

    if (ex->net == SOCK_NONE) {
        if (exchange_port(port)) {
            warn_report("GeoPort line: UDP port %u is the exchange's: calls "
                        "from other computers can't come in", port);
            port = 0;
        }
        ex->net = udp_bind(INADDR_ANY, port, &ex->net_port);
        if (ex->net < 0) {
            ex->net = SOCK_FAILED;
            warn_report("GeoPort line: can't take calls on UDP port %u: %s",
                        port, strerror(errno));
        } else if (port) {
            info_report("GeoPort line: takes calls from the phone book's "
                        "addresses on UDP port %u", ex->net_port);
        }
    }
    return ex->net;
}

static void ex_open(Exchange *ex)
{
    ex_socket(ex);
    if (ex->listen_port) {
        ex_net_socket(ex);
    }
}

static void ex_send(Exchange *ex, const struct sockaddr_in *to, bool net,
                    uint8_t kind, const uint8_t *payload, size_t len)
{
    uint8_t msg[5 + 4 + 2 * DATAGRAM_SAMPLES * (1 + REDUNDANCY)];
    int fd = net ? ex_net_socket(ex) : ex_socket(ex);

    if (fd < 0 || len > sizeof(msg) - 5) {
        return;
    }
    memcpy(msg, magic, 4);
    msg[4] = kind;
    if (len) {
        memcpy(msg + 5, payload, len);
    }
    sendto(fd, msg, 5 + len, 0, (const struct sockaddr *)to, sizeof(*to));
}

/* calls the number dialled: the book's line, or every other line here */
static void ex_call(Exchange *ex, const char *dialled)
{
    g_autofree char *address = NULL;
    struct sockaddr_in to = { .sin_family = AF_INET };
    int i, p;

    if (ex->book && book_lookup(ex->book, dialled, &address, ex->target,
                                &ex->ntarget)) {
        if (!ex->ntarget) {
            warn_report("GeoPort line: no address for %s", address);
        }
        for (i = 0; i < ex->ntarget; i++) {
            ex_send(ex, &ex->target[i], true, MSG_CALL, NULL, 0);
        }
        ex->has_target = true;
        return;
    }
    ex->has_target = false;
    if (ex_socket(ex) < 0) {
        return;
    }
    to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    for (p = EXCHANGE_FIRST; p < EXCHANGE_FIRST + EXCHANGE_PORTS; p++) {
        if (p != ex->sock_port) {
            to.sin_port = htons(p);
            ex_send(ex, &to, false, MSG_CALL, NULL, 0);
        }
    }
}

/* whether a line that answers is the one called */
static bool ex_expects(Exchange *ex, const struct sockaddr_in *from, bool net)
{
    int i;

    if (!ex->has_target) {
        return is_loopback(from);
    }
    for (i = 0; net && i < ex->ntarget; i++) {
        if (ex->target[i].sin_addr.s_addr == from->sin_addr.s_addr) {
            return true;
        }
    }
    return false;
}

/* whether datagrams from there are this line's own */
static bool ex_own_address(Exchange *ex, const struct sockaddr_in *from)
{
    uint16_t port = ntohs(from->sin_port);

    return is_loopback(from) &&
           ((ex->sock >= 0 && port == ex->sock_port) ||
            (ex->net >= 0 && port == ex->net_port));
}

static bool ex_admits(Exchange *ex, const struct sockaddr_in *from)
{
    return is_loopback(from) || (ex->book && book_admits(ex->book, from));
}

static void ex_connect(Exchange *ex, const struct sockaddr_in *peer, bool net)
{
    ex->has_peer = true;
    ex->peer = *peer;
    ex->peer_net = net;
    ex->has_target = false;
    ex->in_head = ex->in_count = 0;
    ex->primed = false;
    ex->starved = 0;
    ex->nout = 0;
    ex->nsent = 0;
    ex->tx_seq = 0;
    ex->has_rx_seq = false;
    ex->lost = 0;
    ex->dropped_warned = false;
}

static void ex_call_ended(Exchange *ex)
{
    if (ex->lost) {
        info_report("GeoPort line: %" PRIu64 " datagrams from the far end "
                    "were lost on the call", ex->lost);
    }
}

static void ex_hang_up(Exchange *ex)
{
    if (ex->has_peer) {
        ex->has_peer = false;
        ex_send(ex, &ex->peer, ex->peer_net, MSG_HANGUP, NULL, 0);
        ex_call_ended(ex);
    }
}

static void ex_signal(Exchange *ex, SignalKind kind,
                      const struct sockaddr_in *from, bool net)
{
    if (ex->nsignals < MAX_SIGNALS) {
        ex->signals[ex->nsignals++] = (Signal){ kind, *from, net };
    }
}

static void ex_inbox_push(Exchange *ex, const int16_t *v, int n, bool zero)
{
    int i;

    for (i = 0; i < n; i++) {
        if (ex->in_count == LINE_INBOX_MAX) {
            /* full: the oldest goes */
            ex->in_head = (ex->in_head + 1) % LINE_INBOX_MAX;
            ex->in_count--;
            if (!ex->dropped_warned) {
                ex->dropped_warned = true;
                warn_report("GeoPort line: samples from the far end dropped");
            }
        }
        ex->inbox[(ex->in_head + ex->in_count) % LINE_INBOX_MAX] =
            zero ? 0 : v[i];
        ex->in_count++;
    }
}

static void ex_audio(Exchange *ex, const uint8_t *msg, size_t len)
{
    int16_t samples[DATAGRAM_SAMPLES * (1 + REDUNDANCY)];
    int nblocks, i;
    uint32_t seq;

    if (len < 9) {
        return;
    }
    seq = ldl_le_p(msg + 5);
    nblocks = MIN((int)(len - 9) / (2 * DATAGRAM_SAMPLES), 1 + REDUNDANCY);
    if (nblocks < 1) {
        return;
    }
    for (i = 0; i < nblocks * DATAGRAM_SAMPLES; i++) {
        samples[i] = lduw_le_p(msg + 9 + 2 * i);
    }
    if (ex->has_rx_seq) {
        uint32_t ahead = seq - ex->rx_seq;
        uint32_t carried, silent;

        if (ahead >= 1u << 31) {
            return;             /* late, its place already filled */
        }
        /*
         * Those that didn't come, oldest first: silence for those this one
         * doesn't carry (up to LOST_FILL_MAX; the line waits for the rest),
         * then the ones it carries
         */
        carried = MIN(ahead, (uint32_t)nblocks - 1);
        silent = ahead - carried;
        ex_inbox_push(ex, NULL,
                      MIN(silent, LOST_FILL_MAX / DATAGRAM_SAMPLES) *
                      DATAGRAM_SAMPLES, true);
        ex->lost += silent;
        for (i = carried; i >= 1; i--) {
            ex_inbox_push(ex, samples + i * DATAGRAM_SAMPLES,
                          DATAGRAM_SAMPLES, false);
        }
    }
    ex->rx_datagrams++;
    ex->has_rx_seq = true;
    ex->rx_seq = seq + 1;
    ex_inbox_push(ex, samples, DATAGRAM_SAMPLES, false);
}

static void ex_datagram(Exchange *ex, const uint8_t *msg, size_t len,
                        const struct sockaddr_in *from, bool net)
{
    bool from_peer = ex->has_peer && same_addr(&ex->peer, from);
    char buf[32];

    if (len < 5 || memcmp(msg, magic, 4)) {
        return;
    }
    switch (msg[4]) {
    case MSG_CALL:
        if (ex_own_address(ex, from)) {
            break;              /* its own call */
        }
        if (ex_admits(ex, from)) {
            ex_signal(ex, SIG_CALL, from, net);
        } else {
            info_report("GeoPort line: a call from %s, not in the phone book",
                        addr_str(from, buf, sizeof(buf)));
        }
        break;
    case MSG_ACCEPT:
        if (ex_expects(ex, from, net) || from_peer) {
            ex_signal(ex, SIG_ACCEPT, from, net);
        } else {
            /* a line that wasn't called: tell it to hang up */
            ex_send(ex, from, net, MSG_HANGUP, NULL, 0);
        }
        break;
    case MSG_HANGUP:
        if (from_peer) {
            ex->has_peer = false;
            ex_call_ended(ex);
            ex_signal(ex, SIG_HANGUP, from, net);
        }
        break;
    case MSG_AUDIO:
        if (from_peer) {
            ex_audio(ex, msg, len);
        }
        break;
    }
}

/* takes what came in */
static void ex_poll(Exchange *ex)
{
    uint8_t buf[2048];
    struct sockaddr_in from;
    socklen_t flen;
    ssize_t n;
    int net, fd;

    for (net = 0; net < 2; net++) {
        fd = net ? ex->net : ex->sock;
        while (fd >= 0) {
            flen = sizeof(from);
            n = recvfrom(fd, buf, sizeof(buf), 0, (struct sockaddr *)&from,
                         &flen);
            if (n < 0) {
                break;
            }
            if (from.sin_family == AF_INET) {
                ex_datagram(ex, buf, n, &from, net);
            }
        }
    }
}

/* a sample from this end */
static void ex_put(Exchange *ex, int16_t v)
{
    uint8_t payload[4 + 2 * DATAGRAM_SAMPLES * (1 + REDUNDANCY)];
    int i, j, k = 4;

    if (!ex->has_peer) {
        return;
    }
    ex->outbox[ex->nout++] = v;
    if (ex->nout < DATAGRAM_SAMPLES) {
        return;
    }
    ex->nout = 0;
    stl_le_p(payload, ex->tx_seq);
    for (i = 0; i < DATAGRAM_SAMPLES; i++, k += 2) {
        stw_le_p(payload + k, ex->outbox[i]);
    }
    for (j = 0; j < ex->nsent; j++) {
        for (i = 0; i < DATAGRAM_SAMPLES; i++, k += 2) {
            stw_le_p(payload + k, ex->sent[j][i]);
        }
    }
    memmove(ex->sent[1], ex->sent[0],
            sizeof(ex->sent[0]) * (REDUNDANCY - 1));
    memcpy(ex->sent[0], ex->outbox, sizeof(ex->outbox));
    ex->nsent = MIN(ex->nsent + 1, REDUNDANCY);
    ex->tx_seq++;
    ex->tx_datagrams++;
    ex_send(ex, &ex->peer, ex->peer_net, MSG_AUDIO, payload, k);
}

/*
 * A sample from the far end, LINE_DELAY behind. Both ends run on their
 * host's clock, so the samples come as fast as they go; with none there,
 * the far end fell behind for a moment, and the line goes on with
 * silence. A far end that sent nothing for LINE_WAIT is gone or stopped:
 * the line waits for the delay to fill again.
 */
static int16_t ex_take(Exchange *ex)
{
    int16_t v;

    if (!ex->primed) {
        if (ex->in_count < LINE_DELAY) {
            return 0;
        }
        ex->primed = true;
        ex->starved = 0;
    }
    if (!ex->in_count) {
        ex->starved_total++;
        if (++ex->starved == LINE_WAIT) {
            if (ex->has_peer) {
                warn_report("GeoPort line: no samples from the far end for "
                            "2 s");
            }
            ex->primed = false;
        }
        return 0;
    }
    ex->starved = 0;
    v = ex->inbox[ex->in_head];
    ex->in_head = (ex->in_head + 1) % LINE_INBOX_MAX;
    ex->in_count--;
    return v;
}

static void ex_close(Exchange *ex)
{
    ex_hang_up(ex);
    if (ex->sock >= 0) {
        close(ex->sock);
    }
    if (ex->net >= 0) {
        close(ex->net);
    }
    ex->sock = ex->net = SOCK_NONE;
}

/* --- the line ---------------------------------------------------------- */

typedef enum {
    LINE_DIAL_TONE,
    LINE_IDLE,                  /* on-hook, no call */
    LINE_RINGING,               /* on-hook, a call coming in */
    LINE_DIALLING,              /* digits came; ringback when they stop */
    LINE_RINGBACK,
    LINE_CONNECTED,
    LINE_SILENT,                /* the far end hung up */
} LineState;

static const char *const line_state_names[] = {
    "dial tone", "on-hook", "ringing", "dialling", "ringback", "connected",
    "far end hung up",
};

/* a DTMF detector: Goertzel filters over blocks of 205 samples */
#define DTMF_N 205

typedef struct Dtmf {
    int16_t block[DTMF_N];
    int n;
    char last, held;            /* the digit the last block heard, 0: none */
    char digits[MAX_DIGITS + 1];
    int ndigits;
    uint32_t since_digit;
} Dtmf;

typedef struct Line {
    Exchange ex;
    LineState state;
    int off_hook;               /* the Mac's hook relay: -1 not told yet */
    bool has_caller, caller_net;
    struct sockaddr_in caller;
    uint32_t caller_t;          /* the sample of its last call */
    uint32_t t;                 /* samples since the state began */
    Dtmf dtmf;
    uint16_t sample;            /* the rx frame being sent */
    uint32_t noise;
    int16_t echo[8];
    int necho;
} Line;

static double goertzel(const int16_t *x, int n, double f)
{
    double k = 2.0 * cos(2.0 * M_PI * f / LINE_RATE);
    double a = 0, b = 0, t;
    int i;

    for (i = 0; i < n; i++) {
        t = x[i] + k * a - b;
        b = a;
        a = t;
    }
    return 2.0 * (a * a + b * b - k * a * b) / ((double)n * n);
}

/* takes a sample; returns a digit when one starts, else 0 */
static char dtmf_feed(Dtmf *d, int16_t v)
{
    static const double low[4] = { 697, 770, 852, 941 };
    static const double high[4] = { 1209, 1336, 1477, 1633 };
    static const char keys[4][4] = {
        { '1', '2', '3', 'A' }, { '4', '5', '6', 'B' },
        { '7', '8', '9', 'C' }, { '*', '0', '#', 'D' },
    };
    double ms = 0, p, plo = 0, phi = 0;
    int i, lo = 0, hi = 0;
    char now, prev;

    if (d->since_digit < UINT32_MAX) {
        d->since_digit++;
    }
    d->block[d->n++] = v;
    if (d->n < DTMF_N) {
        return 0;
    }
    d->n = 0;
    for (i = 0; i < DTMF_N; i++) {
        ms += (double)d->block[i] * d->block[i];
    }
    ms /= DTMF_N;
    for (i = 0; i < 4; i++) {
        p = goertzel(d->block, DTMF_N, low[i]);
        if (p > plo) {
            plo = p;
            lo = i;
        }
        p = goertzel(d->block, DTMF_N, high[i]);
        if (p > phi) {
            phi = p;
            hi = i;
        }
    }
    now = (ms > 300.0 * 300.0 && plo + phi > 0.25 * ms && plo > 0.08 * ms &&
           phi > 0.08 * ms) ? keys[lo][hi] : 0;
    prev = d->last;
    d->last = now;
    /* two blocks alike make a digit; a gap between digits */
    if (now && now == prev && d->held != now) {
        d->held = now;
        d->since_digit = 0;
        if (d->ndigits < MAX_DIGITS) {
            d->digits[d->ndigits++] = now;
            d->digits[d->ndigits] = 0;
        }
        return now;
    }
    if (!now && !prev) {
        d->held = 0;
    }
    return 0;
}

static void dtmf_reset(Dtmf *d)
{
    memset(d, 0, sizeof(*d));
}

static Line *line_new(Book *book, uint16_t listen_port)
{
    Line *l = g_new0(Line, 1);

    l->ex.book = book;
    l->ex.listen_port = listen_port;
    l->ex.sock = l->ex.net = SOCK_NONE;
    l->state = LINE_DIAL_TONE;
    l->off_hook = -1;
    l->noise = 1;
    return l;
}

static void line_free(Line *l)
{
    if (l) {
        ex_close(&l->ex);
        g_free(l);
    }
}

static int16_t sat16(int v)
{
    return v > INT16_MAX ? INT16_MAX : v < INT16_MIN ? INT16_MIN : v;
}

static int16_t tone(uint32_t t, double f1, double f2)
{
    double s = (double)t / LINE_RATE;

    return (int16_t)((sin(2 * M_PI * f1 * s) + sin(2 * M_PI * f2 * s)) * 4000);
}

static void line_set_state(Line *l, LineState state)
{
    l->state = state;
    l->t = 0;
}

/* the Mac's control word */
static void line_control(Line *l, uint16_t word)
{
    char buf[32];
    bool off;

    if (!(word & CONTROL_WORD)) {
        return;
    }
    off = word & CONTROL_OFF_HOOK;
    if (l->off_hook == off) {
        return;
    }
    l->off_hook = off;
    if (off) {
        if (l->state == LINE_RINGING && l->has_caller) {
            l->has_caller = false;
            info_report("GeoPort line: answered the call from %s",
                        addr_str(&l->caller, buf, sizeof(buf)));
            ex_connect(&l->ex, &l->caller, l->caller_net);
            ex_send(&l->ex, &l->caller, l->caller_net, MSG_ACCEPT, NULL, 0);
            l->state = LINE_CONNECTED;
        } else if (l->state == LINE_IDLE) {
            line_set_state(l, LINE_DIAL_TONE);
            dtmf_reset(&l->dtmf);
        }
    } else {
        /* hung up: a call, or one being dialled */
        ex_hang_up(&l->ex);
        l->ex.has_target = false;
        l->has_caller = false;
        line_set_state(l, LINE_IDLE);
    }
}

/* what came from the exchange, every datagram's worth of samples */
static void line_poll(Line *l)
{
    char buf[32];
    int i, n;

    /* on the exchange from the first sample, to be called */
    ex_open(&l->ex);
    if (l->t % DATAGRAM_SAMPLES) {
        return;
    }
    if (l->ex.book && l->t % LINE_RATE == 0) {
        book_refresh(l->ex.book);
    }
    ex_poll(&l->ex);
    n = l->ex.nsignals;
    l->ex.nsignals = 0;
    for (i = 0; i < n; i++) {
        Signal *sig = &l->ex.signals[i];

        addr_str(&sig->from, buf, sizeof(buf));
        switch (sig->kind) {
        case SIG_CALL:
            if (l->state == LINE_IDLE) {
                /* ringing on-hook, till the Mac answers */
                info_report("GeoPort line: a call from %s, ringing", buf);
                line_set_state(l, LINE_RINGING);
                l->has_caller = true;
                l->caller = sig->from;
                l->caller_net = sig->net;
                l->caller_t = 0;
            } else if (l->state == LINE_RINGING) {
                if (l->has_caller && same_addr(&l->caller, &sig->from)) {
                    l->caller_t = l->t;
                }
            } else if (l->state == LINE_DIAL_TONE ||
                       l->state == LINE_SILENT) {
                /* off-hook, or a Mac that doesn't tell: put through */
                info_report("GeoPort line: a call from %s, put through", buf);
                ex_connect(&l->ex, &sig->from, sig->net);
                ex_send(&l->ex, &sig->from, sig->net, MSG_ACCEPT, NULL, 0);
                l->state = LINE_CONNECTED;
            }
            break;
        case SIG_ACCEPT:
            if (l->state == LINE_RINGBACK) {
                info_report("GeoPort line: %s answered", buf);
                ex_connect(&l->ex, &sig->from, sig->net);
                l->state = LINE_CONNECTED;
            } else if (!(l->ex.has_peer && same_addr(&l->ex.peer, &sig->from))) {
                /* a second line answered too late */
                ex_send(&l->ex, &sig->from, sig->net, MSG_HANGUP, NULL, 0);
            }
            break;
        case SIG_HANGUP:
            info_report("GeoPort line: the far end hung up");
            l->state = LINE_SILENT;
            break;
        }
    }
}

static int16_t line_next_clean(Line *l)
{
    g_autofree char *address = NULL;
    struct sockaddr_in addrs[MAX_TARGETS];
    uint32_t ring;
    int n;

    l->t++;
    line_poll(l);
    switch (l->state) {
    case LINE_CONNECTED:
        return ex_take(&l->ex);
    case LINE_SILENT:
    case LINE_IDLE:
        return 0;
    case LINE_RINGING:
        if (!l->has_caller || l->t - l->caller_t > RING_GIVE_UP) {
            info_report("GeoPort line: the caller gave up");
            l->has_caller = false;
            line_set_state(l, LINE_IDLE);
        }
        return 0;
    case LINE_DIAL_TONE:
        return tone(l->t, 350, 440);
    case LINE_DIALLING:
        /* 3 s after the last digit, the far end rings */
        if (l->dtmf.since_digit > 3 * LINE_RATE) {
            if (l->ex.book) {
                book_refresh(l->ex.book);
            }
            if (l->ex.book && book_lookup(l->ex.book, l->dtmf.digits,
                                          &address, addrs, &n)) {
                info_report("GeoPort line: dialled %s, calling %s",
                            l->dtmf.digits, address);
            } else {
                info_report("GeoPort line: dialled %s", l->dtmf.digits);
            }
            line_set_state(l, LINE_RINGBACK);
        }
        return 0;
    case LINE_RINGBACK:
        /* 2 s on, 4 s off; each ring calls the other lines again */
        ring = l->t % (6 * LINE_RATE);
        if (ring == 1) {
            ex_call(&l->ex, l->dtmf.digits);
        }
        return ring < 2 * LINE_RATE ? tone(l->t, 440, 480) : 0;
    }
    return 0;
}

/*
 * The next sample to the Mac, with the echo and the faint noise of a real
 * line: the modem's software measures the line's levels, and a level of
 * exactly 0 hangs its DSP code. Bit 0 is the ring detector.
 */
static int16_t line_next(Line *l)
{
    const int noise = 128;
    int16_t v = line_next_clean(l);
    /* the hybrid's echo of what the Mac sends, 1 ms on, at -20 dB */
    int16_t echo = l->necho == 8 ? l->echo[0] / 10 : 0;
    bool ring;
    int n;

    l->noise = l->noise * 1103515245u + 12345u;
    n = ((int)((l->noise >> 16) & 0xffff) * (2 * noise + 1) >> 16) - noise;
    v = sat16(sat16(v + echo) + n);
    ring = l->state == LINE_RINGING && l->t % (6 * LINE_RATE) < 2 * LINE_RATE &&
           l->t % RING_PULSE < RING_PULSE / 2;
    return (v & ~1) | ring;
}

/* a sample from the Mac */
static void line_heard(Line *l, int16_t v)
{
    char d;

    if (l->necho == 8) {
        memmove(l->echo, l->echo + 1, sizeof(l->echo[0]) * 7);
        l->echo[7] = v;
    } else {
        l->echo[l->necho++] = v;
    }
    if (l->state == LINE_CONNECTED) {
        ex_put(&l->ex, v);
        return;
    }
    d = dtmf_feed(&l->dtmf, v);
    if (!d) {
        return;
    }
    switch (l->state) {
    case LINE_DIAL_TONE:
        line_set_state(l, LINE_DIALLING);
        break;
    case LINE_RINGBACK:
    case LINE_SILENT:
        /*
         * dialling again while it rings, or after the far end hung up,
         * without the modem letting go of the line: a new number
         */
        l->dtmf.digits[0] = d;
        l->dtmf.digits[1] = 0;
        l->dtmf.ndigits = 1;
        l->ex.has_target = false;
        line_set_state(l, LINE_DIALLING);
        break;
    default:
        break;
    }
}

/* --- the adapter ------------------------------------------------------- */

typedef enum {
    REPLY_NONE, REPLY_UNREAD, REPLY_AT,
} Reply;

struct MacGeoPort {
    ESCCState *escc;
    MacPSCState *psc;
    QEMUTimer *timer;
    Book *book;
    uint16_t listen_port;

    bool awake;                 /* DTR is high */
    Reply reply;
    int64_t reply_at;
    bool streaming;
    int64_t stream_from;        /* when its first byte comes */
    int64_t next;               /* the stream's next byte, off the frames */
    uint32_t tx_credit;
    uint32_t phase;
    int tx_pos;                 /* in the Mac's frame; -1 till the 5A */
    uint8_t tx_ctl, tx_hi;
    Line *line;
    /* the Mac's sound frames clock the stream */
    bool has_frame;
    int64_t frame_at, frame_period;
    uint64_t frame_target, made_due;
    uint32_t rx_pending;        /* due, but the receiver had no room */
    bool rx_drop;               /* the receiver had no room for a frame */
    bool aligned;               /* the DMA blocks are placed in the frames */
    uint32_t tx_extra;          /* tx credit given to place them */
    uint32_t tx_hold;           /* tx credit held back to place them */
    bool tx_aligned;
    uint64_t rx_lost;
    int64_t holding_since;      /* a frame waits for the far end since */
    uint64_t holds;             /* times a frame waited */
    uint64_t rx_bytes, tx_bytes;    /* of the stream, each way */
};

/* the ID packet, for the original adapter, mode 4 */
static const uint8_t id_packet[7] = {
    0xa5, 0x5a, 0x00, 0x01, 0x00, 0x04, (uint8_t)(0xff + 0x01 + 0x04),
};

static void geoport_dtr(void *opaque, bool high)
{
    MacGeoPort *gp = opaque;

    if (high && !gp->awake) {
        gp->reply = REPLY_UNREAD;
    } else if (!high) {
        gp->streaming = false;
        gp->tx_credit = 0;
        /* the modem let go of the line */
        if (gp->line) {
            ex_hang_up(&gp->line->ex);
        }
        /* a wake-up nobody looked at goes unanswered */
        if (gp->reply == REPLY_UNREAD) {
            gp->reply = REPLY_NONE;
        }
    }
    gp->awake = high;
}

/* the receiver went to DMA: the ID packet follows 1 ms on */
static void geoport_rx_dma(void *opaque)
{
    MacGeoPort *gp = opaque;

    if (gp->reply == REPLY_UNREAD) {
        gp->reply = REPLY_AT;
        gp->reply_at = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SCALE_MS;
    }
}

/* the receiver came on: the stream goes on from the start of a frame */
static void geoport_rx_on(void *opaque)
{
    MacGeoPort *gp = opaque;

    gp->phase = ROUND_UP(gp->phase, 4) % 32000;
}

/* the driver polls RR0: the ID packet comes now */
static void geoport_rr0_read(void *opaque)
{
    MacGeoPort *gp = opaque;

    if (gp->awake && gp->reply == REPLY_UNREAD) {
        gp->reply = REPLY_NONE;
        escc_push_rx(gp->escc, escc_chn_a, id_packet, sizeof(id_packet));
    }
}

/* a byte of the stream from the Mac: frames of its control word and sample */
static void geoport_stream_byte(MacGeoPort *gp, uint8_t val)
{
    if (gp->tx_pos < 0) {
        if (val == 0x5a) {
            gp->tx_pos = 0;
        }
        return;
    }
    switch (gp->tx_pos) {
    case 0:
        gp->tx_ctl = val;
        break;
    case 1:
        line_control(gp->line, gp->tx_ctl << 8 | val);
        break;
    case 2:
        gp->tx_hi = val;
        break;
    case 3:
        line_heard(gp->line, (int16_t)(gp->tx_hi << 8 | val));
        break;
    }
    gp->tx_pos = (gp->tx_pos + 1) % 4;
}

static void geoport_tx(void *opaque, uint8_t val)
{
    MacGeoPort *gp = opaque;

    if (gp->streaming) {
        gp->tx_bytes++;
        geoport_stream_byte(gp, val);
    } else if (gp->awake && val == 0xa5) {
        gp->streaming = true;
        gp->stream_from = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                          STREAM_START_NS;
        gp->next = gp->stream_from;
        gp->made_due = 0;
        gp->rx_pending = 0;
        gp->aligned = false;
        gp->tx_extra = 0;
        gp->tx_hold = 0;
        gp->tx_aligned = false;
        gp->tx_pos = -1;
        line_free(gp->line);
        gp->line = line_new(gp->book, gp->listen_port);
    }
}

/* whether the adapter's clock lets one more byte out of the Mac */
static bool geoport_tx_credit(void *opaque)
{
    MacGeoPort *gp = opaque;

    if (gp->tx_extra) {
        gp->tx_extra--;
        return true;
    }
    if (!gp->tx_credit) {
        return false;
    }
    gp->tx_credit--;
    return true;
}

/*
 * A sound frame of the Mac began at @now, @period_ns after the last one if the
 * sound engine ran on (it starts over when the Mac sets it up again)
 */
static void geoport_frame(void *opaque, int64_t now, int64_t period_ns)
{
    MacGeoPort *gp = opaque;

    if (gp->has_frame) {
        gp->frame_target += FRAME_BYTES;
    }
    gp->frame_period = period_ns;
    gp->has_frame = true;
    gp->frame_at = now;

    /*
     * The DSP reads the receive block the DMA just finished, and writes
     * the transmit block it sends next, early in each frame; the DMA must
     * not switch blocks near then. The adapter's clock has no tie to the
     * frames: where the switches fall depends on when the driver's DMA
     * took its first byte. Once it has, a few frames of the stream go at
     * once, both ways, so the switches come RX_SWITCH_AT into the frames.
     * They come earlier, never later, so a block the DSP is to read next
     * is still done before the frame it reads it in.
     */
    if (gp->streaming && !gp->aligned) {
        int left = mac_psc_scc_rx_left(gp->psc);

        if (left >= 0 && left < FRAME_BYTES) {
            int until = left - escc_rx_held(gp->escc, escc_chn_a);
            uint32_t ahead = (((until - RX_SWITCH_AT) % FRAME_BYTES) +
                              FRAME_BYTES) % FRAME_BYTES & ~3u;

            gp->rx_pending += ahead;
            gp->aligned = true;
        }
    }
    /*
     * The driver starts its transmit DMA after, and the credit it finds
     * takes it ahead at once. Its switches come TX_SWITCH_AFTER the
     * receiver's: it moves to them by the nearer way, less than half a
     * frame, so the blocks keep their turns.
     */
    if (gp->streaming && gp->aligned && !gp->tx_aligned) {
        int rx_left = mac_psc_scc_rx_left(gp->psc);
        int tx_left = mac_psc_scc_tx_left(gp->psc);

        if (rx_left >= 0 && tx_left >= 0) {
            int rx_until = rx_left - escc_rx_held(gp->escc, escc_chn_a) -
                           (int)gp->rx_pending;
            int tx_until = tx_left - (int)gp->tx_credit - (int)gp->tx_extra;
            int d = (((tx_until - rx_until - TX_SWITCH_AFTER) % FRAME_BYTES) +
                     FRAME_BYTES) % FRAME_BYTES;

            if (d > FRAME_BYTES / 2) {
                gp->tx_hold += (FRAME_BYTES - d) & ~3u;
            } else {
                gp->tx_extra += d & ~3u;
            }
            gp->tx_aligned = true;
        }
    }
}

/* the bytes due by @now from the frame clock; false without one */
static bool geoport_frame_due(MacGeoPort *gp, int64_t now, uint64_t *due)
{
    int64_t shift, since;
    uint64_t base, into;

    if (!gp->has_frame || gp->frame_period <= 0) {
        return false;
    }
    shift = muldiv64(FRAME_PHASE, gp->frame_period, FRAME_BYTES);
    if (now - gp->frame_at >= shift) {
        base = gp->frame_target;
        since = now - gp->frame_at - shift;
    } else {
        base = gp->frame_target >= FRAME_BYTES ?
               gp->frame_target - FRAME_BYTES : 0;
        since = now - gp->frame_at + gp->frame_period - shift;
    }
    into = muldiv64(since, FRAME_BYTES, gp->frame_period);
    *due = base + MIN(into, FRAME_BYTES);
    return true;
}

/* the next byte of the stream to the Mac */
static uint8_t geoport_rx_byte(MacGeoPort *gp)
{
    uint8_t b;

    if (gp->phase % 4 == 0) {
        gp->line->sample = line_next(gp->line);
    }
    switch (gp->phase % 4) {
    case 2:
        b = gp->line->sample >> 8;
        break;
    case 3:
        b = gp->line->sample;
        break;
    default:
        b = 0;                  /* the status word: all clear */
    }
    gp->phase = (gp->phase + 1) % 32000;
    return b;
}

/* the stream, both ways, up to @now */
static void geoport_pump(MacGeoPort *gp, int64_t now)
{
    uint8_t buf[4];
    uint64_t target;
    uint32_t due = 0, tx_due;
    int held, n, i;

    if (gp->streaming && now >= gp->stream_from) {
        if (geoport_frame_due(gp, now, &target)) {
            if (!gp->made_due) {
                gp->made_due = MAX(target, 1);
            }
            due = target > gp->made_due ? target - gp->made_due : 0;
            gp->made_due += due;
            gp->next = now;
        } else {
            while (gp->next + STREAM_STEP_NS <= now) {
                gp->next += STREAM_STEP_NS;
                due++;
            }
        }
        /*
         * The adapter clocks the Mac's bytes out as it clocks its own in.
         * When the machine falls behind, the frames and the bytes they are
         * due catch up at once, and the DMA must take every one of them:
         * a byte left out would move its block switches in the frames.
         */
        if (gp->tx_hold) {
            uint32_t held_back = MIN(gp->tx_hold, due);

            gp->tx_hold -= held_back;
            tx_due = due - held_back;
        } else {
            tx_due = due;
        }
        gp->tx_credit = MIN(gp->tx_credit + tx_due,
                            mac_psc_scc_tx_streaming(gp->psc) ?
                            TX_CREDIT_LATE : TX_CREDIT_MAX);
        gp->rx_pending += due;
        /*
         * The receiver's DMA takes each frame as it comes. The adapter
         * sends on regardless: a frame that finds the receiver full is
         * lost, as before the driver starts its DMA. So the DMA fills its
         * blocks at the adapter's pace from the moment it starts, which
         * the DSP counts on: the driver tells it the frame to begin
         * reading in.
         */
        while (gp->rx_pending && gp->streaming) {
            if (gp->phase % 4 == 0) {
                held = escc_rx_held(gp->escc, escc_chn_a);
                gp->rx_drop = held + 4 > RX_ROOM;
            }
            n = MIN(4 - gp->phase % 4, gp->rx_pending);
            for (i = 0; i < n; i++) {
                buf[i] = geoport_rx_byte(gp);
            }
            gp->rx_pending -= n;
            if (gp->rx_drop) {
                gp->rx_lost += n;
                continue;
            }
            gp->rx_bytes += n;
            escc_push_rx(gp->escc, escc_chn_a, buf, n);
        }
        /* the Mac's bytes, as the credit lets them out */
        escc_dma_notify(gp->escc);
    }
}

/*
 * Whether the Mac's next sound frame may begin. This end runs on the
 * host's clock; a far end that cannot keep up with it, such as an emulator
 * running slower than its machine, would leave the line without samples,
 * and the modems would hear silence. So while a call is up, a frame waits
 * for the far end's samples, and the DSP's modem runs at the far end's
 * pace, as the far end waits for this one's. A far end silent for longer
 * than HOLD_MAX_NS has stopped, and the frames go on without it.
 */
#define HOLD_MIN        120         /* samples: a frame's, and some over */
#define HOLD_MAX_NS     (500 * SCALE_MS)

static bool geoport_frame_ready(void *opaque)
{
    MacGeoPort *gp = opaque;
    Line *l = gp->line;
    int64_t now;

    if (!gp->streaming || l->state != LINE_CONNECTED || !l->ex.primed ||
        !l->ex.has_peer) {
        gp->holding_since = 0;
        return true;
    }
    if (l->ex.in_count < HOLD_MIN) {
        line_poll(l);           /* what has come since the last sample */
    }
    if (l->ex.in_count >= HOLD_MIN) {
        gp->holding_since = 0;
        return true;
    }
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (!gp->holding_since) {
        gp->holding_since = now;
        gp->holds++;
    } else if (now - gp->holding_since > HOLD_MAX_NS) {
        return true;
    }
    return false;
}

/* the stream up to a sound frame, before the DSP gets its pulse */
static void geoport_frame_sync(void *opaque, int64_t at)
{
    geoport_pump(opaque, at);
}

static void geoport_tick(void *opaque)
{
    MacGeoPort *gp = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (gp->reply == REPLY_AT && now >= gp->reply_at) {
        gp->reply = REPLY_NONE;
        escc_push_rx(gp->escc, escc_chn_a, id_packet, sizeof(id_packet));
    }
    /*
     * The stream goes no further than the DSP is: when the machine runs
     * late, the DSP catches up in steps, and a block switch the stream
     * came to first would take a block the DSP has yet to write or read
     */
    if (gp->psc->dsp_running) {
        now = MIN(now, gp->psc->dsp_last_ns + STREAM_LEAD_NS);
    }
    geoport_pump(gp, now);
    timer_mod(gp->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + TICK_NS);
}

static void geoport_reset(void *opaque)
{
    geoport_dtr(opaque, false);
}

static const ESCCPeer geoport_peer = {
    .dtr = geoport_dtr,
    .rx_on = geoport_rx_on,
    .rx_dma = geoport_rx_dma,
    .rr0_read = geoport_rr0_read,
    .tx = geoport_tx,
};

MacGeoPort *mac_geoport_new(ESCCState *escc, MacPSCState *psc,
                            uint16_t listen_port, const char *book)
{
    MacGeoPort *gp = g_new0(MacGeoPort, 1);

    gp->escc = escc;
    gp->psc = psc;
    gp->listen_port = listen_port;
    gp->tx_pos = -1;
    if (book) {
        gp->book = g_new0(Book, 1);
        gp->book->path = g_strdup(book);
        gp->book->entries = g_ptr_array_new_with_free_func(book_entry_free);
        qemu_mutex_init(&gp->book->lock);
        book_refresh(gp->book);
    }
    escc_attach_peer(escc, escc_chn_a, &geoport_peer, gp);
    psc->geoport = gp;
    psc->scc_tx_credit = geoport_tx_credit;
    psc->frame_hook = geoport_frame;
    psc->frame_sync = geoport_frame_sync;
    psc->frame_ready = geoport_frame_ready;
    psc->dsp_pins_in |= GEOPORT_BIO;
    gp->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, geoport_tick, gp);
    timer_mod(gp->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + TICK_NS);
    qemu_register_reset(geoport_reset, gp);
    return gp;
}

void mac_geoport_info(MacGeoPort *gp, GString *buf)
{
    Line *l = gp->line;
    char a[32];

    if (!gp->streaming || !l) {
        g_string_append_printf(buf, "GeoPort adapter: %s\n",
                               gp->awake ? "awake, no stream" : "idle");
    } else {
        g_string_append_printf(buf, "GeoPort line: %s",
                               line_state_names[l->state]);
        if (l->state == LINE_CONNECTED && l->ex.has_peer) {
            g_string_append_printf(buf, " to %s",
                                   addr_str(&l->ex.peer, a, sizeof(a)));
        }
        if (l->dtmf.ndigits) {
            g_string_append_printf(buf, ", dialled %s", l->dtmf.digits);
        }
        g_string_append_c(buf, '\n');
        if (l->ex.sock >= 0) {
            g_string_append_printf(buf, "  exchange port 127.0.0.1:%u\n",
                                   l->ex.sock_port);
        }
        g_string_append_printf(buf, "  stream: %" PRIu64 " bytes in (%"
                               PRIu64 " lost), %" PRIu64 " out, sound frames %"
                               PRId64 " us apart\n",
                               gp->rx_bytes, gp->rx_lost, gp->tx_bytes,
                               gp->frame_period / 1000);
        g_string_append_printf(buf, "  call: %" PRIu64 " datagrams in, %"
                               PRIu64 " out, %" PRIu64 " lost; %d samples "
                               "waiting, %" PRIu64 " missing; frames "
                               "waited for the far end %" PRIu64 " times\n",
                               l->ex.rx_datagrams, l->ex.tx_datagrams,
                               l->ex.lost, l->ex.in_count,
                               l->ex.starved_total, gp->holds);
    }
    if (gp->listen_port) {
        g_string_append_printf(buf, "  takes calls on UDP port %u\n",
                               gp->listen_port);
    }
    if (gp->book) {
        guint i;

        qemu_mutex_lock(&gp->book->lock);
        g_string_append_printf(buf, "  phone book %s: %u entries\n",
                               gp->book->path, gp->book->entries->len);
        for (i = 0; i < gp->book->entries->len; i++) {
            BookEntry *e = g_ptr_array_index(gp->book->entries, i);

            g_string_append_printf(buf, "    %-12s %s%s\n", e->digits,
                                   e->address, e->naddrs ? "" : " (not found)");
        }
        qemu_mutex_unlock(&gp->book->lock);
    }
}
