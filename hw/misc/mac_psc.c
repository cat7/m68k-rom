/*
 * Apple PSC ("Peripheral Subsystem Controller") of the Quadra 660AV and
 * 840AV
 *
 * The PSC holds VIA1 (a separate device here), a pseudo-VIA2 for the slot,
 * SCSI, floppy and sound-frame interrupts, four more interrupt levels with
 * flag and enable registers of their own, a DMA engine (SCSI, Ethernet
 * receive and transmit, floppy, SCC) and the sound engine that streams the
 * Singer codec's samples from and to memory.
 *
 * DMA channels: 0 SCSI, 1 and 2 Ethernet receive and transmit, 3 floppy,
 * 4 and 5 the SCC's channels A and B on their /W//REQ pins, 6 channel A's
 * transmitter on its /DTR//REQ pin (Mac OS receives on 4 and transmits on
 * 5 and 6). Command bit 14 is a circular mode, as the GeoPort's serial
 * layer uses it: set 0 moves the data, and when its count runs out it
 * starts over from set 1's address and count and sets IF.
 *
 * Pseudo-VIA2 ($50F02000): VIA register n at n * $200, byte wide; only the
 * IFR (13), IER (14) and the slot register (1 and 15, active low) work, the
 * ACR (11) and PCR (12) read fixed values.
 *
 * Registers ($50F31000):
 *   +$130 + $10 * (l - 3)  level l flags, +4 its enables (3 <= l <= 6),
 *                          in the most significant byte; bit 7 of the flags
 *                          reads "any enabled", writing a 1 clears an event
 *   +$200  sndComCtl (16 bits): 6 frame interrupt, 7 input, 8 output,
 *          9-10 rate (24, 32, 48 kHz)
 *   +$204  singerCtl: 0-3 ?, 4-11 output attenuation, 12-15 and 16-19
 *          input gain (right, left), 20-21 input (0 microphone, 3 CD),
 *          22 output mute
 *   +$208  singerStatus (read only)
 *   +$20C  sndPhase (read only)
 *   +$210  sndInBase          +$214  sndOutBase
 *   +$218  sndSize (16 bits)  +$21C  DSPOVERRUN (8 bits)
 *   +$804  DMA interrupt status, bit 31 - channel
 *   +$C00 + $10 * c        channel c's control (16 bits)
 *   +$1000 + $20 * c + $10 * s   set s of channel c: address, count,
 *                          command (16 bits, at +8)
 *
 * The sound engine plays and records two halves of a buffer of 2 * sndSize
 * stereo 16-bit samples, interrupting at the end of each half (a "frame").
 * Recording takes the host's input (a microphone) while the Mac has it on,
 * or, with audio-in=chardev:<id>, a WAV stream from a character device
 * (e.g. ffmpeg -f wav into a socket), resampled to the Mac's rate.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "qemu/main-loop.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "hw/misc/mac_psc.h"
#include "hw/audio/wav-stream.h"
#include "chardev/char.h"
#include "dsp3210/dsp3210_emu.h"
#include "system/calib-governor.h"
#include "migration/vmstate.h"
#include "trace.h"

/* pseudo-VIA2 IFR bits */
#define PV_SCSI_DRQ     0x01
#define PV_ANY_SLOT     0x02
#define PV_SCSI_IRQ     0x08
#define PV_FDC          0x20
#define PV_SND_FRAME    0x40

/*
 * singerStatus: what is plugged in. Bit 2 is the sound input jack (with
 * bit 0 clear, a microphone): without it Mac OS has a sound input, but
 * Apple Media Conference finds none. Bit 3 turns the speaker off.
 */
#define SINGER_STATUS_MIC   0x04

/* sndComCtl */
#define SNDCOM_FRMIE    0x0040
#define SNDCOM_INEN     0x0080
#define SNDCOM_OUTEN    0x0100

/* DMA control */
#define CTRL_SET        0x0001
#define CTRL_CIRQ       0x0100
#define CTRL_FLUSH      0x0200
#define CTRL_PAUSE      0x0400
#define CTRL_SWRESET    0x0800
#define CTRL_CIE        0x1000
#define CTRL_BERR       0x2000
#define CTRL_FROZEN     0x4000
#define CTRL_SETBITS    0x8000

/* DMA command */
#define CMD_IF          0x0100
#define CMD_DIR         0x0200      /* device to memory */
#define CMD_TERMCNT     0x0400
#define CMD_ENABLED     0x0800
#define CMD_IE          0x1000
#define CMD_CIRCULAR    0x4000

#define DMA_SCSI        0
#define DMA_ENET_RX     1
#define DMA_ENET_TX     2
#define DMA_FDC         3
#define DMA_SCCA        4
#define DMA_SCCB        5
#define DMA_SCCA_TX     6

#define ENET_RX_SLOT    0x800       /* one received frame per 2 KB */

#define OUT_RING        32768       /* stereo samples */
#define OUT_PRIME_MS    200         /* buffered before playing, after a gap */
#define IN_RING         32768
#define IN_DELAY_MS     50          /* covers the host's bursts */
#define IN_STREAM_MS    300         /* ffmpeg writes in 32 KB pieces */

#define SINGER_MUTE         0x00400000
#define SINGER_INPUT_CD     0x00300000

/* input gain in 1.5 dB steps, times 256 */
static const uint16_t singer_gain[16] = {
    256, 305, 362, 431, 512, 609, 724, 861,
    1024, 1218, 1448, 1722, 2048, 2435, 2896, 3444,
};

static const uint32_t snd_rates[4] = { 24000, 32000, 48000, 48000 };

static void psc_update_ipl(MacPSCState *s)
{
    int ipl = 0, l;

    for (l = 6; l >= 3 && !ipl; l--) {
        if ((s->lvl_src[l - 3] | s->lvl_latch[l - 3]) & s->lvl_ier[l - 3] &
            0x7f) {
            ipl = l;
        }
    }
    if (!ipl && (s->ifr & s->ier & 0x7f)) {
        ipl = 2;
    }
    if (!ipl && s->via1_irq) {
        ipl = 1;
    }
    if (ipl != s->cur_ipl) {
        s->cur_ipl = ipl;
        qemu_set_irq(s->ipl, ipl);
    }
}

static void psc_update_slots(MacPSCState *s)
{
    if (s->slot_lines & 0x7f) {
        s->ifr |= PV_ANY_SLOT;
    } else {
        s->ifr &= ~PV_ANY_SLOT;
    }
    psc_update_ipl(s);
}

/* DMA: channel interrupts on level 4 bit 3 */
static void psc_update_dma_irq(MacPSCState *s)
{
    int c, set;
    bool any = false;

    for (c = 0; c < MAC_PSC_DMA_CHANNELS; c++) {
        s->dma_ctrl[c] &= ~CTRL_CIRQ;
        for (set = 0; set < 2; set++) {
            if ((s->dma_set[c][set].cmd & (CMD_IE | CMD_IF)) ==
                (CMD_IE | CMD_IF)) {
                s->dma_ctrl[c] |= CTRL_CIRQ;
            }
        }
        if ((s->dma_ctrl[c] & (CTRL_CIRQ | CTRL_CIE)) ==
            (CTRL_CIRQ | CTRL_CIE)) {
            any = true;
        }
    }
    s->lvl_src[1] = deposit32(s->lvl_src[1], 3, 1, any);
    psc_update_ipl(s);
}

static uint32_t psc_dma_irq_status(MacPSCState *s)
{
    uint32_t val = 0;
    int c;

    for (c = 0; c < MAC_PSC_DMA_CHANNELS; c++) {
        if ((s->dma_ctrl[c] & (CTRL_CIRQ | CTRL_CIE)) ==
            (CTRL_CIRQ | CTRL_CIE)) {
            val |= 0x80000000u >> c;
        }
    }
    return val;
}

/*
 * SCSI DMA: while the 53C96 asks for data and the channel's active set is
 * enabled, move words through the chip's pseudo-DMA window.
 */
static void psc_scsi_dma(MacPSCState *s)
{
    MemTxAttrs attrs = MEMTXATTRS_UNSPECIFIED;
    MacPSCDMASet *set;
    uint64_t val;
    unsigned size;

    if (s->pumping || !s->scsi_pdma) {
        return;
    }
    s->pumping = true;
    for (;;) {
        set = &s->dma_set[DMA_SCSI][s->dma_ctrl[DMA_SCSI] & CTRL_SET];
        if (!s->scsi_drq || !(set->cmd & CMD_ENABLED) || !set->count) {
            break;
        }
        size = set->count == 1 ? 1 : 2;
        if (set->cmd & CMD_DIR) {
            memory_region_dispatch_read(s->scsi_pdma, 0, &val,
                                        size_memop(size) | MO_BE, attrs);
            if (size == 2) {
                stw_be_phys(s->dma_as, set->addr, val);
            } else {
                stb_phys(s->dma_as, set->addr, val);
            }
        } else {
            val = size == 2 ? lduw_be_phys(s->dma_as, set->addr)
                            : ldub_phys(s->dma_as, set->addr);
            memory_region_dispatch_write(s->scsi_pdma, 0, val,
                                         size_memop(size) | MO_BE, attrs);
        }
        set->addr += size;
        set->count -= size;
        if (!set->count) {
            set->cmd &= ~CMD_ENABLED;
            set->cmd |= CMD_IF;
            psc_update_dma_irq(s);
        }
    }
    s->pumping = false;
}

static void psc_scsi_bh(void *opaque)
{
    psc_scsi_dma(opaque);
}

/*
 * A set is done: interrupt, and go on with the other set if that one is
 * ready (the Ethernet channels ping-pong between their two sets)
 */
static void psc_dma_set_done(MacPSCState *s, int c)
{
    int cur = s->dma_ctrl[c] & CTRL_SET;
    MacPSCDMASet *set = &s->dma_set[c][cur];

    set->cmd &= ~CMD_ENABLED;
    set->cmd |= CMD_IF;
    if (s->dma_set[c][cur ^ 1].cmd & CMD_ENABLED) {
        s->dma_ctrl[c] ^= CTRL_SET;
    }
    psc_update_dma_irq(s);
}

/* the channel's set to move data with: the current one, else the other */
static MacPSCDMASet *psc_ready_set(MacPSCState *s, int c)
{
    MacPSCDMASet *set;

    if (s->dma_ctrl[c] & CTRL_PAUSE) {
        return NULL;
    }
    set = &s->dma_set[c][s->dma_ctrl[c] & CTRL_SET];
    if (!(set->cmd & CMD_ENABLED) || !set->count) {
        /* this one is used up: the other one, if it is ready */
        set = &s->dma_set[c][(s->dma_ctrl[c] & CTRL_SET) ^ 1];
        if (!(set->cmd & CMD_ENABLED) || !set->count) {
            return NULL;
        }
        s->dma_ctrl[c] ^= CTRL_SET;
    }
    return set;
}

/*
 * Floppy DMA: the New Age moves whole sectors at once. A set that runs
 * out goes on in the other one (the driver arms both for a track read
 * that starts mid-track).
 */
uint32_t mac_psc_fdc_dma(void *opaque, uint8_t *buf, uint32_t len,
                         bool to_mem)
{
    MacPSCState *s = opaque;
    MacPSCDMASet *set;
    uint32_t done = 0, n;

    while (done < len && (set = psc_ready_set(s, DMA_FDC))) {
        n = MIN(len - done, set->count);
        if (to_mem) {
            dma_memory_write(s->dma_as, set->addr, buf + done, n,
                             MEMTXATTRS_UNSPECIFIED);
        } else {
            dma_memory_read(s->dma_as, set->addr, buf + done, n,
                            MEMTXATTRS_UNSPECIFIED);
        }
        set->addr += n;
        set->count -= n;
        done += n;
        if (!set->count) {
            psc_dma_set_done(s, DMA_FDC);
        }
    }
    return done;
}

bool mac_psc_enet_receive(void *opaque, const uint8_t *buf, size_t len,
                          const uint8_t status[4])
{
    MacPSCState *s = opaque;
    MacPSCDMASet *set = psc_ready_set(s, DMA_ENET_RX);
    /* the four status bytes, each in both byte lanes of a word */
    uint8_t hdr[16] = { status[0], status[0], status[1], status[1],
                        status[2], status[2], status[3], status[3] };

    if (!set) {
        return false;
    }
    len = MIN(len, ENET_RX_SLOT - sizeof(hdr));
    dma_memory_write(s->dma_as, set->addr, hdr, sizeof(hdr),
                     MEMTXATTRS_UNSPECIFIED);
    dma_memory_write(s->dma_as, set->addr + sizeof(hdr), buf, len,
                     MEMTXATTRS_UNSPECIFIED);
    set->addr += ENET_RX_SLOT;
    set->count--;
    if (set->count) {
        set->cmd |= CMD_IF;
        psc_update_dma_irq(s);
    } else {
        psc_dma_set_done(s, DMA_ENET_RX);
    }
    return true;
}

static void psc_enet_tx(MacPSCState *s)
{
    MacPSCDMASet *set;
    uint8_t buf[2048];
    uint32_t len;

    while (s->mace && mac_mace_can_transmit(s->mace) &&
           (set = psc_ready_set(s, DMA_ENET_TX))) {
        len = MIN(set->count, sizeof(buf));
        dma_memory_read(s->dma_as, set->addr, buf, len,
                        MEMTXATTRS_UNSPECIFIED);
        set->addr += set->count;
        set->count = 0;
        mac_mace_transmit(s->mace, buf, len);
        psc_dma_set_done(s, DMA_ENET_TX);
    }
}

/*
 * The SCC channels: a byte at a time while the SCC's request pin asks for
 * one in the direction the set moves, going on in the other set when one
 * runs out. Channel A's transmit channel sends while the transmitter is
 * on: the serial driver of Mac OS keeps /W//REQ A on the receiver and
 * /DTR//REQ A off. A circular stream goes out at the pace of the GeoPort
 * adapter's clock.
 */
static void psc_dsp_run(void *opaque);

/*
 * The bytes SCC A's receive DMA takes before it moves to its other block,
 * or -1 when it isn't running circular
 */
int mac_psc_scc_rx_left(MacPSCState *s)
{
    MacPSCDMASet *set = &s->dma_set[DMA_SCCA][0];

    if (!(set->cmd & CMD_CIRCULAR) || !(set->cmd & CMD_DIR) || !set->count) {
        return -1;
    }
    return set->count - (s->dma_set[DMA_SCCA][1].count & 3);
}

/* whether SCC A's transmit DMA runs its circular stream */
bool mac_psc_scc_tx_streaming(MacPSCState *s)
{
    MacPSCDMASet *set = &s->dma_set[DMA_SCCA_TX][0];

    return (set->cmd & CMD_CIRCULAR) && !(set->cmd & CMD_DIR) &&
           !(s->dma_ctrl[DMA_SCCA_TX] & CTRL_PAUSE) && set->count;
}

/* the bytes SCC A's transmit DMA sends before it switches blocks; -1 if none */
int mac_psc_scc_tx_left(MacPSCState *s)
{
    if (!mac_psc_scc_tx_streaming(s)) {
        return -1;
    }
    return s->dma_set[DMA_SCCA_TX][0].count -
           (s->dma_set[DMA_SCCA_TX][1].count & 3);
}

void mac_psc_scc_dma(void *opaque)
{
    static const struct {
        int c;
        ESCCChnID ch;
    } chans[] = {
        { DMA_SCCA, escc_chn_a },
        { DMA_SCCB, escc_chn_b },
        { DMA_SCCA_TX, escc_chn_a },
    };
    MacPSCState *s = opaque;
    MacPSCDMASet *set;
    uint32_t rest;
    bool circular, to_mem, asks;
    unsigned i;
    int c;

    if (!s->scc || s->scc_pumping) {
        return;
    }
    s->scc_pumping = true;
    for (i = 0; i < ARRAY_SIZE(chans); i++) {
        c = chans[i].c;
        for (;;) {
            circular = s->dma_set[c][0].cmd & CMD_CIRCULAR;
            if (circular) {
                if ((s->dma_ctrl[c] & CTRL_PAUSE) || !s->dma_set[c][0].count) {
                    break;
                }
                set = &s->dma_set[c][0];
            } else if (!(set = psc_ready_set(s, c))) {
                break;
            }
            rest = s->dma_set[c][1].count & 3;
            to_mem = set->cmd & CMD_DIR;
            if (c == DMA_SCCA_TX) {
                asks = !to_mem && escc_tx_enabled(s->scc, chans[i].ch) &&
                       (!circular ||
                        (s->scc_tx_credit && s->scc_tx_credit(s->geoport)));
            } else {
                switch (escc_wreq(s->scc, chans[i].ch, &asks)) {
                case ESCC_WREQ_RX:
                    asks = asks && to_mem;
                    break;
                case ESCC_WREQ_TX:
                    asks = asks && !to_mem;
                    break;
                default:
                    asks = false;
                }
            }
            if (!asks) {
                break;
            }
            if (to_mem) {
                stb_phys(s->dma_as, set->addr,
                         escc_dma_read(s->scc, chans[i].ch));
            } else {
                escc_dma_write(s->scc, chans[i].ch,
                               ldub_phys(s->dma_as, set->addr));
            }
            set->addr++;
            set->count--;
            /*
             * A circular channel moves whole 4-byte frames, in two blocks
             * that take turns: set 1's address, and that plus its count
             * rounded up to 4. The GeoPort's serial layer gives a count of
             * $142 and reads $140 bytes at its base and at base + $144.
             */
            if (circular && set->count <= rest) {
                uint32_t base = s->dma_set[c][1].addr;
                uint32_t count = s->dma_set[c][1].count;

                s->circ_second[c] = !s->circ_second[c];
                set->addr = s->circ_second[c] ? base + ((count + 3) & ~3u)
                                              : base;
                /*
                 * the control register's set bit tells which block the DMA
                 * is in: the driver takes the other one at the interrupt
                 */
                s->dma_ctrl[c] = (s->dma_ctrl[c] & ~CTRL_SET) |
                                 s->circ_second[c];
                set->count = count;
                /*
                 * The DSP takes a frame's start at once, and the driver's
                 * interrupt code reads the frame it's in to tell it where
                 * the stream begins: it must be up to date by then.
                 */
                psc_dsp_run(s);
                set->cmd |= CMD_IF;
                psc_update_dma_irq(s);
            } else if (!set->count) {
                psc_dma_set_done(s, c);
            }
        }
    }
    s->scc_pumping = false;
}

/* a channel was (re)programmed */
static void psc_dma_kick(MacPSCState *s, int c)
{
    switch (c) {
    case DMA_SCSI:
        psc_scsi_dma(s);
        break;
    case DMA_ENET_RX:
        if (s->mace) {
            mac_mace_rx_ready(s->mace);
        }
        break;
    case DMA_ENET_TX:
        psc_enet_tx(s);
        break;
    case DMA_SCCA:
    case DMA_SCCB:
    case DMA_SCCA_TX:
        mac_psc_scc_dma(s);
        break;
    }
}

/* --- the DSP3210 ------------------------------------------------------ */

#define DSP_SLICE_NS    (100 * SCALE_US)
#define DSP_MAX_STEPS   100000
#define DSP_BOOT_NS     (2 * NANOSECONDS_PER_SECOND)   /* host handshakes */
#define DSP_CHIP        0x50030000u     /* on-chip window, processor mode */
#define DSP_IO_ALIAS    0xf0000000u     /* the host's I/O, from $50800000 */
#define DSP_IO_SIZE     0x00800000u
#define DSP_IO_HOST     0x50800000u

#define LV5_DSP         0x01            /* doorbell: BIO0 changed */
#define LV5_FRMOVRN     0x02            /* frame overrun */

#define OVRN_DSPRESET   0x01
#define OVRN_FRMOVRN    0x04

/* the BIO register reads back each pin and its output bit */
static uint32_t psc_dsp_bio_read(MacPSCState *s)
{
    uint8_t pins = (s->dsp_bio & s->dsp_bioc) |
                   (s->dsp_pins_in & ~s->dsp_bioc);
    uint32_t v = 0;
    int i;

    for (i = 0; i < 8; i++) {
        v |= ((pins >> i) & 1) << (2 * i);
        v |= ((s->dsp_bio >> i) & 1) << (2 * i + 1);
    }
    return v;
}

/* the on-chip MMIO word at offset @off, as a big-endian longword */
static uint32_t psc_dsp_mmio_word(MacPSCState *s, uint32_t off)
{
    switch (off) {
    case 0x410:
        return s->dsp_tcon;
    case 0x414:
        return s->dsp_timer_count;
    case 0x418:
        return s->dsp_bioc;
    case 0x41c:
        return psc_dsp_bio_read(s);
    }
    return 0;
}

static uint32_t psc_dsp_io_read(void *ctx, uint32_t addr, int size,
                                int *fault)
{
    MacPSCState *s = ctx;
    uint8_t buf[4];

    if (addr - DSP_CHIP < 0x10000u) {
        uint32_t off = addr - DSP_CHIP;
        uint32_t w = psc_dsp_mmio_word(s, off & ~3u);

        return extract32(w, (4 - (off & 3) - size) * 8, size * 8);
    }
    if (addr - DSP_IO_ALIAS < DSP_IO_SIZE &&
        address_space_read(s->dma_as, DSP_IO_HOST + (addr - DSP_IO_ALIAS),
                           MEMTXATTRS_UNSPECIFIED, buf, size) == MEMTX_OK) {
        return size == 4 ? ldl_be_p(buf) : size == 2 ? lduw_be_p(buf)
                                                     : buf[0];
    }
    trace_mac_psc_dsp_berr(addr);
    *fault = 1;
    return 0;
}

static void psc_dsp_io_write(void *ctx, uint32_t addr, uint32_t val, int size,
                             int *fault)
{
    MacPSCState *s = ctx;
    uint8_t buf[4];

    if (addr - DSP_CHIP < 0x10000u) {
        uint32_t off = addr - DSP_CHIP;
        unsigned shift = (4 - (off & 3) - size) * 8;
        uint32_t mask = MAKE_64BIT_MASK(shift, size * 8);
        uint32_t data = val << shift;
        uint8_t bio;
        int i;

        trace_mac_psc_dsp_mmio_write(off, val, size);
        switch (off & ~3u) {
        case 0x410:
            if (mask & 0xff) {
                s->dsp_tcon = data;
            }
            break;
        case 0x414:
            s->dsp_timer_count = s->dsp_timer_reload =
                (s->dsp_timer_count & ~mask) | (data & mask);
            break;
        case 0x418:
            if (mask & 0xff) {
                s->dsp_bioc = data;
            }
            break;
        case 0x41c:
            /* two bits per pin: keep, clear, set, toggle */
            bio = s->dsp_bio;
            for (i = 0; i < 8; i++) {
                switch (((data & mask) >> (2 * i)) & 3) {
                case 1:
                    bio &= ~(1 << i);
                    break;
                case 2:
                    bio |= 1 << i;
                    break;
                case 3:
                    bio ^= 1 << i;
                    break;
                }
            }
            /* a change of BIO0 rings the host (whatever bioc says) */
            if ((bio ^ s->dsp_bio) & 1) {
                s->lvl_latch[2] |= LV5_DSP;
                psc_update_ipl(s);
            }
            s->dsp_bio = bio;
            break;
        }
        return;
    }
    if (addr - DSP_IO_ALIAS < DSP_IO_SIZE) {
        if (size == 4) {
            stl_be_p(buf, val);
        } else if (size == 2) {
            stw_be_p(buf, val);
        } else {
            buf[0] = val;
        }
        if (address_space_write(s->dma_as,
                                DSP_IO_HOST + (addr - DSP_IO_ALIAS),
                                MEMTXATTRS_UNSPECIFIED, buf, size) ==
            MEMTX_OK) {
            return;
        }
    }
    trace_mac_psc_dsp_berr(addr);
    *fault = 1;
}

/* the timer, counting CKI/4 per instruction slot when tcon[0] is set */
static void psc_dsp_timer_tick(MacPSCState *s, uint32_t slots)
{
    if (!(s->dsp_tcon & 1) || !slots) {
        return;
    }
    while (slots) {
        if (s->dsp_timer_count > slots) {
            s->dsp_timer_count -= slots;
            return;
        }
        slots -= s->dsp_timer_count;
        s->dsp_timer_count = 0;
        dsp3210_request_interrupt(s->dsp, DSP3210_VEC_TIMER);
        if (!(s->dsp_tcon & 2) || !s->dsp_timer_reload) {
            return;                 /* one-shot */
        }
        s->dsp_timer_count = s->dsp_timer_reload;
    }
}

/* the DSP's time up to @now, or as much of it as one go takes */
static void psc_dsp_run_to(MacPSCState *s, int64_t now)
{
    int64_t steps;
    int64_t i;
    int st;
    bool behind = false;

    /*
     * never past a frame that is due but not given yet: the frame timer
     * may be late, and the DSP must get the frame's pulse at its time
     */
    if ((s->snd_com & SNDCOM_FRMIE) &&
        (timer_pending(s->frame_timer) || s->in_frame) &&
        now > s->frame_due_ns) {
        now = s->frame_due_ns;
    }
    if (s->dsp_in_run || now <= s->dsp_last_ns) {
        return;
    }
    steps = muldiv64(now - s->dsp_last_ns, s->dsp_hz / 4,
                     NANOSECONDS_PER_SECOND);
    if (!s->dsp_running || s->dsp_dead) {
        s->dsp_last_ns = now;
        return;
    }
    /*
     * A late timer leaves more to do than one go may take: the rest is
     * owed, and done in the next goes, so the DSP keeps up with the
     * sound frames.
     */
    s->dsp_in_run = true;
    if (steps > DSP_MAX_STEPS) {
        steps = DSP_MAX_STEPS;
        s->dsp_last_ns += muldiv64(steps, NANOSECONDS_PER_SECOND,
                                   s->dsp_hz / 4);
        behind = true;
    } else {
        s->dsp_last_ns = now;
    }
    for (i = 0; i < steps; i++) {
        st = dsp3210_step(s->dsp);
        if (!(s->dsp_tcon & 1)) {
            if (st == DSP3210_STEP_WAITI) {
                s->dsp_last_ns = now;   /* asleep: nothing is owed */
                behind = false;
                break;
            }
        } else {
            /* per slot: the kernel times short stretches of its code */
            psc_dsp_timer_tick(s, 1);
        }
        if (st == DSP3210_STEP_BKPT || st == DSP3210_STEP_DERROR) {
            qemu_log_mask(LOG_GUEST_ERROR, "mac-psc: DSP stopped (%s) at "
                          "0x%08x\n", dsp3210_step_name(st),
                          s->dsp->cur_insn);
            s->dsp_dead = true;
            s->dsp_in_run = false;
            calib_governor_set_coproc_busy(false);
            return;
        }
    }
    s->dsp_in_run = false;
    trace_mac_psc_dsp_slice(i, s->dsp->cur_insn, s->dsp->waiting,
                            s->dsp->pending, s->dsp->emr);
    /* the 68040's polling loops wait at real speed while it works */
    calib_governor_set_coproc_busy(!s->dsp->waiting ||
                                   now - s->dsp_start_ns < DSP_BOOT_NS);
    timer_mod(s->dsp_timer, behind ? qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)
                                   : qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                     DSP_SLICE_NS);
}

static void psc_dsp_run(void *opaque)
{
    MacPSCState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    psc_dsp_run_to(s, now);
    /* with nothing owed it did nothing, but it runs on */
    if (s->dsp_running && !s->dsp_dead && !timer_pending(s->dsp_timer)) {
        timer_mod(s->dsp_timer, now + DSP_SLICE_NS);
    }
}

/* DSPRESET held or released */
static void psc_dsp_set_reset(MacPSCState *s, bool hold)
{
    if (!s->dsp || hold == !s->dsp_running) {
        return;
    }
    trace_mac_psc_dsp_reset(hold);
    if (hold) {
        s->dsp_running = false;
        timer_del(s->dsp_timer);
        calib_governor_set_coproc_busy(false);
        return;
    }
    /* processor mode: it runs from physical 0, the window at $50030000 */
    dsp3210_reset(s->dsp, 0);
    s->dsp_bio = 0;
    s->dsp_dead = false;
    s->dsp_running = true;
    calib_governor_set_coproc_busy(true);
    s->dsp_last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->dsp_start_ns = s->dsp_last_ns;
    timer_mod(s->dsp_timer, s->dsp_last_ns + DSP_SLICE_NS);
}

void mac_psc_cpu_reset(MacPSCState *s)
{
    s->dsp_overrun |= OVRN_DSPRESET;
    psc_dsp_set_reset(s, true);
}

/*
 * a sound frame, due at @at: IR1 to the DSP; an untaken one is an
 * overrun. The frame timer may fire late, but the DSP gets its pulse at
 * the frame's own time, so each of its frames is as long as on the real
 * machine.
 */
static void psc_dsp_frame(MacPSCState *s, int64_t at)
{
    if (!s->dsp_running || s->dsp_dead) {
        return;
    }
    int64_t now = at;
    int go;

    /*
     * the DSP's time up to this frame first, all of it: an untaken frame
     * it was never given the time for is no overrun
     */
    for (go = 0; go < 50 && s->dsp_last_ns < now &&
                 s->dsp_running && !s->dsp_dead; go++) {
        psc_dsp_run_to(s, now);
    }
    if (!s->dsp_running || s->dsp_dead) {
        return;
    }
    if (s->frame_sync) {
        /* the DSP stays at the frame till its pulse, whatever the DMA does */
        s->in_frame = true;
        s->frame_sync(s->geoport, at);
        s->in_frame = false;
    }
    trace_mac_psc_dsp_frame(s->dsp->pending);
    if (s->dsp->pending & (1u << DSP3210_VEC_EXT1)) {
        trace_mac_psc_dsp_overrun(s->dsp->cur_insn);
        s->dsp_overrun |= OVRN_FRMOVRN;
        s->lvl_src[2] |= LV5_FRMOVRN;
        psc_update_ipl(s);
        return;
    }
    /*
     * A short low pulse on IR1: the kernel times a frame by waiting for
     * two pulses in a row, so one must be over before its code gets back.
     */
    dsp3210_ext_pulse(s->dsp, DSP3210_VEC_EXT1, 4);
}

/* --- sound ---------------------------------------------------------- */

static uint32_t psc_snd_rate(MacPSCState *s)
{
    return snd_rates[(s->snd_com >> 9) & 3];
}

static uint32_t psc_snd_size(MacPSCState *s)
{
    return MAX(s->snd_size, 4);
}

/* samples played since the epoch, in 64ths */
static uint64_t psc_snd_ticks64(MacPSCState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    return muldiv64(now - s->snd_epoch_ns, psc_snd_rate(s) * 64ULL,
                    NANOSECONDS_PER_SECOND);
}

static uint32_t psc_snd_phase(MacPSCState *s)
{
    uint64_t t = psc_snd_ticks64(s);
    uint32_t pos = (t >> 6) % (2 * psc_snd_size(s));

    return ((pos & 0xfff) << 6) | (t & 63);
}

static void psc_arm_frame(MacPSCState *s)
{
    uint64_t samples = (uint64_t)s->frame_next * psc_snd_size(s);
    int64_t when = s->snd_epoch_ns +
                   muldiv64(samples, NANOSECONDS_PER_SECOND, psc_snd_rate(s));

    s->frame_due_ns = when;
    timer_mod(s->frame_timer, when);
}

/* restart the sample counter (rate or size change) */
static void psc_snd_restart(MacPSCState *s)
{
    s->snd_epoch_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->frame_next = 1;
    psc_arm_frame(s);
}

static uint32_t psc_out_fill(MacPSCState *s)
{
    return (s->out_tail - s->out_head + OUT_RING) % OUT_RING;
}

/*
 * The guest's clock may fall behind the host's for a while: play from a
 * cushion, and build it up again after running dry. Once the output is
 * off, what is left plays out, then the voice stops.
 */
static void psc_out_cb(void *opaque, int free_b)
{
    MacPSCState *s = opaque;
    int16_t buf[512];
    uint32_t fill, h;
    int n, i, done;
    bool on = s->snd_com & SNDCOM_OUTEN;

    if (!s->out_primed &&
        (!on || psc_out_fill(s) >= psc_snd_rate(s) * OUT_PRIME_MS / 1000)) {
        s->out_primed = true;
    }
    while (free_b >= 4) {
        n = MIN(free_b / 4, ARRAY_SIZE(buf) / 2);
        fill = s->out_primed ? psc_out_fill(s) : 0;
        if (!fill && !on) {
            audio_be_set_active_out(s->audio_be, s->voice, false);
            return;
        }
        for (i = 0, h = s->out_head; i < n; i++) {
            if (i < fill) {
                buf[2 * i] = s->out_ring[2 * h];
                buf[2 * i + 1] = s->out_ring[2 * h + 1];
                h = (h + 1) % OUT_RING;
            } else {
                buf[2 * i] = buf[2 * i + 1] = 0;
            }
        }
        done = audio_be_write(s->audio_be, s->voice, buf, n * 4) / 4;
        if (done <= 0) {
            break;
        }
        s->out_head = (s->out_head + MIN(done, fill)) % OUT_RING;
        if (done > fill) {
            s->out_primed = false;          /* ran dry */
        }
        free_b -= done * 4;
    }
}

static void psc_open_voice(MacPSCState *s)
{
    struct audsettings as = {
        .freq = psc_snd_rate(s),
        .nchannels = 2,
        .fmt = AUDIO_FORMAT_S16,
        .big_endian = HOST_BIG_ENDIAN,
    };

    if (!s->audio_be) {
        return;
    }
    s->voice = audio_be_open_out(s->audio_be, s->voice, "psc.out", s,
                                 psc_out_cb, &as);
}

/* the host has recorded samples: keep them for the next frames */
static void psc_in_cb(void *opaque, int avail)
{
    MacPSCState *s = opaque;
    int16_t buf[512];
    size_t n, i;

    while (avail >= 4) {
        n = audio_be_read(s->audio_be, s->voice_in, buf,
                          MIN(avail, sizeof(buf)));
        if (n < 4) {
            break;
        }
        avail -= n;
        for (i = 0; i < n / 4; i++) {
            s->in_ring[2 * s->in_tail] = buf[2 * i];
            s->in_ring[2 * s->in_tail + 1] = buf[2 * i + 1];
            s->in_tail = (s->in_tail + 1) % IN_RING;
            if (s->in_tail == s->in_head) {
                s->in_head = (s->in_head + 1) % IN_RING;  /* drop the oldest */
            }
        }
    }
}

/* audio-in=chardev:<id>: a WAV stream in place of the host's input */
static void psc_stream_frame(void *opaque, int16_t l, int16_t r)
{
    MacPSCState *s = opaque;

    if (!(s->snd_com & SNDCOM_INEN)) {
        return;
    }
    s->in_ring[2 * s->in_tail] = l;
    s->in_ring[2 * s->in_tail + 1] = r;
    s->in_tail = (s->in_tail + 1) % IN_RING;
    if (s->in_tail == s->in_head) {
        s->in_head = (s->in_head + 1) % IN_RING;  /* drop the oldest */
    }
}

static int psc_stream_can_read(void *opaque)
{
    return 65536;
}

static void psc_stream_read(void *opaque, const uint8_t *buf, int size)
{
    MacPSCState *s = opaque;

    wav_stream_feed(s->wav, buf, size);
}

static void psc_stream_event(void *opaque, QEMUChrEvent event)
{
    MacPSCState *s = opaque;

    if (event == CHR_EVENT_OPENED || event == CHR_EVENT_CLOSED) {
        wav_stream_reset(s->wav);
    }
}

static void psc_open_voice_in(MacPSCState *s)
{
    struct audsettings as = {
        .freq = psc_snd_rate(s),
        .nchannels = 2,
        .fmt = AUDIO_FORMAT_S16,
        .big_endian = HOST_BIG_ENDIAN,
    };

    if (s->wav) {
        wav_stream_set_rate(s->wav, psc_snd_rate(s));
        return;                 /* the stream replaces the host's input */
    }
    if (!s->audio_be) {
        return;
    }
    s->voice_in = audio_be_open_in(s->audio_be, s->voice_in, "psc.in", s,
                                   psc_in_cb, &as);
}

/* the host's input runs only while the Mac records */
static void psc_voices_active(MacPSCState *s)
{
    /* off, it stops once what is left has played */
    if (s->voice && (s->snd_com & SNDCOM_OUTEN)) {
        audio_be_set_active_out(s->audio_be, s->voice, true);
    }
    if (s->voice_in) {
        audio_be_set_active_in(s->audio_be, s->voice_in,
                               !!(s->snd_com & SNDCOM_INEN));
    }
}

static int16_t psc_gain(int16_t v, unsigned g)
{
    return MIN(MAX(v * singer_gain[g] / 256, INT16_MIN), INT16_MAX);
}

/*
 * A frame of recorded samples, through Singer's input gain. The host
 * delivers them in bursts, so they wait until there are IN_DELAY_MS more
 * than a frame (IN_STREAM_MS for a stream, whose writer sends bigger
 * pieces); after a gap, they wait again. Too many (the host's clock
 * ran ahead) are dropped. The CD input has nothing.
 */
static void psc_record(MacPSCState *s, hwaddr base, uint32_t size)
{
    uint32_t fill = (s->in_tail - s->in_head + IN_RING) % IN_RING;
    uint32_t delay = s->wav ? IN_STREAM_MS : IN_DELAY_MS;
    uint32_t target = MIN(size + psc_snd_rate(s) * delay / 1000,
                          IN_RING / 3);
    bool mic = (s->singer_ctl & SINGER_INPUT_CD) != SINGER_INPUT_CD;
    unsigned gl = extract32(s->singer_ctl, 16, 4);
    unsigned gr = extract32(s->singer_ctl, 12, 4);
    uint32_t i;
    int16_t l, r;

    if (fill >= target) {
        s->in_primed = true;
    }
    if (fill > 2 * target) {
        s->in_head = (s->in_tail - target + IN_RING) % IN_RING;
    }
    if (s->in_primed && fill < size) {
        s->in_primed = false;
    }
    for (i = 0; i < size; i++) {
        bool have = s->in_primed && s->in_head != s->in_tail;

        if (have) {
            l = psc_gain(s->in_ring[2 * s->in_head], gl);
            r = psc_gain(s->in_ring[2 * s->in_head + 1], gr);
            s->in_head = (s->in_head + 1) % IN_RING;
        }
        if (!have || !mic) {
            /* nothing: a little noise, as silence upsets speech recognition */
            l = r = (i * 7 + s->frame_next) % 3 - 1;
        }
        stw_be_phys(s->dma_as, base + i * 4, l);
        stw_be_phys(s->dma_as, base + i * 4 + 2, r);
    }
}

/* how long a held frame waits before it looks again */
#define FRAME_HOLD_NS   (250 * SCALE_US)

static void psc_frame(void *opaque)
{
    MacPSCState *s = opaque;
    uint32_t size = psc_snd_size(s);
    uint32_t half = s->frame_next & 1;
    uint32_t i, base, next;
    int64_t at;
    int16_t l, r;
    bool mute;

    if ((s->snd_com & SNDCOM_FRMIE) && s->frame_ready &&
        !s->frame_ready(s->geoport)) {
        /*
         * The frame waits, and the sound clock with it: every later frame
         * comes as much later, so the frames run at the phone line's pace
         */
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

        s->snd_epoch_ns += MAX(now - s->frame_due_ns, 0) + FRAME_HOLD_NS;
        psc_arm_frame(s);
        return;
    }

    if (s->snd_com & SNDCOM_OUTEN) {
        /* the half that has just played: frame n - 1 plays half (n - 1) & 1 */
        base = s->snd_out_base + (~half & 1) * size * 4;
        mute = s->singer_ctl & SINGER_MUTE;
        for (i = 0; i < size; i++) {
            next = (s->out_tail + 1) % OUT_RING;
            if (next == s->out_head) {
                break;
            }
            l = mute ? 0 : lduw_be_phys(s->dma_as, base + i * 4);
            r = mute ? 0 : lduw_be_phys(s->dma_as, base + i * 4 + 2);
            s->out_ring[2 * s->out_tail] = l;
            s->out_ring[2 * s->out_tail + 1] = r;
            s->out_tail = next;
        }
    }
    if (s->snd_com & SNDCOM_INEN) {
        psc_record(s, s->snd_in_base + half * size * 4, size);
    }
    /* the frame's own time: the timer may be late */
    at = s->snd_epoch_ns + muldiv64((uint64_t)s->frame_next * size,
                                    NANOSECONDS_PER_SECOND, psc_snd_rate(s));
    if (s->snd_com & SNDCOM_FRMIE) {
        psc_dsp_frame(s, at);
        s->ifr |= PV_SND_FRAME;
        psc_update_ipl(s);
    }
    if (s->frame_hook) {
        s->frame_hook(s->geoport, at,
                      muldiv64(size, NANOSECONDS_PER_SECOND,
                               psc_snd_rate(s)));
    }
    s->frame_next++;
    psc_arm_frame(s);
}

static void psc_snd_com_write(MacPSCState *s, uint16_t val)
{
    uint16_t old = s->snd_com;

    s->snd_com = val;
    if ((old ^ val) & (3 << 9)) {
        psc_snd_restart(s);
        psc_open_voice(s);
        psc_open_voice_in(s);
    }
    if (!(val & SNDCOM_INEN)) {
        s->in_head = s->in_tail = 0;
        s->in_primed = false;
    }
    if ((old ^ val) & (SNDCOM_OUTEN | SNDCOM_INEN | 3 << 9)) {
        psc_voices_active(s);
    }
}

/* --- pseudo-VIA2 ----------------------------------------------------- */

static uint64_t psc_via2_read(void *opaque, hwaddr addr, unsigned size)
{
    MacPSCState *s = opaque;
    uint8_t val;

    switch ((addr >> 9) & 0xf) {
    case 1:
    case 15:
        val = ~s->slot_lines & 0x7f;
        break;
    case 11:
        val = 0xc0;
        break;
    case 12:
        val = 0x26;
        break;
    case 13:
        val = s->ifr | ((s->ifr & s->ier & 0x7f) ? 0x80 : 0);
        break;
    case 14:
        val = s->ier | 0x80;
        break;
    default:
        val = 0xff;
        break;
    }
    trace_mac_psc_via2_read(addr, val);
    return val;
}

static void psc_via2_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    MacPSCState *s = opaque;

    trace_mac_psc_via2_write(addr, val);
    switch ((addr >> 9) & 0xf) {
    case 13:
        /* only the sound frame flag is cleared here; others at the source */
        if (val & PV_SND_FRAME) {
            s->ifr &= ~PV_SND_FRAME;
        }
        break;
    case 14:
        if (val & 0x80) {
            s->ier |= val & 0x7f;
        } else {
            s->ier &= ~val & 0x7f;
        }
        break;
    }
    psc_update_ipl(s);
}

static const MemoryRegionOps psc_via2_ops = {
    .read = psc_via2_read,
    .write = psc_via2_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 1,
    },
};

/* --- registers ------------------------------------------------------- */

static uint32_t psc_reg_read32(MacPSCState *s, hwaddr addr)
{
    MacPSCDMASet *set;
    int c, l;

    if (addr >= 0x130 && addr < 0x170 && (addr & 0xf) < 8) {
        l = (addr - 0x130) >> 4;
        if (addr & 4) {
            return (uint32_t)s->lvl_ier[l] << 24;
        }
        c = s->lvl_src[l] | s->lvl_latch[l];
        if (c & s->lvl_ier[l] & 0x7f) {
            c |= 0x80;
        }
        return (uint32_t)c << 24;
    }
    if (addr >= 0xc00 && addr < 0xc00 + 0x10 * MAC_PSC_DMA_CHANNELS) {
        c = (addr - 0xc00) >> 4;
        return (uint32_t)(s->dma_ctrl[c] | 0x8000) << 16;
    }
    if (addr >= 0x1000 && addr < 0x1000 + 0x20 * MAC_PSC_DMA_CHANNELS) {
        c = (addr - 0x1000) >> 5;
        set = &s->dma_set[c][(addr >> 4) & 1];
        switch (addr & 0xc) {
        case 0:
            return set->addr;
        case 4:
            return set->count;
        case 8:
            return (uint32_t)(set->cmd | (set->count ? 0 : CMD_TERMCNT)) << 16;
        }
        return 0;
    }
    switch (addr) {
    case 0x200:
        return (uint32_t)s->snd_com << 16;
    case 0x204:
        return s->singer_ctl;
    case 0x208:
        return SINGER_STATUS_MIC;
    case 0x20c:
        return psc_snd_phase(s);
    case 0x210:
        return s->snd_in_base;
    case 0x214:
        return s->snd_out_base;
    case 0x218:
        return (uint32_t)s->snd_size << 16;
    case 0x21c:
        return (uint32_t)s->dsp_overrun << 24;
    case 0x804:
        return psc_dma_irq_status(s);
    }
    qemu_log_mask(LOG_UNIMP, "mac-psc: read of register 0x%03" HWADDR_PRIx
                  "\n", addr);
    return 0;
}

static void psc_dma_ctrl_write(MacPSCState *s, int c, uint16_t val)
{
    uint16_t *ctrl = &s->dma_ctrl[c];

    if (val & CTRL_SETBITS) {
        *ctrl |= val & (CTRL_CIE | CTRL_PAUSE);
        if (val & CTRL_SWRESET) {
            *ctrl = (*ctrl & CTRL_CIE) | CTRL_FROZEN | CTRL_PAUSE;
            s->dma_set[c][0].cmd &= ~CMD_ENABLED;
            s->dma_set[c][1].cmd &= ~CMD_ENABLED;
        }
        if (val & CTRL_PAUSE) {
            *ctrl |= CTRL_FROZEN;
        }
        if (val & CTRL_FLUSH) {
            /*
             * a flush ends the current set with what it has moved: it is
             * done, as when its count runs out, which the Mac waits for
             */
            s->dma_set[c][*ctrl & CTRL_SET].cmd &= ~CMD_ENABLED;
            s->dma_set[c][*ctrl & CTRL_SET].cmd |= CMD_IF;
            *ctrl = (*ctrl ^ CTRL_SET) | CTRL_PAUSE | CTRL_FROZEN;
        }
    } else {
        *ctrl &= ~(val & (CTRL_CIE | CTRL_PAUSE | CTRL_BERR));
        if (val & CTRL_PAUSE) {
            *ctrl &= ~CTRL_FROZEN;
        }
    }
    psc_update_dma_irq(s);
}

static void psc_reg_write32(MacPSCState *s, hwaddr addr, uint32_t val,
                            uint32_t mask)
{
    MacPSCDMASet *set;
    uint16_t bits;
    int c, l;

    if (addr >= 0x130 && addr < 0x170 && (addr & 0xf) < 8) {
        if (!(mask & 0xff000000)) {
            return;
        }
        l = (addr - 0x130) >> 4;
        bits = val >> 24;
        if (addr & 4) {
            if (bits & 0x80) {
                s->lvl_ier[l] |= bits & 0x7f;
            } else {
                s->lvl_ier[l] &= ~bits & 0x7f;
            }
        } else {
            s->lvl_latch[l] &= ~bits;
        }
        psc_update_ipl(s);
        return;
    }
    if (addr >= 0xc00 && addr < 0xc00 + 0x10 * MAC_PSC_DMA_CHANNELS) {
        c = (addr - 0xc00) >> 4;
        if (mask & 0xffff0000) {
            psc_dma_ctrl_write(s, c, val >> 16);
            psc_dma_kick(s, c);
        }
        return;
    }
    if (addr >= 0x1000 && addr < 0x1000 + 0x20 * MAC_PSC_DMA_CHANNELS) {
        c = (addr - 0x1000) >> 5;
        set = &s->dma_set[c][(addr >> 4) & 1];
        switch (addr & 0xc) {
        case 0:
            set->addr = (set->addr & ~mask) | (val & mask);
            break;
        case 4:
            set->count = (set->count & ~mask) | (val & mask);
            break;
        case 8:
            if (mask & 0xffff0000) {
                bits = (val >> 16) & (CMD_IE | CMD_ENABLED | CMD_DIR | CMD_IF |
                                      CMD_CIRCULAR);
                if (val & 0x80000000) {
                    set->cmd |= bits;
                } else {
                    set->cmd &= ~bits;
                }
            }
            break;
        }
        /* a new set 0 address: a circular channel starts with its first block */
        if ((addr & 0x1c) == 0) {
            s->circ_second[c] = false;
        }
        psc_update_dma_irq(s);
        psc_dma_kick(s, c);
        return;
    }
    switch (addr) {
    case 0x200:
        if (mask & 0xffff0000) {
            psc_snd_com_write(s, val >> 16);
        }
        return;
    case 0x204:
        s->singer_ctl = (s->singer_ctl & ~mask) | (val & mask);
        return;
    case 0x210:
        s->snd_in_base = ((s->snd_in_base & ~mask) | (val & mask)) & ~0xfu;
        return;
    case 0x214:
        s->snd_out_base = ((s->snd_out_base & ~mask) | (val & mask)) & ~0xfu;
        return;
    case 0x218:
        if (mask & 0xffff0000) {
            s->snd_size = (val >> 16) & 0x07fc;
            psc_snd_restart(s);
        }
        return;
    case 0x21c:
        if (mask & 0xff000000) {
            bits = val >> 24;
            if (bits & 0x80) {
                s->dsp_overrun |= bits & 7;
            } else {
                s->dsp_overrun &= ~bits & 7;
            }
            /* the frame overrun is a level on level 5 until cleared here */
            s->lvl_src[2] = deposit32(s->lvl_src[2], 1, 1,
                                      !!(s->dsp_overrun & OVRN_FRMOVRN));
            psc_update_ipl(s);
            if (bits & OVRN_DSPRESET) {
                psc_dsp_set_reset(s, s->dsp_overrun & OVRN_DSPRESET);
            }
        }
        return;
    }
    qemu_log_mask(LOG_UNIMP, "mac-psc: write 0x%08x to register 0x%03"
                  HWADDR_PRIx "\n", val, addr);
}

static uint64_t psc_regs_read(void *opaque, hwaddr addr, unsigned size)
{
    MacPSCState *s = opaque;
    uint32_t val = psc_reg_read32(s, addr & ~3);
    unsigned shift = (4 - (addr & 3) - size) * 8;

    val = extract32(val, shift, size * 8);
    trace_mac_psc_reg_read(addr, size, val);
    return val;
}

static void psc_regs_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    MacPSCState *s = opaque;
    unsigned shift = (4 - (addr & 3) - size) * 8;
    uint32_t mask = MAKE_64BIT_MASK(shift, size * 8);

    trace_mac_psc_reg_write(addr, size, val);
    psc_reg_write32(s, addr & ~3, (uint32_t)val << shift, mask);
}

static const MemoryRegionOps psc_regs_ops = {
    .read = psc_regs_read,
    .write = psc_regs_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

/* --- inputs ---------------------------------------------------------- */

static void psc_set_irq(void *opaque, int n, int level)
{
    MacPSCState *s = opaque;

    switch (n) {
    case MAC_PSC_IN_VIA1:
        s->via1_irq = level;
        break;
    case MAC_PSC_IN_SCSI_IRQ:
        s->ifr = deposit32(s->ifr, 3, 1, level);
        break;
    case MAC_PSC_IN_SCSI_DRQ:
        /*
         * The 53C96 raises DRQ while it is updating its own state: move
         * the data later, not from inside the chip
         */
        s->scsi_drq = level;
        s->ifr = deposit32(s->ifr, 0, 1, level);
        if (level) {
            qemu_bh_schedule(s->scsi_bh);
        }
        break;
    case MAC_PSC_IN_FDC:
        s->ifr = deposit32(s->ifr, 5, 1, level);
        break;
    case MAC_PSC_IN_ENET:
        s->lvl_src[0] = deposit32(s->lvl_src[0], 0, 1, level);
        break;
    case MAC_PSC_IN_SCC_A:
        s->lvl_src[1] = deposit32(s->lvl_src[1], 1, 1, level);
        s->lvl_src[3] = deposit32(s->lvl_src[3], 1, 1, level);
        break;
    case MAC_PSC_IN_SCC_B:
        s->lvl_src[1] = deposit32(s->lvl_src[1], 2, 1, level);
        s->lvl_src[3] = deposit32(s->lvl_src[3], 2, 1, level);
        break;
    }
    psc_update_ipl(s);
}

static void psc_set_slot(void *opaque, int n, int level)
{
    MacPSCState *s = opaque;

    s->slot_lines = deposit32(s->slot_lines, n, 1, level);
    psc_update_slots(s);
}

static void psc_reset(DeviceState *dev)
{
    MacPSCState *s = MAC_PSC(dev);
    int c;

    s->ifr &= PV_SCSI_DRQ | PV_SCSI_IRQ | PV_FDC | PV_ANY_SLOT;
    s->ier = 0;
    memset(s->lvl_latch, 0, sizeof(s->lvl_latch));
    memset(s->lvl_ier, 0, sizeof(s->lvl_ier));
    for (c = 0; c < MAC_PSC_DMA_CHANNELS; c++) {
        s->dma_ctrl[c] = 0;
        memset(s->dma_set[c], 0, sizeof(s->dma_set[c]));
        s->circ_second[c] = false;
    }
    s->snd_com = 0;
    s->singer_ctl = SINGER_MUTE;
    s->snd_size = 240;              /* 10 ms at 24 kHz */
    s->dsp_overrun = OVRN_DSPRESET;
    psc_dsp_set_reset(s, true);
    s->out_head = s->out_tail = 0;
    s->out_primed = false;
    s->in_head = s->in_tail = 0;
    s->in_primed = false;
    psc_voices_active(s);
    psc_snd_restart(s);
    psc_update_dma_irq(s);
}

static void psc_realize(DeviceState *dev, Error **errp)
{
    MacPSCState *s = MAC_PSC(dev);

    s->dma_as = &address_space_memory;
    s->scsi_bh = qemu_bh_new_guarded(psc_scsi_bh, s,
                                     &DEVICE(s)->mem_reentrancy_guard);
    s->frame_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, psc_frame, s);
    s->out_ring = g_new0(int16_t, 2 * OUT_RING);
    s->in_ring = g_new0(int16_t, 2 * IN_RING);
    if (s->dsp_ram) {
        s->dsp = g_new0(struct dsp3210_emu, 1);
        dsp3210_init(s->dsp, s->dsp_ram, s->dsp_ram_size);
        s->dsp->io_read_fn = psc_dsp_io_read;
        s->dsp->io_write_fn = psc_dsp_io_write;
        s->dsp->hook_ctx = s;
        s->dsp_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, psc_dsp_run, s);
    }
    if (s->audio_in && *s->audio_in) {
        Chardev *chr;

        if (!g_str_has_prefix(s->audio_in, "chardev:")) {
            error_setg(errp, "mac-psc: audio-in must be chardev:<id>");
            return;
        }
        chr = qemu_chr_find(s->audio_in + 8);
        if (!chr) {
            error_setg(errp, "mac-psc: no chardev '%s'", s->audio_in + 8);
            return;
        }
        if (!qemu_chr_fe_init(&s->audio_chr, chr, errp)) {
            return;
        }
        s->wav = wav_stream_new(psc_stream_frame, s);
        qemu_chr_fe_set_handlers(&s->audio_chr, psc_stream_can_read,
                                 psc_stream_read, psc_stream_event,
                                 NULL, s, NULL, true);
    }
    if (s->audio_be || audio_be_check(&s->audio_be, NULL)) {
        psc_open_voice(s);
    }
    psc_open_voice_in(s);
}

static void psc_init(Object *obj)
{
    MacPSCState *s = MAC_PSC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->via2_mmio, obj, &psc_via2_ops, s,
                          "mac-psc.via2", 0x2000);
    memory_region_init_io(&s->regs_mmio, obj, &psc_regs_ops, s,
                          "mac-psc.regs", 0x2000);
    sysbus_init_mmio(sbd, &s->via2_mmio);
    sysbus_init_mmio(sbd, &s->regs_mmio);
    qdev_init_gpio_in(DEVICE(obj), psc_set_irq, MAC_PSC_IN_NB);
    qdev_init_gpio_in_named(DEVICE(obj), psc_set_slot, "slot",
                            MAC_PSC_SLOT_LINES);
    qdev_init_gpio_out_named(DEVICE(obj), &s->ipl, "ipl", 1);
}

static const VMStateDescription vmstate_psc_dma_set = {
    .name = "mac-psc/dma-set",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(addr, MacPSCDMASet),
        VMSTATE_UINT32(count, MacPSCDMASet),
        VMSTATE_UINT16(cmd, MacPSCDMASet),
        VMSTATE_END_OF_LIST()
    },
};

/* the voices follow the loaded rate and enables */
static int psc_post_load(void *opaque, int version_id)
{
    MacPSCState *s = opaque;

    psc_open_voice(s);
    psc_open_voice_in(s);
    psc_voices_active(s);
    return 0;
}

static const VMStateDescription vmstate_psc = {
    .name = "mac-psc",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = psc_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(ifr, MacPSCState),
        VMSTATE_UINT8(ier, MacPSCState),
        VMSTATE_UINT8(slot_lines, MacPSCState),
        VMSTATE_UINT8_ARRAY(lvl_src, MacPSCState, 4),
        VMSTATE_UINT8_ARRAY(lvl_latch, MacPSCState, 4),
        VMSTATE_UINT8_ARRAY(lvl_ier, MacPSCState, 4),
        VMSTATE_BOOL(via1_irq, MacPSCState),
        VMSTATE_BOOL(scsi_drq, MacPSCState),
        VMSTATE_INT32(cur_ipl, MacPSCState),
        VMSTATE_UINT16_ARRAY(dma_ctrl, MacPSCState, MAC_PSC_DMA_CHANNELS),
        VMSTATE_STRUCT_2DARRAY(dma_set, MacPSCState, MAC_PSC_DMA_CHANNELS, 2,
                               1, vmstate_psc_dma_set, MacPSCDMASet),
        VMSTATE_UINT16(snd_com, MacPSCState),
        VMSTATE_UINT32(singer_ctl, MacPSCState),
        VMSTATE_UINT32(snd_in_base, MacPSCState),
        VMSTATE_UINT32(snd_out_base, MacPSCState),
        VMSTATE_UINT16(snd_size, MacPSCState),
        VMSTATE_UINT8(dsp_overrun, MacPSCState),
        VMSTATE_INT64(snd_epoch_ns, MacPSCState),
        VMSTATE_INT64(frame_next, MacPSCState),
        VMSTATE_TIMER_PTR(frame_timer, MacPSCState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property psc_properties[] = {
    DEFINE_AUDIO_PROPERTIES(MacPSCState, audio_be),
    DEFINE_PROP_STRING("audio-in", MacPSCState, audio_in),
};

static void psc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = psc_realize;
    device_class_set_legacy_reset(dc, psc_reset);
    dc->vmsd = &vmstate_psc;
    device_class_set_props(dc, psc_properties);
}

static const TypeInfo psc_types[] = {
    {
        .name = TYPE_MAC_PSC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(MacPSCState),
        .instance_init = psc_init,
        .class_init = psc_class_init,
    },
};

DEFINE_TYPES(psc_types)
