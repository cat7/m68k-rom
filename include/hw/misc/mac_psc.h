/*
 * Apple PSC ("Peripheral Subsystem Controller") of the Quadra 660AV and
 * 840AV: the pseudo-VIA2, the interrupt levels 3-6, the DMA engine and the
 * sound frame engine. VIA1 is a separate device.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_MAC_PSC_H
#define HW_MISC_MAC_PSC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "qemu/audio.h"
#include "chardev/char-fe.h"
#include "hw/net/mac_mace.h"
#include "hw/char/escc.h"

#define TYPE_MAC_PSC "mac-psc"
OBJECT_DECLARE_SIMPLE_TYPE(MacPSCState, MAC_PSC)

/* sysbus MMIO regions */
enum {
    MAC_PSC_MMIO_VIA2,          /* $50F02000, 8 KB */
    MAC_PSC_MMIO_REGS,          /* $50F31000, 8 KB */
};

/* unnamed GPIO inputs */
enum {
    MAC_PSC_IN_VIA1,            /* VIA1's interrupt: level 1 */
    MAC_PSC_IN_SCSI_IRQ,        /* pseudo-VIA2 IFR bit 3 */
    MAC_PSC_IN_SCSI_DRQ,        /* IFR bit 0, and the SCSI DMA channel */
    MAC_PSC_IN_FDC,             /* IFR bit 5 */
    MAC_PSC_IN_ENET,            /* level 3 bit 0 */
    MAC_PSC_IN_SCC_A,           /* level 4 bit 1 */
    MAC_PSC_IN_SCC_B,           /* level 4 bit 2 */
    MAC_PSC_IN_NB,
};

/*
 * Named GPIO input "slot", lines 0-6: the slot interrupts (active high
 * here), shown active low in the pseudo-VIA2's slot register. Lines 3-5
 * are NuBus slots $C-$E, line 6 is the built-in video's VBL.
 */
#define MAC_PSC_SLOT_LINES 7

#define MAC_PSC_DMA_CHANNELS 9

typedef struct MacPSCDMASet {
    uint32_t addr;
    uint32_t count;
    uint16_t cmd;
} MacPSCDMASet;

struct MacPSCState {
    SysBusDevice parent_obj;

    MemoryRegion via2_mmio;
    MemoryRegion regs_mmio;
    MemoryRegion *scsi_pdma;    /* the 53C96's pseudo-DMA data window */
    MacMACEState *mace;         /* the Ethernet controller */
    ESCCState *scc;             /* the SCC, on DMA channels 4 to 6 */
    /*
     * A GeoPort adapter on the modem port: it clocks a circular stream out
     * of channel 6 a byte per credit, and its samples run on the sound
     * frames
     */
    bool (*scc_tx_credit)(void *opaque);
    void (*frame_hook)(void *opaque, int64_t at_ns, int64_t period_ns);
    /* the stream up to a frame, once the DSP is there and before its pulse */
    void (*frame_sync)(void *opaque, int64_t at_ns);
    /*
     * whether the next frame may begin: a phone line whose far end fell
     * behind holds the frames, and with them the DSP and the stream, till
     * its samples come
     */
    bool (*frame_ready)(void *opaque);
    void *geoport;
    bool scc_pumping;
    bool dsp_in_run;
    bool in_frame;              /* a frame is being given */
    int64_t frame_due_ns;       /* when the next sound frame is due */
    bool circ_second[MAC_PSC_DMA_CHANNELS];

    /* the DSP3210: it sees the machine's RAM at 0 */
    uint8_t *dsp_ram;
    uint64_t dsp_ram_size;
    uint32_t dsp_hz;            /* CKI; one instruction per 4 */
    struct dsp3210_emu *dsp;
    QEMUTimer *dsp_timer;
    bool dsp_running;
    bool dsp_dead;              /* double error or bkpt: stopped */
    int64_t dsp_last_ns;
    int64_t dsp_start_ns;       /* last release from reset */
    uint8_t dsp_bio, dsp_bioc, dsp_tcon;
    uint8_t dsp_pins_in;        /* driven from outside: BIO3 is a GeoPort */
    uint32_t dsp_timer_count, dsp_timer_reload;
    AddressSpace *dma_as;
    qemu_irq ipl;               /* the CPU's interrupt level, 0-6 */
    QEMUTimer *frame_timer;
    QEMUBH *scsi_bh;
    AudioBackend *audio_be;
    SWVoiceOut *voice;
    SWVoiceIn *voice_in;
    char *audio_in;             /* chardev:<id>: a WAV stream instead */
    CharFrontend audio_chr;
    struct WavStream *wav;

    /* pseudo-VIA2 */
    uint8_t ifr;
    uint8_t ier;
    uint8_t slot_lines;         /* asserted slot interrupts */

    /* levels 3-6: level inputs, latched events and enables */
    uint8_t lvl_src[4];
    uint8_t lvl_latch[4];
    uint8_t lvl_ier[4];

    bool via1_irq;
    bool scsi_drq;
    bool pumping;               /* inside the SCSI DMA loop */
    int cur_ipl;

    /* DMA */
    uint16_t dma_ctrl[MAC_PSC_DMA_CHANNELS];
    MacPSCDMASet dma_set[MAC_PSC_DMA_CHANNELS][2];

    /* sound */
    uint16_t snd_com;
    uint32_t singer_ctl;
    uint32_t snd_in_base;
    uint32_t snd_out_base;
    uint16_t snd_size;
    uint8_t dsp_overrun;
    int64_t snd_epoch_ns;       /* when the sample counter was 0 */
    int64_t frame_next;         /* index of the next frame boundary */
    int16_t *out_ring;          /* stereo samples for the audio backend */
    uint32_t out_head, out_tail;
    bool out_primed;            /* enough is buffered to play from */
    int16_t *in_ring;           /* stereo samples from the host's input */
    uint32_t in_head, in_tail;
    bool in_primed;             /* enough is buffered to take from */
};

/* the 68040 RESET instruction: the DSP is held in reset again */
void mac_psc_cpu_reset(MacPSCState *s);
void mac_psc_scc_dma(void *opaque);
int mac_psc_scc_rx_left(MacPSCState *s);
bool mac_psc_scc_tx_streaming(MacPSCState *s);
int mac_psc_scc_tx_left(MacPSCState *s);

/* New Age floppy DMA (MacNewAgeDMAFunc): channel 3 */
uint32_t mac_psc_fdc_dma(void *opaque, uint8_t *buf, uint32_t len,
                         bool to_mem);

/* MACE receive callback: store a frame through DMA channel 1 */
bool mac_psc_enet_receive(void *opaque, const uint8_t *buf, size_t len,
                          const uint8_t status[4]);

#endif
