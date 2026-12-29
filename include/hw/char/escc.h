#ifndef HW_ESCC_H
#define HW_ESCC_H

#include "chardev/char-fe.h"
#include "chardev/char-serial.h"
#include "hw/core/sysbus.h"
#include "ui/input.h"
#include "qom/object.h"

/* escc.c */
#define TYPE_ESCC "escc"
#define ESCC_SIZE 4

OBJECT_DECLARE_SIMPLE_TYPE(ESCCState, ESCC)

typedef enum {
    escc_chn_a, escc_chn_b,
} ESCCChnID;

typedef enum {
    escc_serial, escc_kbd, escc_mouse,
} ESCCChnType;

#define ESCC_SERIO_QUEUE_SIZE 256

typedef struct {
    uint8_t data[ESCC_SERIO_QUEUE_SIZE];
    int rptr, wptr, count;
} ESCCSERIOQueue;

/*
 * Something on a channel's pins instead of the character device: it sees
 * DTR (WR5 bit 7), the receiver coming on, the receiver going to DMA, the
 * driver polling RR0 and the bytes sent, and feeds the receiver with
 * escc_push_rx(). Apple's GeoPort Telecom Adapter is one.
 */
typedef struct ESCCPeer {
    void (*dtr)(void *opaque, bool high);
    void (*rx_on)(void *opaque);
    void (*rx_dma)(void *opaque);
    void (*rr0_read)(void *opaque);
    void (*tx)(void *opaque, uint8_t val);
} ESCCPeer;

/* what a channel's /W//REQ pin asks for (WR1 bits 5-7) */
typedef enum {
    ESCC_WREQ_NONE, ESCC_WREQ_RX, ESCC_WREQ_TX,
} ESCCWreq;

#define ESCC_SERIAL_REGS 16
typedef struct ESCCChannelState {
    qemu_irq irq;
    uint32_t rxint, txint, rxint_under_svc, txint_under_svc;
    struct ESCCChannelState *otherchn;
    uint32_t reg;
    uint8_t wregs[ESCC_SERIAL_REGS], rregs[ESCC_SERIAL_REGS];
    ESCCSERIOQueue queue;
    CharFrontend chr;
    int e0_mode, led_mode, caps_lock_mode, num_lock_mode;
    int disabled;
    int clock;
    uint32_t vmstate_dummy;
    ESCCChnID chn; /* this channel, A (base+4) or B (base+0) */
    ESCCChnType type;
    uint8_t rx, tx;
    QemuInputHandlerState *hs;
    char *sunkbd_layout;
    int sunmouse_dx;
    int sunmouse_dy;
    int sunmouse_buttons;

    /* Baud rate generator zero count (external/status) interrupt */
    QEMUTimer *brg_timer;
    uint32_t brg_freq;      /* PCLK */
    uint32_t rtxc_freq;
    uint8_t zcint;

    const ESCCPeer *peer;
    void *peer_opaque;
    struct ESCCState *escc;
} ESCCChannelState;

struct ESCCState {
    SysBusDevice parent_obj;

    struct ESCCChannelState chn[2];
    uint32_t it_shift;
    bool bit_swap;
    MemoryRegion mmio;
    uint32_t disabled;
    uint32_t frequency;
    uint32_t pclk;

    /* a DMA controller on the request pins, told when they may have changed */
    void (*dma_notify)(void *opaque);
    void *dma_opaque;
};

void escc_attach_peer(ESCCState *s, ESCCChnID chn, const ESCCPeer *peer,
                      void *opaque);
int escc_push_rx(ESCCState *s, ESCCChnID chn, const uint8_t *buf, int len);
int escc_rx_held(ESCCState *s, ESCCChnID chn);
void escc_set_dma_notify(ESCCState *s, void (*fn)(void *), void *opaque);
void escc_dma_notify(ESCCState *s);
ESCCWreq escc_wreq(ESCCState *s, ESCCChnID chn, bool *asks);
bool escc_tx_enabled(ESCCState *s, ESCCChnID chn);
uint8_t escc_dma_read(ESCCState *s, ESCCChnID chn);
void escc_dma_write(ESCCState *s, ESCCChnID chn, uint8_t val);

#endif
