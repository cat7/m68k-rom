/*
 * Apple TV/FM Radio tuner card (US version)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_MAC_TVTUNER_H
#define HW_MISC_MAC_TVTUNER_H

#include "hw/i2c/i2c.h"
#include "qom/object.h"

#define TYPE_MAC_TV_TUNER   "mac-tv-tuner"
#define TYPE_TDA9850        "tda9850"
#define TYPE_MAC_FM_RADIO   "mac-fm-radio"
OBJECT_DECLARE_SIMPLE_TYPE(MacTVTunerState, MAC_TV_TUNER)
OBJECT_DECLARE_SIMPLE_TYPE(TDA9850State, TDA9850)
OBJECT_DECLARE_SIMPLE_TYPE(MacFMRadioState, MAC_FM_RADIO)

#define MAC_TV_TUNER_I2C_ADDR   0x61    /* 0xC2 on the wire */
#define TDA9850_I2C_ADDR        0x5a    /* 0xB4 on the wire */
#define MAC_FM_RADIO_I2C_ADDR   0x38    /* 0x70 on the wire */

#define TUNER_MAX_STATIONS      256

typedef struct TunerStations {
    uint32_t khz[TUNER_MAX_STATIONS];   /* where something plays */
    unsigned n;                         /* none = everywhere */
} TunerStations;

struct MacTVTunerState {
    I2CSlave parent_obj;

    uint8_t pair[2];            /* the bytes of a transfer, two at a time */
    uint8_t npair;
    bool divider_next;          /* the next pair is the divider */
    uint16_t divider;
    uint8_t control;
    uint8_t band;
    uint64_t frequency;         /* picture carrier in Hz, 0 = not tuned */
    TunerStations stations;
};

struct TDA9850State {
    I2CSlave parent_obj;

    uint8_t regs[16];
    uint8_t sub;
    bool sub_set;
    MacTVTunerState *tuner;
};

/*
 * The radio: a PCF8574A port whose lines drive a TEA5757 radio chip's
 * three-wire bus (data, clock, write enable) and choose between the TV
 * and the radio sound
 */
struct MacFMRadioState {
    I2CSlave parent_obj;

    uint8_t port;               /* the PCF8574A's output latch */
    uint32_t shift;             /* bits coming in */
    uint8_t nbits;
    uint32_t reg;               /* the TEA5757's register */
    uint8_t read_pos;           /* clocks into a read */
    uint64_t frequency;         /* Hz, 0 = not tuned */
    TunerStations stations;
    MacTVTunerState *tuner;
};

/* whether the tuner is set to a channel that has a picture */
bool mac_tv_tuner_signal(MacTVTunerState *s);

#endif
