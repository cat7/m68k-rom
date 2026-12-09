/*
 * Apple TV/FM Radio tuner card (US version)
 *
 * The card sits on the I2C bus that Cuda drives (pseudo command 0x22).
 * Apple's TV Tuner component finds it by tuning channel 2 at 0xC2 (or
 * 0xC0): a write that gets through is a tuner. It then looks for a
 * sound decoder; at 0xB4 it finds a TDA9850 BTSC stereo decoder, which
 * also tells the FM radio software it is on a US card.
 *
 * The tuner takes four bytes: the divider and the control and band
 * bytes, in either order (a first byte with bit 7 set is the control
 * byte). The picture carrier is divider * 62.5 kHz - 45.75 MHz.
 *
 * Nothing comes through the antenna: the picture and sound come from the
 * machine's video and sound inputs. Each new frequency is sent out as a
 * TUNER_CHANGED event, so whoever feeds those inputs can switch to what
 * plays on that channel. The "stations" property lists the frequencies
 * (in kHz, comma separated) where something plays; elsewhere the decoder
 * finds no signal, so the Mac's Auto Tune finds just those channels.
 * With no list, every channel has the picture.
 *
 * The radio is a TEA5757 behind a PCF8574A port at 0x70: port bit 1 is
 * the data line, bit 2 write enable, bit 3 the clock, bit 0 reads the
 * stereo light (low = stereo), bits 5-7 pick the sound (0 = radio, 3 =
 * TV). The software clocks in 25 bits with write enable high: bit 24
 * search, bit 23 search up, bits 13-0 the frequency in 12.5 kHz steps
 * above 10.7 MHz below it. With write enable low each clock moves the
 * next register bit onto the data line, from bit 24 down; the software
 * always reads 24 bits, so the 25th pulse starts over. Bit 24 still set
 * (data high) means still searching. Search here lands on the next
 * station at once.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/qapi-events-misc.h"
#include "qapi/visitor.h"
#include "qemu/cutils.h"
#include "migration/vmstate.h"
#include "hw/misc/mac_tvtuner.h"
#include "hw/core/qdev-properties.h"
#include "trace.h"

#define TUNER_IF_HZ         45750000ULL
#define TUNER_STEP_HZ       62500ULL
#define TUNER_CATCH_KHZ     1000        /* fine tuning still finds it */

#define TDA9850_STATUS_STEREO   0x20
#define TDA9850_STATUS_SAP      0x40

#define RADIO_IF_HZ         10700000ULL
#define RADIO_STEP_HZ       12500ULL
#define RADIO_CATCH_KHZ     50
#define RADIO_BAND_LO_KHZ   87500
#define RADIO_BAND_HI_KHZ   108000

#define PORT_STEREO         0x01    /* in: low = stereo */
#define PORT_DATA           0x02
#define PORT_WREN           0x04
#define PORT_CLOCK          0x08
#define PORT_SOUND(p)       ((p) >> 5)
#define SOUND_RADIO         0

#define TEA_SEARCH          (1u << 24)
#define TEA_UP              (1u << 23)
#define TEA_FREQ            0x3fff
#define TEA_READ_BITS       24

static bool stations_have(TunerStations *st, uint64_t hz, unsigned catch)
{
    uint64_t khz = hz / 1000;
    unsigned i;

    if (!hz) {
        return false;
    }
    if (!st->n) {
        return true;
    }
    for (i = 0; i < st->n; i++) {
        if (khz + catch > st->khz[i] && khz < st->khz[i] + catch) {
            return true;
        }
    }
    return false;
}

static char *stations_get(TunerStations *st)
{
    GString *str = g_string_new("");
    unsigned i;

    for (i = 0; i < st->n; i++) {
        g_string_append_printf(str, "%s%u", i ? "," : "", st->khz[i]);
    }
    return g_string_free(str, false);
}

static void stations_set(TunerStations *st, const char *value, Error **errp)
{
    g_auto(GStrv) list = g_strsplit(value, ",", -1);
    TunerStations n = { };
    uint64_t khz;
    char **p;

    for (p = list; *p; p++) {
        g_strstrip(*p);
        if (!**p) {
            continue;
        }
        if (qemu_strtou64(*p, NULL, 10, &khz) || !khz || khz > UINT32_MAX) {
            error_setg(errp, "stations: '%s' is not a frequency in kHz", *p);
            return;
        }
        if (n.n == TUNER_MAX_STATIONS) {
            error_setg(errp, "stations: at most %d", TUNER_MAX_STATIONS);
            return;
        }
        n.khz[n.n++] = khz;
    }
    *st = n;
}

static void tuner_announce(Object *obj, const char *band, uint64_t hz,
                           bool station)
{
    g_autofree char *path = object_get_canonical_path(obj);

    qapi_event_send_tuner_changed(path, band, hz, station);
}

bool mac_tv_tuner_signal(MacTVTunerState *s)
{
    return stations_have(&s->stations, s->frequency, TUNER_CATCH_KHZ);
}

static void tv_tuner_tuned(MacTVTunerState *s)
{
    uint64_t hz = s->divider * TUNER_STEP_HZ;

    hz = hz > TUNER_IF_HZ ? hz - TUNER_IF_HZ : 0;
    trace_mac_tv_tuner_tune(s->divider, s->control, s->band, hz);
    if (hz == s->frequency) {
        return;
    }
    s->frequency = hz;
    tuner_announce(OBJECT(s), "tv", hz, mac_tv_tuner_signal(s));
}

static int tv_tuner_event(I2CSlave *i2c, enum i2c_event event)
{
    MacTVTunerState *s = MAC_TV_TUNER(i2c);

    switch (event) {
    case I2C_START_SEND:
        s->npair = 0;
        s->divider_next = true;
        break;
    case I2C_FINISH:
        if (s->divider) {
            tv_tuner_tuned(s);
        }
        break;
    default:
        break;
    }
    return 0;
}

static int tv_tuner_send(I2CSlave *i2c, uint8_t data)
{
    MacTVTunerState *s = MAC_TV_TUNER(i2c);

    if (s->npair == 0 && (data & 0x80)) {
        s->divider_next = false;
    }
    s->pair[s->npair++] = data;
    if (s->npair == 2) {
        if (s->divider_next) {
            s->divider = (s->pair[0] & 0x7f) << 8 | s->pair[1];
        } else {
            s->control = s->pair[0];
            s->band = s->pair[1];
        }
        s->divider_next = !s->divider_next;
        s->npair = 0;
    }
    return 0;
}

/* status: power-on reset done, locked, the AFC centred */
static uint8_t tv_tuner_recv(I2CSlave *i2c)
{
    return 0x42;
}

static char *tv_tuner_get_stations(Object *obj, Error **errp)
{
    return stations_get(&MAC_TV_TUNER(obj)->stations);
}

static void tv_tuner_set_stations(Object *obj, const char *value,
                                  Error **errp)
{
    stations_set(&MAC_TV_TUNER(obj)->stations, value, errp);
}

static void tv_tuner_get_frequency(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    MacTVTunerState *s = MAC_TV_TUNER(obj);

    visit_type_uint64(v, name, &s->frequency, errp);
}

static void tv_tuner_reset(DeviceState *dev)
{
    MacTVTunerState *s = MAC_TV_TUNER(dev);

    s->npair = 0;
    s->divider_next = true;
}

static void tv_tuner_init(Object *obj)
{
    object_property_add_str(obj, "stations", tv_tuner_get_stations,
                            tv_tuner_set_stations);
    object_property_add(obj, "frequency", "uint64", tv_tuner_get_frequency,
                        NULL, NULL, NULL);
}

static const VMStateDescription vmstate_tv_tuner = {
    .name = TYPE_MAC_TV_TUNER,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, MacTVTunerState),
        VMSTATE_UINT8_ARRAY(pair, MacTVTunerState, 2),
        VMSTATE_UINT8(npair, MacTVTunerState),
        VMSTATE_BOOL(divider_next, MacTVTunerState),
        VMSTATE_UINT16(divider, MacTVTunerState),
        VMSTATE_UINT8(control, MacTVTunerState),
        VMSTATE_UINT8(band, MacTVTunerState),
        VMSTATE_UINT64(frequency, MacTVTunerState),
        VMSTATE_END_OF_LIST()
    },
};

static void tv_tuner_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = tv_tuner_event;
    k->send = tv_tuner_send;
    k->recv = tv_tuner_recv;
    device_class_set_legacy_reset(dc, tv_tuner_reset);
    dc->vmsd = &vmstate_tv_tuner;
    dc->desc = "Apple TV/FM Radio card: TV tuner";
}

/*
 * TDA9850: writes start with a register number (4 to 10 are used) and
 * go on to the next ones; a read returns the status, where the decoder
 * says it hears a stereo pilot or a second audio program.
 */
static int tda9850_event(I2CSlave *i2c, enum i2c_event event)
{
    TDA9850State *s = TDA9850(i2c);

    if (event == I2C_START_SEND) {
        s->sub_set = false;
    }
    return 0;
}

static int tda9850_send(I2CSlave *i2c, uint8_t data)
{
    TDA9850State *s = TDA9850(i2c);

    if (!s->sub_set) {
        s->sub = data;
        s->sub_set = true;
        return 0;
    }
    trace_tda9850_write(s->sub, data);
    s->regs[s->sub++ & 15] = data;
    return 0;
}

static uint8_t tda9850_recv(I2CSlave *i2c)
{
    TDA9850State *s = TDA9850(i2c);

    /* the streams are stereo; a station that plays has the pilot */
    return s->tuner && mac_tv_tuner_signal(s->tuner) ?
           TDA9850_STATUS_STEREO : 0;
}

static void tda9850_reset(DeviceState *dev)
{
    TDA9850State *s = TDA9850(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->sub = 0;
    s->sub_set = false;
}

static const VMStateDescription vmstate_tda9850 = {
    .name = TYPE_TDA9850,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, TDA9850State),
        VMSTATE_UINT8_ARRAY(regs, TDA9850State, 16),
        VMSTATE_UINT8(sub, TDA9850State),
        VMSTATE_BOOL(sub_set, TDA9850State),
        VMSTATE_END_OF_LIST()
    },
};

static const Property tda9850_properties[] = {
    DEFINE_PROP_LINK("tuner", TDA9850State, tuner, TYPE_MAC_TV_TUNER,
                     MacTVTunerState *),
};

static void tda9850_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = tda9850_event;
    k->send = tda9850_send;
    k->recv = tda9850_recv;
    device_class_set_legacy_reset(dc, tda9850_reset);
    dc->vmsd = &vmstate_tda9850;
    device_class_set_props(dc, tda9850_properties);
    dc->desc = "Apple TV/FM Radio card: TDA9850 stereo decoder";
}

/* the radio */

static uint64_t radio_hz(uint32_t reg)
{
    uint64_t hz = (reg & TEA_FREQ) * RADIO_STEP_HZ;

    return hz > RADIO_IF_HZ ? hz - RADIO_IF_HZ : 0;
}

static uint32_t radio_divider(uint64_t khz)
{
    return (khz * 1000 + RADIO_IF_HZ) / RADIO_STEP_HZ;
}

static bool radio_on(MacFMRadioState *s)
{
    return PORT_SOUND(s->port) == SOUND_RADIO;
}

static bool radio_station(MacFMRadioState *s)
{
    return stations_have(&s->stations, s->frequency, RADIO_CATCH_KHZ);
}

/* the next station up or down from here; with no list, one a step on */
static uint32_t radio_search(MacFMRadioState *s, uint32_t reg)
{
    uint64_t from = radio_hz(reg) / 1000, best = 0, k;
    bool up = reg & TEA_UP;
    unsigned i;

    if (!s->stations.n) {
        best = up ? from + 200 : from - 200;
    }
    for (i = 0; i < s->stations.n; i++) {
        k = s->stations.khz[i];
        if (k < RADIO_BAND_LO_KHZ || k > RADIO_BAND_HI_KHZ) {
            continue;
        }
        if (up ? k > from + RADIO_CATCH_KHZ && (!best || k < best)
               : k + RADIO_CATCH_KHZ < from && k > best) {
            best = k;
        }
    }
    /* none: the band's end, where the software turns round */
    if (!best) {
        best = up ? RADIO_BAND_HI_KHZ + 200 : RADIO_BAND_LO_KHZ - 200;
    }
    return radio_divider(best);
}

static void radio_tuned(MacFMRadioState *s)
{
    uint64_t hz = radio_hz(s->reg);

    trace_mac_fm_radio_tune(s->reg, hz);
    if (hz == s->frequency) {
        return;
    }
    s->frequency = hz;
    if (radio_on(s)) {
        tuner_announce(OBJECT(s), "fm", hz, radio_station(s));
    }
}

static void radio_port(MacFMRadioState *s, uint8_t port)
{
    uint8_t old = s->port;

    s->port = port;
    trace_mac_fm_radio_port(port, s->nbits, s->read_pos);
    if ((port & PORT_WREN) && !(old & PORT_WREN)) {
        s->shift = 0;
        s->nbits = 0;
    }
    if ((port & PORT_CLOCK) && !(old & PORT_CLOCK)) {
        if (port & PORT_WREN) {
            s->shift = s->shift << 1 | !!(port & PORT_DATA);
            s->nbits++;
        } else {
            /* a read is 24 pulses; the next pulse starts a new one */
            s->read_pos = s->read_pos >= TEA_READ_BITS ? 1 : s->read_pos + 1;
        }
    }
    if (!(port & PORT_WREN) && (old & PORT_WREN) && s->nbits >= 25) {
        trace_mac_fm_radio_latch(s->shift, s->nbits);
        s->reg = s->shift & 0x1ffffff;
        if (s->reg & TEA_SEARCH) {
            s->reg = (s->reg & ~(TEA_SEARCH | TEA_FREQ)) |
                     radio_search(s, s->reg);
        }
        s->read_pos = 0;
        radio_tuned(s);
    }

    /* the sound switch: the radio, or back to the TV */
    if (PORT_SOUND(port) != PORT_SOUND(old)) {
        if (radio_on(s)) {
            if (s->frequency) {
                tuner_announce(OBJECT(s), "fm", s->frequency,
                               radio_station(s));
            }
        } else if (PORT_SOUND(old) == SOUND_RADIO && s->tuner &&
                   s->tuner->frequency) {
            tuner_announce(OBJECT(s->tuner), "tv", s->tuner->frequency,
                           mac_tv_tuner_signal(s->tuner));
        }
    }
}

static int radio_send(I2CSlave *i2c, uint8_t data)
{
    radio_port(MAC_FM_RADIO(i2c), data);
    return 0;
}

static uint8_t radio_recv(I2CSlave *i2c)
{
    MacFMRadioState *s = MAC_FM_RADIO(i2c);
    unsigned pos = s->read_pos;
    uint8_t in = s->port & ~(PORT_DATA | PORT_STEREO);

    /* the data line, when the port lets it float */
    if ((s->port & PORT_DATA) &&
        (pos > 24 || (s->reg >> (24 - pos) & 1))) {
        in |= PORT_DATA;
    }
    if ((s->port & PORT_STEREO) && !radio_station(s)) {
        in |= PORT_STEREO;
    }
    trace_mac_fm_radio_read(in, pos);
    return in;
}

static char *radio_get_stations(Object *obj, Error **errp)
{
    return stations_get(&MAC_FM_RADIO(obj)->stations);
}

static void radio_set_stations(Object *obj, const char *value, Error **errp)
{
    stations_set(&MAC_FM_RADIO(obj)->stations, value, errp);
}

static void radio_get_frequency(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    MacFMRadioState *s = MAC_FM_RADIO(obj);

    visit_type_uint64(v, name, &s->frequency, errp);
}

static void radio_get_on(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    bool on = radio_on(MAC_FM_RADIO(obj));

    visit_type_bool(v, name, &on, errp);
}

static void radio_reset(DeviceState *dev)
{
    MacFMRadioState *s = MAC_FM_RADIO(dev);

    s->port = 0xff;             /* a PCF8574A starts with its lines high */
    s->nbits = 0;
    s->read_pos = 0;
}

static void radio_init(Object *obj)
{
    object_property_add_str(obj, "stations", radio_get_stations,
                            radio_set_stations);
    object_property_add(obj, "frequency", "uint64", radio_get_frequency,
                        NULL, NULL, NULL);
    object_property_add(obj, "on", "bool", radio_get_on, NULL, NULL, NULL);
}

static const VMStateDescription vmstate_radio = {
    .name = TYPE_MAC_FM_RADIO,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, MacFMRadioState),
        VMSTATE_UINT8(port, MacFMRadioState),
        VMSTATE_UINT32(shift, MacFMRadioState),
        VMSTATE_UINT8(nbits, MacFMRadioState),
        VMSTATE_UINT32(reg, MacFMRadioState),
        VMSTATE_UINT8(read_pos, MacFMRadioState),
        VMSTATE_UINT64(frequency, MacFMRadioState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property radio_properties[] = {
    DEFINE_PROP_LINK("tuner", MacFMRadioState, tuner, TYPE_MAC_TV_TUNER,
                     MacTVTunerState *),
};

static void radio_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->send = radio_send;
    k->recv = radio_recv;
    device_class_set_legacy_reset(dc, radio_reset);
    dc->vmsd = &vmstate_radio;
    device_class_set_props(dc, radio_properties);
    dc->desc = "Apple TV/FM Radio card: FM radio";
}

static const TypeInfo mac_tvtuner_types[] = {
    {
        .name = TYPE_MAC_TV_TUNER,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(MacTVTunerState),
        .instance_init = tv_tuner_init,
        .class_init = tv_tuner_class_init,
    },
    {
        .name = TYPE_TDA9850,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(TDA9850State),
        .class_init = tda9850_class_init,
    },
    {
        .name = TYPE_MAC_FM_RADIO,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(MacFMRadioState),
        .instance_init = radio_init,
        .class_init = radio_class_init,
    },
};

DEFINE_TYPES(mac_tvtuner_types)
