/*
 * Apple GeoPort Telecom Adapter on the modem port of a Quadra 840AV, and
 * a phone line behind it
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHAR_MAC_GEOPORT_H
#define HW_CHAR_MAC_GEOPORT_H

#include "hw/char/escc.h"
#include "hw/misc/mac_psc.h"

typedef struct MacGeoPort MacGeoPort;

/*
 * Plugs an adapter into channel A of @escc, whose DMA the PSC does.
 * @listen_port: the UDP port the line takes calls from other computers on
 * (0: it only calls out); @book: a phone book file, or NULL.
 */
MacGeoPort *mac_geoport_new(ESCCState *escc, MacPSCState *psc,
                            uint16_t listen_port, const char *book);

/* what the line is doing, for the monitor */
void mac_geoport_info(MacGeoPort *gp, GString *buf);

#endif
