/* Copyright (c) 2026 Multitap
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#ifndef LINK_GB_H
#define LINK_GB_H

/* The Game Boy link cable over the frontend's link bus, protocol "gb-sio" as
 * RetroArch's libretro-common/link/PROTOCOLS.md defines it (Gambatte's), the
 * same exchange as Multitap's SameBoy driver. Every message is 8 bytes,
 * broadcast:
 *   STATE (1): byte 2 = SB if ARMED else 0xFF, byte 3 bit 0 = ARMED (SC bit 7
 *              set, external clock, no transfer running), byte 3 bit 4 =
 *              OFF (SC bit 7 clear). Sent on change.
 *   CLOCK (2): byte 2 = the byte the clocking end shifts out, byte 3 bit 1 =
 *              FAST (the Game Boy Color's 262144 Hz rate).
 * The end on the internal clock sends CLOCK as its transfer starts and shifts
 * in the byte of the peer's last STATE; a peer there but not ARMED gives 0x00
 * when OFF (a Game Boy not shifting holds its line low) and 0xFF otherwise,
 * and only a missing peer is an open line, 0xFF. A driver that never sends
 * OFF reads as 0xFF. A peer ARMED once its clock reaches
 * the CLOCK's stamp shifts in the CLOCK's byte over the transfer's length
 * (8192 ticks, 256 when FAST); a CLOCK not taken within that is dropped. A
 * tick is mGBA's own Game Boy cycle unit, 8388608 Hz.
 *
 * Multitap's addition, in CLOCK's reserved bytes, so that both ends follow
 * one verdict, the clocking end's, never their own timing:
 *   byte 3 bit 2 = VERDICT, bit 3 = TOOK (the clocking end counted the peer
 *   as armed), byte 4 = the byte it took, bytes 5-7 = the transfer number
 *   (little-endian, counting the transfers that took place).
 * A peer receiving a VERDICT shifts the clock in exactly when TOOK is set, at
 * the CLOCK's stamp, and never otherwise. A CLOCK without one (Gambatte's)
 * follows the window above. A number out of step is logged as "Link cable:
 * desync at transfer N". */

#include <mgba-util/common.h>

CXX_GUARD_START

#include <mgba/internal/gb/sio.h>

#include "link_port.h"

struct GBLinkSIO {
	struct GBSIODriver d;
	struct LinkPort* port;
	bool cgb;

	/* The peer's serial register, from its last STATE that has landed. */
	uint8_t peerSb;
	bool peerArmed;
	bool peerOff;
	/* What this console said last, so a game polling SC doesn't flood the
	 * wire. */
	uint8_t lastSb;
	uint8_t lastFlags;
	bool published;

	uint64_t lastClock;
	bool clockSeen;
	bool fastSeen;

	/* A peer's CLOCK, waiting for this console to be armed. */
	bool clockReady;
	bool clockFast;
	uint64_t clockAt;
	uint8_t clockSb;

	/* The running transfer number, the same at both ends once a VERDICT has
	 * carried one. */
	uint32_t transferNumber;
	bool numberSynced;
};

void GBLinkSIOCreate(struct GBLinkSIO* sio, struct LinkPort* port, bool cgb);
void GBLinkSIOProtocol(struct GBLinkSIO* sio, struct LinkPortProtocol* protocol);

CXX_GUARD_END

#endif
