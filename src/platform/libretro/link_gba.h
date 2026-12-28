/* Copyright (c) 2026 Multitap
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#ifndef LINK_GBA_H
#define LINK_GBA_H

/* The Game Boy Advance link cable over the frontend's link bus, protocol
 * "gba-sio": multiplayer mode for up to four consoles, and normal mode (8 and
 * 32 bits). One console per core instance, each on its own port; the bus in
 * the frontend takes the place of mGBA's GBASIOLockstepCoordinator, which
 * only joins consoles inside one program.
 *
 * The payloads are those of RetroXR/mgba's src/platform/libretro/sio_netlink.c
 * (by Ryan McClelland, MPL-2.0), which defined "gba-sio" for RetroArch's
 * libretro-common/link/PROTOCOLS.md. Every message is 12 bytes: byte 0 the
 * kind, byte 1 the sender's index on the bus, bytes 4-7 and 8-11 two
 * little-endian words.
 *   MODE (1):       the SIO mode (mGBA's enum GBASIOMode), a state token.
 *   XFER_START (2): stamped at the transfer's start; the transfer's length
 *                   in cycles.
 *   XFER_DATA (3):  the sender's word for the transfer. In normal mode a
 *                   console on the external clock sends it when it arms.
 *   LINES (4):      RCNT's low byte (the general-purpose lines), a token.
 *   STATE_ACK (5):  1 for a MODE, 2 for LINES; the token acknowledged.
 * Multitap's additions, in fields RetroXR's driver leaves at 0 and in a new
 * kind, so that both ends of a transfer follow one verdict, the clocking
 * console's, never their own timing:
 *   XFER_START:     second word = VERDICT (bit 31) | the slots counted in the
 *                   transfer (bits 0-3) | the transfer's number (bits 8-30).
 *   XFER_DATA:      second word = the sender's transfer number: the transfer
 *                   it belongs to, or in normal mode the last one it saw.
 *   XFER_VERDICT (8, normal mode): the word the clocking console took from a
 *                   counted peer; second word = slot | number << 8.
 * Every console counts the transfers; a START whose number is not the next
 * one is logged as "Link cable: desync at transfer N".
 * Their driver was written for an earlier draft of the interface, which
 * handed messages over on arrival; this one is written for version 1, where a
 * message is applied at its landing tick. */

#include <mgba-util/common.h>

CXX_GUARD_START

#include <mgba/internal/gba/sio.h>

#include "link_port.h"

struct GBALinkSIO {
	struct GBASIODriver d;
	struct LinkPort* port;

	enum GBASIOMode mode;
	int selfId;
	unsigned peers;

	/* What this console said last, and what is still to say: a MODE or
	 * LINES that comes up outside retro_run waits for the next stop. */
	uint8_t lines;
	bool announceMode;
	bool announceLines;
	uint32_t generation;

	enum GBASIOMode peerModes[MAX_GBAS];
	uint32_t peerModesSeen;
	uint8_t peerLines[MAX_GBAS];
	uint32_t peerLinesSeen;

	/* The transfer in flight, this console's half and its peers'. */
	bool transferActive;
	/* Normal mode on the external clock: the word sent when it armed. */
	bool armedSent;
	uint32_t armedWord;
	uint64_t finishTick;

	/* The running transfer number, the same on every console: the last
	 * transfer started. Synced once a START has carried one. */
	uint32_t transferNumber;
	bool numberSynced;
	/* The transfer in flight: who clocks it, whether its START carried a
	 * verdict, and the slots the verdict counted. */
	int clocker;
	bool verdict;
	uint32_t mask;
	/* The words the transfer moves, by slot. */
	uint32_t words[MAX_GBAS];
	uint32_t wordsSeen;
	/* Normal mode: the armed peers' words that landed since the last
	 * transfer, which the clocking console counts at its start. */
	uint32_t candidates[MAX_GBAS];
	uint32_t candidatesSeen;
};

void GBALinkSIOCreate(struct GBALinkSIO* sio, struct LinkPort* port);
/* The LinkPortProtocol hooks this driver gives the port. */
void GBALinkSIOProtocol(struct GBALinkSIO* sio, struct LinkPortProtocol* protocol);
/* A savestate was loaded: GBAIODeserialize restores the SIO mode without
 * telling the driver (01's lockstep fix), so the driver takes it from the
 * machine here. */
void GBALinkSIOStateLoaded(struct GBALinkSIO* sio, enum GBASIOMode mode);

CXX_GUARD_END

#endif
