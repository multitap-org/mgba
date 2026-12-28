/* Copyright (c) 2026 Multitap
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#ifndef LINK_PORT_H
#define LINK_PORT_H

/* One link port of this console on the frontend's link bus
 * (RETRO_ENVIRONMENT_GET_LINK_INTERFACE, experimental; libretro_link.h,
 * interface version 1 as RetroArch pull request #20167 defines it).
 *
 * This is the part every wire protocol shares: the port's clock (mGBA's own
 * cycle counter, which is 16777216 Hz on a GBA and 8388608 Hz on a Game Boy,
 * exactly the clocks "gba-sio" and "gb-sio" use), the advances the interface
 * asks for, and a queue that applies each message at its landing tick, between
 * two instructions, never when it is received. link_gba.c and link_gb.c put a
 * serial port on top.
 *
 * While the port is attached every retro_run covers one fixed span of emulated
 * time, one video frame's worth of cycles, instead of running to a vblank: the
 * interface asks for it, and it is what lets two consoles meet at every frame
 * edge. The picture shown is the last video frame that finished within it. */

#include <mgba-util/common.h>

CXX_GUARD_START

#include <mgba/core/timing.h>

#include "libretro.h"
#include "libretro_link.h"

struct mCore;

#define LINK_PORT_MAX_MESSAGE 16
#define LINK_PORT_MAX_PENDING 64

struct LinkPortMessage {
	uint64_t tick;
	unsigned from;
	size_t len;
	uint8_t data[LINK_PORT_MAX_MESSAGE];
};

/* What a wire protocol gives the port. Every hook is called on the core's
 * thread, inside retro_run or an attach. */
struct LinkPortProtocol {
	void* context;
	/* How far ahead of itself this console promises to send nothing, in
	 * ticks. Every message it sends lands at least that late, and the consoles
	 * meet once every horizon. */
	uint64_t (*horizon)(void* context);
	/* A message at its landing tick (or right after the instruction that
	 * passed it). */
	void (*apply)(void* context, const struct LinkPortMessage* message);
	/* The bus changed (index and count in struct LinkPort). May come
	 * outside retro_run, at the attach, where nothing may be sent. */
	void (*membership)(void* context);
	/* At every stop of the port inside retro_run (the frame start, each
	 * grant, each landing): a protocol publishes here what it couldn't send
	 * outside retro_run, or what changed without telling it. */
	void (*poll)(void* context);
};

struct LinkPort {
	const struct retro_link_interface* iface;
	retro_link_port_t* handle;
	struct mTiming* timing;
	struct mTimingEvent event;
	struct LinkPortProtocol protocol;

	/* The clock: mGBA's cycle counter is an int32 that wraps (and starts over
	 * at a reset), so it is accumulated into a 64-bit tick here. */
	uint64_t now;
	int32_t lastRaw;
	bool haveRaw;

	uint64_t span;
	uint64_t frameStart;
	uint64_t promise;
	uint64_t grant;
	bool inFrame;
	/* Inside retro_run, the only place messages may be sent. */
	bool inRun;

	int index;
	unsigned count;
	/* Released (RETRO_LINK_WAKE_DETACHED): the release ends with a session
	 * state's load and reports nothing more, so the membership is read again
	 * at the first advance that returns without it. */
	bool released;

	struct LinkPortMessage pending[LINK_PORT_MAX_PENDING];
	unsigned pendingCount;
};

/* retro_init: asks the frontend for the interface. False: no link bus. */
/* Multitap's RETRO_ENVIRONMENT_EXT_LINK_WANTED (libretro_extensions.h in
 * Multitap's host-libretro; PRIVATE, so other frontends answer false): the
 * game started a transfer on its own clock and no peer is on the cable. The
 * frontend may offer to plug more consoles in. Called each time; it keeps
 * no state here. */
#define RETRO_ENVIRONMENT_EXT_LINK_WANTED (RETRO_ENVIRONMENT_PRIVATE | 0x4D08)
void LinkPortWanted(const struct LinkPort* port);

bool LinkPortGetInterface(retro_environment_t environment, struct retro_link_interface* iface,
                          const struct retro_link_port_info* const* ports);

/* retro_load_game, after the console's reset: attaches the port. span: the
 * cycles of one retro_run (one video frame). */
bool LinkPortAttach(struct LinkPort* port, const struct retro_link_interface* iface, unsigned number,
                    const char* protocolId, uint64_t clockRate, uint64_t span, struct mTiming* timing,
                    const struct LinkPortProtocol* protocol);
void LinkPortDetach(struct LinkPort* port);

/* After a reset or a loaded state: mGBA's counter jumped, the tick doesn't. */
void LinkPortReanchor(struct LinkPort* port);

/* retro_run: one span, with the frame-start advance, the advances at every
 * grant and the frame-end publish. runLoop is the core's. */
void LinkPortRunFrame(struct LinkPort* port, struct mCore* core);

/* Where the console stands, in ticks of the port's clock. */
uint64_t LinkPortNow(struct LinkPort* port);
/* The earliest tick this console may send at: its horizon ahead, and never
 * before what it has promised. */
uint64_t LinkPortCommit(struct LinkPort* port);
/* Broadcast (to = RETRO_LINK_BROADCAST) or to one index, stamped at tick. */
void LinkPortSend(struct LinkPort* port, uint64_t tick, unsigned to, const void* data, size_t len);
/* Inside retro_run: a message may be sent now. */
bool LinkPortCanSend(const struct LinkPort* port);
/* On a bus with at least one peer. */
bool LinkPortOnBus(const struct LinkPort* port);

CXX_GUARD_END

#endif
