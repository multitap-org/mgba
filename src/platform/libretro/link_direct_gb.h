/* Copyright (c) 2026 Multitap
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#ifndef LINK_DIRECT_GB_H
#define LINK_DIRECT_GB_H
/* EXPERIMENT (direct-link-experiment): the Game Boy link cable over a private
 * Multitap extension instead of the link bus. The frontend runs both consoles
 * on one OS thread, each on a cothread of its own, and a console hands the
 * turn to the other with `yield`: nothing waits on a lock, and a message is
 * in the peer's queue the moment it is sent.
 *
 * The consoles leapfrog: the one behind runs until it is `bound` ticks ahead
 * of the other, then yields. A console that starts a transfer first lets the
 * peer catch up to that very tick, so it reads the peer's register as it
 * stands then. A clock that reaches a peer already past it is shifted in so
 * the transfer still ends where it would have.
 *
 * The frontend's side is host-libretro's libretro_link_session (piccolo's
 * feature-link-cable-direct), RETRO_ENVIRONMENT_EXT_GET_DIRECT_LINK in its
 * libretro_extensions.h; the struct below must match it. */
#include <mgba-util/common.h>

CXX_GUARD_START

#include <mgba/core/timing.h>
#include <mgba/internal/gb/sio.h>
#include "libretro.h"

#define RETRO_ENVIRONMENT_EXT_GET_DIRECT_LINK (RETRO_ENVIRONMENT_PRIVATE | 0x4D07)

struct retro_ext_direct_link {
	const char* protocol;   /* the core fills it: "gb-sio" */
	/* The frontend fills the rest. */
	void* link;
	/* This console stands at `now`; the peer may run until `peer_until`.
	 * Returns how far this console may run, once the peer hands the turn
	 * back (at once if the peer already stands at peer_until or beyond). */
	uint64_t (*yield)(void* link, uint64_t now, uint64_t peer_until);
	void (*send)(void* link, const void* data, size_t len);
	size_t (*recv)(void* link, void* data, size_t cap);   /* 0: none */
	bool (*peer)(void* link);
	uint64_t (*frame)(void* link);   /* the session's frame this retro_run covers */
};

#define GB_DIRECT_MAX_PENDING 64

struct GBDirectMessage {
	uint64_t tick;
	uint8_t data[8];
};

struct mCore;

struct GBDirectSIO {
	struct GBSIODriver d;
	struct retro_ext_direct_link ext;
	retro_environment_t environCb; /* for EXT_LINK_WANTED */
	struct mTiming* timing;
	struct mTimingEvent event;
	uint64_t now;
	int32_t lastRaw;
	bool haveRaw;
	uint64_t span;
	uint64_t frameStart;
	uint64_t until;
	bool inFrame;
	bool cgb;
	bool hadPeer;

	uint8_t peerSb;
	bool peerArmed;
	bool peerOff;
	uint8_t lastSb;
	uint8_t lastFlags;
	bool published;
	bool fastSeen;
	bool clockSeen;
	uint64_t lastClock;
	uint32_t transferNumber;
	bool numberSynced;

	struct GBDirectMessage pending[GB_DIRECT_MAX_PENDING];
	unsigned pendingCount;
};

bool GBDirectSIOAttach(struct GBDirectSIO* sio, retro_environment_t environCb, struct mTiming* timing,
                       uint64_t span, bool cgb);
void GBDirectSIORunFrame(struct GBDirectSIO* sio, struct mCore* core);
void GBDirectSIOReanchor(struct GBDirectSIO* sio);

CXX_GUARD_END

#endif
