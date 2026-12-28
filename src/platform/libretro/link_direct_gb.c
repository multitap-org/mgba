/* Copyright (c) 2026 Multitap
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#include "link_direct_gb.h"

#include <mgba/core/core.h>
#include <mgba/internal/gb/gb.h>
#include <mgba/internal/gb/io.h>

/* The "gb-sio" message layout link_gb.c uses, stamped at the tick it is sent. */
#define DIRECT_STATE 1
#define DIRECT_CLOCK 2
#define DIRECT_FLAG_ARMED 1
#define DIRECT_FLAG_FAST 2
#define DIRECT_FLAG_TOOK 8
#define DIRECT_FLAG_OFF 16
#define DIRECT_NUMBER_MASK 0xFFFFFFu

#define DIRECT_XFER_NORMAL 8192
#define DIRECT_XFER_FAST 256

/* How far ahead of the other a console runs before it yields. A clock that
 * reaches a console already past it still ends on time when the gap is
 * shorter than the transfer, so: under a normal transfer's length, and under
 * a fast one's once the cable has carried one. */
#define DIRECT_BOUND_IDLE 4096
#define DIRECT_BOUND_IN_USE 2048
#define DIRECT_BOUND_FAST 192
#define DIRECT_IN_USE_HOLD 1048576

/* Multitap's RETRO_ENVIRONMENT_EXT_LINK_WANTED (link_port.h has it too). */
#ifndef RETRO_ENVIRONMENT_EXT_LINK_WANTED
#define RETRO_ENVIRONMENT_EXT_LINK_WANTED (RETRO_ENVIRONMENT_PRIVATE | 0x4D08)
#endif

static struct GB* _gb(struct GBDirectSIO* sio) {
	return sio->d.p->p;
}

static uint64_t _now(struct GBDirectSIO* sio) {
	int32_t raw = mTimingCurrentTime(sio->timing);
	int32_t delta;
	if (!sio->haveRaw) {
		sio->haveRaw = true;
		sio->lastRaw = raw;
		return sio->now;
	}
	delta = (int32_t) ((uint32_t) raw - (uint32_t) sio->lastRaw);
	sio->lastRaw = raw;
	if (delta > 0) {
		sio->now += (uint64_t) delta;
	}
	return sio->now;
}

static uint64_t _bound(struct GBDirectSIO* sio) {
	bool inUse = sio->clockSeen && sio->now - sio->lastClock < DIRECT_IN_USE_HOLD;
	if (inUse && sio->fastSeen) {
		return DIRECT_BOUND_FAST;
	}
	return inUse ? DIRECT_BOUND_IN_USE : DIRECT_BOUND_IDLE;
}

static void _send(struct GBDirectSIO* sio, uint8_t kind, uint8_t sb, uint8_t flags, uint8_t taken, uint32_t number) {
	struct GBDirectMessage message = { 0 };
	message.tick = _now(sio);
	message.data[0] = kind;
	message.data[2] = sb;
	message.data[3] = flags;
	message.data[4] = taken;
	message.data[5] = number & 0xFF;
	message.data[6] = (number >> 8) & 0xFF;
	message.data[7] = (number >> 16) & 0xFF;
	sio->ext.send(sio->ext.link, &message, sizeof(message));
}

static void _receive(struct GBDirectSIO* sio) {
	struct GBDirectMessage message;
	while (sio->ext.recv(sio->ext.link, &message, sizeof(message)) == sizeof(message)) {
		if (sio->pendingCount >= GB_DIRECT_MAX_PENDING) {
			mLOG(GB_SIO, WARN, "Direct link: queue full, one dropped");
			continue;
		}
		sio->pending[sio->pendingCount++] = message;
	}
}

static bool _busy(struct GBDirectSIO* sio, uint8_t sc) {
	return sio->d.p->remainingBits > 0 || (GBRegisterSCIsEnable(sc) && GBRegisterSCIsShiftClock(sc));
}

static void _publishState(struct GBDirectSIO* sio, uint8_t sb, uint8_t sc) {
	uint8_t flags = 0;
	uint8_t out;
	if (!sio->inFrame || !sio->ext.peer(sio->ext.link)) {
		return;
	}
	if (GBRegisterSCIsEnable(sc) && !GBRegisterSCIsShiftClock(sc) && !_busy(sio, sc)) {
		flags |= DIRECT_FLAG_ARMED;
	}
	if (!GBRegisterSCIsEnable(sc)) {
		flags |= DIRECT_FLAG_OFF;
	}
	out = (flags & DIRECT_FLAG_ARMED) ? sb : 0xFF;
	if (sio->published && out == sio->lastSb && flags == sio->lastFlags) {
		return;
	}
	sio->lastSb = out;
	sio->lastFlags = flags;
	sio->published = true;
	_send(sio, DIRECT_STATE, out, flags, 0, 0);
}

/* A peer's clock that started at `tick`: its bits shifted in so the transfer
 * ends at tick + its length, the bits already due shifted at once. */
static void _shiftIn(struct GBDirectSIO* sio, uint8_t sb, bool fast, uint64_t tick) {
	struct GBSIO* gbSio = sio->d.p;
	struct GB* gb = _gb(sio);
	uint64_t bitTicks = (fast ? DIRECT_XFER_FAST : DIRECT_XFER_NORMAL) / 8;
	uint64_t now = _now(sio);
	uint64_t elapsed = now > tick ? now - tick : 0;
	uint64_t due = elapsed / bitTicks;
	uint64_t delay = bitTicks - (elapsed % bitTicks);
	unsigned i;
	if (due >= 8) {
		due = 7;
		delay = 1;
	}
	sio->fastSeen = fast;
	gbSio->pendingSB = sb;
	gbSio->period = (int) (bitTicks / (2 - gb->doubleSpeed));
	for (i = 0; i < due; ++i) {
		unsigned remaining = 7 - i;
		gb->memory.io[GB_REG_SB] &= ~(128 >> remaining);
		gb->memory.io[GB_REG_SB] |= sb & (128 >> remaining);
	}
	gbSio->remainingBits = 8 - (int) due;
	mTimingDeschedule(&gb->timing, &gbSio->event);
	mTimingSchedule(&gb->timing, &gbSio->event, (int32_t) delay);
	_publishState(sio, gb->memory.io[GB_REG_SB], gb->memory.io[GB_REG_SC]);
}

static void _apply(struct GBDirectSIO* sio, const struct GBDirectMessage* message) {
	const uint8_t* data = message->data;
	if (data[0] == DIRECT_STATE) {
		sio->peerSb = data[2];
		sio->peerArmed = (data[3] & DIRECT_FLAG_ARMED) != 0;
		sio->peerOff = (data[3] & DIRECT_FLAG_OFF) != 0;
	} else if (data[0] == DIRECT_CLOCK) {
		uint8_t sc = _gb(sio)->memory.io[GB_REG_SC];
		bool took = (data[3] & DIRECT_FLAG_TOOK) != 0;
		uint32_t number = (uint32_t) data[5] | ((uint32_t) data[6] << 8) | ((uint32_t) data[7] << 16);
		uint32_t expected = took ? ((sio->transferNumber + 1) & DIRECT_NUMBER_MASK) : sio->transferNumber;
		sio->lastClock = message->tick;
		sio->clockSeen = true;
		sio->fastSeen = (data[3] & DIRECT_FLAG_FAST) != 0;
		if (sio->numberSynced && number != expected) {
			mLOG(GB_SIO, WARN, "Link cable: desync at transfer %u", (unsigned) number);
		}
		sio->transferNumber = number;
		sio->numberSynced = true;
		if (!took) {
			return;
		}
		if (!GBRegisterSCIsEnable(sc) || GBRegisterSCIsShiftClock(sc) || sio->d.p->remainingBits > 0) {
			mLOG(GB_SIO, WARN, "Link cable: desync at transfer %u", (unsigned) number);
			return;
		}
		_shiftIn(sio, data[2], (data[3] & DIRECT_FLAG_FAST) != 0, message->tick);
	}
}

static void _applyDue(struct GBDirectSIO* sio) {
	uint64_t now = _now(sio);
	while (sio->pendingCount > 0 && sio->pending[0].tick <= now) {
		struct GBDirectMessage message = sio->pending[0];
		--sio->pendingCount;
		memmove(&sio->pending[0], &sio->pending[1], sizeof(sio->pending[0]) * sio->pendingCount);
		_apply(sio, &message);
	}
}

static void _schedule(struct GBDirectSIO* sio) {
	uint64_t now = _now(sio);
	uint64_t target = sio->frameStart + sio->span;
	uint64_t delta;
	if (sio->until < target) {
		target = sio->until;
	}
	if (sio->pendingCount > 0 && sio->pending[0].tick < target) {
		target = sio->pending[0].tick;
	}
	delta = target > now ? target - now : 1;
	if (delta > INT32_MAX) {
		delta = INT32_MAX;
	}
	mTimingDeschedule(sio->timing, &sio->event);
	mTimingSchedule(sio->timing, &sio->event, (int32_t) delta);
}

/* Hands the turn over and takes in what the peer sent meanwhile. */
static void _yield(struct GBDirectSIO* sio, uint64_t peerUntil) {
	sio->until = sio->ext.yield(sio->ext.link, _now(sio), peerUntil);
	_receive(sio);
	_applyDue(sio);
}

static void _event(struct mTiming* timing, void* context, uint32_t cyclesLate) {
	struct GBDirectSIO* sio = context;
	struct GB* gb;
	uint64_t frameEnd = sio->frameStart + sio->span;
	uint64_t now;
	UNUSED(timing);
	UNUSED(cyclesLate);
	if (!sio->inFrame) {
		return;
	}
	_applyDue(sio);
	now = _now(sio);
	if (now >= sio->until && now < frameEnd) {
		_yield(sio, now + _bound(sio));
	}
	gb = _gb(sio);
	_publishState(sio, gb->memory.io[GB_REG_SB], gb->memory.io[GB_REG_SC]);
	if (_now(sio) < frameEnd) {
		_schedule(sio);
	}
}

static bool _init(struct GBSIODriver* driver) {
	UNUSED(driver);
	return true;
}

static void _deinit(struct GBSIODriver* driver) {
	UNUSED(driver);
}

static void _writeSB(struct GBSIODriver* driver, uint8_t value) {
	struct GBDirectSIO* sio = (struct GBDirectSIO*) driver;
	_publishState(sio, value, _gb(sio)->memory.io[GB_REG_SC]);
}

static uint8_t _writeSC(struct GBSIODriver* driver, uint8_t value) {
	struct GBDirectSIO* sio = (struct GBDirectSIO*) driver;
	struct GB* gb = _gb(sio);
	uint8_t sb = gb->memory.io[GB_REG_SB];
	if (GBRegisterSCIsEnable(value) && GBRegisterSCIsShiftClock(value) && sio->inFrame &&
	    sio->ext.peer(sio->ext.link)) {
		/* This console clocks a transfer: the peer first catches up to this
		 * tick, so its register is read as it stands now. */
		bool took;
		uint8_t taken;
		uint8_t flags;
		_yield(sio, _now(sio));
		took = sio->peerArmed;
		taken = took ? sio->peerSb : (sio->peerOff ? 0x00 : 0xFF);
		sio->fastSeen = sio->cgb && GBRegisterSCIsClockSpeed(value);
		flags = (took ? DIRECT_FLAG_TOOK : 0) | (sio->fastSeen ? DIRECT_FLAG_FAST : 0);
		sio->lastClock = _now(sio);
		sio->clockSeen = true;
		if (took) {
			sio->transferNumber = (sio->transferNumber + 1) & DIRECT_NUMBER_MASK;
			sio->peerArmed = false;
		}
		sio->numberSynced = true;
		_send(sio, DIRECT_CLOCK, sb, flags, taken, sio->transferNumber);
		driver->p->pendingSB = taken;
	} else if (GBRegisterSCIsEnable(value) && GBRegisterSCIsShiftClock(value) && sio->inFrame) {
		/* The game clocks a byte and nobody is on the cable: the frontend
		 * may offer more consoles. */
		sio->environCb(RETRO_ENVIRONMENT_EXT_LINK_WANTED, (void*) "gb-sio");
	}
	_publishState(sio, sb, value);
	return value;
}

bool GBDirectSIOAttach(struct GBDirectSIO* sio, retro_environment_t environCb, struct mTiming* timing,
                       uint64_t span, bool cgb) {
	memset(sio, 0, sizeof(*sio));
	sio->ext.protocol = "gb-sio";
	if (!environCb(RETRO_ENVIRONMENT_EXT_GET_DIRECT_LINK, &sio->ext) || !sio->ext.yield || !sio->ext.frame) {
		return false;
	}
	sio->d.init = _init;
	sio->d.deinit = _deinit;
	sio->d.writeSB = _writeSB;
	sio->d.writeSC = _writeSC;
	sio->environCb = environCb;
	sio->timing = timing;
	sio->span = span;
	sio->cgb = cgb;
	sio->peerSb = 0xFF;
	sio->event.context = sio;
	sio->event.name = "Libretro direct link";
	sio->event.callback = _event;
	sio->event.priority = 0x7F;
	return true;
}

void GBDirectSIOReanchor(struct GBDirectSIO* sio) {
	sio->haveRaw = false;
}

/* A peer plugged in or out: what was known of the old one goes. */
static void _peerChanged(struct GBDirectSIO* sio, bool peer) {
	sio->hadPeer = peer;
	sio->peerSb = 0xFF;
	sio->peerArmed = false;
	sio->peerOff = false;
	sio->published = false;
	sio->pendingCount = 0;
	sio->transferNumber = 0;
	sio->numberSynced = false;
	mLOG(GB_SIO, INFO, "Direct link: %s", peer ? "a peer is plugged in" : "the peer is gone");
}

void GBDirectSIORunFrame(struct GBDirectSIO* sio, struct mCore* core) {
	struct GB* gb = _gb(sio);
	uint64_t frameEnd;
	uint64_t carry;
	bool peer = sio->ext.peer(sio->ext.link);
	if (peer != sio->hadPeer) {
		_peerChanged(sio, peer);
	}
	/* The session's ticks: this frame starts at frame * span, plus whatever
	 * the last frame ran past its end. */
	_now(sio);
	carry = sio->now > sio->frameStart ? sio->now - sio->frameStart : 0;
	if (carry >= sio->span) {
		carry = 0;
	}
	sio->frameStart = sio->ext.frame(sio->ext.link) * sio->span;
	sio->now = sio->frameStart + carry;
	frameEnd = sio->frameStart + sio->span;
	sio->inFrame = true;
	/* How far this console may run (the peer stands at the frame edge). */
	_yield(sio, _now(sio));
	_publishState(sio, gb->memory.io[GB_REG_SB], gb->memory.io[GB_REG_SC]);
	_schedule(sio);
	while (_now(sio) < frameEnd) {
		core->runLoop(core);
	}
	mTimingDeschedule(sio->timing, &sio->event);
	/* The peer reaches the frame edge too before this frame ends. */
	_yield(sio, frameEnd);
	sio->inFrame = false;
	sio->frameStart = frameEnd;
}
