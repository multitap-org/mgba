/* Copyright (c) 2026 Multitap
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#include "link_gb.h"

#include <mgba/internal/gb/gb.h>
#include <mgba/internal/gb/io.h>

#define GB_LINK_MESSAGE_SIZE 8
#define GB_LINK_STATE 1
#define GB_LINK_CLOCK 2
#define GB_LINK_FLAG_ARMED 1
#define GB_LINK_FLAG_FAST 2
#define GB_LINK_FLAG_VERDICT 4
#define GB_LINK_FLAG_TOOK 8
#define GB_LINK_FLAG_OFF 16
#define GB_LINK_NUMBER_MASK 0xFFFFFFu

#define GB_LINK_XFER_NORMAL 8192
#define GB_LINK_XFER_FAST 256

/* How far ahead a console promises to send nothing, which is how late each
 * message lands and how often the consoles meet. The clocking end finds the
 * other re-armed only if the game leaves about two horizons and an interrupt
 * between two bytes (Pokémon leaves about 2600 ticks), and the consoles run
 * on two OS threads, where a meeting is costly: a cable in use promises 512
 * (64 after a FAST transfer), an idle one 2048. The values of the SameBoy
 * driver. */
#define GB_LINK_HORIZON_IN_USE 512
#define GB_LINK_HORIZON_FAST 64
#define GB_LINK_HORIZON_IDLE 2048
/* The cable counts as in use for an eighth of a second after a clock. */
#define GB_LINK_IN_USE_HOLD 1048576

static struct GB* _gb(struct GBLinkSIO* sio) {
	return sio->d.p->p;
}

static bool _inUse(struct GBLinkSIO* sio) {
	return sio->clockSeen && LinkPortNow(sio->port) - sio->lastClock < GB_LINK_IN_USE_HOLD;
}

static uint64_t _horizon(void* context) {
	struct GBLinkSIO* sio = context;
	if (sio->fastSeen) {
		return GB_LINK_HORIZON_FAST;
	}
	return _inUse(sio) ? GB_LINK_HORIZON_IN_USE : GB_LINK_HORIZON_IDLE;
}

static void _wireFull(struct GBLinkSIO* sio, uint8_t kind, uint8_t sb, uint8_t flags, uint8_t taken,
                      uint32_t number) {
	uint8_t message[GB_LINK_MESSAGE_SIZE] = { 0 };
	message[0] = kind;
	message[1] = (uint8_t) (sio->port->index >= 0 ? sio->port->index : 0);
	message[2] = sb;
	message[3] = flags;
	message[4] = taken;
	message[5] = number & 0xFF;
	message[6] = (number >> 8) & 0xFF;
	message[7] = (number >> 16) & 0xFF;
	LinkPortSend(sio->port, LinkPortCommit(sio->port), RETRO_LINK_BROADCAST, message, sizeof(message));
}

static void _wire(struct GBLinkSIO* sio, uint8_t kind, uint8_t sb, uint8_t flags) {
	_wireFull(sio, kind, sb, flags, 0, 0);
}

static void _desync(uint32_t number) {
	mLOG(GB_SIO, WARN, "Link cable: desync at transfer %u", (unsigned) number);
}

/* A transfer running: this console clocking one (SC enabled on the internal
 * clock), or shifting a peer's clock in. */
static bool _busy(struct GBLinkSIO* sio, uint8_t sc) {
	return sio->d.p->remainingBits > 0 || (GBRegisterSCIsEnable(sc) && GBRegisterSCIsShiftClock(sc));
}

/* A STATE when what a peer would read changed. sb and sc as they are now,
 * which inside a register write is the value being written. */
static void _publishState(struct GBLinkSIO* sio, uint8_t sb, uint8_t sc) {
	uint8_t flags = 0;
	uint8_t out;
	if (!LinkPortOnBus(sio->port)) {
		sio->published = false;
		return;
	}
	if (!LinkPortCanSend(sio->port)) {
		return;
	}
	if (GBRegisterSCIsEnable(sc) && !GBRegisterSCIsShiftClock(sc) && !_busy(sio, sc)) {
		flags |= GB_LINK_FLAG_ARMED;
	}
	if (!GBRegisterSCIsEnable(sc)) {
		flags |= GB_LINK_FLAG_OFF;
	}
	out = (flags & GB_LINK_FLAG_ARMED) ? sb : 0xFF;
	if (sio->published && out == sio->lastSb && flags == sio->lastFlags) {
		return;
	}
	sio->lastSb = out;
	sio->lastFlags = flags;
	sio->published = true;
	_wire(sio, GB_LINK_STATE, out, flags);
}

/* Shifts a peer's clock in, from now: mGBA's own serial event shifts the byte
 * in, one bit per period, and raises the interrupt after the eighth. Its
 * period is in CPU cycles, doubled at normal speed. */
static void _shiftIn(struct GBLinkSIO* sio, uint8_t sb, bool fast, uint8_t sc) {
	struct GBSIO* gbSio = sio->d.p;
	struct GB* gb = _gb(sio);
	int32_t bitTicks = (int32_t) ((fast ? GB_LINK_XFER_FAST : GB_LINK_XFER_NORMAL) / 8);
	sio->clockReady = false;
	sio->fastSeen = fast;
	gbSio->pendingSB = sb;
	gbSio->remainingBits = 8;
	gbSio->period = bitTicks / (2 - gb->doubleSpeed);
	mTimingDeschedule(&gb->timing, &gbSio->event);
	mTimingSchedule(&gb->timing, &gbSio->event, bitTicks);
	_publishState(sio, gb->memory.io[GB_REG_SB], sc);
}

/* A peer's clock without a verdict: taken if this console is armed on the
 * external clock within the transfer's length, else dropped. sc as it is
 * now. */
static void _takeClock(struct GBLinkSIO* sio, uint8_t sc) {
	uint64_t now = LinkPortNow(sio->port);
	uint64_t length;
	if (!sio->clockReady || now < sio->clockAt || _busy(sio, sc)) {
		return;
	}
	length = sio->clockFast ? GB_LINK_XFER_FAST : GB_LINK_XFER_NORMAL;
	if (!GBRegisterSCIsEnable(sc) || GBRegisterSCIsShiftClock(sc)) {
		if (now > sio->clockAt + length) {
			sio->clockReady = false;
		}
		return;
	}
	_shiftIn(sio, sio->clockSb, sio->clockFast, sc);
}

/* A peer's clock with a verdict, at its stamp: shifted in exactly when the
 * clocking end counted this console as armed. */
static void _followVerdict(struct GBLinkSIO* sio, const uint8_t* data) {
	uint8_t sc = _gb(sio)->memory.io[GB_REG_SC];
	bool took = (data[3] & GB_LINK_FLAG_TOOK) != 0;
	uint32_t number = (uint32_t) data[5] | ((uint32_t) data[6] << 8) | ((uint32_t) data[7] << 16);
	uint32_t expected = took ? ((sio->transferNumber + 1) & GB_LINK_NUMBER_MASK) : sio->transferNumber;
	sio->clockReady = false;
	if (sio->numberSynced && number != expected) {
		_desync(number);
	}
	sio->transferNumber = number;
	sio->numberSynced = true;
	if (!took) {
		return;
	}
	if (!GBRegisterSCIsEnable(sc) || GBRegisterSCIsShiftClock(sc) || sio->d.p->remainingBits > 0) {
		/* Counted as armed, and not armed: the ends disagree. */
		_desync(number);
		return;
	}
	_shiftIn(sio, data[2], (data[3] & GB_LINK_FLAG_FAST) != 0, sc);
}

static void _applyMessage(void* context, const struct LinkPortMessage* message) {
	struct GBLinkSIO* sio = context;
	const uint8_t* data = message->data;
	if (message->len != GB_LINK_MESSAGE_SIZE || !LinkPortOnBus(sio->port)) {
		return;
	}
	if (data[0] == GB_LINK_STATE) {
		sio->peerSb = data[2];
		sio->peerArmed = (data[3] & GB_LINK_FLAG_ARMED) != 0;
		sio->peerOff = (data[3] & GB_LINK_FLAG_OFF) != 0;
	} else if (data[0] == GB_LINK_CLOCK) {
		sio->lastClock = message->tick;
		sio->clockSeen = true;
		sio->clockReady = true;
		sio->clockAt = message->tick;
		sio->clockSb = data[2];
		sio->clockFast = (data[3] & GB_LINK_FLAG_FAST) != 0;
		if (data[3] & GB_LINK_FLAG_VERDICT) {
			_followVerdict(sio, data);
		} else {
			_takeClock(sio, _gb(sio)->memory.io[GB_REG_SC]);
		}
	}
}

static void _forgetPeer(struct GBLinkSIO* sio) {
	sio->peerSb = 0xFF;
	sio->peerArmed = false;
	sio->peerOff = false;
	sio->published = false;
	sio->clockReady = false;
}

static void _membership(void* context) {
	struct GBLinkSIO* sio = context;
	_forgetPeer(sio);
	/* A new cable: the transfers are counted afresh. */
	sio->transferNumber = 0;
	sio->numberSynced = false;
}

static void _poll(void* context) {
	struct GBLinkSIO* sio = context;
	struct GB* gb;
	if (!sio->d.p) {
		return;
	}
	gb = _gb(sio);
	_takeClock(sio, gb->memory.io[GB_REG_SC]);
	_publishState(sio, gb->memory.io[GB_REG_SB], gb->memory.io[GB_REG_SC]);
}

static bool _init(struct GBSIODriver* driver) {
	UNUSED(driver);
	return true;
}

static void _deinit(struct GBSIODriver* driver) {
	UNUSED(driver);
}

static void _writeSB(struct GBSIODriver* driver, uint8_t value) {
	struct GBLinkSIO* sio = (struct GBLinkSIO*) driver;
	_publishState(sio, value, _gb(sio)->memory.io[GB_REG_SC]);
}

static uint8_t _writeSC(struct GBSIODriver* driver, uint8_t value) {
	struct GBLinkSIO* sio = (struct GBLinkSIO*) driver;
	struct GB* gb = _gb(sio);
	uint8_t sb = gb->memory.io[GB_REG_SB];
	if (GBRegisterSCIsEnable(value) && GBRegisterSCIsShiftClock(value) && !LinkPortOnBus(sio->port)) {
		/* The game clocks a byte and nobody is on the cable: the frontend
		 * may offer more consoles (EXT_LINK_WANTED). */
		LinkPortWanted(sio->port);
	}
	if (GBRegisterSCIsEnable(value) && GBRegisterSCIsShiftClock(value) && LinkPortOnBus(sio->port) &&
	    LinkPortCanSend(sio->port)) {
		/* This console clocks a transfer: mGBA has scheduled its bits, and
		 * shifts in what the other end had in its register. Not armed, the
		 * peer still drives the line: 0x00 with its port off, 0xFF while it
		 * clocks a transfer of its own. */
		/* The verdict, decided here once and sent with the clock: whether
		 * the peer counts as armed, and the byte taken from it. */
		bool took = sio->peerArmed;
		uint8_t taken = took ? sio->peerSb : (sio->peerOff ? 0x00 : 0xFF);
		uint8_t flags = GB_LINK_FLAG_VERDICT | (took ? GB_LINK_FLAG_TOOK : 0);
		sio->fastSeen = sio->cgb && GBRegisterSCIsClockSpeed(value);
		if (sio->fastSeen) {
			flags |= GB_LINK_FLAG_FAST;
		}
		sio->lastClock = LinkPortNow(sio->port);
		sio->clockSeen = true;
		if (took) {
			/* Consumed: the peer says ARMED again once it re-arms. */
			sio->transferNumber = (sio->transferNumber + 1) & GB_LINK_NUMBER_MASK;
			sio->peerArmed = false;
		}
		sio->numberSynced = true;
		_wireFull(sio, GB_LINK_CLOCK, sb, flags, taken, sio->transferNumber);
		driver->p->pendingSB = taken;
	}
	_takeClock(sio, value);
	_publishState(sio, sb, value);
	return value;
}

void GBLinkSIOCreate(struct GBLinkSIO* sio, struct LinkPort* port, bool cgb) {
	memset(sio, 0, sizeof(*sio));
	sio->d.init = _init;
	sio->d.deinit = _deinit;
	sio->d.writeSB = _writeSB;
	sio->d.writeSC = _writeSC;
	sio->port = port;
	sio->cgb = cgb;
	_forgetPeer(sio);
}

void GBLinkSIOProtocol(struct GBLinkSIO* sio, struct LinkPortProtocol* protocol) {
	protocol->context = sio;
	protocol->horizon = _horizon;
	protocol->apply = _applyMessage;
	protocol->membership = _membership;
	protocol->poll = _poll;
}
