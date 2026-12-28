/* Copyright (c) 2026 Multitap
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#include "link_gba.h"

#include <mgba/internal/gba/gba.h>
#include <mgba/internal/gba/io.h>

/* Message kinds, numbered as RetroXR/mgba numbers them (append only there:
 * 6 and 7 are the GameCube lead's, on port "gba-joy", not carried here). */
enum {
	GBA_LINK_MODE = 1,
	GBA_LINK_XFER_START = 2,
	GBA_LINK_XFER_DATA = 3,
	GBA_LINK_LINES = 4,
	GBA_LINK_STATE_ACK = 5,
	GBA_LINK_XFER_VERDICT = 8,
};
/* XFER_START's second word: a verdict, the slots it counts, the number. */
#define GBA_LINK_VERDICT 0x80000000u
#define GBA_LINK_SLOT_MASK 0xFu
#define GBA_LINK_NUMBER_MASK 0x7FFFFFu
#define GBA_LINK_MESSAGE_SIZE 12
#define GBA_LINK_TOKEN_CARTRIDGE 0x80000000u
#define GBA_LINK_TOKEN_FLAGS 0xC0000000u

/* The horizon, in cycles: the consoles meet once every horizon.
 *
 * A multiplayer child latches its word when its clock reaches the transfer's
 * start (its IRQ handler writes the next word after the previous transfer)
 * and sends it stamped at most one horizon later, so the horizon stays below
 * the shortest multiplayer transfer, 5755 cycles (two consoles at 115200
 * baud).
 *
 * Normal mode's transfers are far shorter (256 cycles for 32 bits at 2 MHz,
 * 64 for 8 bits), and a horizon below that would have the consoles meet
 * every few dozen cycles. So a console on the external clock sends its word
 * when it arms (start bit set), which is when a game has written it; a
 * console clocking a transfer stamps its start one horizon after it wrote the
 * start bit, so the word of a peer armed before that write lands first. That
 * console counts the peers whose words have landed and says so in the START;
 * a peer it didn't count stays armed for the next transfer, even if it armed
 * before the clock reached it. */
#define GBA_LINK_HORIZON 2048

static void _write32(uint8_t* p, uint32_t value) {
	p[0] = value & 0xFF;
	p[1] = (value >> 8) & 0xFF;
	p[2] = (value >> 16) & 0xFF;
	p[3] = (value >> 24) & 0xFF;
}

static uint32_t _read32(const uint8_t* p) {
	return (uint32_t) p[0] | ((uint32_t) p[1] << 8) | ((uint32_t) p[2] << 16) | ((uint32_t) p[3] << 24);
}

static bool _carried(enum GBASIOMode mode) {
	return mode == GBA_SIO_MULTI || mode == GBA_SIO_NORMAL_8 || mode == GBA_SIO_NORMAL_32;
}

static bool _onBus(const struct GBALinkSIO* sio) {
	return sio->peers >= 2;
}

static struct GBA* _gba(struct GBALinkSIO* sio) {
	return sio->d.p->p;
}

static void _sendTo(struct GBALinkSIO* sio, unsigned to, uint8_t kind, uint32_t a, uint32_t b) {
	uint8_t message[GBA_LINK_MESSAGE_SIZE] = { 0 };
	message[0] = kind;
	message[1] = (uint8_t) sio->selfId;
	_write32(&message[4], a);
	_write32(&message[8], b);
	LinkPortSend(sio->port, LinkPortCommit(sio->port), to, message, sizeof(message));
}

static void _send(struct GBALinkSIO* sio, uint8_t kind, uint32_t a, uint32_t b) {
	_sendTo(sio, RETRO_LINK_BROADCAST, kind, a, b);
}

/* The token that rides with MODE and LINES, as RetroXR's driver builds it: a
 * generation that changes with the bus, and whether a cartridge is in. */
static uint32_t _token(struct GBALinkSIO* sio) {
	uint32_t token = sio->generation & ~GBA_LINK_TOKEN_FLAGS;
	if (_gba(sio)->memory.romSize > 0) {
		token |= GBA_LINK_TOKEN_CARTRIDGE;
	}
	return token;
}

/* MODE and LINES, now if a message may be sent, else at the next stop. */
static void _announce(struct GBALinkSIO* sio) {
	if (!_onBus(sio) || !LinkPortCanSend(sio->port)) {
		return;
	}
	if (sio->announceMode) {
		sio->announceMode = false;
		_send(sio, GBA_LINK_MODE, (uint32_t) sio->mode, _token(sio));
	}
	if (sio->announceLines) {
		sio->announceLines = false;
		_send(sio, GBA_LINK_LINES, sio->lines, _token(sio));
	}
}

/* SIOCNT's "all GBAs ready", id and slave bits are driven by the cable, and a
 * game reads them without writing SIOCNT. The ready line is pulled up, and no
 * console here pulls it down: like mGBA with no cable, and like RetroXR's
 * driver, which found that a console booted before its peers otherwise reads
 * "not ready" once and keeps that answer. */
static void _updateReady(struct GBALinkSIO* sio) {
	struct GBASIO* gbaSio = sio->d.p;
	if (!gbaSio || sio->mode != GBA_SIO_MULTI) {
		return;
	}
	gbaSio->siocnt = GBASIOMultiplayerSetReady(gbaSio->siocnt, true);
	gbaSio->rcnt = GBASIORegisterRCNTSetSd(gbaSio->rcnt, true);
	gbaSio->siocnt = GBASIOMultiplayerSetId(gbaSio->siocnt, sio->selfId);
	gbaSio->siocnt = GBASIOMultiplayerSetSlave(gbaSio->siocnt, sio->selfId || !_onBus(sio));
}

static bool _normalMode(const struct GBALinkSIO* sio) {
	return sio->mode == GBA_SIO_NORMAL_8 || sio->mode == GBA_SIO_NORMAL_32;
}

/* Normal mode, external clock, start bit set: waiting for a peer's clock. */
static bool _armed(const struct GBALinkSIO* sio, uint16_t siocnt) {
	return _normalMode(sio) && GBASIONormalIsStart(siocnt) && !GBASIONormalGetSc(siocnt);
}

static uint32_t _nextNumber(uint32_t number) {
	return (number + 1) & GBA_LINK_NUMBER_MASK;
}

static void _clearTransfer(struct GBALinkSIO* sio) {
	sio->armedSent = false;
	sio->verdict = false;
	sio->clocker = -1;
	sio->mask = 0;
	sio->wordsSeen = 0;
	memset(sio->words, 0xFF, sizeof(sio->words));
}

/* The word this console offers, from the register its mode sends from. */
static uint32_t _localWord(struct GBALinkSIO* sio) {
	struct GBA* gba = _gba(sio);
	switch (sio->mode) {
	case GBA_SIO_NORMAL_8:
		return gba->memory.io[GBA_REG(SIODATA8)] & 0xFF;
	case GBA_SIO_NORMAL_32:
		return (uint32_t) gba->memory.io[GBA_REG(SIODATA32_LO)] |
		       ((uint32_t) gba->memory.io[GBA_REG(SIODATA32_HI)] << 16);
	default:
		return gba->memory.io[GBA_REG(SIOMLT_SEND)];
	}
}

static void _storeWord(struct GBALinkSIO* sio, unsigned index, uint32_t word) {
	if (index >= MAX_GBAS) {
		return;
	}
	sio->words[index] = word;
	sio->wordsSeen |= 1u << index;
}

static void _desync(struct GBALinkSIO* sio, uint32_t number) {
	UNUSED(sio);
	mLOG(GBA_SIO, WARN, "Link cable: desync at transfer %u", (unsigned) number);
}

/* Normal mode: this console's word, sent when it arms, and again if the game
 * changes it while armed. It carries the last transfer this console saw: the
 * clocking console counts it only for the transfer after that one. */
static void _sendArmedWord(struct GBALinkSIO* sio, uint16_t siocnt) {
	uint32_t word;
	if (!_armed(sio, siocnt) || !_onBus(sio) || !LinkPortCanSend(sio->port) || sio->transferActive) {
		return;
	}
	word = _localWord(sio);
	if (sio->armedSent && word == sio->armedWord) {
		return;
	}
	sio->armedSent = true;
	sio->armedWord = word;
	_send(sio, GBA_LINK_XFER_DATA, word, sio->transferNumber);
}

/* mGBA finishes the transfer (registers, busy bit, interrupt) at finishTick. */
static void _scheduleFinish(struct GBALinkSIO* sio, uint64_t finishTick) {
	struct GBASIO* gbaSio = sio->d.p;
	uint64_t now = LinkPortNow(sio->port);
	int32_t delay = finishTick > now ? (int32_t) (finishTick - now) : 1;
	sio->transferActive = true;
	sio->finishTick = finishTick;
	mTimingDeschedule(&gbaSio->p->timing, &gbaSio->completeEvent);
	mTimingSchedule(&gbaSio->p->timing, &gbaSio->completeEvent, delay);
}

/* A transfer still in flight: one that its parent stopped (start bit written
 * back to 0) has no completion left to wait for. */
static bool _transferInFlight(struct GBALinkSIO* sio) {
	return sio->transferActive && mTimingIsScheduled(&sio->d.p->p->timing, &sio->d.p->completeEvent);
}

/* A peer's XFER_START, at its landing tick, which is the transfer's start.
 * With a verdict, this console takes part exactly when the clocking console
 * counted it, whatever its own registers say now: both ends then move the
 * same words. A START without one (RetroXR's driver) counts everyone. */
static void _peerStart(struct GBALinkSIO* sio, unsigned from, uint32_t cycles, uint32_t info) {
	struct GBASIO* gbaSio = sio->d.p;
	struct GBA* gba = _gba(sio);
	bool verdict = (info & GBA_LINK_VERDICT) != 0;
	uint32_t mask = verdict ? (info & GBA_LINK_SLOT_MASK) : GBA_LINK_SLOT_MASK;
	uint32_t number = (info >> 8) & GBA_LINK_NUMBER_MASK;
	uint32_t self = 1u << sio->selfId;
	uint32_t word;
	if (verdict) {
		if (sio->numberSynced && number != _nextNumber(sio->transferNumber)) {
			_desync(sio, number);
		}
		sio->transferNumber = number;
		sio->numberSynced = true;
	}
	if (cycles == 0 || cycles > GBA_ARM7TDMI_FREQUENCY || from >= MAX_GBAS) {
		return;
	}
	if (sio->mode == GBA_SIO_MULTI) {
		/* Only player 0 clocks a multiplayer transfer. */
		if (sio->selfId == 0 || !(mask & self)) {
			return;
		}
		gba->memory.io[GBA_REG(SIOMULTI0)] = 0xFFFF;
		gba->memory.io[GBA_REG(SIOMULTI1)] = 0xFFFF;
		gba->memory.io[GBA_REG(SIOMULTI2)] = 0xFFFF;
		gba->memory.io[GBA_REG(SIOMULTI3)] = 0xFFFF;
		gbaSio->siocnt = GBASIOMultiplayerFillBusy(gbaSio->siocnt);
		gbaSio->rcnt = GBASIORegisterRCNTClearSc(gbaSio->rcnt);
		/* The word is taken now, when the clock reaches it, as hardware
		 * takes it: a child's IRQ handler writes its next word after the
		 * previous transfer. */
		_clearTransfer(sio);
		sio->clocker = (int) from;
		sio->verdict = verdict;
		sio->mask = mask;
		word = _localWord(sio);
		_storeWord(sio, (unsigned) sio->selfId, word);
		_send(sio, GBA_LINK_XFER_DATA, word, sio->transferNumber);
		_scheduleFinish(sio, LinkPortNow(sio->port) + cycles);
	} else if (_normalMode(sio)) {
		if (verdict) {
			if (!(mask & self)) {
				/* Not counted: its word goes out again, for the next
				 * transfer. */
				sio->armedSent = false;
				return;
			}
		} else if (!_armed(sio, gbaSio->siocnt)) {
			return;
		}
		/* The clocking console's word lands right after this START, and the
		 * words it took from the counted peers after that. */
		_clearTransfer(sio);
		sio->clocker = (int) from;
		sio->verdict = verdict;
		sio->mask = mask;
		_scheduleFinish(sio, LinkPortNow(sio->port) + cycles);
	} else if (verdict && (mask & self)) {
		/* Counted while in another mode: the ends disagree. */
		_desync(sio, number);
	}
}

/* An XFER_DATA: a word of the transfer in flight, or in normal mode an armed
 * peer's word for the next one. */
static void _peerData(struct GBALinkSIO* sio, unsigned from, uint32_t word, uint32_t number) {
	if (from >= MAX_GBAS) {
		return;
	}
	if (sio->transferActive && (!sio->verdict || number == sio->transferNumber)) {
		if (sio->mode == GBA_SIO_MULTI && (sio->mask & (1u << from))) {
			_storeWord(sio, from, word);
			return;
		}
		if (_normalMode(sio) && (int) from == sio->clocker) {
			_storeWord(sio, from, word);
			return;
		}
	}
	if (_normalMode(sio) && number == sio->transferNumber) {
		sio->candidates[from] = word;
		sio->candidatesSeen |= 1u << from;
	}
}

/* Normal mode: the word the clocking console took from a counted peer. */
static void _peerVerdict(struct GBALinkSIO* sio, unsigned from, uint32_t word, uint32_t info) {
	unsigned slot = info & 0xFF;
	uint32_t number = (info >> 8) & GBA_LINK_NUMBER_MASK;
	if (!sio->transferActive || (int) from != sio->clocker || slot >= MAX_GBAS) {
		return;
	}
	if (number != sio->transferNumber || !(sio->mask & (1u << slot))) {
		_desync(sio, number);
		return;
	}
	_storeWord(sio, slot, word);
}

static void _applyMessage(void* context, const struct LinkPortMessage* message) {
	struct GBALinkSIO* sio = context;
	const uint8_t* data = message->data;
	unsigned from = message->from;
	if (message->len != GBA_LINK_MESSAGE_SIZE || !_onBus(sio)) {
		return;
	}
	switch (data[0]) {
	case GBA_LINK_MODE:
		if (from < MAX_GBAS) {
			sio->peerModes[from] = (enum GBASIOMode) _read32(&data[4]);
			sio->peerModesSeen |= 1u << from;
			_sendTo(sio, from, GBA_LINK_STATE_ACK, 1, _read32(&data[8]));
		}
		break;
	case GBA_LINK_LINES:
		if (from < MAX_GBAS) {
			sio->peerLines[from] = (uint8_t) _read32(&data[4]);
			sio->peerLinesSeen |= 1u << from;
			_sendTo(sio, from, GBA_LINK_STATE_ACK, 2, _read32(&data[8]));
		}
		break;
	case GBA_LINK_XFER_START:
		_peerStart(sio, from, _read32(&data[4]), _read32(&data[8]));
		break;
	case GBA_LINK_XFER_DATA:
		_peerData(sio, from, _read32(&data[4]), _read32(&data[8]) & GBA_LINK_NUMBER_MASK);
		break;
	case GBA_LINK_XFER_VERDICT:
		_peerVerdict(sio, from, _read32(&data[4]), _read32(&data[8]));
		break;
	case GBA_LINK_STATE_ACK:
	default:
		/* This driver needs no acknowledgements: version 1 of the interface
		 * delivers to every port on the bus, so nothing has to be repeated.
		 * It still sends them for a peer that waits for them. */
		break;
	}
}

static void _forgetPeers(struct GBALinkSIO* sio) {
	memset(sio->peerModes, 0, sizeof(sio->peerModes));
	sio->peerModesSeen = 0;
	memset(sio->peerLines, 0, sizeof(sio->peerLines));
	sio->peerLinesSeen = 0;
	++sio->generation;
	sio->generation &= ~GBA_LINK_TOKEN_FLAGS;
	if (!sio->generation) {
		sio->generation = 1;
	}
}

static void _membership(void* context) {
	struct GBALinkSIO* sio = context;
	struct LinkPort* port = sio->port;
	if (port->index < 0 || port->count < 2 || port->count > MAX_GBAS || port->index >= MAX_GBAS) {
		if (port->count > MAX_GBAS) {
			mLOG(GBA_SIO, WARN, "Link: %u consoles on the cable; a GBA cable carries %i", port->count, MAX_GBAS);
		}
		sio->selfId = 0;
		sio->peers = 0;
	} else {
		sio->selfId = port->index;
		sio->peers = port->count;
	}
	/* Indexed by bus slot: what the slots said before is about other
	 * consoles now. Everyone says it all again. */
	_forgetPeers(sio);
	/* A new cable: the transfers are counted afresh. */
	sio->transferNumber = 0;
	sio->numberSynced = false;
	sio->candidatesSeen = 0;
	sio->announceMode = true;
	sio->announceLines = true;
	if (sio->d.p) {
		_updateReady(sio);
	}
	_announce(sio);
}

static void _poll(void* context) {
	struct GBALinkSIO* sio = context;
	_announce(sio);
	if (sio->d.p) {
		_sendArmedWord(sio, sio->d.p->siocnt);
	}
}

static uint64_t _horizon(void* context) {
	UNUSED(context);
	return GBA_LINK_HORIZON;
}

/* The four general-purpose lines as the cable leaves them: SC and SD are
 * shared and read low if any console pulls them low, SI reads the peer's SO.
 * A line nobody drives floats high. As RetroXR's driver wires them. */
static uint16_t _wireLines(struct GBALinkSIO* sio, uint16_t value) {
	bool sc = true;
	bool sd = true;
	bool si = true;
	unsigned i;
	if (value & 0x10) {
		sc = !!(value & 0x1);
	}
	if (value & 0x20) {
		sd = !!(value & 0x2);
	}
	for (i = 0; i < MAX_GBAS; ++i) {
		uint8_t peer;
		if (!(sio->peerLinesSeen & (1u << i)) || (int) i == sio->selfId) {
			continue;
		}
		peer = sio->peerLines[i];
		if (peer & 0x10) {
			sc = sc && (peer & 0x1);
		}
		if (peer & 0x20) {
			sd = sd && (peer & 0x2);
		}
		if (peer & 0x80) {
			si = si && (peer & 0x8);
		}
	}
	if (!(value & 0x10)) {
		value = (value & ~0x1) | (sc ? 0x1 : 0);
	}
	if (!(value & 0x20)) {
		value = (value & ~0x2) | (sd ? 0x2 : 0);
	}
	if (!(value & 0x40)) {
		value = (value & ~0x4) | (si ? 0x4 : 0);
	}
	return value;
}

static bool _init(struct GBASIODriver* driver) {
	struct GBALinkSIO* sio = (struct GBALinkSIO*) driver;
	sio->mode = driver->p->mode;
	_updateReady(sio);
	return true;
}

static void _deinit(struct GBASIODriver* driver) {
	UNUSED(driver);
}

static void _reset(struct GBASIODriver* driver) {
	struct GBALinkSIO* sio = (struct GBALinkSIO*) driver;
	/* The reset button: this console's side of the wire starts over; the
	 * cable and what the peers said stay. */
	sio->transferActive = false;
	_clearTransfer(sio);
	sio->announceMode = true;
	sio->announceLines = true;
}

/* A multiplayer game alone on the cable: it switches to MULTI and rewrites
 * SIOCNT while it looks for the others, but never writes the start bit
 * (Four Swords: only SIOCNT reads after that). The frontend may offer more
 * consoles (EXT_LINK_WANTED). */
static void _multiAlone(struct GBALinkSIO* sio) {
	if (sio->mode == GBA_SIO_MULTI && !_onBus(sio)) {
		LinkPortWanted(sio->port);
	}
}

static void _setMode(struct GBASIODriver* driver, enum GBASIOMode mode) {
	struct GBALinkSIO* sio = (struct GBALinkSIO*) driver;
	sio->mode = mode;
	sio->transferActive = false;
	_clearTransfer(sio);
	sio->announceMode = true;
	_updateReady(sio);
	_announce(sio);
	_multiAlone(sio);
}

static bool _handlesMode(struct GBASIODriver* driver, enum GBASIOMode mode) {
	UNUSED(driver);
	UNUSED(mode);
	/* Every mode: GBASIOWriteSIOCNT asks deviceId and connectedDevices only
	 * of a driver that handles the mode, and a game that reads "nobody
	 * connected" in the mode it probes from never goes to multiplayer. */
	return true;
}

static int _connectedDevices(struct GBASIODriver* driver) {
	struct GBALinkSIO* sio = (struct GBALinkSIO*) driver;
	/* The other consoles on the cable, not counting this one. */
	return _onBus(sio) ? (int) sio->peers - 1 : 0;
}

static int _deviceId(struct GBASIODriver* driver) {
	struct GBALinkSIO* sio = (struct GBALinkSIO*) driver;
	return sio->selfId;
}

static uint16_t _writeSIOCNT(struct GBASIODriver* driver, uint16_t value) {
	struct GBALinkSIO* sio = (struct GBALinkSIO*) driver;
	/* Alone in normal mode SI reads high, as with no driver at all. */
	if (_normalMode(sio) && !_onBus(sio)) {
		value = GBASIONormalFillSi(value);
	}
	_multiAlone(sio);
	_sendArmedWord(sio, value);
	return value;
}

static uint16_t _writeRCNT(struct GBASIODriver* driver, uint16_t value) {
	struct GBALinkSIO* sio = (struct GBALinkSIO*) driver;
	uint8_t lines = (uint8_t) (value & 0xFF);
	if (lines != sio->lines) {
		sio->lines = lines;
		sio->announceLines = true;
		_announce(sio);
	}
	if (!_onBus(sio)) {
		return value;
	}
	return _wireLines(sio, value);
}

static bool _start(struct GBASIODriver* driver) {
	struct GBALinkSIO* sio = (struct GBALinkSIO*) driver;
	uint64_t commit;
	int32_t cycles;
	uint32_t mask;
	uint32_t number;
	unsigned i;
	if (_carried(sio->mode) && !_onBus(sio) &&
	    (sio->mode == GBA_SIO_MULTI || GBASIONormalGetSc(driver->p->siocnt))) {
		/* The game clocks a transfer and nobody is on the cable: the
		 * frontend may offer more consoles (EXT_LINK_WANTED). */
		LinkPortWanted(sio->port);
	}
	if (!_carried(sio->mode) || !_onBus(sio) || !LinkPortCanSend(sio->port)) {
		/* mGBA times it and the game reads an unanswered cable. */
		return true;
	}
	if (sio->mode == GBA_SIO_MULTI && sio->selfId != 0) {
		return false;
	}
	if (sio->mode != GBA_SIO_MULTI && !GBASIONormalGetSc(driver->p->siocnt)) {
		/* On the external clock: armed, waiting for a peer's clock. */
		return false;
	}
	if (_transferInFlight(sio)) {
		mLOG(GBA_SIO, GAME_ERROR, "Link: transfer restarted while one is in flight");
		return false;
	}
	cycles = GBASIOTransferCycles(sio->mode, driver->p->siocnt, (int) sio->peers - 1);
	if (cycles <= 0) {
		return true;
	}
	/* The verdict: which peers this transfer counts, decided here, once, and
	 * sent to all of them. A multiplayer child counts if its last MODE that
	 * landed says multiplayer; a normal-mode peer if its armed word for this
	 * transfer has landed. */
	mask = 1u << sio->selfId;
	for (i = 0; i < sio->peers && i < MAX_GBAS; ++i) {
		uint32_t bit = 1u << i;
		if ((int) i == sio->selfId) {
			continue;
		}
		if (sio->mode == GBA_SIO_MULTI) {
			if ((sio->peerModesSeen & bit) && sio->peerModes[i] == GBA_SIO_MULTI) {
				mask |= bit;
			}
		} else if (sio->candidatesSeen & bit) {
			mask |= bit;
		}
	}
	number = _nextNumber(sio->transferNumber);
	_clearTransfer(sio);
	sio->transferNumber = number;
	sio->numberSynced = true;
	sio->clocker = sio->selfId;
	sio->verdict = true;
	sio->mask = mask;
	_storeWord(sio, (unsigned) sio->selfId, _localWord(sio));
	/* The transfer starts one horizon ahead, where this console promised
	 * its peers it might; the length rides in the body, a duration that means
	 * the same on every clock. START first, then this console's word, then
	 * in normal mode the words it took. */
	commit = LinkPortCommit(sio->port);
	_send(sio, GBA_LINK_XFER_START, (uint32_t) cycles, GBA_LINK_VERDICT | mask | (number << 8));
	_send(sio, GBA_LINK_XFER_DATA, sio->words[sio->selfId], number);
	if (sio->mode != GBA_SIO_MULTI) {
		for (i = 0; i < MAX_GBAS; ++i) {
			if ((int) i == sio->selfId || !(mask & (1u << i))) {
				continue;
			}
			_storeWord(sio, i, sio->candidates[i]);
			_send(sio, GBA_LINK_XFER_VERDICT, sio->candidates[i], i | (number << 8));
		}
		/* The words not counted were for this transfer: their senders send
		 * them again, for the next. */
		sio->candidatesSeen = 0;
	}
	_scheduleFinish(sio, commit + (uint64_t) cycles);
	return false;
}

/* A slot's word at the transfer's end: a counted slot whose word is missing
 * means the ends disagree. */
static bool _counted(struct GBALinkSIO* sio, unsigned slot) {
	uint32_t bit = 1u << slot;
	if (!_onBus(sio) || slot >= MAX_GBAS || slot >= sio->peers || !(sio->mask & bit)) {
		return false;
	}
	if (!(sio->wordsSeen & bit)) {
		if (sio->verdict) {
			_desync(sio, sio->transferNumber);
		}
		return false;
	}
	return true;
}

static void _finishMultiplayer(struct GBASIODriver* driver, uint16_t data[4]) {
	struct GBALinkSIO* sio = (struct GBALinkSIO*) driver;
	unsigned i;
	for (i = 0; i < 4; ++i) {
		data[i] = _counted(sio, i) ? (uint16_t) sio->words[i] : 0xFFFF;
	}
	sio->transferActive = false;
	_clearTransfer(sio);
}

/* Normal mode is SO to SI: a pair reads each other's word; a chain of more
 * reads the console before it, and the head reads nothing. */
static uint32_t _peerWord(struct GBALinkSIO* sio, uint32_t empty) {
	unsigned other;
	if (!_onBus(sio)) {
		return empty;
	}
	if (sio->peers == 2) {
		other = sio->selfId == 0 ? 1 : 0;
	} else {
		if (sio->selfId == 0) {
			return empty;
		}
		other = (unsigned) sio->selfId - 1;
	}
	return _counted(sio, other) ? sio->words[other] : empty;
}

static uint8_t _finishNormal8(struct GBASIODriver* driver) {
	struct GBALinkSIO* sio = (struct GBALinkSIO*) driver;
	uint8_t data = (uint8_t) _peerWord(sio, 0xFF);
	sio->transferActive = false;
	_clearTransfer(sio);
	return data;
}

static uint32_t _finishNormal32(struct GBASIODriver* driver) {
	struct GBALinkSIO* sio = (struct GBALinkSIO*) driver;
	uint32_t data = _peerWord(sio, 0xFFFFFFFF);
	sio->transferActive = false;
	_clearTransfer(sio);
	return data;
}

void GBALinkSIOStateLoaded(struct GBALinkSIO* sio, enum GBASIOMode mode) {
	/* The mode the state left: unchanged, a rewind or run-ahead load keeps
	 * the transfer as it was; changed, as if the game had just set it (the
	 * peers hear it, a transfer starts over). Either way a multiplayer game
	 * loaded alone asks for the cable. */
	if (sio->mode != mode) {
		_setMode(&sio->d, mode);
	} else {
		_multiAlone(sio);
	}
}

void GBALinkSIOCreate(struct GBALinkSIO* sio, struct LinkPort* port) {
	memset(sio, 0, sizeof(*sio));
	sio->d.init = _init;
	sio->d.deinit = _deinit;
	sio->d.reset = _reset;
	sio->d.setMode = _setMode;
	sio->d.handlesMode = _handlesMode;
	sio->d.connectedDevices = _connectedDevices;
	sio->d.deviceId = _deviceId;
	sio->d.writeSIOCNT = _writeSIOCNT;
	sio->d.writeRCNT = _writeRCNT;
	sio->d.start = _start;
	sio->d.finishMultiplayer = _finishMultiplayer;
	sio->d.finishNormal8 = _finishNormal8;
	sio->d.finishNormal32 = _finishNormal32;
	sio->port = port;
	sio->mode = (enum GBASIOMode) -1;
	sio->generation = 1;
	sio->announceMode = true;
	sio->announceLines = true;
	_clearTransfer(sio);
}

void GBALinkSIOProtocol(struct GBALinkSIO* sio, struct LinkPortProtocol* protocol) {
	protocol->context = sio;
	protocol->horizon = _horizon;
	protocol->apply = _applyMessage;
	protocol->membership = _membership;
	protocol->poll = _poll;
}
