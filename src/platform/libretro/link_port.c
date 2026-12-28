/* Copyright (c) 2026 Multitap
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#include "link_port.h"

#include <mgba/core/core.h>
#include <mgba/core/log.h>

mLOG_DECLARE_CATEGORY(LIBRETRO_LINK);
mLOG_DEFINE_CATEGORY(LIBRETRO_LINK, "Libretro link", "libretro.link");

static void _linkEvent(struct mTiming* timing, void* context, uint32_t cyclesLate);

static uint64_t _min(uint64_t a, uint64_t b) {
	return a < b ? a : b;
}

static uint64_t _max(uint64_t a, uint64_t b) {
	return a > b ? a : b;
}

/* The frontend's environment callback, for LinkPortWanted (one core per
 * console: a frontend running several loads a copy of the core for each). */
static retro_environment_t _environment;
static const char* _wantedProtocol;

void LinkPortWanted(const struct LinkPort* port) {
	if (port->handle && _environment) {
		_environment(RETRO_ENVIRONMENT_EXT_LINK_WANTED, (void*) _wantedProtocol);
	}
}

bool LinkPortGetInterface(retro_environment_t environment, struct retro_link_interface* iface,
                          const struct retro_link_port_info* const* ports) {
	_environment = environment;
	_wantedProtocol = ports && ports[0] ? ports[0]->protocol_id : NULL;
	memset(iface, 0, sizeof(*iface));
	iface->interface_version = RETRO_LINK_INTERFACE_VERSION;
	iface->ports = ports;
	if (!environment(RETRO_ENVIRONMENT_GET_LINK_INTERFACE, iface)) {
		memset(iface, 0, sizeof(*iface));
		return false;
	}
	return true;
}

uint64_t LinkPortNow(struct LinkPort* port) {
	int32_t raw = mTimingCurrentTime(port->timing);
	int32_t delta;
	if (!port->haveRaw) {
		port->haveRaw = true;
		port->lastRaw = raw;
		return port->now;
	}
	/* Unsigned subtraction read as signed: the wrap of the int32 counter is
	 * just another step forward. Called at least once a frame, far more often
	 * than it would take to wrap. */
	delta = (int32_t) ((uint32_t) raw - (uint32_t) port->lastRaw);
	port->lastRaw = raw;
	if (delta > 0) {
		port->now += (uint64_t) delta;
	}
	return port->now;
}

void LinkPortReanchor(struct LinkPort* port) {
	port->haveRaw = false;
}

bool LinkPortCanSend(const struct LinkPort* port) {
	return port->handle && port->inRun;
}

bool LinkPortOnBus(const struct LinkPort* port) {
	return port->handle && port->index >= 0 && port->count >= 2;
}

uint64_t LinkPortCommit(struct LinkPort* port) {
	uint64_t commit = LinkPortNow(port) + port->protocol.horizon(port->protocol.context);
	return _max(commit, port->promise);
}

void LinkPortSend(struct LinkPort* port, uint64_t tick, unsigned to, const void* data, size_t len) {
	if (!LinkPortCanSend(port)) {
		return;
	}
	port->iface->send_msg(port->handle, tick, to, data, len);
}

static void _readMembership(struct LinkPort* port) {
	unsigned count = 0;
	port->index = port->iface->peers(port->handle, &count);
	port->count = port->index >= 0 ? count : 0;
	port->protocol.membership(port->protocol.context);
}

static void _receiveAll(struct LinkPort* port) {
	while (true) {
		struct LinkPortMessage* message;
		uint8_t buffer[LINK_PORT_MAX_MESSAGE];
		uint64_t tick = 0;
		unsigned from = 0;
		size_t len = sizeof(buffer);
		if (!port->iface->recv_msg(port->handle, &tick, &from, buffer, &len)) {
			if (len == 0) {
				return;
			}
			/* Longer than any message of ours: discarded. */
			port->iface->recv_msg(port->handle, NULL, NULL, NULL, NULL);
			continue;
		}
		if (port->pendingCount >= LINK_PORT_MAX_PENDING) {
			/* Dropped rather than applied early, which would depend on when it
			 * arrived. No peer of ours sends that much within one horizon. */
			mLOG(LIBRETRO_LINK, WARN, "Link: message queue full, one dropped");
			continue;
		}
		/* Messages come out in landing order, and each drain only hands out
		 * messages that land at or after the previous grant, so appending
		 * keeps the queue in order. */
		message = &port->pending[port->pendingCount];
		++port->pendingCount;
		message->tick = tick;
		message->from = from;
		message->len = len;
		memcpy(message->data, buffer, len);
	}
}

static void _advance(struct LinkPort* port, uint64_t local, bool frameEndPublish) {
	uint64_t frameEnd = port->frameStart + port->span;
	uint64_t request;
	uint32_t wake = RETRO_LINK_WAKE_NONE;
	if (frameEndPublish) {
		port->promise = _max(port->promise, local);
		request = local;
	} else {
		uint64_t horizon = port->protocol.horizon(port->protocol.context);
		port->promise = _max(port->promise, local + horizon);
		request = _min(local + horizon, frameEnd);
	}
	port->grant = port->iface->advance(port->handle, local, port->promise, request, &wake);
	if (wake & RETRO_LINK_WAKE_DETACHED) {
		/* Released: the session is shutting down or loading a state. Run
		 * freely to the frame's end, and read the membership again once the
		 * release is over (a release is not a pulled cable). */
		if (!port->released) {
			port->released = true;
			port->index = -1;
			port->count = 0;
			port->protocol.membership(port->protocol.context);
		}
	} else if (port->released || (wake & RETRO_LINK_WAKE_TOPOLOGY)) {
		port->released = false;
		_readMembership(port);
	}
	_receiveAll(port);
}

/* What has landed by now, between two instructions. */
static void _applyDue(struct LinkPort* port) {
	uint64_t now = LinkPortNow(port);
	while (port->pendingCount > 0 && port->pending[0].tick <= now) {
		struct LinkPortMessage message = port->pending[0];
		--port->pendingCount;
		memmove(&port->pending[0], &port->pending[1], sizeof(port->pending[0]) * port->pendingCount);
		port->protocol.apply(port->protocol.context, &message);
	}
}

/* The next stop: the grant, the next landing, or the frame's end. */
static void _schedule(struct LinkPort* port) {
	uint64_t now = LinkPortNow(port);
	uint64_t target = port->frameStart + port->span;
	uint64_t delta;
	if (port->grant != RETRO_LINK_UNBOUNDED) {
		target = _min(target, port->grant);
	}
	if (port->pendingCount > 0) {
		target = _min(target, port->pending[0].tick);
	}
	delta = target > now ? target - now : 1;
	if (delta > INT32_MAX) {
		delta = INT32_MAX;
	}
	mTimingDeschedule(port->timing, &port->event);
	mTimingSchedule(port->timing, &port->event, (int32_t) delta);
}

static void _linkEvent(struct mTiming* timing, void* context, uint32_t cyclesLate) {
	struct LinkPort* port = context;
	uint64_t frameEnd = port->frameStart + port->span;
	UNUSED(timing);
	UNUSED(cyclesLate);
	if (!port->inFrame) {
		return;
	}
	_applyDue(port);
	/* Past the grant (an instruction or a DMA may finish beyond it): counts
	 * as stopped at the grant. */
	while (port->grant != RETRO_LINK_UNBOUNDED && LinkPortNow(port) >= port->grant && port->grant < frameEnd) {
		_advance(port, port->grant, false);
		_applyDue(port);
	}
	port->protocol.poll(port->protocol.context);
	if (LinkPortNow(port) < frameEnd) {
		_schedule(port);
	}
}

bool LinkPortAttach(struct LinkPort* port, const struct retro_link_interface* iface, unsigned number,
                    const char* protocolId, uint64_t clockRate, uint64_t span, struct mTiming* timing,
                    const struct LinkPortProtocol* protocol) {
	memset(port, 0, sizeof(*port));
	if (!iface || !iface->attach) {
		return false;
	}
	port->handle = iface->attach(number, protocolId, clockRate);
	if (!port->handle) {
		mLOG(LIBRETRO_LINK, WARN, "Link: the frontend refused port %u (%s)", number, protocolId);
		return false;
	}
	port->iface = iface;
	port->timing = timing;
	port->protocol = *protocol;
	port->span = span;
	port->grant = RETRO_LINK_UNBOUNDED;
	port->event.context = port;
	port->event.name = "Libretro link";
	port->event.callback = _linkEvent;
	port->event.priority = 0x7F;
	_readMembership(port);
	mLOG(LIBRETRO_LINK, INFO, "Link: port %u attached (%s), %s", number, protocolId,
	     LinkPortOnBus(port) ? "a peer is plugged in" : "nothing plugged in yet");
	return true;
}

void LinkPortDetach(struct LinkPort* port) {
	if (!port->handle) {
		return;
	}
	mTimingDeschedule(port->timing, &port->event);
	port->iface->detach(port->handle);
	port->handle = NULL;
	port->index = -1;
	port->count = 0;
}

void LinkPortRunFrame(struct LinkPort* port, struct mCore* core) {
	uint64_t frameEnd = port->frameStart + port->span;
	port->inRun = true;
	port->inFrame = true;
	LinkPortNow(port);
	/* The frame-start advance, at the edge. Whatever the last frame ran past
	 * its end (port->now beyond frameStart) is carried into this one. */
	_advance(port, port->frameStart, false);
	_applyDue(port);
	port->protocol.poll(port->protocol.context);
	_schedule(port);
	while (LinkPortNow(port) < frameEnd) {
		core->runLoop(core);
	}
	mTimingDeschedule(port->timing, &port->event);
	port->inFrame = false;
	/* The frame-end publish: asks for nothing, returns at once. */
	_advance(port, frameEnd, true);
	port->frameStart = frameEnd;
	port->inRun = false;
}
