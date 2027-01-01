// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

// Wireless mouse movement that survives lost packets.
// The controller adds running totals of all the movement to each mouse packet.
// The dongle outputs the difference with the last total it received, so the
// next packet recovers the movement of the lost ones. The dongle also holds the
// movement while the USB endpoint is busy, instead of discarding it.

#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "hid.h"

// Position in the AT_HID payload (after report id and MouseReport).
#define MOUSE_SYNC_IDX 8

// After a longer silence do not recover movement, to avoid cursor jumps.
// Must be longer than the replay period (HID_REPLAY_THRESHOLD, 64 ms).
#define MOUSE_SYNC_MAX_GAP_US 100000

#define MOUSE_PENDING_LEN 8

typedef struct __packed _MouseSync {
    int16_t total_x;
    int16_t total_y;
    int8_t total_scroll;
} MouseSync;

typedef struct _MouseReceiver {
    uint32_t last_us;
    MouseSync last;
} MouseReceiver;

typedef struct _MousePending {
    MouseReport moves[MOUSE_PENDING_LEN];
    uint8_t count;
} MousePending;

// Controller: Add report to the totals. Totals wrap around by design.
static inline void mouse_sync_add(MouseSync *sync, const MouseReport *report) {
    sync->total_x = (int16_t)(uint16_t)(sync->total_x + report->x);
    sync->total_y = (int16_t)(uint16_t)(sync->total_y + report->y);
    sync->total_scroll = (int8_t)(uint8_t)(sync->total_scroll + report->scroll);
}

// Dongle: Get actual movement from a packet (payload starting at report id).
static inline MouseReport mouse_sync_receive(
    MouseReceiver *receiver,
    const uint8_t *payload,
    uint32_t now
) {
    MouseReport move;
    MouseSync sync;
    memcpy(&move, &payload[1], sizeof(move));
    memcpy(&sync, &payload[MOUSE_SYNC_IDX], sizeof(sync));
    if ((uint32_t)(now - receiver->last_us) <= MOUSE_SYNC_MAX_GAP_US) {
        move.x = (int16_t)(uint16_t)(sync.total_x - receiver->last.total_x);
        move.y = (int16_t)(uint16_t)(sync.total_y - receiver->last.total_y);
        move.scroll = (int8_t)(uint8_t)(sync.total_scroll - receiver->last.total_scroll);
    }
    receiver->last_us = now;
    receiver->last = sync;
    return move;
}

// Dongle: Queue movement for USB. Returns false if a button change was merged.
static inline bool mouse_pending_add(MousePending *pending, MouseReport move) {
    bool ok = true;
    if (pending->count > 0) {
        MouseReport *tail = &pending->moves[pending->count - 1];
        bool full = pending->count == MOUSE_PENDING_LEN;
        if (tail->buttons == move.buttons || full) {
            ok = tail->buttons == move.buttons;
            tail->buttons = move.buttons;
            tail->x += move.x;
            tail->y += move.y;
            tail->scroll += move.scroll;
            tail->pan += move.pan;
            return ok;
        }
    }
    pending->moves[pending->count++] = move;
    return ok;
}

// Dongle: Extract next USB report.
static inline bool mouse_pending_pop(MousePending *pending, MouseReport *report) {
    if (pending->count == 0) return false;
    *report = pending->moves[0];
    pending->count--;
    memmove(&pending->moves[0], &pending->moves[1], pending->count * sizeof(MouseReport));
    return true;
}

void hid_dongle_mouse_add(MouseReport move);
void hid_dongle_mouse_flush();
