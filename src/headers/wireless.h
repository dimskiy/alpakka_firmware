// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#pragma once
#include "ctrl.h"
#include "config.h"

#define BATTERY_MIN 2700
#define BATTERY_MAX 3350
#define BATTERY_LOW_THRESHOLD 2810
#define BATTERY_CAPACITY (BATTERY_MAX - BATTERY_MIN)

#define FAKE_PAIR_TIME_MS 2000
#define WIRELESS_LOST_TIMEOUT_US 5000000 //5 sec, after being connected.
#define WIRELESS_SEARCH_TIMEOUT_US 10000000 //10 sec, if never connected.
#define WIRELESS_HEARBEAT_INTERVAL_US 250000 //250 ms
#define WIRELESS_DIAG_INTERVAL_US 2000000 //2 sec

// Unused tail bytes in AT_HID payload carry a rolling sequence number.
#define AT_HID_SEQ_MAGIC 0xA5
#define AT_HID_SEQ_MAGIC_IDX 30
#define AT_HID_SEQ_IDX 31

void wireless_init();
void wireless_controller_task();
void wireless_dongle_task();
void wireless_set_uart_data_mode(bool mode);

void wireless_send_hid(uint8_t report_id, void *packet, uint8_t len);
void wireless_send_webusb(Ctrl ctrl);
void wireless_send_usb_protocol(Protocol protocol);
void wireless_diag_record_loop_time(uint32_t used_us, bool overrun);

void wireless_reset_connection();
bool is_wireless_timed_out();
