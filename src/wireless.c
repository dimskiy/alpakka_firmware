// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#include <stdio.h>
#include <string.h>
#include <pico/time.h>
#include <hardware/uart.h>
#include "wireless.h"
#include "config.h"
#include "pin.h"
#include "hid.h"
#include "mouse_sync.h"
#include "loop.h"
#include "logging.h"
#include "common.h"
#include "uart.h"
#include "esp.h"
#include "ctrl.h"
#include "webusb.h"

static bool uart_data_mode = false;

static MouseSync mouse_sync = {0,};  // Controller: Totals of the movement sent.
static MouseReceiver mouse_receiver = {0,};  // Dongle: Last totals received.

uint32_t heartbeat_received_time = 0, heartbeat_sent_time = 0;
static bool heartbeat_received = false;  // Any heartbeat since wireless mode started.

// Wireless diagnostics state.
static uint8_t diag_hid_tx_seq = 0;
#ifdef DEVICE_DONGLE
    static bool diag_has_hid_seq = false;
    static uint8_t diag_last_hid_seq = 0;
    static uint32_t diag_hid_rx_ok = 0;
    static uint32_t diag_hid_rx_lost = 0;
    static uint32_t diag_hid_rx_ooo = 0;
    static uint32_t diag_mouse_last_move_us = 0;
    static uint32_t diag_mouse_max_gap_ms = 0;
#endif
#ifdef DEVICE_ALPAKKA_V1
    static uint32_t diag_hb_max_gap_ms = 0;
#endif
static uint32_t diag_uart_unknown_at = 0;
static uint32_t diag_uart_sync_resets = 0;
static uint32_t diag_loop_overruns = 0;
static uint32_t diag_loop_max_used_us = 0;
static uint32_t diag_last_report_us = 0;

void wireless_diag_record_loop_time(uint32_t used_us, bool overrun) {
    if (used_us > diag_loop_max_used_us) diag_loop_max_used_us = used_us;
    if (overrun) diag_loop_overruns++;
}

static void wireless_diag_report() {
    uint32_t now = time_us_32();
    if (diag_last_report_us == 0) {
        diag_last_report_us = now;
        return;
    }
    if ((uint32_t)(now - diag_last_report_us) < WIRELESS_DIAG_INTERVAL_US) return;
    diag_last_report_us = now;

    uint32_t uart_ovf = uart_rx_take_overflow_count();
    uint32_t uart_unk = diag_uart_unknown_at;
    uint32_t uart_syn = diag_uart_sync_resets;
    uint32_t loop_ovf = diag_loop_overruns;
    uint32_t loop_max = diag_loop_max_used_us;
    diag_uart_unknown_at = 0;
    diag_uart_sync_resets = 0;
    diag_loop_overruns = 0;
    diag_loop_max_used_us = 0;

    #ifdef DEVICE_DONGLE
        uint32_t mouse_drop = 0;
        uint32_t other_drop = 0;
        hid_diag_take_usb_drops(&mouse_drop, &other_drop);
        uint32_t ok = diag_hid_rx_ok;
        uint32_t lost = diag_hid_rx_lost;
        uint32_t ooo = diag_hid_rx_ooo;
        uint32_t mgap = diag_mouse_max_gap_ms;
        diag_hid_rx_ok = 0;
        diag_hid_rx_lost = 0;
        diag_hid_rx_ooo = 0;
        diag_mouse_max_gap_ms = 0;

        bool has_issue = (
            lost || ooo || mouse_drop || other_drop ||
            uart_ovf || uart_unk || uart_syn || loop_ovf
        );
        if (has_issue || logging_has_mask(LOG_WIRELESS)) {
            info(
                "RF-D: ok=%lu lost=%lu ooo=%lu uD=%lu/%lu mg=%lums lO=%lu\n",
                ok, lost, ooo, mouse_drop, other_drop, mgap, loop_ovf
            );
            if (uart_ovf || uart_unk || uart_syn || loop_ovf) {
                info(
                    "UART-D: ovf=%lu unk=%lu syn=%lu lMax=%luus\n",
                    uart_ovf, uart_unk, uart_syn, loop_max
                );
            }
        }
    #elif defined DEVICE_ALPAKKA_V1
        uint32_t hb_gap = diag_hb_max_gap_ms;
        diag_hb_max_gap_ms = 0;
        bool has_issue = (
            uart_ovf || uart_unk || uart_syn || loop_ovf || hb_gap >= 1500
        );
        if (has_issue || logging_has_mask(LOG_WIRELESS)) {
            info(
                "RF-C: hbG=%lums ovf=%lu unk=%lu syn=%lu lO=%lu/%luus\n",
                hb_gap, uart_ovf, uart_unk, uart_syn, loop_ovf, loop_max
            );
        }
    #else
        (void)uart_ovf;
        (void)uart_unk;
        (void)uart_syn;
        (void)loop_ovf;
        (void)loop_max;
    #endif
}

void wireless_set_uart_data_mode(bool mode) {
    info("RF: data_mode=%i\n", mode);
    uart_data_mode = mode;
    if (mode) {
        esp_restart();
        uart_deinit(ESP_UART);
        uart_init(ESP_UART, ESP_DATA_BAUD);
        info("RF: UART1 init (%i)\n", ESP_DATA_BAUD);
        uart_rx_buffer_init();
        irq_set_exclusive_handler(UART1_IRQ, uart_rx_irq_callback);
        irq_set_enabled(UART1_IRQ, true);
        uart_set_irq_enables(ESP_UART, true, false);  // RX - TX
    } else {
        uart_deinit(ESP_UART);
        uart_init(ESP_UART, ESP_BOOTLOADER_BAUD);
        info("RF: UART1 init (%i)\n", ESP_BOOTLOADER_BAUD);
    }
}

void wireless_init() {
    #ifdef DEVICE_HAS_MARMOTA
        info("RF: Init\n");
        // Prepare ESP.
        esp_init();
        // Secondary UART.
        info("RF: UART1 init (%i)\n", ESP_BOOTLOADER_BAUD);
        uart_init(ESP_UART, ESP_BOOTLOADER_BAUD);
        gpio_set_function(PIN_UART1_TX, GPIO_FUNC_UART);
        gpio_set_function(PIN_UART1_RX, GPIO_FUNC_UART);
    #endif
}

void wireless_send_hid(uint8_t report_id, void *payload, uint8_t len) {
    uint8_t message[AT_HEADER_LEN+AT_HID_LEN] = {UART_CONTROL_BYTES, AT_HID, report_id,};
    memcpy(&message[AT_HEADER_LEN+1], payload, len);
    if (report_id == REPORT_MOUSE) {
        mouse_sync_add(&mouse_sync, (MouseReport*)payload);
        memcpy(&message[AT_HEADER_LEN+MOUSE_SYNC_IDX], &mouse_sync, sizeof(mouse_sync));
    }
    if (len <= AT_HID_SEQ_MAGIC_IDX - 1) {
        message[AT_HEADER_LEN + AT_HID_SEQ_MAGIC_IDX] = AT_HID_SEQ_MAGIC;
        message[AT_HEADER_LEN + AT_HID_SEQ_IDX] = diag_hid_tx_seq++;
    }
    uart_write_blocking(ESP_UART, message, AT_HEADER_LEN+AT_HID_LEN);
}

void wireless_send_webusb(Ctrl ctrl) {
    ctrl.protocol_flags = CTRL_FLAG_WIRELESS;
    uint8_t message[AT_HEADER_LEN+AT_WEBUSB_LEN] = {UART_CONTROL_BYTES, AT_WEBUSB,};
    memcpy(&message[AT_HEADER_LEN], (uint8_t*)&ctrl, AT_WEBUSB_LEN);
    uart_write_blocking(ESP_UART, message, AT_HEADER_LEN+AT_WEBUSB_LEN);
}

void wireless_send_usb_protocol(Protocol protocol) {
    uint8_t message[AT_HEADER_LEN+AT_USB_PROTOCOL_LEN] = {UART_CONTROL_BYTES, AT_USB_PROTOCOL,};
    message[AT_HEADER_LEN] = protocol;
    uart_write_blocking(ESP_UART, message, AT_HEADER_LEN+AT_USB_PROTOCOL_LEN);
}

void wireless_uart_commands() {
    static uint8_t i = 0;
    static uint8_t command = 0;
    static uint8_t payload[AT_PAYLOAD_MAX_LEN] = {0,};
    while(!uart_rx_buffer_is_empty()) {
        char c = uart_rx_buffer_getc();
        // Check control bytes.
        if (i < 3) {
            if (
                (i==0 && c==UART_CONTROL_0) ||
                (i==1 && c==UART_CONTROL_1) ||
                (i==2 && c==UART_CONTROL_2)
            ) {
                i += 1;
            } else {
                if (i > 0) diag_uart_sync_resets++;
                i = 0;
                // Redirect to RP2040 uart log.
                info("%c", c);
            }
        }
        // Get AT command.
        else if (i == 3) {
            if (c >= AT_HID && c <= AT_USB_PROTOCOL) {
                command = c;
                i += 1;
            } else {
                i = 0;
                diag_uart_unknown_at++;
                warn("UART: AT command unknown %i\n", c);
            }
        }
        // Get payload.
        else {
            payload[i-AT_HEADER_LEN] = c;
            i += 1;
            // Payload complete.
            if (command==AT_HID && i==AT_HEADER_LEN+AT_HID_LEN) {
                #ifdef DEVICE_DONGLE
                    uint32_t now = time_us_32();
                    diag_hid_rx_ok++;
                    if (payload[AT_HID_SEQ_MAGIC_IDX] == AT_HID_SEQ_MAGIC) {
                        uint8_t seq = payload[AT_HID_SEQ_IDX];
                        if (!diag_has_hid_seq) {
                            diag_has_hid_seq = true;
                            diag_last_hid_seq = seq;
                        } else {
                            uint8_t delta = (uint8_t)(seq - diag_last_hid_seq);
                            if (delta == 0 || delta > 128) {
                                diag_hid_rx_ooo++;
                            } else {
                                if (delta > 1) diag_hid_rx_lost += (delta - 1);
                                diag_last_hid_seq = seq;
                            }
                        }
                    }
                    if (payload[0] == REPORT_MOUSE) {
                        const MouseReport *mr = (const MouseReport*)&payload[1];
                        if (mr->x != 0 || mr->y != 0) {
                            if (diag_mouse_last_move_us != 0) {
                                uint32_t gap_ms = (uint32_t)(now - diag_mouse_last_move_us) / 1000;
                                if (gap_ms < 250 && gap_ms > diag_mouse_max_gap_ms) {
                                    diag_mouse_max_gap_ms = gap_ms;
                                }
                            }
                            diag_mouse_last_move_us = now;
                        }
                    }
                #endif
                if (payload[0] == REPORT_MOUSE) {
                    hid_dongle_mouse_add(mouse_sync_receive(&mouse_receiver, payload, time_us_32()));
                } else {
                    hid_report_dongle(payload[0], &payload[1]);
                }
                i = 0;
                command = 0;
            }
            else if (command==AT_WEBUSB && i==AT_HEADER_LEN+AT_WEBUSB_LEN) {
                Ctrl ctrl = {0,};
                memcpy(&ctrl, payload, AT_WEBUSB_LEN);
                #ifdef DEVICE_DONGLE
                    // Ctrl message from controller, gets read at dongle uart,
                    // and sent to the USB.
                    webusb_transfer_wired(ctrl);
                #else
                    // Ctrl message from dongle, gets read at controller uart,
                    // and is handled as if received via USB.
                    webusb_handle(ctrl);
                #endif
                i = 0;
                command = 0;
            }
            else if (command==AT_BATTERY && i==AT_HEADER_LEN+AT_BATTERY_LEN) {
                #ifdef DEVICE_ALPAKKA_V1
                    // Convert to 32 bit.
                    uint32_t battery_level = 0;
                    memcpy(&battery_level, payload, 4);
                    // Optional logging.
                    if (logging_has_mask(LOG_WIRELESS)) {
                        float normalized = ((float)battery_level - BATTERY_MIN) / BATTERY_CAPACITY;
                        float percentage = fmax(0, fmin(100, normalized * 100));
                        info("RF: Battery at %.0f%% (%lu)\n", percentage, battery_level);
                    }
                    if (battery_level < BATTERY_LOW_THRESHOLD) {
                        loop_set_battery_low(true);
                        static bool battery_low_was_triggered = false;
                        if (!battery_low_was_triggered) {
                            config_set_problem(PROBLEM_LOW_BATTERY, true);
                            battery_low_was_triggered = true;
                        }
                    } else {
                        loop_set_battery_low(false);
                    }
                #endif
                i = 0;
                command = 0;
            }
            else if (command==AT_HEARTBEAT && i==AT_HEADER_LEN+AT_HEARTBEAT_LEN) {
                #ifdef DEVICE_ALPAKKA_V1
                    uint32_t now = time_us_32();
                    if (heartbeat_received) {
                        uint32_t hb_gap_ms = (uint32_t)(now - heartbeat_received_time) / 1000;
                        if (hb_gap_ms > diag_hb_max_gap_ms) diag_hb_max_gap_ms = hb_gap_ms;
                    }
                    heartbeat_received_time = now;
                    heartbeat_received = true;
                #endif
                i = 0;
                command = 0;
            }
            else if (command==AT_USB_PROTOCOL && i==AT_HEADER_LEN+AT_USB_PROTOCOL_LEN) {
                config_set_protocol(payload[0]);
            }
        }
    }
}

void wireless_dongle_heartbeat_task() {
    int32_t timestamp = time_us_32();
    if (timestamp - heartbeat_sent_time > WIRELESS_HEARBEAT_INTERVAL_US) {
        const uint8_t message[AT_HEADER_LEN + AT_HEARTBEAT_LEN] = {
            UART_CONTROL_BYTES,
            AT_HEARTBEAT,
            1
        };
        uart_write_blocking(ESP_UART, message, sizeof(message));
        heartbeat_sent_time = timestamp;
        debug("Heartbeat sent\n");
    }
}

void wireless_controller_task() {
    hid_report_wireless();
    wireless_uart_commands();
    wireless_diag_report();
}

void wireless_dongle_task() {
    // led_task();
    wireless_dongle_heartbeat_task();
    wireless_uart_commands();
    hid_dongle_mouse_flush();
    wireless_diag_report();
}

// Forget any previous connection, called when the wireless mode starts.
void wireless_reset_connection() {
    heartbeat_received = false;
    heartbeat_received_time = time_us_32();
}

// No heartbeat for too long. There is more time to find the dongle for the first
// time (counting from the start of the wireless mode) than to recover it.
bool is_wireless_timed_out() {
    uint32_t timeout = heartbeat_received ? WIRELESS_LOST_TIMEOUT_US : WIRELESS_SEARCH_TIMEOUT_US;
    return time_us_32() - heartbeat_received_time > timeout;
}
