// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdbool.h>
#include <stdint.h>

// Reasons a failsafe can be triggered — logged and queryable for diagnostics
typedef enum {
    FAILSAFE_REASON_THROTTLE_TIMEOUT = 0,  // Remote link lost (no packets for THROTTLE_TIMEOUT_MS)
    FAILSAFE_REASON_CAN_FAULT,             // CAN bus hardware fault
    FAILSAFE_REASON_VESC_DROPOUT,          // Previously-active VESC stopped responding
    FAILSAFE_REASON_BLE_DISCONNECT,        // BLE link explicitly dropped (GATTS_DISCONNECT_EVT)
    FAILSAFE_REASON_MANUAL,                // Explicitly requested (test/debug)
} failsafe_reason_t;

void failsafe_init(void);

// Trigger the failsafe from any context (ISR-safe via task notification).
// Idempotent — calling while already active is harmless.
void failsafe_trigger(failsafe_reason_t reason);

bool failsafe_is_active(void);
failsafe_reason_t failsafe_last_reason(void);

// Attempt to clear the failsafe.  Returns true only when:
//   - All VESCs are responding, AND
//   - Max |ERPM| across all VESCs is below the stopped threshold, AND
//   - The rider is not holding throttle (lever: the byte just received).
// Intended to be called when a valid throttle packet is received.
bool failsafe_try_clear(uint16_t lever);

// Every motor essentially at rest.
bool failsafe_board_stopped(void);
