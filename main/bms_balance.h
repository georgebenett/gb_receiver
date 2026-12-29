// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Switches on the BMS's own cell balancing. Only that one bit is changed: the
 * start voltage, the balance window and all protection limits stay. */
#define BMS_REG_FACTORY_ENTER 0x00
#define BMS_REG_FACTORY_EXIT 0x01
#define BMS_REG_FUNCTIONS 0x2D
#define BMS_FUNCTION_BALANCE (1u << 2)

typedef enum {
    BMS_BALANCE_NOT_TRIED = 0,  // these go out in gb_status_frame_t
    BMS_BALANCE_WAS_ON = 1,
    BMS_BALANCE_SWITCHED_ON = 2,
    BMS_BALANCE_FAILED = 3,
} bms_balance_result_t;

/** Read or write one 16-bit register; true if the BMS confirmed it. */
typedef bool (*bms_reg_fn)(bool write, uint8_t reg, uint16_t *value);

static inline bms_balance_result_t bms_balance_enable(bms_reg_fn reg) {
    uint16_t enter = 0x5678, leave = 0x0000, save = 0x2828, now = 0;
    bms_balance_result_t result = BMS_BALANCE_FAILED;

    if (reg(true, BMS_REG_FACTORY_ENTER, &enter) && reg(false, BMS_REG_FUNCTIONS, &now)) {
        uint16_t want = now | BMS_FUNCTION_BALANCE;
        if (now == want) {
            result = BMS_BALANCE_WAS_ON;
        } else if (reg(true, BMS_REG_FUNCTIONS, &want) &&
                   reg(false, BMS_REG_FUNCTIONS, &now) && now == want) {
            result = BMS_BALANCE_SWITCHED_ON;
        }
    }
    // Always leave, even if entering went unanswered; save only a checked change.
    bool saving = result == BMS_BALANCE_SWITCHED_ON;
    if (!reg(true, BMS_REG_FACTORY_EXIT, saving ? &save : &leave) && saving) {
        result = BMS_BALANCE_FAILED;
    }
    return result;
}

/** Bit i set: cell i + 1 is balancing. From the basic info frame, 0 if it is
 *  too short to say. */
static inline uint16_t bms_balancing_cells(const uint8_t *frame, uint8_t data_len) {
    return data_len >= 14 ? (uint16_t)(frame[16] << 8 | frame[17]) : 0;
}
