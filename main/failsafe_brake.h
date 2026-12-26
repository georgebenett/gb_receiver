// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdbool.h>
#include <stdint.h>

/*
 * What the failsafe does with the lever once the remote is back while the
 * board still rolls: braking harder than the ramp is allowed, driving is not.
 * lever: throttle byte, 128 = neutral, below = brake.
 *
 *   cc -Wall -Wextra -o /tmp/t test/test_failsafe_brake.c && /tmp/t
 */

// Fractions of each VESC's own |l_current_min|.
#define BRAKE_REL_FINAL        0.3f   // tune toward 0.2 for softer, 0.6 for harder
#define BRAKE_RAMP_DURATION_MS 10000  // from zero to BRAKE_REL_FINAL

// Remotes before 3.0.10 can rest a little off neutral (trim).
#define FAILSAFE_LEVER_REST_MAX (128 + 12)

static inline float failsafe_brake(bool stopped, uint32_t elapsed_ms, uint16_t lever) {
    if (stopped) {
        return 0.0f;
    }
    float ramp = elapsed_ms >= BRAKE_RAMP_DURATION_MS
                     ? BRAKE_REL_FINAL
                     : BRAKE_REL_FINAL * elapsed_ms / BRAKE_RAMP_DURATION_MS;
    float rider = lever < 128 ? (128 - lever) / 128.0f : 0.0f;
    return rider > ramp ? rider : ramp;
}

// A throttle still held when the board comes to rest must not launch it again.
static inline bool failsafe_may_clear(bool stopped, uint16_t lever) {
    return stopped && lever <= FAILSAFE_LEVER_REST_MAX;
}
