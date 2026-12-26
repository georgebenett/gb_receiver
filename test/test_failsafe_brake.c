// SPDX-License-Identifier: GPL-3.0-or-later
#include "../main/failsafe_brake.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void) {
    // No remote (lever at neutral): the ramp alone, then it holds.
    assert(failsafe_brake(false, 0, 128) == 0.0f);
    assert(fabsf(failsafe_brake(false, 5000, 128) - 0.15f) < 1e-6f);
    assert(failsafe_brake(false, 60000, 128) == BRAKE_REL_FINAL);

    // The remote is back: more brake counts, less does not weaken the ramp,
    // and throttle neither drives nor releases it.
    assert(failsafe_brake(false, 0, 0) == 1.0f);
    assert(failsafe_brake(false, 60000, 64) == 0.5f);
    assert(failsafe_brake(false, 60000, 120) == BRAKE_REL_FINAL);
    assert(failsafe_brake(false, 60000, 255) == BRAKE_REL_FINAL);

    // At rest the brake lets go; it ends only with the throttle released.
    assert(failsafe_brake(true, 60000, 0) == 0.0f);
    assert(!failsafe_may_clear(false, 128));
    assert(!failsafe_may_clear(true, 255) && !failsafe_may_clear(true, 160));
    assert(failsafe_may_clear(true, 128) && failsafe_may_clear(true, 0));
    printf("failsafe_brake: all tests passed\n");
}
